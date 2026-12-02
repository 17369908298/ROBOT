param(
    [string]$SourceDirectory = (Join-Path $PSScriptRoot '../CHASSIS/RtosTask'),
    [string]$OutputDirectory = (Join-Path ([IO.Path]::GetTempPath()) ("sentry-chassis-command-" + [guid]::NewGuid().ToString('N'))),
    [switch]$ObserveFollowReset
)

$ErrorActionPreference = 'Stop'
$compiler = (Get-Command cl.exe -CommandType Application).Source
$board = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../CHASSIS')).Path
$fixture = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../tests/chassis_command')).Path
$source = (Resolve-Path -LiteralPath $SourceDirectory).Path
$build = (New-Item -ItemType Directory -Path $OutputDirectory).FullName
foreach ($name in 'chassis_command.cpp', 'chassis_command.hpp') {
    $inputPath = Join-Path $source $name
    $copyPath = Join-Path $build $name
    Copy-Item -LiteralPath $inputPath -Destination $copyPath
    $hash = (Get-FileHash -LiteralPath $inputPath).Hash
    if ((Get-FileHash -LiteralPath $copyPath).Hash -ne $hash) {
        throw "Source copy differs: $name"
    }
    Write-Host "$name SHA-256 $hash"
}

# A nonzero D gain in a host-only config copy exposes TimePid history across reset paths.
if ($ObserveFollowReset) {
    $config = [IO.File]::ReadAllText((Join-Path $board 'RtosTask/chassis_config.hpp'))
    $start = $config.IndexOf('struct FollowYaw', [StringComparison]::Ordinal)
    if ($start -lt 0) { throw 'FollowYaw config was not found' }
    $follow = $config.Substring($start)
    $gain = 'float kd{0.0f};'
    if ([regex]::Matches($follow, [regex]::Escape($gain)).Count -ne 1) {
        throw 'Expected one default FollowYaw D gain'
    }
    $overlay = (New-Item -ItemType Directory -Path (Join-Path $build 'RtosTask')).FullName
    $configPath = Join-Path $overlay 'chassis_config.hpp'
    [IO.File]::WriteAllText($configPath, $config.Substring(0, $start) + $follow.Replace($gain, 'float kd{0.01f};'))
    Write-Host "Host-only config SHA-256 $((Get-FileHash -LiteralPath $configPath).Hash)"
}

Write-Host "Compile and run logs $build"
Push-Location -LiteralPath $build
try {
    $sources = @('chassis_command.cpp', (Join-Path $board 'communication/robot_state.cpp'), (Join-Path $fixture 'chassis_command_test.cpp'))
    & $compiler /nologo /Bv /std:c++17 /permissive- /utf-8 /W4 /EHsc /Od /fp:precise /I $build /I $fixture /I $board $sources /Fe:chassis_command_check.exe 2>&1 |
        Tee-Object -FilePath 'compile.log'
    $compileExit = $LASTEXITCODE
    "Compile exit $compileExit" | Tee-Object -FilePath 'exit.log'
    if ($compileExit -ne 0) { exit $compileExit }

    $configMode = if ($ObserveFollowReset) { 'observe-reset' } else { 'default' }
    & './chassis_command_check.exe' $configMode 2>&1 | Tee-Object -FilePath 'run.log'
    $runExit = $LASTEXITCODE
    "Run exit $runExit" | Tee-Object -FilePath 'exit.log' -Append
    exit $runExit
}
finally {
    Pop-Location
}
