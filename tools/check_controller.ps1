param(
    [Parameter(Mandatory)][ValidateSet('chassis', 'gimbal')][string]$Controller,
    [string]$SourceDirectory,
    [string]$OutputDirectory = (Join-Path ([IO.Path]::GetTempPath()) ("sentry-controller-" + [guid]::NewGuid().ToString('N'))),
    [switch]$OfficialNavigation
)

$ErrorActionPreference = 'Stop'
if ($OfficialNavigation -and $Controller -ne 'chassis') {
    throw 'OfficialNavigation applies to the chassis controller test.'
}
$repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$board = Join-Path $repo $Controller.ToUpperInvariant()
$fixture = Join-Path $repo 'tests/controllers'
$hal = Join-Path $repo 'tests/chassis_command'
$compiler = (Get-Command cl.exe -CommandType Application).Source
if (!$SourceDirectory) { $SourceDirectory = Join-Path $board 'RtosTask' }
if ((Resolve-Path -LiteralPath $SourceDirectory).Path -ne (Resolve-Path -LiteralPath (Join-Path $board 'RtosTask')).Path) {
    throw 'Run this script inside the complete controller source snapshot; SourceDirectory must belong to that snapshot.'
}
$build = (New-Item -ItemType Directory -Path $OutputDirectory).FullName
$rtos = (New-Item -ItemType Directory -Path (Join-Path $build 'RtosTask')).FullName
$name = $Controller + '_control'
$productionFiles = @("$name.cpp", "$name.hpp")
if ($Controller -eq 'chassis') { $productionFiles += 'chassis_control_motion.cpp' }
else { $productionFiles += 'gimbal_reference.cpp', 'gimbal_loops.cpp', 'gimbal_tuning.hpp' }
foreach ($file in $productionFiles) {
    $inputPath = Join-Path $SourceDirectory $file
    $copyPath = Join-Path $rtos $file
    Copy-Item -LiteralPath $inputPath -Destination $copyPath
    $hash = (Get-FileHash -LiteralPath $inputPath).Hash
    if ((Get-FileHash -LiteralPath $copyPath).Hash -ne $hash) { throw "Source copy differs: $file" }
    Write-Host "$file SHA-256 $hash"
}

if ($OfficialNavigation) {
    $text = [IO.File]::ReadAllText((Join-Path $board 'RtosTask/chassis_config.hpp'))
    $option = 'navigation_debug_mode{true}'
    if ([regex]::Matches($text, [regex]::Escape($option)).Count -ne 1) { throw 'Expected debug default once.' }
    $overlay = Join-Path $rtos 'chassis_config.hpp'
    [IO.File]::WriteAllText($overlay, $text.Replace($option, 'navigation_debug_mode{false}'))
    Write-Host "Official navigation config SHA-256 $((Get-FileHash -LiteralPath $overlay).Hash)"
}

$sources = @((Join-Path $rtos "$name.cpp"), (Join-Path $board 'communication/robot_state.cpp'), (Join-Path $fixture ($name + '_test.cpp')))
if ($Controller -eq 'chassis') {
    $sources += (Join-Path $rtos 'chassis_control_motion.cpp')
    $sources += (Join-Path $board 'RtosTask/chassis_command.cpp')
}
else {
    $sources += (Join-Path $rtos 'gimbal_reference.cpp')
    $sources += (Join-Path $rtos 'gimbal_loops.cpp')
}
Push-Location -LiteralPath $build
try {
    & $compiler /nologo /Bv /std:c++17 /permissive- /utf-8 /W4 /EHsc /Od /fp:precise /I $build /I $hal /I $board /I (Join-Path $board 'RtosTask') $sources /Fe:controller_check.exe 2>&1 |
        Tee-Object -FilePath 'compile.log'
    $compileExit = $LASTEXITCODE
    "Compile exit $compileExit" | Tee-Object -FilePath 'exit.log'
    if ($compileExit -ne 0) { exit $compileExit }
    & './controller_check.exe' 2>&1 | Tee-Object -FilePath 'run.log'
    $runExit = $LASTEXITCODE
    "Run exit $runExit" | Tee-Object -FilePath 'exit.log' -Append
    exit $runExit
}
finally {
    Pop-Location
}
