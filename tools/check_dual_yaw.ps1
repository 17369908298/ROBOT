param(
    [string]$OutputDirectory = (Join-Path ([IO.Path]::GetTempPath()) ("sentry-dual-yaw-" + [guid]::NewGuid().ToString('N'))),
    [ValidateSet('All', 'GIMBAL', 'MC_02')][string]$Board = 'All'
)

$ErrorActionPreference = 'Stop'
$compiler = (Get-Command cl.exe -CommandType Application).Source
$repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$root = (New-Item -ItemType Directory -Path $OutputDirectory).FullName

function Test-Fixture($Name, $Source, $IncludeRoot) {
    $build = (New-Item -ItemType Directory -Path (Join-Path $root $Name)).FullName
    Push-Location -LiteralPath $build
    try {
        $includes = @()
        if ($IncludeRoot) {
            $includes = @('/I', $IncludeRoot)
        }
        Write-Host "Dual yaw fixture $Name"
        & $compiler /nologo /Bv /std:c++17 /permissive- /utf-8 /W4 /EHsc /Od /fp:precise @includes $Source /Fe:dual_yaw_check.exe 2>&1 |
            Tee-Object -FilePath 'compile.log'
        $compileExit = $LASTEXITCODE
        "Compile exit $compileExit" | Tee-Object -FilePath 'exit.log'
        if ($compileExit -ne 0) { exit $compileExit }
        & './dual_yaw_check.exe' 2>&1 | Tee-Object -FilePath 'run.log'
        $runExit = $LASTEXITCODE
        "Run exit $runExit" | Tee-Object -FilePath 'exit.log' -Append
        if ($runExit -ne 0) { exit $runExit }
    }
    finally {
        Pop-Location
    }
}

$boards = if ($Board -eq 'All') { 'GIMBAL', 'MC_02' } else { $Board }
foreach ($name in $boards) {
    $boardRoot = Join-Path $repo $name
    $header = Join-Path $boardRoot 'user/core/Alg/Omni/dual_yaw_algorithm.hpp'
    Write-Host "$header SHA-256 $((Get-FileHash -LiteralPath $header).Hash)"
    Test-Fixture $name (Join-Path $repo 'tests/dual_yaw_algorithm_test.cpp') $boardRoot
}
Test-Fixture 'transport' (Join-Path $repo 'tests/dual_yaw_transport_test.cpp')
