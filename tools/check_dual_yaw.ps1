param(
    [string]$OutputDirectory = (Join-Path ([IO.Path]::GetTempPath()) ("sentry-dual-yaw-" + [guid]::NewGuid().ToString('N')))
)

$ErrorActionPreference = 'Stop'
$compiler = (Get-Command cl.exe -CommandType Application).Source
$source = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../tests/dual_yaw_test.cpp')).Path
$build = (New-Item -ItemType Directory -Path $OutputDirectory).FullName
Push-Location -LiteralPath $build
try {
    & $compiler /nologo /Bv /std:c++17 /permissive- /utf-8 /W4 /EHsc /Od /fp:precise $source /Fe:dual_yaw_check.exe 2>&1 |
        Tee-Object -FilePath 'compile.log'
    $compileExit = $LASTEXITCODE
    "Compile exit $compileExit" | Tee-Object -FilePath 'exit.log'
    if ($compileExit -ne 0) { exit $compileExit }
    & './dual_yaw_check.exe' 2>&1 | Tee-Object -FilePath 'run.log'
    $runExit = $LASTEXITCODE
    "Run exit $runExit" | Tee-Object -FilePath 'exit.log' -Append
    exit $runExit
}
finally {
    Pop-Location
}
