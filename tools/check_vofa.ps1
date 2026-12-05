param(
    [string]$Source = (Join-Path $PSScriptRoot '../GIMBAL/RtosTask/control_task.cpp'),
    [string]$OutputDirectory = (Join-Path ([IO.Path]::GetTempPath()) ("sentry-vofa-" + [guid]::NewGuid().ToString('N')))
)

$ErrorActionPreference = 'Stop'
$compiler = (Get-Command cl.exe -CommandType Application).Source
$fixture = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '../tests/vofa')).Path
$sourceFile = (Resolve-Path -LiteralPath $Source).Path
$build = (New-Item -ItemType Directory -Path $OutputDirectory).FullName

# A byte-identical copy lets the quoted production include names resolve to test-only shims.
$copy = Join-Path $build 'control_task.cpp'
Copy-Item -LiteralPath $sourceFile -Destination $copy
$sourceHash = (Get-FileHash -LiteralPath $sourceFile).Hash
if ((Get-FileHash -LiteralPath $copy).Hash -ne $sourceHash) {
    throw 'Production source copy differs from its input.'
}
foreach ($header in 'control_task.hpp', 'FreeRTOS.h', 'task.h', 'gimbal_control.hpp', 'shooter_control.hpp', 'usart.h') {
    Set-Content -LiteralPath (Join-Path $build $header) -Value '#include "vofa_stubs.hpp"' -Encoding ascii
}

Write-Host "Source SHA-256 $sourceHash"
Write-Host "Compile and run logs $build"
Push-Location -LiteralPath $build
try {
    & $compiler /nologo /Bv /std:c++17 /permissive- /utf-8 /W4 /EHsc /Od /I $fixture control_task.cpp (Join-Path $fixture 'control_task_vofa.cpp') /Fe:vofa_check.exe 2>&1 |
        Tee-Object -FilePath 'compile.log'
    $compileExit = $LASTEXITCODE
    "Compile exit $compileExit" | Tee-Object -FilePath 'exit.log'
    if ($compileExit -ne 0) { exit $compileExit }

    & './vofa_check.exe' 2>&1 | Tee-Object -FilePath 'run.log'
    $runExit = $LASTEXITCODE
    "Run exit $runExit" | Tee-Object -FilePath 'exit.log' -Append
    exit $runExit
}
finally {
    Pop-Location
}
