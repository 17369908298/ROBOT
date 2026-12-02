param(
    [string]$OutputDirectory = (Join-Path ([IO.Path]::GetTempPath()) ("sentry-board-link-" + [guid]::NewGuid().ToString('N')))
)

$ErrorActionPreference = 'Stop'
$repo = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$fixture = Join-Path $repo 'tests/board_link'
$common = Join-Path $repo 'tests/controllers'
$compiler = (Get-Command cl.exe -CommandType Application).Source
$root = (New-Item -ItemType Directory -Path $OutputDirectory).FullName
foreach ($role in 'CHASSIS', 'GIMBAL') {
    $build = (New-Item -ItemType Directory -Path (Join-Path $root $role)).FullName
    foreach ($header in 'main.h', 'usart.h', 'FreeRTOS.h', 'task.h', 'cmsis_os.h', 'tim.h') {
        Set-Content -LiteralPath (Join-Path $build $header) -Value '#include "host_hal.hpp"' -Encoding ascii
    }
    $board = Join-Path $repo $role
    $sources = @(
        (Join-Path $repo 'shared/boards_communication.cpp'),
        (Join-Path $board 'communication/robot_state.cpp'),
        (Join-Path $fixture 'board_link_test.cpp')
    )
    if ($role -eq 'CHASSIS') {
        $sources += @(
            (Join-Path $board 'user/core/BSP/RemoteControl/DT7.cpp'),
            (Join-Path $board 'user/core/BSP/Common/StateWatch/state_watch.cpp')
        )
    }
    Push-Location -LiteralPath $build
    try {
        & $compiler /nologo /Bv /std:c++17 /permissive- /utf-8 /W4 /EHsc /Od "/DSENTRY_$role" /I $build /I $fixture /I $common /I $board /I (Join-Path $board 'user/core') /I (Join-Path $board 'RtosTask') $sources /Fe:board_link_check.exe 2>&1 |
            Tee-Object -FilePath 'compile.log'
        $compileExit = $LASTEXITCODE
        "Compile exit $compileExit" | Tee-Object -FilePath 'exit.log'
        if ($compileExit -ne 0) { exit $compileExit }
        & './board_link_check.exe' (Join-Path $fixture 'wire_vectors.txt') 2>&1 | Tee-Object -FilePath 'run.log'
        $runExit = $LASTEXITCODE
        "Run exit $runExit" | Tee-Object -FilePath 'exit.log' -Append
        if ($runExit -ne 0) { exit $runExit }
    }
    finally {
        Pop-Location
    }
}
