param(
    [Parameter(Mandatory)][string]$Source,
    [Parameter(Mandatory)][string]$Output,
    [switch]$Baseline,
    [string]$VcVars = 'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat'
)
$ErrorActionPreference = 'Stop'
$source = (Resolve-Path -LiteralPath $Source).Path
$Output = (New-Item -ItemType Directory -Path $Output -Force).FullName
$fixture = Join-Path $PSScriptRoot 'motor_bsp.cpp'
$opts = @('/nologo', '/Bv', '/EHsc', '/std:c++17', '/Od', '/Zi', '/utf-8', '/fsanitize=address',
          ('/I"{0}"' -f $source), ('/I"{0}\MDK-ARM"' -f $source))
$files = @('"{0}"' -f $fixture)
if ($Baseline) {
    $stub = (New-Item -ItemType Directory -Path (Join-Path $Output 'old-hal') -Force).FullName
    $opts += '/DMOTOR_BSP_BEFORE', ('/I"{0}"' -f $stub)
    $files += ('"{0}"' -f (Join-Path $source 'user/core/BSP/Common/StateWatch/state_watch.cpp'))
    @('#pragma once', '#include <cstdint>', 'struct CAN_HandleTypeDef {};', 'struct CAN_RxHeaderTypeDef {};') |
        Set-Content -LiteralPath (Join-Path $stub 'can.h') -Encoding ascii
    @('#pragma once', '#include <cstdint>', 'extern "C" uint32_t HAL_GetTick();') |
        Set-Content -LiteralPath (Join-Path $stub 'main.h') -Encoding ascii
}
$batch = @(
    '@echo off',
    ('call "{0}" >nul' -f $VcVars),
    'if errorlevel 1 exit /b %errorlevel%',
    ('cl {0} {1} /Fe:motor_bsp.exe >compile.log 2>&1' -f ($opts -join ' '), ($files -join ' ')),
    'set "result=%errorlevel%"',
    '>compile.exit echo %result%',
    'if not "%result%"=="0" exit /b %result%',
    'motor_bsp.exe >run.log 2>run.stderr.log',
    'set "result=%errorlevel%"',
    '>run.exit echo %result%',
    'exit /b %result%'
)
Push-Location -LiteralPath $Output
try {
    Set-Content -LiteralPath run.cmd -Value $batch -Encoding oem
    cmd.exe /d /c run.cmd
    if ($LASTEXITCODE -ne 0) {
        $result = $LASTEXITCODE
        Get-Content -LiteralPath compile.log -Tail 16
        if (Test-Path -LiteralPath run.stderr.log) { Get-Content -LiteralPath run.stderr.log }
        throw "Motor BSP fixture exited $result"
    }
    Get-Content -LiteralPath run.log, run.stderr.log
}
finally { Pop-Location }
