param(
    [Parameter(Mandatory)][string]$Output,
    [string]$VcVars = 'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat'
)
$ErrorActionPreference = 'Stop'
$board = (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path
$implementation = Join-Path $board 'user\core\HAL\FDCAN\impl'
$Output = (New-Item -ItemType Directory -Path $Output -Force).FullName
$batch = @(
    '@echo off',
    ('call "{0}" >nul' -f $VcVars),
    'if errorlevel 1 exit /b %errorlevel%',
    ('cl /nologo /Bv /EHsc /std:c++17 /Od /Zi /fsanitize=address /I"{0}" /I"{1}\user" "{0}\host.cpp" "{2}\fdcan_bus_impl.cpp" "{2}\fdcan_device_impl.cpp" /Fe:host.exe >compile.log 2>&1' -f $PSScriptRoot, $board, $implementation),
    'set "result=%errorlevel%"',
    '>compile.exit echo %result%',
    'if not "%result%"=="0" exit /b %result%',
    'host.exe >run.log 2>run.stderr.log',
    'set "result=%errorlevel%"',
    '>run.exit echo %result%',
    'exit /b %result%'
)
Push-Location -LiteralPath $Output
try {
    Set-Content -LiteralPath run.cmd -Value $batch -Encoding oem
    cmd.exe /d /c run.cmd
    $result = $LASTEXITCODE
    if ($result -ne 0) {
        Get-Content -LiteralPath compile.log -Tail 14
        if (Test-Path -LiteralPath run.stderr.log) { Get-Content -LiteralPath run.stderr.log }
        throw "Classic CAN host fixture exited $result"
    }
    Get-Content -LiteralPath run.log
}
finally { Pop-Location }
