param(
    [Parameter(Mandatory)][string]$Output,
    [switch]$BeforeExplicitApi,
    [string]$VcVars = 'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat'
)
$ErrorActionPreference = 'Stop'
$can = Join-Path (Resolve-Path (Join-Path $PSScriptRoot '../..')).Path 'user/core/HAL/CAN'
$Output = (New-Item -ItemType Directory -Path $Output -Force).FullName
$define = if ($BeforeExplicitApi) { '/DCAN_REVIEW_BEFORE' } else { '' }
$sources = @((Join-Path $PSScriptRoot 'host.cpp'))
$sources += @('interface/can_bus.cpp','interface/can_device.cpp','impl/can_bus_impl.cpp','impl/can_device_impl.cpp') |
    ForEach-Object { Join-Path $can $_ }
$sources = ($sources | ForEach-Object { '"{0}"' -f $_ }) -join ' '
$batch = @(
    '@echo off',
    ('call "{0}" >nul' -f $VcVars),
    'if errorlevel 1 exit /b %errorlevel%',
    ('cl /nologo /Bv /EHsc /std:c++17 /Od /Zi /utf-8 /fsanitize=address {0} /I"{1}" /I"{2}\interface" {3} /Fe:host.exe >compile.log 2>&1' -f $define, $PSScriptRoot, $can, $sources),
    'set "result=%errorlevel%"',
    '>compile.exit echo %result%',
    'if not "%result%"=="0" exit /b %result%',
    'host.exe legacy >legacy.log 2>legacy.stderr.log',
    'set "result=%errorlevel%"',
    '>legacy.exit echo %result%',
    'if not "%result%"=="0" exit /b %result%',
    'host.exe lookup >lookup.log 2>lookup.stderr.log',
    'set "result=%errorlevel%"',
    '>lookup.exit echo %result%',
    'exit /b %result%'
)
Push-Location -LiteralPath $Output
try {
    Set-Content -LiteralPath run.cmd -Value $batch -Encoding oem
    cmd.exe /d /c run.cmd
    if ($LASTEXITCODE -ne 0) {
        $result = $LASTEXITCODE
        foreach ($file in 'compile.log', 'legacy.stderr.log', 'lookup.stderr.log') {
            if (Test-Path -LiteralPath $file) { Get-Content -LiteralPath $file -Tail 6 }
        }
        throw "YawId Classic CAN fixture exited $result"
    }
    Get-Content -LiteralPath legacy.log, lookup.log
}
finally { Pop-Location }
