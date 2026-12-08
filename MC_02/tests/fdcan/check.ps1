param(
    [Parameter(Mandatory)][string]$Baseline,
    [Parameter(Mandatory)][string]$Candidate,
    [Parameter(Mandatory)][string]$Output,
    [string]$VcVars = 'C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat'
)
$ErrorActionPreference = 'Stop'
$Baseline = (Resolve-Path -LiteralPath $Baseline).Path
$Candidate = (Resolve-Path -LiteralPath $Candidate).Path
if ($Baseline -ieq $Candidate) { throw 'Baseline and candidate must use different source snapshots.' }
$fixture = (Resolve-Path -LiteralPath $PSScriptRoot).Path
$Output = (New-Item -ItemType Directory -Force -Path $Output).FullName
$sources = @(
    'user/core/HAL/CAN/interface/can_bus.cpp',
    'user/core/HAL/CAN/impl/can_bus_impl.cpp',
    'user/core/HAL/CAN/impl/can_device_impl.cpp',
    'user/core/BSP/Common/StateWatch/state_watch.cpp'
)
$fdcanSources = @(
    'user/core/HAL/FDCAN/interface/fdcan_bus.cpp',
    'user/core/HAL/FDCAN/interface/fdcan_device.cpp',
    'user/core/HAL/FDCAN/impl/fdcan_bus_impl.cpp',
    'user/core/HAL/FDCAN/impl/fdcan_device_impl.cpp',
    'user/fdcan_rx.cpp'
)
foreach ($phase in 'before', 'after') {
    $isBefore = $phase -eq 'before'
    $root = if ($isBefore) { $Baseline } else { $Candidate }
    $phaseSources = if ($isBefore) { $sources + 'user/core/HAL/CAN/interface/can_device.cpp' } else { $sources + $fdcanSources }
    $dir = (New-Item -ItemType Directory -Force -Path (Join-Path $Output $phase)).FullName
    $compilerArgs = @('/nologo', '/std:c++17', '/EHsc', '/Od', '/Zi', '/utf-8', '/fsanitize=address', '/D_USE_MATH_DEFINES', '/showIncludes',
        ('/I"{0}"' -f $fixture), ('/I"{0}"' -f $root), ('/I"{0}\user"' -f $root))
    if ($isBefore) { $compilerArgs += '/DBASELINE' }
    $compilerArgs += ('"{0}"' -f (Join-Path $fixture 'host.cpp'))
    $compilerArgs += @($phaseSources | ForEach-Object { '"{0}"' -f (Join-Path $root $_) })
    $batch = @(
        '@echo off',
        ('call "{0}" >nul' -f $VcVars),
        'if errorlevel 1 exit /b %errorlevel%',
        ('cl /Bv {0} /Fe:host.exe > compile.log 2>&1' -f ($compilerArgs -join ' ')),
        'set "compile_exit=%errorlevel%"',
        '>compile.exit echo %compile_exit%',
        'if not "%compile_exit%"=="0" exit /b %compile_exit%',
        'host.exe > run.log 2> run.stderr.log',
        'set "run_exit=%errorlevel%"',
        '>run.exit echo %run_exit%',
        'exit /b %run_exit%'
    )
    Push-Location -LiteralPath $dir
    try {
        Set-Content -LiteralPath 'run.cmd' -Value $batch -Encoding oem
        & cmd.exe /d /c run.cmd
        if ($LASTEXITCODE -ne 0) {
            Get-Content -LiteralPath 'compile.log' -Tail 12
            if (Test-Path -LiteralPath 'run.stderr.log') { Get-Content -LiteralPath 'run.stderr.log' }
            throw "$phase fixture exited $LASTEXITCODE"
        }
    }
    finally { Pop-Location }
}
$beforeHash = (Get-FileHash -LiteralPath (Join-Path $Output 'before/run.log')).Hash
$afterHash = (Get-FileHash -LiteralPath (Join-Path $Output 'after/run.log')).Hash
if ($beforeHash -ne $afterHash) { throw 'BSP trace differs between before and after' }
Get-Content -LiteralPath (Join-Path $Output 'after/run.log')
Get-Content -LiteralPath (Join-Path $Output 'after/run.stderr.log')
Write-Output "Both compile and run exits: 0. Matching BSP trace SHA-256: $afterHash"
