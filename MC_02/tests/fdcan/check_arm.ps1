param(
    [Parameter(Mandatory)][string]$Candidate,
    [Parameter(Mandatory)][string]$Output,
    [string]$ArmBin = $env:SENTRY_ARM_BIN
)
$ErrorActionPreference = 'Stop'
if (-not $ArmBin) {
    $ArmBin = Split-Path -Parent (Get-Command armclang.exe -CommandType Application).Source
}
$armclang = (Resolve-Path -LiteralPath (Join-Path $ArmBin 'armclang.exe')).Path
$armlink = (Resolve-Path -LiteralPath (Join-Path $ArmBin 'armlink.exe')).Path
$fromelf = (Resolve-Path -LiteralPath (Join-Path $ArmBin 'fromelf.exe')).Path
$Candidate = (Resolve-Path -LiteralPath $Candidate).Path
$projectDir = Join-Path $Candidate 'MDK-ARM'
[xml]$project = Get-Content -Raw -LiteralPath (Join-Path $projectDir 'tank_gimbal.uvprojx')
$target = $project.Project.Targets.Target | Where-Object TargetName -CEQ 'tank_gimbal'
$group = $target.Groups.Group | Where-Object GroupName -CEQ 'Application/User/FDCAN'
$boardFiles = $target.Groups.Group.Files.File | Where-Object {
    $_.FileName -cin 'stm32h7xx_it.c', 'stm32h7xx_hal_fdcan.c'
}
if (@($group.Files.File).Count -ne 9 -or @($boardFiles).Count -ne 2) {
    throw 'tank_gimbal is missing the FDCAN application units, IRQ handlers, or vendor HAL.'
}

$Output = (New-Item -ItemType Directory -Force -Path $Output).FullName
function Invoke-LoggedTool {
    param([string]$Tool, [string]$Record, [string[]]$ToolArgs)
    ConvertTo-Json -Depth 3 -InputObject (@($Tool) + $ToolArgs) |
        Set-Content -LiteralPath (Join-Path $Output "$Record.args.json")
    & $Tool @ToolArgs > (Join-Path $Output "$Record.log") 2>&1
    $result = $LASTEXITCODE
    Set-Content -LiteralPath (Join-Path $Output "$Record.exit") -Value $result
    if ($result -ne 0) {
        Get-Content -LiteralPath (Join-Path $Output "$Record.log") -Tail 25
        throw "$Record exited $result"
    }
}

Invoke-LoggedTool -Tool $armclang -Record 'armclang-version' -ToolArgs @('--version')
Invoke-LoggedTool -Tool $armlink -Record 'armlink-version' -ToolArgs @('--vsn')
$includes = $target.TargetOption.TargetArmAds.Cads.VariousControls.IncludePath -split ';' |
    Where-Object { $_ } |
    ForEach-Object { '-I' + [IO.Path]::GetFullPath((Join-Path $projectDir $_)) }
$targetArgs = @('--target=arm-arm-none-eabi', '-mcpu=cortex-m7', '-mfpu=fpv5-d16',
    '-mfloat-abi=hard', '-fshort-wchar', '-fshort-enums', '-ffunction-sections', '-fdata-sections',
    '-DUSE_HAL_DRIVER', '-DSTM32H723xx', '-H') + $includes
$fixture = Join-Path $Candidate 'tests\fdcan\arm_link_probe.cpp'
$sources = @($fixture) + @(@($group.Files.File) + @($boardFiles) | ForEach-Object {
    (Resolve-Path -LiteralPath (Join-Path $projectDir $_.FilePath)).Path
})
$objects = foreach ($source in $sources) {
    if (-not $source.StartsWith($Candidate + [IO.Path]::DirectorySeparatorChar,
            [StringComparison]::OrdinalIgnoreCase)) {
        throw "Source must come from the candidate snapshot: $source"
    }
    $name = [IO.Path]::GetFileNameWithoutExtension($source)
    $obj = Join-Path $Output "$name.o"
    $standard = if ($source.EndsWith('.cpp')) { '-std=c++17' } else { '-std=c11' }
    Invoke-LoggedTool -Tool $armclang -Record $name -ToolArgs ($targetArgs + @($standard, '-c', $source, '-o', $obj))
    $obj
}

# Armlink checks unresolved references before dropping their sections. Check the
# real IRQ object's relocations separately, so the probe needs no DMA/USB stubs.
$irqObject = Join-Path $Output 'stm32h7xx_it.o'
Invoke-LoggedTool -Tool $fromelf -Record 'irq-relocations' -ToolArgs @('--text', '-r', $irqObject)
$relocations = Get-Content -Raw -LiteralPath (Join-Path $Output 'irq-relocations.log')
foreach ($port in 1..3) {
    $handler = 'FDCAN{0}_IT0_IRQHandler' -f $port
    $section = [regex]::Match($relocations, "(?ms)^\*\* Section #\d+ '\.rel\.text\.$handler'.*?(?=^\*\* Section|\z)")
    $irqCalls = @([regex]::Matches($section.Value, 'R_ARM_THM_CALL\s+\d+\s+(\w+)') |
        ForEach-Object { $_.Groups[1].Value })
    if (($irqCalls -join ',') -cne 'HAL_FDCAN_IRQHandler,mc02_fdcan_rx_recover_irq' -or
        $section.Value -cnotmatch "\bhfdcan$port\s+Ref") {
        throw "$handler does not call HAL then the recovery tail with its handle."
    }
}
$objects = @($objects | Where-Object { $_ -ne $irqObject })
foreach ($symbolSource in @{ Name = 'application'; Object = 'fdcan_rx'; Binding = 'Gb' },
                          @{ Name = 'vendor'; Object = 'stm32h7xx_hal_fdcan'; Binding = 'Wk' }) {
    $record = "$($symbolSource.Name)-symbols"
    $obj = Join-Path $Output "$($symbolSource.Object).o"
    Invoke-LoggedTool -Tool $fromelf -Record $record -ToolArgs @('--text', '-s', $obj)
    $binding = Get-Content -LiteralPath (Join-Path $Output "$record.log") |
        Where-Object { $_ -cmatch "^\s+\d+\s+HAL_FDCAN_RxFifo0Callback\s+0x[0-9a-fA-F]+\s+$($symbolSource.Binding)\s+\d+\s+Code" }
    if (@($binding).Count -ne 1) { throw "Unexpected FIFO0 callback binding in $obj" }
}

$map = Join-Path $Output 'probe.map'
$axf = Join-Path $Output 'probe.axf'
$linkArgs = @('--entry=mc02_link_probe', '--remove', '--info=sizes', '--map', '--symbols',
    "--list=$map", "--output=$axf") + $objects
Invoke-LoggedTool -Tool $armlink -Record 'link' -ToolArgs $linkArgs
$symbols = Get-Content -LiteralPath $map
$required = @('HAL_FDCAN_RxFifo0Callback', 'HAL_FDCAN_IRQHandler',
    'mc02_fdcan_rx_recover_irq', 'mc02_fdcan_rx_poll', 'mc02_fdcan_rx_get_stats')
$verified = foreach ($symbol in $required) {
    $matchesForSymbol = @($symbols -cmatch ('^\s+' + [regex]::Escape($symbol) + '\s+0x[0-9a-fA-F]+\s+Thumb Code\s'))
    if ($matchesForSymbol.Count -ne 1) { throw "Expected a single code symbol for $symbol in $map" }
    $matchesForSymbol[0].Trim()
}
$stateWatch = @($symbols -cmatch 'StateWatch.*UpdateLastTime.*Thumb Code')
if ($stateWatch.Count -ne 1) { throw "Expected StateWatch::UpdateLastTime() in $map" }
$verified += $stateWatch[0].Trim()
$verified | Set-Content -LiteralPath (Join-Path $Output 'verified-symbols.txt')
$verified
