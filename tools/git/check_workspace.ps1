[CmdletBinding()]
param([Alias('Repository')][string]$ScanPath = '.')

# Dot-sourced by the two write-side entry points to share read-only Git and path handling.
$GovernanceUtf8 = New-Object System.Text.UTF8Encoding($false, $true)
$GovernanceOperations = @('MERGE_HEAD','CHERRY_PICK_HEAD','REVERT_HEAD','rebase-merge',
    'rebase-apply','sequencer','BISECT_START','index.lock')
$GovernanceParams = '(?i)^(CHASSIS|GIMBAL)/RtosTask/[^/]+_(config|tuning)\.hpp$'
$GovernanceLogs = @('CHASSIS/MDK-ARM/JLinkLog.txt', 'GIMBAL/MDK-ARM/JLinkLog.txt')
$GovernanceOutputs = '(?i)^(CHASSIS/MDK-ARM/Board_C_F407|GIMBAL/MDK-ARM/Hero_gimbal)/[^/]+\.(axf|d|dep|hex|htm|iex|lnp|map|o|sct|lst|crf)$'

function Stop-Governance([string]$Message, [int]$Code = 2) {
    $failure = New-Object System.InvalidOperationException($Message)
    $failure.Data['GovernanceExitCode'] = $Code
    throw $failure
}

function Get-GovernanceErrorCode($ErrorRecord) {
    $failure = $ErrorRecord.Exception
    while ($null -ne $failure) {
        if ($failure.Data.Contains('GovernanceExitCode')) { return $failure.Data['GovernanceExitCode'] }
        $failure = $failure.InnerException
    }
    return 3
}

function Assert-GitEnvironment {
    foreach ($name in 'GIT_DIR','GIT_WORK_TREE','GIT_INDEX_FILE','GIT_COMMON_DIR','GIT_NAMESPACE',
        'GIT_OBJECT_DIRECTORY','GIT_ALTERNATE_OBJECT_DIRECTORIES') {
        if ([Environment]::GetEnvironmentVariable($name)) { Stop-Governance "Unset $name before using this tool." }
    }
    if (!(Get-Command git -CommandType Application -ErrorAction SilentlyContinue)) {
        Stop-Governance 'Git was not found on PATH.' 3
    }
}

# ProcessStartInfo.ArgumentList is unavailable in Windows PowerShell 5.1.
function ConvertTo-WindowsGitArgument([string]$Argument) {
    '"' + [regex]::Replace([regex]::Replace($Argument, '(\\*)"', '$1$1\"'), '(\\+)$', '$1$1') + '"'
}

function Invoke-GovernanceGit {
    param([string]$Directory, [string[]]$Arguments, [int[]]$Allowed = @(0), [byte[]]$InputBytes, [string]$PrivateIndex)
    $start = New-Object System.Diagnostics.ProcessStartInfo
    $start.FileName = (Get-Command git -CommandType Application -ErrorAction Stop | Select-Object -First 1).Source
    $start.WorkingDirectory = $Directory
    $start.UseShellExecute = $false
    $start.CreateNoWindow = $true
    $start.RedirectStandardOutput = $true
    $start.RedirectStandardError = $true
    $start.RedirectStandardInput = $null -ne $InputBytes
    if ($PrivateIndex) { $start.EnvironmentVariables["GIT_INDEX_FILE"] = $PrivateIndex }
    $gitArguments = @('--no-optional-locks','-c','core.fsmonitor=false','-c','diff.autoRefreshIndex=false') + $Arguments
    if ($start.PSObject.Properties['ArgumentList']) {
        foreach ($argument in $gitArguments) { $start.ArgumentList.Add([string]$argument) }
    } else {
        $start.Arguments = ($gitArguments | ForEach-Object { ConvertTo-WindowsGitArgument $_ }) -join ' '
    }
    $process = New-Object System.Diagnostics.Process
    $process.StartInfo = $start
    $buffer = New-Object System.IO.MemoryStream
    try {
        [void]$process.Start()
        $reader = $process.StandardOutput.BaseStream.CopyToAsync($buffer)
        $errors = $process.StandardError.ReadToEndAsync()
        if ($null -ne $InputBytes) {
            $stdin = $process.StandardInput.BaseStream
            $stdin.Write($InputBytes, 0, $InputBytes.Length)
            $stdin.Close()
        }
        $process.WaitForExit()
        [void]$reader.GetAwaiter().GetResult()
        $message = $errors.GetAwaiter().GetResult()
        $code = $process.ExitCode
        if ($code -notin $Allowed) {
            Stop-Governance "git $($Arguments[0]) failed ($code). $message"
        }
        $data = $buffer.ToArray()
        [pscustomobject]@{ Code = $code; Bytes = $data; Text = $GovernanceUtf8.GetString($data) }
    } finally {
        $buffer.Dispose()
        $process.Dispose()
    }
}

function Split-GitNull([string]$Text) {
    foreach ($entry in $Text.Split([char]0)) { if ($entry.Length) { $entry } }
}

function Test-SameBytes([byte[]]$A, [byte[]]$B) {
    [Convert]::ToBase64String($A) -ceq [Convert]::ToBase64String($B)
}

function Get-LiteralFullPath([string]$Path) {
    if (!$Path -or $Path -match '^[^\\/]+::' -or $Path -match '^\.[A-Za-z]+:') {
        Stop-Governance "Expected a filesystem path: $Path" 3
    }
    $provider = $null
    $drive = $null
    $resolved = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Path, [ref]$provider, [ref]$drive)
    if ($provider.Name -ne 'FileSystem') { Stop-Governance "Expected a filesystem path: $Path" 3 }
    $full = [IO.Path]::GetFullPath($resolved)
    $itemPath = $full
    while ($itemPath) {
        try {
            $attributes = [IO.File]::GetAttributes($itemPath)
            if ($attributes -band [IO.FileAttributes]::ReparsePoint) {
                Stop-Governance "Reparse points require separate handling: $itemPath"
            }
        } catch [IO.FileNotFoundException] {
        } catch [IO.DirectoryNotFoundException] {
        }
        $itemPath = [IO.Path]::GetDirectoryName($itemPath)
    }
    $full
}

function Test-WithinPath([string]$Parent, [string]$Child) {
    $base = $Parent.TrimEnd('\','/')
    $item = $Child.TrimEnd('\','/')
    $item.Equals($base, [StringComparison]::OrdinalIgnoreCase) -or
        $item.StartsWith($base + [IO.Path]::DirectorySeparatorChar, [StringComparison]::OrdinalIgnoreCase)
}

function Get-RepoPath([string]$Root, [string]$Relative) {
    if (!$Relative -or $Relative -match '[:\\\x00-\x1f]' -or [IO.Path]::IsPathRooted($Relative) -or
        $Relative -match '(?i)(^|/)([.]git|[.]|[.][.]|)(/|$)' -or $Relative -match '[. ](/|$)') {
        Stop-Governance "Unsafe or unsupported repository path: $Relative"
    }
    $full = Get-LiteralFullPath (Join-Path $Root $Relative)
    if (!(Test-WithinPath $Root $full)) { Stop-Governance "Path leaves the repository: $Relative" }
    $full
}

function Get-GitRoot([string]$Path) {
    $dir = Get-LiteralFullPath $Path
    if (![IO.Directory]::Exists($dir)) { Stop-Governance "Directory does not exist: $dir" 3 }
    Get-LiteralFullPath ((Invoke-GovernanceGit $dir @('rev-parse','--show-toplevel')).Text.TrimEnd([char]13,[char]10))
}

function Get-GitPath([string]$Root, [string]$Name) {
    Get-LiteralFullPath ((Invoke-GovernanceGit $Root @('rev-parse','--path-format=absolute','--git-path',$Name)).Text.TrimEnd([char]13,[char]10))
}

function Get-Operations([string]$Root) {
    foreach ($name in $GovernanceOperations) {
        if (Test-Path -LiteralPath (Get-GitPath $Root $name)) { $name }
    }
}

function Get-WorktreePaths([string]$Root) {
    $list = Invoke-GovernanceGit $Root @('worktree','list','--porcelain','-z')
    foreach ($record in Split-GitNull $list.Text) {
        if ($record.StartsWith('worktree ')) { Get-LiteralFullPath $record.Substring(9) }
    }
}

function Get-BranchDistance([string]$Root) {
    $result = Invoke-GovernanceGit $Root @('rev-list','--left-right','--count','refs/heads/main...refs/remotes/origin/main') @(0,128)
    if ($result.Code -ne 0) { return $null }
    if ($result.Text.Trim() -notmatch '^(\d+)\s+(\d+)$') { Stop-Governance 'Could not parse main / origin/main divergence.' }
    [pscustomobject]@{ Ahead = [int]$Matches[1]; Behind = [int]$Matches[2] }
}

function Invoke-WorkspaceDiff([string]$Root, [string[]]$Arguments) {
    # Git diff refreshes stat entries on disk even with --no-optional-locks.
    # Use a private byte copy so ordinary diff filtering cannot change the real index.
    $index = Get-GitPath $Root 'index'
    $probe = [IO.Path]::GetTempFileName()
    try {
        [IO.File]::Copy($index,$probe,$true)
        Invoke-GovernanceGit $Root (@('-c','diff.autoRefreshIndex=true')+$Arguments) -PrivateIndex $probe
    } finally {
        [IO.File]::Delete($probe)
    }
}

function Get-WorkspaceStatus([string]$Root) {
    $diff = @('diff','--no-ext-diff','--no-textconv','--no-color','--no-relative')
    @{
        Status = Invoke-GovernanceGit $Root @('status','--porcelain=v2','-z','--untracked-files=all','--renames')
        Staged = Invoke-WorkspaceDiff $Root ($diff + @('--cached','--name-status','--find-renames','-z'))
        Unstaged = Invoke-WorkspaceDiff $Root ($diff + @('--name-status','--find-renames','-z'))
        StagedNames = Invoke-WorkspaceDiff $Root ($diff + @('--cached','--name-only','--no-renames','-z'))
        UnstagedNames = Invoke-WorkspaceDiff $Root ($diff + @('--name-only','--no-renames','-z'))
        Untracked = Invoke-GovernanceGit $Root @('ls-files','--others','--exclude-standard','-z')
        Ignored = Invoke-GovernanceGit $Root @('ls-files','--others','--ignored','--exclude-standard','-z')
    }
}

function Show-WorkspaceChanges($State) {
    $hasWarnings = $false
    foreach ($key in 'Staged','Unstaged','Untracked') {
        $records = @(Split-GitNull $State[$key].Text)
        if ($records.Count) {
            $hasWarnings = $true
            Write-Host "[WARN] $key entries:"
            foreach ($record in $records) { Write-Host "  $record" }
        }
    }
    foreach ($key in 'StagedNames','UnstagedNames') {
        foreach ($entry in Split-GitNull $State[$key].Text) {
            if ($entry -match $GovernanceParams) { Write-Host "[WARN] Parameter $key : $entry" }
        }
    }
    return $hasWarnings
}

function Invoke-WorkspaceCheck([string]$Path) {
    Assert-GitEnvironment
    $root = Get-GitRoot $Path
    $common = (Invoke-GovernanceGit $root @('rev-parse','--path-format=absolute','--git-common-dir')).Text.Trim()
    $head = (Invoke-GovernanceGit $root @('rev-parse','--verify','HEAD')).Text.Trim()
    $branch = (Invoke-GovernanceGit $root @('symbolic-ref','--short','--quiet','HEAD') @(0,1)).Text.Trim()
    Write-Host "[OK] Repository: $root"
    Write-Host "[OK] Common directory: $common"
    Write-Host "[OK] HEAD: $head  Branch: $branch"
    $operations = @(Get-Operations $root)
    $unmerged = (Invoke-GovernanceGit $root @('ls-files','--unmerged','-z')).Text
    if ($operations.Count -or $unmerged) {
        Stop-Governance "Unresolved index entries or Git operations: $($operations -join ', ')"
    }
    Write-Host '[OK] No merge conflict or in-progress Git operation.'
    $state = Get-WorkspaceStatus $root
    $warn = Show-WorkspaceChanges $state
    $distance = Get-BranchDistance $root
    if ($null -eq $distance) {
        Write-Host '[WARN] Local main or cached origin/main is unavailable.'
        $warn = $true
    } else {
        Write-Host "[OK] Local main vs cached origin/main: ahead $($distance.Ahead), behind $($distance.Behind)."
        if ($distance.Ahead -or $distance.Behind) { $warn = $true }
    }
    $tracked = (Invoke-GovernanceGit $root @('ls-files','-z')).Text
    foreach ($entry in Split-GitNull $tracked) {
        if ($entry -match '(?i)(^|/)JLinkLog\.txt$') { Write-Host "[INFO] Tracked J-Link log: $entry" }
    }
    foreach ($entry in Split-GitNull $state.Ignored.Text) {
        if ($entry -notmatch $GovernanceOutputs) {
            Write-Host "[WARN] Ignored local file: $entry"
            $warn = $true
        }
    }
    $trees = (Invoke-GovernanceGit $root @('worktree','list','--porcelain')).Text.TrimEnd()
    $stash = (Invoke-GovernanceGit $root @('stash','list','--format=%gd %H')).Text.TrimEnd()
    $version = (Invoke-GovernanceGit $root @('--version')).Text.Trim()
    Write-Host "[INFO] $version"
    Write-Host $trees
    if ($stash) { Write-Host $stash }
    foreach ($key in 'core.autocrlf','core.eol','core.safecrlf') {
        $config = (Invoke-GovernanceGit $root @('config','--show-origin','--get',$key) @(0,1)).Text.Trim()
        if ($config) { Write-Host "[INFO] ${key}: $config" }
    }
    if ($warn) { return 1 }
    return 0
}

if ($MyInvocation.InvocationName -ne '.') {
    $ErrorActionPreference = 'Stop'
    try { exit (Invoke-WorkspaceCheck $ScanPath) } catch {
        [Console]::Error.WriteLine($_.Exception.Message)
        exit (Get-GovernanceErrorCode $_)
    }
}
