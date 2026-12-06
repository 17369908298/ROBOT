[CmdletBinding()]
param(
    [string]$Repository = '.',
    [string]$BackupRoot,
    [string[]]$Protect = @()
)

. (Join-Path $PSScriptRoot 'check_workspace.ps1')
$ErrorActionPreference = 'Stop'
$DiffOptions = @('diff','--no-ext-diff','--no-textconv','--no-color','--no-relative')
$ConfigKeys = @('core.autocrlf','core.eol','core.safecrlf','core.filemode','core.symlinks',
    'core.ignorecase','core.excludesFile','core.attributesFile')

function Get-Fingerprint([string]$Path) {
    $before = Get-Item -LiteralPath $Path -Force
    if ($before.PSIsContainer) { Stop-Governance "Expected a regular file: $Path" }
    $stream = [IO.File]::OpenRead($Path)
    $algorithm = [Security.Cryptography.SHA256]::Create()
    try { $hash = [BitConverter]::ToString($algorithm.ComputeHash($stream)).Replace('-','').ToLowerInvariant() }
    finally { $algorithm.Dispose(); $stream.Dispose() }
    $after = Get-Item -LiteralPath $Path -Force
    if ($before.Length -ne $after.Length -or $before.LastWriteTimeUtc -ne $after.LastWriteTimeUtc) {
        Stop-Governance "File was modified during capture: $Path"
    }
    [pscustomobject]@{ Size=$before.Length; SHA256=$hash }
}

function Write-BackupJson($Path, $Value) {
    [IO.File]::WriteAllText($Path, ($Value | ConvertTo-Json -Depth 10) + "`n", $GovernanceUtf8)
}

function Convert-IndexRecord($Record) {
    if ($Record -cnotmatch '^(100644|100755|160000) ([0-9a-f]+) 0\t(.+)$') {
        Stop-Governance 'The index contains an unsupported mode or an unresolved stage.'
    }
    [pscustomobject]@{ Mode=$Matches[1]; Object=$Matches[2]; Path=$Matches[3] }
}

function Get-BackupAttributes($Root, $Paths, $Selector) {
    if (!$Paths.Count) { return [pscustomobject]@{ Bytes=[byte[]]@() } }
    $data = $GovernanceUtf8.GetBytes(($Paths -join [char]0) + [char]0)
    $attributes = Invoke-GovernanceGit $Root (@('check-attr','--all','-z','--stdin') + $Selector) -InputBytes $data
    $fields = $attributes.Text.Split([char]0)
    for ($i=0; $i+2 -lt $fields.Count; $i+=3) {
        if ($fields[$i+1] -cin @('filter','working-tree-encoding') -and $fields[$i+2] -cne 'unset') {
            Stop-Governance "External Git conversion attribute on $($fields[$i]); protect it separately."
        }
    }
    $attributes
}

function Get-BackupState([string]$Root) {
    $ops = @(Get-Operations $Root)
    if ($ops.Count) { Stop-Governance "In-progress Git operation: $($ops -join ', ')" }
    if ((Invoke-GovernanceGit $Root @('rev-parse','--shared-index-path')).Text.Trim()) {
        Stop-Governance 'Split-index metadata requires separate handling.'
    }
    $index = Invoke-GovernanceGit $Root @('ls-files','--stage','-z')
    $entries = @(Split-GitNull $index.Text | ForEach-Object { Convert-IndexRecord $_ })
    $flags = Invoke-GovernanceGit $Root @('ls-files','-v','-z')
    foreach ($entry in Split-GitNull $flags.Text) {
        if (!$entry.StartsWith('H ')) { Stop-Governance "Unsupported index flag on $entry" }
    }
    $head = (Invoke-GovernanceGit $Root @('rev-parse','--verify','HEAD^{commit}')).Text.Trim()
    $tree = @(Split-GitNull (Invoke-GovernanceGit $Root @('ls-tree','-r','-z',$head)).Text)
    $headLinks = @{}
    $headPaths = foreach ($line in $tree) {
        if ($line -cnotmatch '^(100644|100755|160000) (blob|commit) ([0-9a-f]+)\t(.+)$') {
            Stop-Governance 'HEAD contains an unsupported tree mode.'
        }
        if ($Matches[1] -eq '160000') { $headLinks[$Matches[4]] = $Matches[3] }
        else { $Matches[4] }
    }
    $gitlinks = [ordered]@{}
    $tracked = foreach ($entry in $entries) {
        if ($entry.Mode -eq '160000') {
            if (!$headLinks.ContainsKey($entry.Path) -or $headLinks[$entry.Path] -cne $entry.Object) {
                Stop-Governance "Changed gitlink: $($entry.Path)"
            }
            $p = Get-RepoPath $Root $entry.Path
            if (Test-Path -LiteralPath $p) {
                if (![IO.Directory]::Exists($p) -or [IO.Directory]::EnumerateFileSystemEntries($p).GetEnumerator().MoveNext()) {
                    Stop-Governance "Gitlink contains local content: $($entry.Path)"
                }
            }
            $gitlinks[$entry.Path] = $entry.Object
        } else { $entry.Path }
    }
    if ($gitlinks.Count -ne $headLinks.Count) { Stop-Governance 'A base gitlink has been removed or changed.' }
    $protectedIndexPaths = @(@($tracked) + @($headPaths) | Sort-Object -CaseSensitive -Unique | Where-Object { $_ })
    $attributes = Get-BackupAttributes $Root $protectedIndexPaths @()
    $indexAttrs = Get-BackupAttributes $Root $protectedIndexPaths @('--cached')
    $headAttrs = Get-BackupAttributes $Root $protectedIndexPaths @("--source=$head")
    $visible = Invoke-WorkspaceDiff $Root ($DiffOptions + @('--cached','--raw','-z','--ita-visible-in-index'))
    $invisible = Invoke-WorkspaceDiff $Root ($DiffOptions + @('--cached','--raw','-z','--ita-invisible-in-index'))
    if (!(Test-SameBytes $visible.Bytes $invisible.Bytes)) { Stop-Governance 'Intent-to-add entries require separate handling.' }

    $state = Get-WorkspaceStatus $Root
    $state.Index = $index
    $state.Flags = $flags
    $state.Attributes = $attributes
    $state.IndexAttributes = $indexAttrs
    $state.HeadAttributes = $headAttrs
    $state.Head = $head
    $state.Branch = (Invoke-GovernanceGit $Root @('symbolic-ref','--quiet','--short','HEAD') @(0,1)).Text.Trim()
    $state.Format = (Invoke-GovernanceGit $Root @('rev-parse','--show-object-format')).Text.Trim()
    $state.Tracked = @($tracked)
    $state.Gitlinks = $gitlinks
    $state.IndexSha256 = (Get-Fingerprint (Get-GitPath $Root 'index')).SHA256
    $state.Refs = Invoke-GovernanceGit $Root @('for-each-ref','--format=%(objectname) %(refname)','refs/heads','refs/remotes')
    $state.Stash = Invoke-GovernanceGit $Root @('stash','list','--format=%gd %H')
    $state.Worktrees = Invoke-GovernanceGit $Root @('worktree','list','--porcelain','-z')
    $settings = [ordered]@{}
    $inputs = [ordered]@{}
    foreach ($key in $ConfigKeys) {
        $command = @('config','--get',$key)
        if ($key -in 'core.excludesFile','core.attributesFile') { $command = @('config','--path','--get',$key) }
        $config = Invoke-GovernanceGit $Root $command @(0,1)
        if ($config.Code -eq 0 -and $config.Text.TrimEnd([char]13,[char]10)) {
            $settings[$key] = $config.Text.TrimEnd([char]13,[char]10)
            if ($key -in 'core.excludesFile','core.attributesFile') {
                $p = if ([IO.Path]::IsPathRooted($settings[$key])) { $settings[$key] } else { Join-Path $Root $settings[$key] }
                $inputs[$key] = Get-LiteralFullPath $p
            }
        }
    }
    foreach ($name in 'attributes','exclude') { $inputs["info-$name"] = Get-GitPath $Root "info/$name" }
    $state.Settings = $settings
    $state.Inputs = [ordered]@{}
    foreach ($key in $inputs.Keys) {
        if (Test-Path -LiteralPath $inputs[$key]) {
            $null = Get-Fingerprint $inputs[$key]
            $state.Inputs[$key] = [IO.File]::ReadAllBytes($inputs[$key])
        }
    }
    $state
}

function Get-BackupInventory([string]$Root, $State, [string[]]$Extra) {
    $untracked = @(Split-GitNull $State.Untracked.Text)
    $ignored = @(Split-GitNull $State.Ignored.Text)
    $gone = New-Object 'System.Collections.Generic.List[string]'
    $outputs = @($ignored | Where-Object { $_ -match $GovernanceOutputs -and $_ -cnotin $Extra })
    $known = foreach ($board in 'CHASSIS','GIMBAL') {
        foreach ($name in 'JLinkLog.txt','JLinkSettings.ini','host_watch.ini') { "$board/MDK-ARM/$name" }
    }
    $params = @($State.Tracked | Where-Object { $_ -match $GovernanceParams })
    $changed = @(Split-GitNull ($State.StagedNames.Text + $State.UnstagedNames.Text))
    $all = (@($known) + $params + $changed + $untracked + $ignored + $Extra) | Sort-Object -CaseSensitive -Unique
    $copies = foreach ($relative in $all) {
        $path = Get-RepoPath $Root $relative
        if ($State.Gitlinks.Contains($relative)) { Stop-Governance "A gitlink is not an ordinary backup file: $relative" }
        if ($relative -cin $outputs) {
            if (![IO.File]::Exists($path)) { Stop-Governance "Rebuildable output disappeared: $relative" }
            continue
        }
        if (![IO.File]::Exists($path)) {
            if ((Test-Path -LiteralPath $path) -or $relative -cin ($Extra + $untracked + $ignored)) {
                Stop-Governance "Expected a regular, present file: $relative"
            }
            $gone.Add($relative)
            continue
        }
        $category = if ($relative -cin $untracked) { 'untracked' } elseif ($relative -cin $ignored) { 'ignored' } else { 'tracked' }
        $fingerprint = Get-Fingerprint $path
        [ordered]@{ path=$relative; category=$category; size=$fingerprint.Size
            sourceSha256=$fingerprint.SHA256; backupPath="raw/$category/$relative"; rebuildable=$false }
    }
    $attributes = Get-BackupAttributes $Root @($copies | ForEach-Object { $_.path }) @()
    [ordered]@{ Copies=@($copies); Excluded=@($outputs); Absent=$gone.ToArray(); Attributes=$attributes }
}

function Write-Patches([string]$Root, [string]$Folder) {
    [void][IO.Directory]::CreateDirectory($Folder)
    $argsCommon = $DiffOptions + @('--binary','--full-index','--src-prefix=a/','--dst-prefix=b/','--find-renames')
    [void](Invoke-WorkspaceDiff $Root ($argsCommon + @('--cached',('--output='+(Join-Path $Folder 'staged.patch')),'--')))
    [void](Invoke-WorkspaceDiff $Root ($argsCommon + @(('--output='+(Join-Path $Folder 'unstaged.patch')),'--')))
}

function Convert-LogicalStatus($State, $Protected) {
    $changed = @(Split-GitNull $State.UnstagedNames.Text)
    $kept = New-Object 'System.Collections.Generic.List[string]'
    $statOnly = New-Object 'System.Collections.Generic.List[string]'
    $renameSource = $false
    foreach ($record in Split-GitNull $State.Status.Text) {
        $logical = $record
        if (!$renameSource -and $record -cmatch '^[12] [ACDMRT.]M ') {
            $columns = if ($record.StartsWith('2 ')) { 10 } else { 9 }
            $fields = $record -split ' ',$columns
            $path = $fields[-1]
            if ($fields.Count -eq $columns -and $path -cnotin $changed -and $path -cin $Protected) {
                $statOnly.Add($path)
                if ($record.StartsWith('1 .M ')) { continue }
                # Keep the staged state and, for a rename, its separate source path record.
                $logical = $record.Substring(0,3)+'.'+$record.Substring(4)
            }
        }
        $kept.Add($logical)
        $renameSource = !$renameSource -and $record.StartsWith('2 ')
    }
    @{ Records=$kept.ToArray() -join [char]0; StatOnly=$statOnly.ToArray() }
}

function Assert-SourceState($Root, $Old, $Inventory, $Extra) {
    $new = Get-BackupState $Root
    foreach ($key in 'Head','Branch','IndexSha256') {
        if ($new[$key] -cne $Old[$key]) { Stop-Governance "Source $key changed during backup." }
    }
    foreach ($key in 'Status','Index','Flags','Staged','Unstaged','StagedNames','UnstagedNames',
        'Untracked','Ignored','Refs','Stash','Worktrees','Attributes','IndexAttributes','HeadAttributes') {
        if (!(Test-SameBytes $new[$key].Bytes $Old[$key].Bytes)) { Stop-Governance "Source $key changed during backup." }
    }
    if (($new.Settings | ConvertTo-Json -Compress) -cne ($Old.Settings | ConvertTo-Json -Compress) -or
        ($new.Inputs.Keys -join [char]0) -cne ($Old.Inputs.Keys -join [char]0)) {
        Stop-Governance 'Git configuration changed during backup.'
    }
    foreach ($key in $Old.Inputs.Keys) {
        if (!(Test-SameBytes $new.Inputs[$key] $Old.Inputs[$key])) { Stop-Governance "Git input changed: $key" }
    }
    $after = Get-BackupInventory $Root $new $Extra
    if (($after | ConvertTo-Json -Depth 8 -Compress) -cne ($Inventory | ConvertTo-Json -Depth 8 -Compress)) {
        Stop-Governance 'Protected files or output inventory changed during backup.'
    }
}

function Test-BackupRestore($Root, $Snapshot, $StatusFolder, $Inventory, $State, $Outside) {
    $probe = Join-Path $Outside ('.sentry-restore-' + [guid]::NewGuid().ToString('N'))
    if (!(Test-WithinPath $Outside $probe) -or (Test-Path -LiteralPath $probe)) { Stop-Governance 'Invalid restore probe path.' }
    [void][IO.Directory]::CreateDirectory($probe)
    try {
        [void](Invoke-GovernanceGit $probe @('init','--template=',"--object-format=$($State.Format)"))
        $gitDir = Get-GitPath $probe '.'
        [void](Invoke-GovernanceGit $probe @('config','--local','core.hooksPath','/dev/null'))
        foreach ($key in $State.Settings.Keys) {
            $v = $State.Settings[$key]
            if ($key -in 'core.excludesFile','core.attributesFile') {
                # An explicitly configured missing file remains effectively empty.
                $v = Join-Path $StatusFolder ("config-"+$key)
            }
            [void](Invoke-GovernanceGit $probe @('config','--local',$key,$v))
        }
        foreach ($key in 'info-attributes','info-exclude') {
            if ($State.Inputs.Contains($key)) {
                $dest = Join-Path $gitDir ('info/'+$key.Substring(5))
                [void][IO.Directory]::CreateDirectory((Split-Path -Parent $dest))
                [IO.File]::Copy((Join-Path $StatusFolder ("config-"+$key)), $dest)
            }
        }
        [void](Invoke-GovernanceGit $probe @('fetch','--no-tags','--no-recurse-submodules','--',$Root,$State.Head))
        [void](Invoke-GovernanceGit $probe @('checkout','--detach',$State.Head))
        foreach ($kind in 'staged','unstaged') {
            $patch = Join-Path $Snapshot "patches/$kind.patch"
            if ((Get-Item -LiteralPath $patch).Length) {
                $flags = if ($kind -eq 'staged') { @('--index') } else { @() }
                [void](Invoke-GovernanceGit $probe (@('apply','--whitespace=nowarn') + $flags + @('--',$patch)))
            }
        }
        foreach ($record in $Inventory.Copies) {
            $path = Get-RepoPath $probe $record.path
            [void][IO.Directory]::CreateDirectory((Split-Path -Parent $path))
            [IO.File]::Copy((Join-Path $Snapshot $record.backupPath), $path, $true)
            if ((Get-Fingerprint $path).SHA256 -cne $record.sourceSha256) {
                Stop-Governance "Restored bytes differ: $($record.path)"
            }
        }
        $restored = Get-BackupState $probe
        if ($State.Head -cne $restored.Head) { Stop-Governance 'Restored HEAD differs.' }
        foreach ($key in 'Index','Staged','Unstaged','Untracked','Attributes','HeadAttributes','IndexAttributes') {
            if (!(Test-SameBytes $State[$key].Bytes $restored[$key].Bytes)) {
                Stop-Governance "Restored $key differs."
            }
        }
        $protected = @($Inventory.Copies | ForEach-Object { $_.path })
        $originalLogical = Convert-LogicalStatus $State $protected
        $restoredLogical = Convert-LogicalStatus $restored $protected
        [IO.File]::WriteAllBytes((Join-Path $StatusFolder 'restore-porcelain.z'), $restored.Status.Bytes)
        if ($originalLogical.Records -cne $restoredLogical.Records) { Stop-Governance 'Restored logical status differs.' }
        $ignored = @(Split-GitNull $restored.Ignored.Text)
        foreach ($record in $Inventory.Copies) {
            if ($record.category -eq 'ignored' -and $record.path -cnotin $ignored) {
                Stop-Governance "Restored ignore classification differs: $($record.path)"
            }
        }
        foreach ($path in $Inventory.Absent) {
            if (Test-Path -LiteralPath (Get-RepoPath $probe $path)) { Stop-Governance "Unexpected restored path: $path" }
        }
        $compareFolder = Join-Path $gitDir 'verify-patches'
        Write-Patches $probe $compareFolder
        foreach ($kind in 'staged','unstaged') {
            if ((Get-Fingerprint (Join-Path $Snapshot "patches/$kind.patch")).SHA256 -cne
                (Get-Fingerprint (Join-Path $compareFolder "$kind.patch")).SHA256) {
                Stop-Governance "Restored $kind patch differs."
            }
        }
        [ordered]@{ result='passed'; head=$State.Head; checkedAt=[DateTimeOffset]::UtcNow.ToString('o')
            rawFiles=$Inventory.Copies.Count; excludedRebuildable=$Inventory.Excluded.Count
            porcelainStatusByteMatch=Test-SameBytes $State.Status.Bytes $restored.Status.Bytes
            sourceStatOnly=$originalLogical.StatOnly; restoredStatOnly=$restoredLogical.StatOnly
            verified=@('HEAD and index object/mode/stage','staged and unstaged patch bytes',
                'logical status and deletions','restored ignore classification','raw file SHA-256') }
    } finally {
        $verified = Get-LiteralFullPath $probe
        if ($verified -ieq $probe -and (Test-WithinPath $Outside $verified) -and
            (Split-Path -Leaf $verified) -match '^\.sentry-restore-[0-9a-f]{32}$') {
            Remove-Item -LiteralPath $verified -Recurse -Force
        }
    }
}

try {
    $started = [DateTimeOffset]::UtcNow.ToString('o')
    Assert-GitEnvironment
    $root = Get-GitRoot $Repository
    $trees = @(Get-WorktreePaths $root)
    if (!$BackupRoot) {
        $primary = $trees[0]
        $BackupRoot = Join-Path (Split-Path -Parent $primary) ((Split-Path -Leaf $primary)+'-backups')
    }
    $outside = Get-LiteralFullPath $BackupRoot
    foreach ($tree in $trees) {
        if (Test-WithinPath $tree $outside) { Stop-Governance "Backup root is inside a registered worktree: $tree" }
    }
    $existing = $outside
    while (![IO.Directory]::Exists($existing)) { $existing = [IO.Path]::GetDirectoryName($existing) }
    if ((Invoke-GovernanceGit $existing @('rev-parse','--git-dir') @(0,128)).Code -eq 0) {
        Stop-Governance "Backup root is inside a Git repository: $outside"
    }
    $extra = @($Protect | ForEach-Object { $_.Replace('\','/') } | Sort-Object -CaseSensitive -Unique)
    $state = Get-BackupState $root
    $inventory = Get-BackupInventory $root $state $extra
    $label = (Get-Date -Format 'yyyyMMdd-HHmmss-ffffff')+'_'+$state.Head.Substring(0,8)+'_'+[guid]::NewGuid().ToString('N').Substring(0,8)
    [void][IO.Directory]::CreateDirectory($outside)
    $output = Join-Path $outside $label
    [void](New-Item -ItemType Directory -Path $output)
    Write-Host "[INFO] Backup: $output"
    $status = Join-Path $output 'status'
    [void][IO.Directory]::CreateDirectory($status)
    foreach ($key in 'Status','Index','Flags','Staged','Unstaged','StagedNames','UnstagedNames',
        'Untracked','Ignored','Refs','Stash','Worktrees','Attributes','IndexAttributes','HeadAttributes') {
        [IO.File]::WriteAllBytes((Join-Path $status "$key.dat"),$state[$key].Bytes)
    }
    [IO.File]::WriteAllBytes((Join-Path $status 'protected-attributes.z'),$inventory.Attributes.Bytes)
    foreach ($key in $state.Inputs.Keys) { [IO.File]::WriteAllBytes((Join-Path $status ("config-"+$key)),$state.Inputs[$key]) }
    Write-Patches $root (Join-Path $output 'patches')
    $records = foreach ($record in $inventory.Copies) {
        $dest = Join-Path $output $record.backupPath
        [void][IO.Directory]::CreateDirectory((Split-Path -Parent $dest))
        [IO.File]::Copy((Get-RepoPath $root $record.path), $dest)
        $copyHash = (Get-Fingerprint $dest).SHA256
        if ($copyHash -cne $record.sourceSha256) { Stop-Governance "Inconsistent source bytes: $($record.path)" }
        $saved = [ordered]@{}
        foreach ($key in $record.Keys) { $saved[$key] = $record[$key] }
        $saved.backupSha256 = $copyHash
        $saved.collectedAt = [DateTimeOffset]::UtcNow.ToString('o')
        $saved
    }
    $manifest = [ordered]@{
        schemaVersion=1; repository=$root; commonDirectory=(Invoke-GovernanceGit $root @('rev-parse','--path-format=absolute','--git-common-dir')).Text.Trim()
        gitVersion=(Invoke-GovernanceGit $root @('--version')).Text.Trim(); head=$state.Head; branch=$state.Branch
        indexSha256=$state.IndexSha256; startedAt=$started; captureCompletedAt=[DateTimeOffset]::UtcNow.ToString('o')
        files=@($records); absentPaths=$inventory.Absent; configuration=$state.Settings; historicalGitlinks=$state.Gitlinks
        excludedRebuildable=@($inventory.Excluded | ForEach-Object { @{ path=$_; rebuildable=$true } })
        dependencies='Incremental backup. Requires original HEAD and necessary Git objects.'
        fileScope='On-disk bytes only. Unsaved Keil UI state and MCU RAM are excluded.'
        logScope='Per-file disk snapshot at its recorded collection time.'
    }
    Write-BackupJson (Join-Path $output 'manifest.json') $manifest
    Assert-SourceState $root $state $inventory $extra
    $validation = Test-BackupRestore $root $output $status $inventory $state $outside
    Assert-SourceState $root $state $inventory $extra
    Write-BackupJson (Join-Path $output 'restore_validation.json') $validation
    $all = foreach ($file in Get-ChildItem -LiteralPath $output -File -Force -Recurse | Sort-Object FullName) {
        $relative = $file.FullName.Substring($output.Length+1).Replace('\','/')
        '{0}  {1}' -f (Get-Fingerprint $file.FullName).SHA256,$relative
    }
    [IO.File]::WriteAllText((Join-Path $output 'checksums.sha256'), (($all -join "`n")+"`n"),$GovernanceUtf8)
    foreach ($row in $all) {
        $digest,$relative = $row -split '  ',2
        if ((Get-Fingerprint (Join-Path $output $relative)).SHA256 -cne $digest) {
            Stop-Governance "Backup checksum mismatch: $relative"
        }
    }
    if (!$validation.porcelainStatusByteMatch) {
        Write-Warning ("Porcelain-only worktree M entries with unchanged patch/index and raw bytes: " +
            ((@($validation.sourceStatOnly) + @($validation.restoredStatOnly)) -join ', '))
    }
    Write-Host "[OK] Restore verified: $($inventory.Copies.Count) raw files, $($inventory.Excluded.Count) rebuildable outputs listed."
    exit 0
} catch {
    if ($output -and [IO.Directory]::Exists($output)) {
        Write-BackupJson (Join-Path $output 'restore_validation.json') @{ result='incomplete'; error=$_.Exception.Message }
    }
    [Console]::Error.WriteLine($_.Exception.Message)
    exit (Get-GovernanceErrorCode $_)
}
