[CmdletBinding()]
param(
    [string]$Type,
    [string]$Name,
    [string]$Repository = '.',
    [string]$WorktreeRoot
)

. (Join-Path $PSScriptRoot 'check_workspace.ps1')
$ErrorActionPreference = 'Stop'

function Get-NewTaskLocation([string]$Root, [string]$DestinationRoot, [string]$Slug) {
    $trees = @(Get-WorktreePaths $Root)
    if (!$trees.Count) { Stop-Governance 'The repository has no registered worktree.' }
    if (!$DestinationRoot) {
        $primary = $trees[0]
        $DestinationRoot = Join-Path ([IO.Path]::GetDirectoryName($primary)) ((Split-Path -Leaf $primary) + '-worktrees')
    }
    $outside = Get-LiteralFullPath $DestinationRoot
    $destination = Get-LiteralFullPath (Join-Path $outside $Slug)
    $manifests = Get-LiteralFullPath (Join-Path $outside '.sentry-tasks')
    if (!(Test-WithinPath $outside $destination) -or !(Test-WithinPath $outside $manifests)) {
        Stop-Governance 'Destination leaves the worktree root.'
    }
    foreach ($tree in $trees) {
        if ((Test-WithinPath $tree $outside) -or (Test-WithinPath $destination $tree)) {
            Stop-Governance "Destination overlaps a registered worktree: $tree"
        }
    }
    $existing = $outside
    while (![IO.Directory]::Exists($existing)) { $existing = [IO.Path]::GetDirectoryName($existing) }
    if ((Invoke-GovernanceGit $existing @('rev-parse','--git-dir') @(0,128)).Code -eq 0) {
        Stop-Governance "Worktree root is inside a Git repository: $outside"
    }
    [pscustomobject]@{ Root=$outside; Destination=$destination; Manifest=Join-Path $manifests ($Slug+'.json') }
}

function Assert-Unoccupied($Root, $Branch, $Location) {
    $refs = (Invoke-GovernanceGit $Root @('for-each-ref','--format=%(refname)','refs/heads')).Text
    $wanted = "refs/heads/$Branch"
    foreach ($ref in ($refs -split '\r?\n')) {
        if ($ref -ieq $wanted -or $ref.StartsWith("$wanted/",[StringComparison]::OrdinalIgnoreCase) -or
            ($ref -and $wanted.StartsWith("$ref/",[StringComparison]::OrdinalIgnoreCase))) {
            Stop-Governance "Local branch already exists or conflicts: $ref"
        }
    }
    foreach ($path in $Location.Destination,$Location.Manifest) {
        if (Test-Path -LiteralPath $path) { Stop-Governance "Destination already exists: $path" }
    }
}

function Get-RemoteMain([string]$Root, [string]$Branch) {
    $result = Invoke-GovernanceGit $Root @('ls-remote','--exit-code','--refs','origin','refs/heads/main',"refs/heads/$Branch")
    $sha = $null
    foreach ($line in $result.Text.TrimEnd().Split("`n")) {
        if ($line.TrimEnd() -notmatch '^([0-9a-f]{40}|[0-9a-f]{64})\t(refs/heads/.+)$') {
            Stop-Governance 'Could not parse the live remote references.'
        }
        if ($Matches[2] -ceq "refs/heads/$Branch") { Stop-Governance "Remote branch already exists: $Branch" }
        if ($Matches[2] -ceq 'refs/heads/main') { $sha = $Matches[1] }
    }
    if (!$sha) { Stop-Governance 'The live remote main could not be confirmed.' }
    $sha
}

try {
    if ($Type -cnotin @('feat','fix','refactor','tune','calib','test','chore','docs') -or
        $Name -cnotmatch '^[a-z0-9]+(-[a-z0-9]+)*$' -or $Name.Length -gt 72) {
        Stop-Governance 'Provide -Type feat|fix|refactor|tune|calib|test|chore|docs and a lowercase hyphenated -Name.' 3
    }
    Assert-GitEnvironment
    $root = Get-GitRoot $Repository
    $slug = "$Type-$Name"
    $branch = "codex/$slug"
    [void](Invoke-GovernanceGit $root @('check-ref-format',"refs/heads/$branch"))
    $ops = @(Get-Operations $root)
    if ($ops.Count -or (Invoke-GovernanceGit $root @('ls-files','--unmerged','-z')).Text) {
        Stop-Governance "Unresolved index entries or Git operations: $($ops -join ', ')"
    }
    $location = Get-NewTaskLocation $root $WorktreeRoot $slug
    Assert-Unoccupied $root $branch $location
    $state = Get-WorkspaceStatus $root
    [void](Show-WorkspaceChanges $state)

    $pinned = $null
    for ($attempt = 1; $attempt -le 2; $attempt++) {
        [void](Invoke-GovernanceGit $root @('fetch','--no-tags','--no-prune','--no-recurse-submodules',
            '--no-write-fetch-head','--refmap=','origin','+refs/heads/main:refs/remotes/origin/main'))
        $remote = Get-RemoteMain $root $branch
        $cached = (Invoke-GovernanceGit $root @('rev-parse','--verify','refs/remotes/origin/main^{commit}')).Text.Trim()
        $confirmed = Get-RemoteMain $root $branch
        if ($cached -ceq $remote -and $cached -ceq $confirmed) {
            $pinned = $cached
            break
        }
        Write-Warning 'Remote main moved during verification. Rechecking once before creating a worktree.'
    }
    if (!$pinned) { Stop-Governance 'Remote main and origin/main disagree. No worktree was created.' }

    $distance = Get-BranchDistance $root
    if (!$distance) {
        Write-Warning 'Local main is unavailable. The task will use the verified remote commit.'
    } elseif ($distance.Ahead -or $distance.Behind) {
        Write-Warning "Local main vs verified origin/main: ahead $($distance.Ahead), behind $($distance.Behind)."
    } else {
        Write-Host '[OK] Local main matches the verified remote commit.'
    }
    Assert-Unoccupied $root $branch $location
    [void][IO.Directory]::CreateDirectory((Split-Path -Parent $location.Manifest))
    [void](Get-LiteralFullPath $location.Manifest)
    [void](Invoke-GovernanceGit $root @('-c','core.hooksPath=/dev/null','worktree','add','-b',$branch,$location.Destination,$pinned))

    $actualRoot = Get-GitRoot $location.Destination
    $actualHead = (Invoke-GovernanceGit $actualRoot @('rev-parse','--verify','HEAD')).Text.Trim()
    $actualBranch = (Invoke-GovernanceGit $actualRoot @('symbolic-ref','--short','HEAD')).Text.Trim()
    if ($actualRoot -ine $location.Destination -or $actualHead -cne $pinned -or $actualBranch -cne $branch) {
        Stop-Governance "Created checkout did not match the pinned request. Inspect $($location.Destination)."
    }
    $report = [ordered]@{
        schemaVersion=1; task=$Name; type=$Type; branch=$branch; worktree=$actualRoot
        createdAt=[DateTimeOffset]::UtcNow.ToString('o'); startSha=$pinned; remoteMainSha=$confirmed
        parameterBaseline=$pinned; scriptVersion='1.0'
    }
    $body = $GovernanceUtf8.GetBytes(($report | ConvertTo-Json) + "`n")
    $stream = [IO.File]::Open($location.Manifest,[IO.FileMode]::CreateNew)
    try { $stream.Write($body,0,$body.Length) } finally { $stream.Dispose() }
    Write-Host "[OK] Created $branch at $actualRoot"
    Write-Host "[OK] Pinned source and parameter baseline: $pinned"
    Write-Host "[OK] Task record: $($location.Manifest)"
    exit 0
} catch {
    [Console]::Error.WriteLine($_.Exception.Message)
    if ($location -and (Test-Path -LiteralPath $location.Destination)) {
        [Console]::Error.WriteLine("Inspect the existing destination before retrying: $($location.Destination)")
    }
    exit (Get-GovernanceErrorCode $_)
}
