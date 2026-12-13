# Git 治理脚本

适用于 Windows PowerShell 5.1 和 PowerShell 7，使用 Git for Windows。以下命令从仓库根运行。也可以通过脚本完整路径调用，并用 `-Repository` 指定主工作区、关联 Worktree 或其子目录。路径可包含空格和中文。在限制执行脚本的系统上，按本机规则从已信任的文件运行。

日常小改、局部修复、文档和注释更新默认在当前工作区就地完成，不新建或切换分支、Worktree，无需先 Fetch 或同步。工作区检查和备份适用于两种工作方式，分支选择见 [Git 工作流](../../docs/GIT_WORKFLOW.md#开始工作)。

## 工作区检查

```powershell
.\tools\git\check_workspace.ps1 -Repository 'D:\RMCODE\SENTRY'
```

本地离线检查。用于差异计算的临时索引副本隔离了 Git diff 的 stat 刷新。main 的领先和落后基于缓存的 `origin/main`。参数在暂存和未暂存差异各有一条记录；删除、重命名及未跟踪文件也会列出。检查同时列出受跟踪的 J-Link 日志、重要 ignored 文件、关联 Worktree、stash 引用和换行配置。普通修改与 ignored 文件会返回警告。

## 备份与恢复验证

```powershell
.\tools\git\backup_workspace.ps1 -Repository 'D:\RMCODE\SENTRY' -BackupRoot 'D:\RMCODE\SENTRY-backups'
.\tools\git\backup_workspace.ps1 -BackupRoot 'D:\RMCODE\SENTRY-backups' -Protect @('calibration/标定 数据.csv')
```

默认目录是人工主工作树旁的 `<repo>-backups`。先确认应保存的文件已落盘。备份目录须位于全部已登记 Worktree 与任何 Git 仓库之外，现有备份保持独立。脚本保护修改后的跟踪文件、未跟踪文件、重要 ignored 文件、两板实际存在的 J-Link 日志和配置。只有两个现役 Keil 目标目录下已忽略的已知可重建扩展名仅登记。指定 `-Protect` 可将其中任一文件改为逐字节备份。

- `manifest.json` 记录 HEAD、分支、文件大小、来源与备份哈希、采集时点、缺失路径及已登记的可重建输出。`status/` 保留索引、Git 状态、差异路径、引用、属性及恢复状态。`patches/` 分开保存暂存和未暂存的二进制补丁。`raw/` 是原始文件副本。
- 脚本在仓库外新建临时 Git 仓库，检出原始 HEAD，复现相关 Git 配置。对非空暂存补丁执行 `git apply --index`，随后应用非空未暂存补丁，再复制原始字节。使用索引路径、对象、模式和 stage，二进制补丁、未跟踪和删除状态，以及文件 SHA-256 验证。临时目录是本次新建的恢复副本。
- `restore_validation.json` 的 `result: passed` 和 `checksums.sha256` 同时存在才表示完成。复制混合换行或暂存重命名的原始字节后，porcelain 的工作区列可能额外显示 `M`。仅在索引、两种补丁、原始文件字节和其余状态均一致时通过，并记录原始及恢复端的该类条目。报告 `incomplete` 时保留现场，检查显示的失败原因。
- 备份依赖可访问的原 HEAD 及必要 Git 对象。特殊索引标记、未合并 stage、intent-to-add、进行中的 Git 操作、变更或含本地内容的 gitlink、重解析点、非普通文件及外部工作树转换需要单独处理。脚本只在自己的临时副本执行恢复。

## 创建任务 Worktree

仅在重大代码重构或实质性方案变更时使用。脚本从执行时核实的远程 `main` 完整 SHA 创建短期 `codex/<type>-<name>` 分支和独立 Worktree。方案文字润色按日常修改处理，改变整体设计则适用此流程。

```powershell
.\tools\git\new_task_worktree.ps1 -Type refactor -Name module-boundaries
.\tools\git\new_task_worktree.ps1 -Type docs -Name architecture-redesign -WorktreeRoot 'D:\RMCODE\SENTRY 任务'
```

支持 `feat`、`fix`、`refactor`、`tune`、`calib`、`test`、`chore`、`docs`，任务名为小写字母或数字组成的连字符分隔名。默认 Worktree 根为主工作树旁的 `<repo>-worktrees`。Codex 管理的任务可按环境约定指定外部目录。目标路径、分支及任务记录必须尚不存在。

脚本 Fetch 后将两次远程实时观测与本地 `origin/main` 对照。若 main 在这段时间推进，重新 Fetch 并核实一次。核实成功后按固定完整 SHA 创建分支和工作树，记录基线、路径、时间和脚本版本至外部 `.sentry-tasks/<type>-<name>.json`。本地 main 提前或分叉时显示实际状态。创建成功返回 0，即使同时提示了人工未提交改动。发生异常时按输出检查是否已经创建工作树，再决定下一步。

## 退出码

| 码 | 含义 |
| --- | --- |
| 0 | 检查通过，或本次写入类任务完成。 |
| 1 | 只读检查报告普通改动、重要 ignored 文件或分支关系警告。 |
| 2 | 检查或 Git 操作遇到阻断，备份失败时查阅恢复验证报告。 |
| 3 | 脚本参数、运行环境或意外错误。PowerShell 自身的脚本解析和绑定错误由宿主报告。 |
