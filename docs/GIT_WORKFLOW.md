# SENTRY Git 工作流

`main` 存放进入稳定开发的提交。人工主工作区 `D:\RMCODE\SENTRY` 用于实机调试、整定与验收。短期任务在独立 Worktree 开发，以执行时核实并固定的远程 `main` 完整 SHA 为起点。已存在的历史分支和 Worktree 由负责人决定保留或回收。

## 开始工作

1. 在人工工作区运行 [只读检查](../tools/git/README.md#工作区检查)。它使用本地记录，联网确认由创建脚本完成。检查列出暂存、未暂存、未跟踪和重要 ignored 文件，区分参数文件在两个暂存边界的状态。
2. 确认要保护的 Keil 个人设置、断点、布局、日志和标定记录已写入磁盘。运行 [备份并验证](../tools/git/README.md#备份与恢复验证)。持续追加的日志按具体时点采集。需要使用尚未提交的实机参数时，先由用户确认参数并形成单独提交。
3. 在 Codex 环境优先使用其 Worktree 目录。若该目录处于其他 Git 仓库内，请指定仓库外的 `-WorktreeRoot` 并将实际工作树附加到聊天。手工创建可用 [创建脚本](../tools/git/README.md#创建任务-worktree)。普通本地修改会提示，创建采用远程提交对象，任务记录保存在源码目录之外。
4. 按路径暂存并检查 `git diff --cached --check` 和 `git diff --cached`。在独立工作树验证并提交。若 main 推进，在该任务工作树处理同步和冲突，逐项核对控制参数、任务和协议语义。硬件、算法与参数各自采用审批和验收。

## Keil 与参数

| 文件 | 保留方式 |
| --- | --- |
| `.uvprojx`、现役启动汇编、受跟踪的 `host_watch.ini`、必要的链接脚本 | 纳入 Git。工程变化须核对受影响 Target。 |
| `.uvoptx`、`.uvguix.*`、含个人标定或调试配置的本地文件 | 保留本机并作外部备份，按需用 `-Protect` 指定。 |
| `CHASSIS/MDK-ARM/JLinkLog.txt`、`GIMBAL/MDK-ARM/JLinkLog.txt` | 两条根目录限定规则，保留本地文件。 |
| 历史工程 J-Link 日志 | 保留各自当前的跟踪方式。 |
| Objects、Listings 及其他构建产物 | 使用各自工作树的独立目录。可复建的现役目标产物纳入清单。 |

用户 Watch 参数经确认后写回对应配置，并与机械标定或参数变更单独提交。文件快照保护已写入磁盘的字节。Keil 尚未保存的界面状态、MCU RAM 及持续追加日志在采集时点之后的内容需另外保留。

## 恢复和回收

默认备份是依赖原 HEAD 及 Git 对象的增量快照。先验证 `checksums.sha256`，再按 [临时恢复顺序](../tools/git/README.md#备份与恢复验证) 核对工作区与索引。空补丁可以跳过。恢复后运行 `git add` 会改变原暂存边界。已启用的非标准索引模式、进行中的 Git 操作、加载了本地内容的 gitlink、重解析点和外部转换属性需分别处理。

默认保留已完成任务的 Worktree。回收需获得授权并检查未合并提交、暂存区、未跟踪文件以及 ignored 文件。对个人设置、实验和标定记录、日志及原有改动完成外部备份和临时恢复验证后，才使用普通 `git worktree remove`。保留任何仍需确认的内容。

## 后续合并和人工主工作区同步

推送、创建远程 PR、合并及更新人工主工作区均需另行授权。将治理提交合入远程 main 后，原来的跟踪删除可能在人工工作区快进时移除两份 J-Link 日志。执行快进前，分别保存日志和重要 ignored 文件，验证 SHA-256，确认日志不再写入或已取得一致副本。核对人工工作区状态后 Fetch，确认可快进时在原 main 工作区同步，再按需从备份逐字节放回两份日志，验证 `git check-ignore`、Keil 个人配置和新的 HEAD。

### 首次快进后的日志核对

同步前若 `check_workspace.ps1` 退出 1，逐项阅读警告。已备份且指纹一致的 ignored 日志及 Keil 个人配置可以保留。暂存、未暂存和未跟踪内容需单独确认已受保护。确认人工工作区没有跟踪文件差异、当前分支为 `main`，并确认本地 HEAD 是远程目标的祖先，再执行快进。

快进可能移除原先跟踪的两份现役日志。在人工工作区根目录，从这次同步前已通过恢复验证的备份检查并按需放回。文件已存在时先核对 SHA-256，指纹不同则保留现有文件并调查；直接复制只用于原路径缺失的日志。

```powershell
$backup = 'D:\RMCODE\SENTRY-backups\<本次已验证的备份目录>'
$manifest = Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $backup 'manifest.json') | ConvertFrom-Json
$logs = @('CHASSIS/MDK-ARM/JLinkLog.txt', 'GIMBAL/MDK-ARM/JLinkLog.txt')
foreach ($path in $logs) {
    $entry = @($manifest.files | Where-Object { $_.path -ceq $path })
    if ($entry.Count -ne 1) { throw "备份清单缺少唯一日志记录：$path" }
    $source = Join-Path $backup $entry[0].backupPath
    $target = Join-Path (Get-Location).Path $path
    if ((Get-FileHash -LiteralPath $source -Algorithm SHA256).Hash -ne $entry[0].sourceSha256) {
        throw "备份日志指纹有差异：$path"
    }
    if (!(Test-Path -LiteralPath $target)) { [IO.File]::Copy($source, $target) }
    if ((Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash -ne $entry[0].sourceSha256) {
        throw "人工工作区日志指纹有差异：$path"
    }
    git check-ignore -- $path
    if ($LASTEXITCODE -ne 0) { throw "Git 忽略状态异常：$path" }
    $tracked = git ls-files -- $path
    if ($LASTEXITCODE -ne 0 -or $tracked) { throw "Git 跟踪状态异常：$path" }
}
```

同样把现存的 `.uvoptx` 和 `.uvguix.*` 逐一与备份清单比对。核对三份历史日志仍由 Git 跟踪、人工工作区状态符合预期，以及本地 HEAD 与本次确认的远程 `main` 一致。

本治理阶段验证 Git 工具、备份及工作树隔离。最新参数版本的固件与实机验收独立记录，见 [现有功能验证记录](REFACTOR_TEST_REPORT.md)。
