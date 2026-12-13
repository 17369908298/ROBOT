# SENTRY Git 工作流

`main` 是唯一稳定开发基线。人工主工作区 `D:\RMCODE\SENTRY` 用于日常修改、实机调试、整定与验收。已存在的历史分支和 Worktree 由负责人决定保留或回收。

## 开始工作

按改动的实际影响选择工作方式。

| 改动范围 | 示例 | 工作方式 |
| --- | --- | --- |
| 日常修改 | 补充 README、润色方案文字、修改注释、局部修复 | 直接在当前工作区编辑，不新建或切换分支、Worktree，无需先 Fetch 或同步 |
| 重大代码重构 | 重新划分多个模块的职责和接口 | 新建短期任务分支和独立 Worktree |
| 实质性方案变更 | 改变总体架构或替换原定技术路线，即使只修改方案文档 | 新建短期任务分支和独立 Worktree |

### 所有任务的共同要求

1. 在当前工作区运行[只读检查](../tools/git/README.md#工作区检查)，记录 HEAD、索引、已有删除、未暂存、未跟踪和重要 ignored 文件。保护原有改动，回退仅限本次差异。
2. 确认要保护的 Keil 个人设置、断点、布局、日志和标定记录已写入磁盘。运行[备份并验证](../tools/git/README.md#备份与恢复验证)。持续追加的日志按具体时点采集。
3. 在实际修改所在的工作区验证。提交时按路径暂存本次改动，检查 `git diff --cached --check` 和 `git diff --cached`。硬件、算法与参数各自采用审批和验收。

### 仅重大代码重构或实质性方案变更

1. 以执行时核实的远程 `main` 完整 SHA 为起点，创建短期 `codex/<type>-<name>` 分支和独立 Worktree。新工作树只采用已提交参数。需要使用尚未提交的实机参数时，先由用户确认参数并形成单独提交。
2. 在 Codex 环境优先使用其 Worktree 目录。若该目录处于其他 Git 仓库内，请指定仓库外的 `-WorktreeRoot` 并将实际工作树附加到聊天。手工创建可用[创建脚本](../tools/git/README.md#创建任务-worktree)。脚本会提示本地修改，任务记录保存在源码目录之外。
3. 在独立工作树完成修改、验证和提交。若 `main` 推进，在该任务工作树处理同步和冲突，逐项核对控制参数、任务和协议语义。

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

日常修改可按任务授权在当前工作区就地编辑。推送、创建远程 PR、合并、通过 Git 同步人工主工作区或切换其分支，以及清理分支、Worktree 或 stash 均需明确授权。

将治理提交合入远程 main 后，原来的跟踪删除可能在人工工作区快进时移除两份 J-Link 日志。执行快进前，分别保存日志和重要 ignored 文件，验证 SHA-256，确认日志不再写入或已取得一致副本。核对人工工作区状态后 Fetch，确认可快进时在原 main 工作区同步，再按需从备份逐字节放回两份日志，验证 `git check-ignore`、Keil 个人配置和新的 HEAD。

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
