# SENTRY 统一测试报告

最新批次 **B3：云台闭环、配置与复位分文件** 已完成本地软件验证，实施基线为 B2 提交 `f2214188b9371909531f65dd2fcfe57f27c19da5`。本轮 B7、B2、B3 完成应用文件职责组织。B4、B5 未实施，B6 暂缓。后文各批次的行号、指纹和结果对应各自历史版本。当前源码位置见[职责地图](CONTROL_RESPONSIBILITY_MAP.md)。

## B3

在 [gimbal_loops.cpp](../GIMBAL/RtosTask/gimbal_loops.cpp) 集中 14 个既有闭环、反馈换算、配置和复位方法。改前与改后逐一比较 76 个 C++ 方法定义，全部签名和正文一致，包含原构造函数。主流程中的采样、状态转换、保护、实际施加量回写、状态发布以及全部变形逻辑保留原调用位置；参考单元和类声明逐字节一致。方法位置、正文指纹和迁移清单见 [B3 验证证据](test-evidence/b3-loops.json)。

| 文件 | 前→后（行） | 内容 |
| --- | ---: | --- |
| [gimbal_control.cpp](../GIMBAL/RtosTask/gimbal_control.cpp) | 1917→1402 | 保留入口、变形及输出发布。单一定义 volatile Watch 内容和共享取值函数。 |
| [gimbal_loops.cpp](../GIMBAL/RtosTask/gimbal_loops.cpp) | 0→510 | 云台常规闭环，反馈换算，roll 执行和配置，以及复位路径。 |
| [gimbal_tuning.hpp](../GIMBAL/RtosTask/gimbal_tuning.hpp) | 0→28 | 原样承接 Watch 类型、默认初始化和板内声明。 |
| [Hero_gimbal.uvprojx](../GIMBAL/MDK-ARM/Hero_gimbal.uvprojx#L703-L707) | 899→904 | 新增一个 C++ 编译节点。 |
| [check_controller.ps1](../tools/check_controller.ps1) | 67→68 | 显式复制和校验云台闭环单元及 Watch 头，链接闭环单元。 |

Watch 类型和初始化表达式逐字一致。`gimbal_tf_tuning` 由 `gimbal_control.o` 提供唯一的 ARM 数据符号，地址 `0x20000168`，大小 156 B。输入对象 `.data.gimbal_tf_tuning` 的 156 个初始字节和 4 B 对齐相同。ARM `fromelf --fieldoffsets` 两边均退出 `0`，Watch 的 48 条字段偏移记录和 `GimbalCtrl` 的 718 条字段偏移记录相同，后者仍为 3004 B。所有 volatile 读取对应相同原方法语句及原分支。roll 与发布共用主实现定义的 `OnmiGimbalDetail::valid_tuning_value`，函数签名与正文保留现有取值策略。

从 B2 提交归档两份完整快照，先执行改前验证，再将上表中的五个文件写入第二份快照。各自核对 1962 个归档文件。Keil 在两个隔离副本各自把 `RTE/_Hero_gimbal/RTE_Components.h` 的 21 处 CRLF 转为 LF。主机入口使用各自快照的脚本、生产源、头和夹具。MSVC 19.44.35217.0 x64、PowerShell 7.6.9 下，两次主机编译与运行都退出 `0`，每次 0 错误、两条既有夹具 C4459，216 行轨迹逐字节一致。固定输入与观测沿用 B2，包括模式、接管、时效、恢复、VISION 失锁宽限、数值、发布和调用标记。轨迹 SHA-256 为 `3cf9b7491d34bc508de11955900cc2a873ef901c22586a1452fbf16a9ed3d4ea`。

uVision 5.39.0.0 与 Arm Compiler 6.21（armclang 5ec1fd00、fromelf 5ec1f200）下，两次 `Hero_gimbal` 重建均退出 `0`，0 错误、0 警告。Code/RO/RW/ZI 均为 173704/3492/536/61120 B。镜像的 177536 个加载地址一致，其中 12291 个地址上的字节值发生变化。链接映射中，1571 个同名 Thumb 代码符号的大小一致，其中 72 个执行地址变化。改前 HEX SHA-256 为 `ab415ea5abb21978acf35188ab47c49fc5f729a14ec207c6ef4f513b332c98e2`，改后为 `cddafebf96377c1b1bb35129240fb64e942f747ed510009cdd61465e2620da42`。

对每个代码符号按函数内偏移比较反汇编和 HEX 字节，55 个符号出现指令编码差异。262 条 `BL` 指向相同的符号目标，包括共享取值助手的等义链接名变化。另有一条 `MOV` 低半字变化，与未变的 `MOVT` 组合后仍指向 `BoardTask` 回调，地址由 `0x080148d9` 变为 `0x08014881`。其余按符号偏移对齐的指令及函数内字节相同，比较范围之外的加载字节相同。另按调用者与目标符号核对 444 条云台方法链接引用，均匹配。该比较以链接符号和指令定位差异，实机验证仍待执行。

116 条控制相关静态栈记录的机器码大小、本帧大小和最大深度全数一致，包含 14 个迁移方法。下表保留链接器 `Unknown Stack Size`。

| 入口 | 本帧（B） | 改前和改后的静态 Max Depth（B） |
| --- | ---: | --- |
| `control_task` | 24 | 2012 + Unknown Stack Size |
| `GimbalCtrl::Update` | 776 | 1988 + Unknown Stack Size |
| `GimbalCtrl::update_control` | 352 | 1212 + Unknown Stack Size |
| `GimbalCtrl::reset_pids` | 40 | 284 |
| `GimbalCtrl::update_roll_control` | 120 | 860 + Unknown Stack Size |
| `GimbalCtrl::configure_gimbal_ctrls` | 520 | 656 |
| `OnmiGimbalDetail::valid_tuning_value` | 20 | 20 |

在每个快照根目录运行。布局与反汇编使用各自构建出的 AXF，两次工具调用在两边都退出 `0`。

```powershell
pwsh -NoProfile -File .\tools\check_controller.ps1 -Controller gimbal -OutputDirectory $hostOutput
Push-Location .\GIMBAL\MDK-ARM
$arguments = '-r Hero_gimbal.uvprojx -t Hero_gimbal -j0 -o "{0}"' -f $keilLog
$process = Start-Process D:\UV4\UV4.exe -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
$process.ExitCode
$axf = '.\Hero_gimbal\Hero_gimbal.axf'
& D:\ARM\ARMCLANG\bin\fromelf.exe --fieldoffsets --output $layoutLog $axf
& D:\ARM\ARMCLANG\bin\fromelf.exe --text -c --output $disassemblyLog $axf
Pop-Location
```

日志在 `%TEMP%\sentry-b3-loops`。主机目录为 `baseline-host/` 和 `candidate-host/`，原始构建日志和退出码为 `baseline-keil.log/.exit`、`candidate-keil.log/.exit`，ARM 字段偏移为 `*-fieldoffsets.txt/.exit`，反汇编为 `*-disassembly.txt/.exit`。各快照的云台目标目录中还有链接 map 和静态栈 HTML。运行时栈水位、在线 Watch 调参行为、完整变形路径、实机任务耗时以及模型与整定来源仍待核实。

主工作区比对 1973 项，分支、HEAD、索引与文件状态一致。隔离分支可用 `git revert <B3提交SHA>` 独立回退本批，B3 SHA 可用 `git log -1 --format=%H -- GIMBAL/RtosTask/gimbal_loops.cpp` 定位。本轮若整体回退，按 B3、B2、B7 顺序应用各自的反向提交。B2 使用 `git revert f2214188b9371909531f65dd2fcfe57f27c19da5`，B7 使用 `git revert 8c66280a09d1fa99fd7302f683a3ce35f7b29c66`。早期独立 B1 提交为 `65f6ffcc49e67e5cc21c6ed8b9b935033675103c`，其验收与回退见历史 B1 节。

## B2

云台参考单元集中模式参考、角度映射、模式过渡插值和视觉底座规划。逐一比较 76 个 C++ 方法定义的签名及完整正文，结果相同且每个只定义一次，包含原本以空花括号实现的构造函数。19 个方法及原注释迁至新单元。300 ms 的 `kVisionInitialAcquireMaxMs` 随唯一使用者迁移。`gimbal_control.cpp` 除移除这两段外逐字节一致，因此采样、去抖、主流程、输出和变形方法位置仍在主文件。独立的额外取时也在原方法语句位置。类头文件字节一致，ARM map 中 `gimbal` 仍在 `0x20002a28`、大小 3004 B。完整方法位置、正文指纹及输入指纹见 [B2 验证证据](test-evidence/b2-reference.json)。

| 文件 | 前→后（行） | 内容 |
| --- | ---: | --- |
| [gimbal_control.cpp](../GIMBAL/RtosTask/gimbal_control.cpp) | 2452→1917 | 保留主流程、采样、闭环、复位和发布等其余实现。 |
| [gimbal_reference.cpp](../GIMBAL/RtosTask/gimbal_reference.cpp) | 0→544 | 集中 19 个既有方法和视觉首次捕获时限，复用原类成员及板内工具。 |
| [Hero_gimbal.uvprojx](../GIMBAL/MDK-ARM/Hero_gimbal.uvprojx#L698-L702) | 894→899 | 新增一个 C++ 编译文件节点。 |
| [check_controller.ps1](../tools/check_controller.ps1) | 63→67 | 云台路径显式复制、校验并链接新增实现单元，沿用完整快照检查。 |

从 B7 提交归档两份完整快照。执行改前回归与构建后，将上表对象中改后版本放入第二份快照。在两个快照中分别核对 1960 个归档文件。Keil 各自将隔离副本 `RTE/_Hero_gimbal/RTE_Components.h` 的 21 处 CRLF 改为 LF，仅换行变化。主机入口分别调用各快照自带的脚本和配置。两次主机编译和执行均退出 `0`，各有两条夹具 `HostControl::mask` 名称遮蔽引发的既有 C4459，错误 0。两份 216 行轨迹逐字节一致，包含固定输入下的模式进入、禁用/接管、反馈过期与恢复、VISION 失锁宽限、发布值及时钟/临界区调用顺序。轨迹 SHA-256 为 `3cf9b7491d34bc508de11955900cc2a873ef901c22586a1452fbf16a9ed3d4ea`。

两次 Hero_gimbal 全量构建均退出 `0`，错误 0、警告 0。Code/RO/RW/ZI 均为 173704/3492/536/61120 B。两份 HEX 逐字节一致，SHA-256 为 `ab415ea5abb21978acf35188ab47c49fc5f729a14ec207c6ef4f513b332c98e2`。链接输入的对象归属和调试行号随分文件变化。统一旧、新对象名后，涉及云台对象的 1082 条链接引用相同，115 条控制相关静态栈记录的机器码大小、本帧和最大深度相同。18 个迁移方法在链接器报告中归入新对象。`set_yaw_ref_from_offset` 仍有源码定义，两次链接均移除其未引用的 204 B 代码与 8 B 异常索引。

| 入口 | 本帧（B） | 改前和改后的静态 Max Depth（B） |
| --- | ---: | --- |
| `control_task` | 24 | 2012 + Unknown Stack Size |
| `GimbalCtrl::Update` | 776 | 1988 + Unknown Stack Size |
| `ShooterCtrl::Update` | 672 | 1208 |
| `GimbalCtrl::update_mode_transition` | 40 | 324 |
| `GimbalCtrl::set_ref` | 40 | 444 |
| `GimbalCtrl::update_vis_base_planner` | 144 | 300 |

在两个快照根目录中复跑。使用 VS 2022 x64 开发者环境中的 MSVC 19.44.35217.0 和 PowerShell 7.6.9，目标构建使用 uVision 5.39.0.0 与 Arm Compiler 6.21（5ec1fd00）。

```powershell
pwsh -NoProfile -File .\tools\check_controller.ps1 -Controller gimbal -OutputDirectory $hostOutput
Push-Location .\GIMBAL\MDK-ARM
$arguments = '-r Hero_gimbal.uvprojx -t Hero_gimbal -j0 -o "{0}"' -f $keilLog
$process = Start-Process D:\UV4\UV4.exe -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
$process.ExitCode
Pop-Location
```

实际日志在 `%TEMP%\sentry-b2-reference`。两套主机目录 `baseline-host/` 和 `candidate-host/` 各有 `compile.log`、`run.log`、`exit.log`。构建证据在 `baseline-keil.log/.exit` 和 `candidate-keil.log/.exit`，map 与静态栈 HTML 位于各自快照目标目录。测试覆盖此批生产云台入口。实机、实际耗时、栈水位和完整变形路径仍待验证。

主工作区比较 1973 项，分支、HEAD、索引及全部现场状态和文件指纹一致。回退时在独立分支对 B2 提交执行 `git revert <B2提交SHA>`。

## B7

从已提交基线通过 `git archive --format=zip -o baseline.zip 65f6ffcc49e67e5cc21c6ed8b9b935033675103c` 准备两份完整隔离源码。改后副本仅从独立工作树复制本批下列四份源码／脚本。两边均核对 1958 个归档文件；云台 Keil 在隔离副本各自把 `RTE/_Hero_gimbal/RTE_Components.h` 的 21 处 CRLF 改为 LF，去除 CR 后原文完全一致。项目的用户命令均未启用，重建和 HEX 输出位于隔离副本。主工作区已有删除、修改、未跟踪文件均未作为编译输入。

| 文件 | 前→后（行） | 变化 |
| --- | ---: | --- |
| [gimbal_control.hpp](../GIMBAL/RtosTask/gimbal_control.hpp) | 449→413 | 包含新的状态头。其余类声明、成员、内联函数和 `cfg` 起至文件末尾的文本经逐字对照一致。 |
| [control_status.hpp](../GIMBAL/communication/control_status.hpp) | 0→43 | 原样承接 `App::Onmi::GimbalMotionStatus`、`VisionTrackingStatus`、`VisionTrackingBlockReason` 及 `gimbalMotionStatus`、`visionTrackingStatus` 两个 extern。 |
| [shooter_control.cpp](../GIMBAL/RtosTask/shooter_control.cpp) | 860→860 | 改为直接包含板内状态头和配置头，显式使用同一个 `AppConfig::OnmiGimbal` 别名。匿名命名空间起至文件末尾逐字一致。 |
| [check_controller.ps1](../tools/check_controller.ps1) | 64→63 | 云台和底盘共用同一完整源码快照检查。改后脚本指向改前云台 RtosTask 的试验按预期以 1 退出，输出目录未创建。 |

快照定义仍见 [control_task.cpp:11–12](../GIMBAL/RtosTask/control_task.cpp#L11-L12)。`gimbal_control.cpp:2284,2318` 原样发布，`shooter_control.cpp:437,765` 原样读取。两个发布者和两个消费者在 ARM map 中仍引用相同的原始符号，两个快照对象位于 `control_task.o`，同地址且尺寸分别为 12、64 B。`GimbalCtrl` 的 ARM 静态对象同地址、同尺寸 3004 B。

MSVC x64 布局探针记录改前和改后相同的大小、对齐及所有状态字段偏移。按声明顺序，`GimbalMotionStatus` 为 12 B、对齐 4 B、偏移 0/4/8；`VisionTrackingStatus` 为 64 B、对齐 4 B、偏移 0/44/48/52/53/54/55/56/60；原因枚举为 1 B、对齐 1 B。`GimbalCtrl` 为 3004 B、对齐 4 B，12 个顶层成员偏移一致。探针源码、输出、源码指纹和相同的 ARM 链接数据见 [B7 验证证据](test-evidence/b7-status.json)。

在各自源码快照根目录运行如下命令。提前设置隔离输出目录与日志路径，并令 $b7Evidence 指向改后工作树的 B7 JSON。主机从 VS 2022 x64 开发者环境启动，使用 MSVC 19.44.35217.0、PowerShell 7.6.9。全量目标重建使用 uVision 5.39.0.0 和 Arm Compiler for Embedded 6.21（5ec1fd00）。

```powershell
pwsh -NoProfile -File .\tools\check_controller.ps1 -Controller gimbal -OutputDirectory $hostOutput
$probe = (Get-Content -Raw "$b7Evidence" | ConvertFrom-Json).layout_probe
$probe | Set-Content -LiteralPath "$layoutOutput\layout.cpp" -Encoding utf8NoBOM
Push-Location $layoutOutput
cl.exe /nologo /std:c++17 /permissive- /utf-8 /EHsc /d1reportSingleClassLayoutGimbalCtrl /I "$snapshot\tests\chassis_command" /I "$snapshot\GIMBAL" "$layoutOutput\layout.cpp" /Fe:layout.exe
.\layout.exe
Pop-Location
Push-Location "$snapshot\GIMBAL\MDK-ARM"
$arguments = '-r Hero_gimbal.uvprojx -t Hero_gimbal -j0 -o "{0}"' -f $keilLog
$process = Start-Process D:\UV4\UV4.exe -ArgumentList $arguments -WindowStyle Hidden -Wait -PassThru
$process.ExitCode
Pop-Location
```

- 两次主机生产入口测试均为编译 0、运行 0、错误 0，各有两条既有 C4459，来自夹具 `HostControl::mask` 与 Snapshot 局部名重叠。216 行轨迹含 215 行观测和最终 PASS，逐字节相同。覆盖原有 STOP/ARMING/MANUAL/SENTRY/VISION、接管、非有限速度回退、过期/禁用/停止及恢复、视觉去抖与失锁宽限；同时对比输出、状态发布和时钟/临界区调用标记。夹具和断言未改。两次布局探针编译和执行亦均为 0。
- 两次 `Hero_gimbal` 重建均为 0，0 错误、0 警告。资源 Code/RO/RW/ZI 为 173704/3492/536/61120 B，差值均为 0。生成 HEX 逐字节相同，SHA-256 为 `ab415ea5abb21978acf35188ab47c49fc5f729a14ec207c6ef4f513b332c98e2`。
- 链接器静态栈的改前→改后数值相同。下表保留 `Unknown Stack Size`，没有运行时栈水位数据。

| 入口 | 本帧（B） | 静态 Max Depth（B） |
| --- | ---: | --- |
| `control_task` | 24 | 2012 + Unknown Stack Size |
| `GimbalCtrl::Update` | 776 | 1988 + Unknown Stack Size |
| `ShooterCtrl::Update` | 672 | 1208 |
| `GimbalCtrl::update_mode_transition` | 40 | 324 |

原始日志本机目录为 `%TEMP%\sentry-b7-db98ae95`，其中 `baseline-host/`、`candidate-host/` 保存 `compile.log`、`run.log`、`exit.log`；`baseline-layout/`、`candidate-layout/` 保存对应布局日志。两份重建日志和退出码为 `baseline-keil.log/.exit`、`candidate-keil.log/.exit`，各自目标目录保存 `Hero_gimbal.map/.htm`。`mixed-source-guard.log/.exit` 记录预期拒绝。

本批范围为云台声明迁移。VOFA 夹具替换原任务所用头文件，本批未更改任务源码或夹具，因此沿用历史 VOFA 结果；底盘未重建，发射运行回归、实机、实际任务耗时、栈水位和完整变形路径仍未覆盖。运动状态现役消费者为本板发射，保留原有待核实的源码注释。回退时在 `codex/sentry-b7-control-status` 对本批独立提交执行 `git revert <B7提交SHA>`。主工作区复核 1973 项，分支、HEAD、索引哈希、空暂存区和完整状态一致，549 项原有删除、14 项修改、9 项未跟踪内容及产物指纹均保持。

## B1

2026-12-03（Asia/Shanghai）。范围仅为获批的 12 个 `ChassisCtrl` 方法移动、底盘工程与控制器主机脚本，以及现有维护文档索引。未修改类头文件、对象/成员、方法接口、公式、采样、参数、任务/保护或原测试期望。

### 结构和实际变更

| 路径 | 改前 → 改后 |
| --- | --- |
| `CHASSIS/RtosTask/chassis_control.cpp` | 701 → 284 行。保留 15 个 cpp 定义：构造、Init/Update/Stop、输入/反馈、功率预算刷新、模式/独立保护、停止与复位。 |
| `CHASSIS/RtosTask/chassis_control_motion.cpp` | 新增 421 行，承载获批的 12 个原方法及必要 include：机体速度/手动变换、轮目标、动力学前馈、轮电流/功率执行及其配置/换算助手。 |
| `CHASSIS/RtosTask/chassis_control.hpp` | 字节不变，继续由同一类声明上述所有方法和状态。27 个原 cpp 定义的签名/正文逐一比较相同，且每个仅定义一次；12 个移动块连同原注释保持原字节。 |
| `CHASSIS/MDK-ARM/Board_C_F407.uvprojx` | 只新增一个类型 8 的 C++ 文件节点；所有目标、选项、输出及前后置动作保持原 XML 含义。 |
| `tools/check_controller.ps1` | 显式复制/校验并链接新单元；底盘 SourceDirectory 校验为脚本所在完整快照的 RtosTask 目录。跨版本比较分别调用各快照自带的脚本，避免只替换控制器 cpp/hpp 而依赖来自另一个版本。云台源码列表不变。 |
| 既有架构/职责/数据/模型/方案文档与本报告 | 更新当前定义路径、行号和 B1 状态；已有问题与其他批次保持待定。 |

方法清单及当前定义位置见[职责地图的 ChassisCtrl 节](CONTROL_RESPONSIBILITY_MAP.md#43-chassisctrl)。调用、生命周期和成员关系保持原样；本批完成的是职责分文件，未签收其他职责解耦或数据依赖参数化。

### 完整隔离快照与运行结果

改前用 `git archive` 导出上述基线，1956 个完整仓库文件；改后从仅暂存四个代码/工程/脚本路径的 Git 树导出，1957 个文件。两份源码根、头文件、配置、库、通信实现、夹具和脚本完全独立；四个之外的归档文件逐项一致。运行均使用各快照自带脚本，未使用跨版本 SourceDirectory，也未读取工作树中的控制实现或依赖。正式配置只在相应主机输出目录的配置副本中将 navigation_debug_mode 改为 false，生产配置仍为 true。

两个隔离 Keil 构建各自动重写了自身 RTE_Components.h 的换行（归档 CRCRLF→生成 CRLF），去掉 CR 后文本相同，两次生成文件的指纹相同；其余归档输入文件保持原字节。此生成动作未触及工作区。完整归档/源码子树、输入核对、方法/布局保留、运行轨迹、两次构建日志和静态栈记录汇入[本批唯一证据清单](test-evidence/b1-motion.json)。最终提交的 CHASSIS/GIMBAL/shared/tests/tools 子树与实际测试的改后树一致；测试后仅更新文档和证据。

| 必要验证 | 改前 | 改后 | 对比 |
| --- | --- | --- | --- |
| 底盘默认主机回归 | 编译/执行 0，56 行 | 编译/执行 0，56 行 | run.log 原始字节一致，SHA-256 `2842fb55d3f70a01bb5f6e5519020ecea93b84f325184153c5ebcef7ab8e0aa7` |
| 底盘正式配置主机回归 | 编译/执行 0，64 行 | 编译/执行 0，64 行 | run.log 原始字节一致，SHA-256 `ce7e594e90a9caa362fdd5cffeaa056a40ec41ca8e324909d4953f05b1c3f2ce` |
| 底盘默认 Board_C_F407 全量重建 | 退出 0，0 错误/0 警告 | 退出 0，0 错误/0 警告 | HEX 完全一致，SHA-256 `2cb9a310638a48f4af22003eb1bbe883954dfeaca011f93495a7821b0c1cbce8` |

两套主机配置的编译警告改前/改后均为各 3 条：2 条 C4459（原夹具全局 mask 与 Snapshot 局部名），1 条 C4127（原 ChassisCmd 常量条件）；没有新增警告。现有输出/时钟/快照轨迹同时核对，未覆盖或改写测试期望。归一 LF 后的两条轨迹与第一阶段已归档文本也相同，因此直接复用这些文本，不重复归档相同轨迹。

实际工具：x64 MSVC 19.44.35217、MDK 5.39、Arm Compiler 6.21 [5ec1fd00]、STM32F4xx_DFP 2.13.0。仅执行以上四次主机编译/运行与两次底盘默认重建，未重复云台、VOFA、板间通信、编译期断言或正式底盘 Keil 构建，也未增加测试框架/夹具。

在 x64 Visual Studio 开发者 PowerShell 中，将 `$beforeRepo` 和 `$afterRepo` 分别指向两份完整、隔离的仓库导出根目录，重跑本批主机入口：

```powershell
pwsh -NoProfile -File "$beforeRepo/tools/check_controller.ps1" -Controller chassis
pwsh -NoProfile -File "$beforeRepo/tools/check_controller.ps1" -Controller chassis -OfficialNavigation
pwsh -NoProfile -File "$afterRepo/tools/check_controller.ps1" -Controller chassis
pwsh -NoProfile -File "$afterRepo/tools/check_controller.ps1" -Controller chassis -OfficialNavigation
```

目标构建按本报告既有 UV4 重建命令在两份快照的 CHASSIS/MDK-ARM 内分别执行，目标均为 Board_C_F407，仅使用 `-r`；编译单元来源及具体命令也记录在证据清单中。

### 静态资源与栈

| 项目 | 改前 → 改后 | 差值 |
| --- | --- | --- |
| Code / RO / RW / ZI（B） | 120220 / 2520 / 252 / 39380 → 相同 | 各 0 |
| ChassisCtrl::Update 本帧 / Max Depth（B） | 408 / `1192 + Unknown Stack Size` → 相同 | 0 |
| control_task 本帧 / Max Depth（B） | 32 / `1224 + Unknown Stack Size` → 相同 | 0 |
| run_motion_command 本帧 / Max Depth（B） | 112 / 784 → 相同 | 0 |
| calculate_feedforward 本帧 / Max Depth（B） | 192 / 348 → 相同 | 0 |
| run_wheel_speed_control 本帧 / Max Depth（B） | 224 / 672 → 相同 | 0 |

链接器调用图中全部 30 个已记录 ChassisCtrl/任务符号的帧与深度前后一致；移动方法的归属已由对象文件确认变为 chassis_control_motion.o。上述含 Unknown 的值仍是静态估计，不是实测栈余量或任务耗时；HEX 相同也不代替实机测量。

### 未解决项与回退

既有惯性前馈注释与权重方向差异、疑似无用成员/输入、模型与整定来源缺口继续仅记录，见第二阶段审查 F7–F10 和模型指南；未顺便修正。B2–B7 未实施。真实中断/外设负载、任务耗时和栈余量未测量，本批不声称实机验收完成。

本批采用独立 Git 提交。需要回退时对该 B1 提交执行 `git revert <B1提交SHA>`，同时恢复原单文件实现、工程条目、脚本和索引，仅反向应用本批差异。原有 549 项删除、两份 JLink 日志、其他本地日志/未跟踪文件和原固件产物保持原状；两板 user/core 原物理文件及 Git 子树保持不变。

---

以下为第一阶段已有结果和重跑说明；其全量矩阵不表示本批再次执行。

2026-12-03（Asia/Shanghai）。软件验收范围为 P0–P4，初始基线为 `56b05af5f619fec9e92d00defb414a8cf76b13db`。本轮对底盘执行层和云台模式过渡做局部整理，完成状态、数据、参数和 Keil 引用审查。其余已验收批次的结果见 [P0](#p0)、[P1a](#p1a) 和 [P1b ChassisCmd](#p1b-chassiscmd)。

[维护索引](ARCHITECTURE.md) 记录状态、保护和参数的当前源码位置。[SHA-256 清单](test-evidence/manifest.json) 含本轮前后源文件原始及 LF 规范化指纹、临时正式配置、目标产物指纹、测试退出码及已归档证据的实际 UTF-8／LF 字节指纹。

## 第一阶段软件验证矩阵（历史）

主机使用 Visual Studio Community 2022 17.14.16／x64 MSVC 19.44.35217。下表主机编译和执行的实际退出码均为 0，所有最终编译均为 0 错误。原有编译期断言单独列出。编译诊断及夹具初次执行结果见 [诊断](test-evidence/diagnostics.txt)。

| 验证 | 结果与覆盖 | 主机编译警告 |
| --- | --- | --- |
| `tests/control_checks.cpp` | 只编译，现有协议和状态机 `static_assert` 通过 | 0 |
| P1a VOFA | 12 项通过，轨迹与 P1a 改前证据相同。[运行日志](test-evidence/vofa.txt) | 0 |
| ChassisCmd 默认、临时 PID 复位观测 | 每套 47 条入口观测，编译与执行均通过，轨迹分别与历史改前证据相同。[默认](test-evidence/chassis-command-default.txt)、[复位观测](test-evidence/chassis-command-reset.txt) | 各 1 条 `C4127` |
| ChassisCtrl 默认调试配置 | 56 行轨迹与本批改前逐字节一致。覆盖手动、跟随、自动接管、源不符、命令过期、非有限输入、单轮 NaN、硬离线与恢复、裁判功率禁用、低缓冲和过期回退。[运行日志](test-evidence/chassis-control-default.txt) | 3 条，`C4459`、`C4127` |
| 正式配置 ChassisCmd → ChassisCtrl | 64 行轨迹与本批改前逐字节一致。编译和执行真实两个生产入口。无裁判数据时禁止导航速度，正常比赛生命周期确认后拒绝切换同 tick 样本、接受后续新样本，裁判输出许可取消及底盘未就绪时输出零导航指令。执行层的电机 enable、规划器状态由各自条件决定。[运行日志](test-evidence/chassis-control-official.txt) | 3 条，`C4459`、`C4127` |
| GimbalCtrl | 216 行轨迹与最新改前基线逐字节一致，覆盖 STOP、ARMING、MANUAL、SENTRY、VISION、无效 yaw 速度回退、IMU 过期、接管、公开 `Stop`、输出和正常姿态恢复。含 VISION 进入、100 ms 数据失效、去抖、宽限最后一刻与结束转回手动。[运行日志](test-evidence/gimbal-control.txt) | 2 条 `C4459` |
| 板间共用任务 | 两个 Keil 角色宏下均实际运行 `BoardRun`。发送 136／82 字节与完整固定帧匹配。接收夹具通过生产 ISR 和循环 DMA 位置注入分片及跨环帧，覆盖 CRC、COBS、方向、序列、源时间去重、底盘 299／300 ms 及云台 99／100 ms 消费过期、peer boot 变化和实际导入清理。[运行日志](test-evidence/board-link.txt) · [固定帧](../tests/board_link/wire_vectors.txt) | 底盘 16 条 `C4458/C4459/C4244`，云台 2 条 `C4459` |

控制器轨迹含每周期模式、使能、电机指令、关键发布字段和时钟／快照调用序列。云台在运行中覆写实际遥控、姿态和 IMU 快照，检查当前代码的门控与恢复。`read_wheel_feedback` 仍在功率预算后读取；`update_mode_transition` 仍在模式决策后、姿态及输出之前运行。两处改动均未改外部头文件接口或对象成员布局。

警告中的 `C4459` 来自主机桩的全局 `mask` 与 `Snapshot` 局部变量同名。其余是现有函数和 DT7 源码在 MSVC `/W4` 下的诊断。目标构建未产生这些警告。

夹具初次运行的失败也已保留。开始时底盘默认及正式运行各退出 1，大输入使轮电流很快饱和，原先“输出应继续变化”的刺激不合适，改用能观察规划器变化的小输入。云台第一次运行退出 1，原因是原版普通模式对非有限 yaw 电机速度有回退，实际仍可输出。两项均在原生产代码下校准新增夹具，之后原版、改后使用相同夹具。VISION 补充序列用先前保存的原生产副本实跑，与最终版全轨迹匹配。板间夹具初次编译缺少 `__enable_irq` 模拟，随后缺少 DT7 所依赖的 `StateWatch` 实现，均以补齐主机环境解决。旧断言和三个已验收测试入口未改。

## 双板目标重建与静态栈

工具为 MDK 5.39、Arm Compiler 6.21、STM32F4xx DFP 2.13.0。五次均在隔离副本中以 `UV4.exe -r` 全量构建并链接，退出 0，各为 0 错误、0 警告。两个默认目标分别比较了本轮改前与改后，另对最终底盘在隔离副本将 `navigation_debug_mode` 单独改为 `false`。正式主机与 Keil 副本的配置字节一致。旧工作树产物未被覆盖。[Keil 文本日志](test-evidence/keil-builds.txt)

| 目标 | 本轮改前 Code / RO / RW / ZI（B） | 最终 Code / RO / RW / ZI（B） |
| --- | --- | --- |
| 底盘 `Board_C_F407` 默认 | 120196 / 2520 / 252 / 39380 | 120220 / 2520 / 252 / 39380 |
| 云台 `Hero_gimbal` | 173648 / 3492 / 536 / 61120 | 173704 / 3492 / 536 / 61120 |
| 底盘 `Board_C_F407` 正式 | 本轮仅重建最终版 | 120220 / 2520 / 252 / 39380 |

| 链接器调用图符号 | 本帧 Stack size（B） | Max Depth（B，含未知项） |
| --- | --- | --- |
| `ChassisCtrl::Update` | 408 → 408 | 两次均为 `1192 + Unknown Stack Size` |
| 底盘 `control_task` | 32 → 32 | 默认改前、改后和正式均为 `1224 + Unknown Stack Size` |
| `ChassisCtrl::read_wheel_feedback` | 新增 104 | 新增 216 |
| `GimbalCtrl::Update` | 792 → 776 | `2004 + Unknown Stack Size` → `1988 + Unknown Stack Size` |
| `GimbalCtrl::update_mode_transition` | 新增 40 | 新增 324 |
| 云台 `control_task` | 24 → 24 | `2028 + Unknown Stack Size` → `2012 + Unknown Stack Size` |

栈数据来自各构建的链接器 HTML，未知项和异步抢占开销仍需实测。目标构建时间是工具耗时，不能据此推算任务实时耗时。

## Git 发布快照验收

主对话在暂存 39 个本轮文件后，通过 `git write-tree` 与 `git archive` 导出隔离源码，未复制工作树中的未收录文件。导出内容的 31 项源码 LF 指纹全部匹配清单；随后运行上述全部主机检查，并重建双板默认目标和正式配置底盘。8 个命令入口均退出 0，其中 `control_checks` 只编译，板间脚本分别编译并执行两端角色。主机警告数量与矩阵一致，所有运行轨迹在统一 LF 后与已归档证据相同。

三次 Keil 重建均为 0 错误、0 警告，资源占用与上表一致，生成 HEX 的 SHA-256 分别与工作者最终默认底盘、云台和正式底盘完全一致。正式配置仅修改隔离副本。验收后只补充本节及发布证据，最终暂存树的 `CHASSIS`、`GIMBAL`、`shared`、`tests` 和 `tools` 子树须与实际测试快照一致。[发布验收清单](test-evidence/release-verification.json) 记录这些 Git 子树及测试、固件指纹；[发布重建日志](test-evidence/release-builds.txt) 保存三次目标构建输出。

两份原先被 `*.s` 忽略的启动汇编以精确路径加入仓库，保证导出源码可构建；工作树中的原文件内容未改，Git 按现有设置规范化换行。空白检查仅豁免这两份供应商原始源码及两份逐字保留的 Keil 日志，其他暂存文件检查通过。原有删除、JLink 日志和其他构建日志未纳入本次提交。

## 重跑命令

在 x64 Visual Studio 开发者 PowerShell 中从仓库根目录运行。各脚本默认用新建的临时目录保存编译、运行和退出日志。ChassisCmd、控制器、VOFA 和板间测试的 MSVC 参数可在对应脚本核对。四个脚本均检查本次入口的编译和运行退出码。

```powershell
$object = Join-Path ([IO.Path]::GetTempPath()) ("sentry-control-checks-" + [guid]::NewGuid() + ".obj")
cl /nologo /std:c++17 /permissive- /utf-8 /W4 /c /I CHASSIS /I GIMBAL tests/control_checks.cpp "/Fo$object"
pwsh -NoProfile -File tools/check_vofa.ps1
pwsh -NoProfile -File tools/check_chassis_command.ps1
pwsh -NoProfile -File tools/check_chassis_command.ps1 -ObserveFollowReset
pwsh -NoProfile -File tools/check_controller.ps1 -Controller chassis
pwsh -NoProfile -File tools/check_controller.ps1 -Controller chassis -OfficialNavigation
pwsh -NoProfile -File tools/check_controller.ps1 -Controller gimbal
pwsh -NoProfile -File tools/check_board_link.ps1
```

第一阶段当时允许给 `check_controller.ps1` 指定控制器副本的 `-SourceDirectory`；B1 起底盘比较采用上节的完整隔离快照方式，脚本会验证目录归属。VOFA 的 `-Source` 和 ChassisCmd 的 `-SourceDirectory` 属于各自历史入口，本批未运行。源码副本的指纹在 [清单](test-evidence/manifest.json) 中。板间测试执行未改动的真实任务及两端数据层。

用发布版本的 `CHASSIS/`、`GIMBAL/`、`shared/` 原相对布局准备两个隔离副本，保留两份项目引用的启动汇编。默认副本构建两个目标，正式副本只将底盘配置第 80 行设为 `false`。对以下命令分别设置临时 `$working` 和 `$target`。

```powershell
# 目标名分别为 Board_C_F407 和 Hero_gimbal
# $working 指向相应隔离副本的板级 MDK-ARM 目录
$project = Join-Path $working "$target.uvprojx"
$log = Join-Path $working "$target-rebuild.log"
$uv = Start-Process -FilePath 'D:\UV4\UV4.exe' -ArgumentList '-r', ('"{0}"' -f $project), '-t', $target, '-o', ('"{0}"' -f $log) -WorkingDirectory $working -WindowStyle Hidden -Wait -PassThru
$uv.ExitCode
```

## 软件边界与回退

- 状态和输出控制权只整理索引与验证。两板 `RobotState`、线格式、共用 FSM、库和驱动保留。各板还有独立通道及采样时机，共用传输任务已集中，无本轮类型迁移收益。
- 参数文档注明类别、单位、生效时机及标定缺口。现有任务与 Keil 引用足以定位编译单元，所以保留现有目录、工程和配置入口。
- 板间任务覆盖两个角色的真实软件发送和导入。测试模拟 HAL、RTOS 和 UART DMA，云台 host 会话失效只验证调用边界，未覆盖 USB 主机的实际会话处理。正式模式覆盖底盘生产入口的裁判许可、新样本和未就绪门控，正式比赛的全状态、全协议组合及场上行为仍待验。真实 UART、CAN、USB、DMA、控制输出负载、任务耗时和栈余量未实测。
- 按各批路径单独回退。最后两处生产结构调整只涉及两板 `chassis_control.cpp/.hpp`、`gimbal_control.cpp/.hpp`，P0/P1a/ChassisCmd 的先前成果继续保留。合并的历史报告置于下方，最终文本证据仅存于本报告引用位置。发布准备保留两份启动汇编原字节，只对这些精确路径开放 Git 收录。既有工作树删除、日志和固件产物保持原有内容和状态。

## 历史批次记录

### P0

以下记录保留 P0 当时的配置、覆盖、命令和结果。

执行日期 2026-12-03（Asia/Shanghai）。工作区为 `D:\RMCODE\SENTRY`，分支 `main`，HEAD 为 `56b05af5f619fec9e92d00defb414a8cf76b13db`。当前范围见 [双板维护索引](ARCHITECTURE.md) 与 [阶段方案](SENTRY_ARCHITECTURE_REFACTOR_PLAN.md)。

#### 主机编译期断言

在仓库根目录的 Windows 命令提示符中执行以下环境初始化和编译。此次执行用 `cmd.exe /d /c` 将两行以 `&&` 连接，并将合并输出定向至所列日志。

```bat
"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
cl /nologo /std:c++17 /permissive- /utf-8 /W4 /c /I CHASSIS /I GIMBAL tests\control_checks.cpp /FoC:\Users\wuhailin\AppData\Local\Temp\sentry-p0-worker-56b05af-2aab7c41\control_checks.obj
```

| 目标 | 工具 | 退出码 | 诊断 |
| --- | --- | --- | --- |
| `tests/control_checks.cpp` → x64 `control_checks.obj` | Visual Studio Community 2022 17.14.16，MSVC 19.44.35217 | 0 | 0 错误、0 警告 |

`cl /Bv` 版本探测保存在 `msvc-version.log`。探测先输出版本，随后因未传入源文件报告 `D8003`。编译检查另行执行并以 0 退出，输出见 `control_checks.log`。重跑可用上面两行命令，修改 `/Fo` 可指定另一处临时输出。本轮省略独立封装脚本。`/c` 生成对象文件，编译过程求值现有 `static_assert`。

| 现有覆盖 | 断言依据 |
| --- | --- |
| CRC 对照向量、固定帧，COBS 编解码、坏输入及容量 | `tests/control_checks.cpp:6–39` 的 CRC 断言与 `CheckCobs` |
| 姿态阶段及故障锁存、请求所有权和会话有效性、姿态故障恢复 | `tests/control_checks.cpp:81,92,219` 的 `CheckTransform`、`CheckModeRequest`、`CheckPoseFaultRecovery` |
| 正式比赛任务、调试模式、本地许可及恢复正式分支 | `tests/control_checks.cpp:93–186` 的 `CheckMatchTask` 和 `CheckNavigationDebug`。测试直接构造 FSM 输入，第 149、169、176、180 行切换输入字段。 |

#### 底盘与云台全量构建

两份工程均声明 Arm Compiler 6.21 和 `Keil.STM32F4xx_DFP.2.13.0`（各 `.uvprojx:14–20`）。实际安装探测中，`D:\UV4\UV4.exe` 的文件和产品版本均为 5.39.0.0，`D:\ARM\ARMCLANG\bin\armclang.exe --version` 报告 MDK Plus 5.39、Arm Compiler for Embedded 6.21、工具标识 `5ec1fd00`。已找到用户 Arm Packs 下的 `Keil\STM32F4xx_DFP\2.13.0\Keil.STM32F4xx_DFP.pdsc`。两份构建日志均识别到 `D:\ARM\ARMCLANG\Bin` 的 V6.21。

运行前检查两份 `.uvprojx:52–59,63–92,133–136`。输出目录为各自 MDK-ARM 下的目标同名目录，启用 HEX，构建前后脚本位均为 0。调试配置包含进调试前更新 Flash 选项。此次命令仅用 `-r` 重建，未进入调试或下载。临时副本保持 `CHASSIS`、`GIMBAL`、`shared` 的原相对布局，复制活动生产文件并核对 SHA-256，未复制原有 HEX、构建日志、JLink 日志或原有目标目录产物。临时副本补入本机现有的两份启动汇编。它们由工程第 391 行列出，且命中 `.gitignore:9` 的 `*.s`。两块板的干净克隆需要额外取得对应启动文件。

本次使用以下 PowerShell 命令，按顺序从各项目临时 MDK-ARM 目录发起。若重跑，先用相同的板级布局和工作树输入建立独立临时副本，再按环境调整绝对安装路径和 `$p`。

```powershell
$p = 'C:\Users\wuhailin\AppData\Local\Temp\sentry-p0-worker-56b05af-2aab7c41'
$targets = @(@('CHASSIS', 'Board_C_F407'), @('GIMBAL', 'Hero_gimbal'))
foreach ($target in $targets) {
    $board, $name = $target
    $working = "$p\src\$board\MDK-ARM"
    $project = "$working\$name.uvprojx"
    $log = "$p\$name-rebuild.log"
    $uv = Start-Process -FilePath 'D:\UV4\UV4.exe' -ArgumentList '-r', $project, '-t', $name, '-o', $log -WorkingDirectory $working -WindowStyle Hidden -Wait -PassThru
    "$name EXIT=$($uv.ExitCode)" | Tee-Object -FilePath "$p\keil-exit.txt" -Append
}
```

| 目标 | 退出码 | 编译及链接诊断 | Code / RO / RW / ZI（字节） | 构建耗时 | 日志（相对临时根） |
| --- | --- | --- | --- | --- | --- |
| `Board_C_F407` | 0 | 0 错误、0 警告 | 120196 / 2520 / 252 / 39380 | 10 s | `Board_C_F407-rebuild.log` |
| `Hero_gimbal` | 0 | 0 错误、0 警告 | 173620 / 3492 / 536 / 61120 | 5 s | `Hero_gimbal-rebuild.log` |

两份日志均记录了启动汇编、活动应用源文件的编译、链接和 FromELF 产出。构建耗时来自 uVision 日志，两板任务的运行耗时未采集。

临时根目录为 `C:\Users\wuhailin\AppData\Local\Temp\sentry-p0-worker-56b05af-2aab7c41`。已重建 HEX 和启动依赖的 SHA-256 如下。新 HEX 均与各自工作区的既有 HEX 字节一致。

| 文件 | SHA-256 |
| --- | --- |
| `src/CHASSIS/MDK-ARM/Board_C_F407/Board_C_F407.hex` | `b314ea86fc6ca350b4d31e5ae0b84d2bbc7e0edd4f979e2a2f1fb60a1c719791` |
| `src/GIMBAL/MDK-ARM/Hero_gimbal/Hero_gimbal.hex` | `0189e41c7a3fd78d32a2bc00f731ffb65309b39fb46ad5abead675b1a32c7a0a` |
| `CHASSIS/MDK-ARM/startup_stm32f407xx.s` | `77b28afaa17d3bd31b983055dcffc57ba475945eb499a453876e2762dac1d6ba` |
| `GIMBAL/MDK-ARM/startup_stm32f427xx.s` | `faa861f620b655241b8c63f061d931b53eaddb2fed7086d68c0bc9d6df599592` |

#### 覆盖边界和下一批验收

| 层级 | 本轮状态 | 待补验收 |
| --- | --- | --- |
| 目标配置 | 当前底盘 `ChassisConfig::Match::navigation_debug_mode` 为 `true`（`CHASSIS/RtosTask/chassis_config.hpp:77–84`）。测试保持该值，两个目标均按现有配置重建。 | 正式 `false` 配置的底盘目标未重建。相关批次获授权后在独立副本只变更该配置，分别记下两套构建和运行结果。 |
| 独立逻辑 | 正式与调试输入均经过 `MatchTaskFSM` 编译期断言。 | 用固定输入从生产调用点验证两种配置的许可、时限、故障和发布状态。 |
| 生产运行 | 未运行生产控制、UART/USB/CAN 回放、台架及真实板间联调。[历史导航验证（第 47–58、68、80–83 行）](https://github.com/17369908298/ROBOT/blob/56b05af5f619fec9e92d00defb414a8cf76b13db/HOST_NAVIGATION_VALIDATION.md) 记载的临时入口、桩和样本已删除，其历史结果未计入本轮。 | P1 涉及诊断前先记录可重跑的帧、DMA 忙闲和调用顺序基线。涉及控制流程、通信或跨板结构时，按范围补足固定生产输入、期望输出及对应日志，再动代码。 |
| 实机与实时性 | 未连接设备，因此无任务耗时、栈余量、释放抖动、截止期及通信负载实测。 | 另行授权并取得台架后，记录测量点、场景、样本量、峰值和保护条件。 |

#### 工作区隔离及指纹

写入前的本地清单含 1,921 个已跟踪路径（含 Gitlink）、9 个未忽略未跟踪文件，加 2 个忽略的既有 HEX，共 1,932 条。缺失路径中已有 549 条 Git 删除。读取交办提供的外部基线路径时返回 `PermissionError [Errno 13]`，采用独立抓取的等口径 1,930 条，加两份既有 HEX 对照。Git 另报告全局 ignore 文件权限不足，本轮两次抓取均在相同环境下进行。

按路径比较 `before.json` 与 `after.json` 的 SHA-256、缺失状态和索引。另对两份启动汇编单独核对，并使用 `physical-before.json` 验证板级目录、共用层、测试和其余工程的现存物理文件，包括忽略文件。

本批预期变更范围如下。已存在的两份方案原来就是未跟踪文件，回退时只反向应用本批增量。仅在回退本批且确认无其他方追加内容时，才可移除三个新增文件。

| 类别 | 路径 |
| --- | --- |
| 已存在且本批增补 | `docs/SENTRY_CODEX_REFACTOR_PROMPT.md`、`docs/SENTRY_ARCHITECTURE_REFACTOR_PLAN.md` |
| 本批新增白名单 | `AGENTS.md`、`docs/ARCHITECTURE.md`、`docs/REFACTOR_TEST_REPORT.md` |

收尾比对确认，原有路径中仅两份方案的内容哈希改变，新出现的路径恰为三个白名单项。分支、HEAD、索引状态和索引 SHA-256 均保持一致，暂存区无差异。原有 549 条删除、两份 `JLinkLog.txt`、既有构建日志和既有 HEX 的状态及字节均吻合。物理指纹另核对了板级、共用层、测试及其余工程中的 2,041 个文件，其中两板 `user/core` 分别为 194 和 195 个文件，相关目录均无内容改变、增加或移除。

五份交付 Markdown 直接通过 UTF-8、行末空白、代码围栏、表格列数、本地链接及带完整路径的行号范围检查。全局 `git diff --check` 返回 2，报告范围为两份原有 JLink 日志的尾随空白。这两份日志的 SHA-256 在前后对照一致。

### P1a

以下记录保留 P1a 当时的入口、构建及复核证据。

执行日期 2026-12-03（Asia/Shanghai）。工作区 `D:\RMCODE\SENTRY`，分支 `main`，执行基线 `56b05af5f619fec9e92d00defb414a8cf76b13db`。本批依据 [架构重构方案](SENTRY_ARCHITECTURE_REFACTOR_PLAN.md) 的 P1a，P0 记录见 [P0 测试报告](REFACTOR_TEST_REPORT.md)。

#### 生产改动

从 `GIMBAL/RtosTask/control_task.cpp:32–52` 提取文件内部 `update_vofa(now, vofa_tick)`。控制任务仍先读取 HAL tick，再依次执行 `gimbal.Update()`、`shooter.Update()`、诊断和 `vTaskDelayUntil`（第 56–69 行）。`vofa_tick` 仍从任务局部零值开始，到期采样后更新，包含 UART 忙、无效长度和 DMA 返回失败的轮次。两处控制器采样接口保持原调用和参数。

`vofa_profile` 和 `vofa_enable` 保留各自的 volatile 定义与默认值。对两次重建的云台 `control_task.o` 执行 `D:\ARM\ARMCLANG\bin\fromelf.exe --text -s <object>`，确认第 16–27 行的 `vofa_profile`、`vofa_enable` 和 `vofa_sendN`（`_Z10vofa_sendNPKfh`）保留全局符号，发送静态区仍为 120 字节。符号记录在临时目录的 `src-control-symbols.log`、`src-after-control-symbols.log`。UART8 波特率配置为 115200（`GIMBAL/Core/Src/usart.c:80–81`）。

| 内容 | SHA-256 |
| --- | --- |
| 生产源文件改动前，临时 `control_task.before.cpp`，与基线提交对象一致 | `c7c4959e037736a9d4159959ec5244336f41ac97746c47505dbf70857510698a` |
| 生产源文件改动后，`GIMBAL/RtosTask/control_task.cpp` | `123a76a1745b08adf4417636cc7b4f4ceee89def73ea8df538dbc723ac81d7f1` |
| 改前及改后主机运行日志 `host-before/run.log`、`host-after/run.log` | `7d1a1ddefa78f824c8fa20192a60e4f997beeb3c06de17f090698699b35bcfc5` |

#### 主机运行回归

先实际运行改动前源文件，全部通过后才编辑生产代码。之后用同一测试和编译参数运行改后文件。入口为 `tools/check_vofa.ps1`，固定输入位于 `tests/vofa/control_task_vofa.cpp:220–245`，接口桩位于 `tests/vofa/vofa_stubs.hpp`。脚本将生产文件原字节复制到临时目录，把其本地 include 解析到桩头，并链接真正的 `control_task` 和 `vofa_sendN`。测试在延时桩的最后一个预定迭代停止循环，生产循环无需加入测试分支。

本次从仓库根目录运行以下命令。临时路径如已使用，重跑时为两次调用分别指定新的输出目录。若临时基线源码不再可用，可从同一 Git 提交重取。用字节写入避免 PowerShell 重定向改变换行。

```powershell
$p = 'C:\Users\wuhailin\AppData\Local\Temp\sentry-p1a-worker-5c0083d9'
$vc = '"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"'
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_vofa.ps1 -Source $p\control_task.before.cpp -OutputDirectory $p\host-before"
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_vofa.ps1 -OutputDirectory $p\host-after"
cmd.exe /d /c "$vc && cl /nologo /std:c++17 /permissive- /utf-8 /W4 /c /I CHASSIS /I GIMBAL tests\control_checks.cpp /Fo$p\control_checks.obj"
```

```powershell
python -c 'import pathlib, subprocess, sys; pathlib.Path(sys.argv[1]).write_bytes(subprocess.check_output(["git", "show", "56b05af5f619fec9e92d00defb414a8cf76b13db:GIMBAL/RtosTask/control_task.cpp"]))' "$p\control_task.before.cpp"
```

实际工具为 Visual Studio Community 2022 17.14.16 的 x64 MSVC 19.44.35217，`/Bv` 随两次编译记录版本。前后均使用 C++17、`/W4 /EHsc /Od`。各次编译、链接、运行退出码均为 0，编译链接各为 0 警告、0 错误。10 个任务场景共执行 33 次固定迭代，另有默认值和直接发送检查，前后共 12 项分别通过，运行日志逐字节一致。每次编译、运行和退出码见相应 `host-before`、`host-after` 子目录中的 `compile.log`、`run.log`、`exit.log`，命令合并输出为 `host-before-command.log`、`host-after-command.log`。既有 `tests/control_checks.cpp` 原样复跑编译，退出 0，0 警告、0 错误，证据见 `control_checks.log`、`control-check-exit.log`。

| 场景 | 固定输入和预期 | 改前 / 改后 |
| --- | --- | --- |
| 默认档位和使能 | 外部 volatile 默认档位 2，默认使能 | 通过 / 通过 |
| 档位 0、1、2、3、4、其他 | 分别选拨盘、摩擦轮、云台、完整、跟踪、云台，严格在 5、20、10、20、5、20 ms 的门槛到达时执行，门槛前不执行 | 通过 / 通过 |
| 禁用和重新启用 | 检查禁用时即使到期也不采样，重新启用时基于上次实际到期的时刻计算 | 通过 / 通过 |
| tick 回绕 | 上次 `UINT32_MAX - 2`，回绕后 1 ms 值处尚未达到 5 ms，值 2 时到期 | 通过 / 通过 |
| UART 忙、DMA 返回失败 | 忙时继续选取采样但跳过 HAL 提交，DMA 返回 `HAL_ERROR`、`HAL_BUSY` 时仍记为到期轮次。下一次未到期不重试 | 通过 / 通过 |
| 空和无效长度 | 控制器返回 0、30 时跳过 HAL，仍消耗到期轮次。`vofa_sendN` 直接入口拒绝空指针及 0、30，接受 1、29 | 通过 / 通过 |
| 帧与 DMA 缓冲 | 给定浮点标记及预清零数组，逐字节核对有效负载和 `00 00 80 7f` 尾标，确认提交 UART8。调用返回后读取 DMA 指针，验证无效和忙状态期间不覆盖，后续有效调用继续复用同一静态地址 | 通过 / 通过 |
| 调用顺序 | 首轮检查两个初始化、RTOS 初始 tick。每轮检查 HAL tick 在两次控制更新前，诊断读取发生在两次更新后，随后按 1 tick 延时。控制器桩在更新时写不同诊断设置以验证读入时机 | 通过 / 通过 |

#### 双板全量构建

改前和改后各使用独立临时副本。两份项目在各自 `.uvprojx:52–92` 声明目标输出目录、启用 HEX 和关闭所有前后置构建程序，第 136 行是进入调试前更新 Flash 的设置。此次仅用 `-r` 构建。副本保持 `CHASSIS`、`GIMBAL`、`shared` 的布局，复制并校验本机启动汇编以及引用的输入文件。改后副本用新的 `GIMBAL/RtosTask/control_task.cpp` 替换同路径的原字节副本。Keil MDK 5.39，日志显示 Arm Compiler 6.21（`D:\ARM\ARMCLANG\Bin`），两个工程使用现有 `Keil.STM32F4xx_DFP.2.13.0`。

实际执行命令如下。按 `before`、`after` 阶段分别运行，对于每个目标，从对应临时工程的 MDK-ARM 目录调用。

```powershell
$source = if ($stage -eq 'before') { 'src' } else { 'src-after' }
# ($board, $name) 分别为 ('CHASSIS', 'Board_C_F407') 和 ('GIMBAL', 'Hero_gimbal')。
$working = "$p\$source\$board\MDK-ARM"
$log = "$p\$name-$stage.log"
$uv = Start-Process -FilePath 'D:\UV4\UV4.exe' -ArgumentList '-r',"$working\$name.uvprojx",'-t',$name,'-o',$log -WorkingDirectory $working -WindowStyle Hidden -Wait -PassThru
$uv.ExitCode
```

| 目标和阶段 | 退出码 | 诊断 | Code / RO / RW / ZI（字节） | 日志 |
| --- | --- | --- | --- | --- |
| 底盘，改前 | 0 | 0 错误、0 警告 | 120196 / 2520 / 252 / 39380 | `Board_C_F407-before.log` |
| 底盘，改后 | 0 | 0 错误、0 警告 | 120196 / 2520 / 252 / 39380 | `Board_C_F407-after.log` |
| 云台，改前 | 0 | 0 错误、0 警告 | 173620 / 3492 / 536 / 61120 | `Hero_gimbal-before.log` |
| 云台，改后 | 0 | 0 错误、0 警告 | 173648 / 3492 / 536 / 61120 | `Hero_gimbal-after.log` |

退出码汇总于 `keil-exits.txt`。底盘 HEX 改前、改后与原工作区的 SHA-256 相同。云台改前与原工作区相同，改后的 Code 增加 28 字节，RO、RW、ZI 保持一致，两次产物都留在对应的临时目录。工作区原产物未覆盖。

云台两次链接生成的 `GIMBAL/MDK-ARM/Hero_gimbal/Hero_gimbal.htm` 给出以下静态栈估计。改后调用图和链接映射均显示 `update_vofa` 为独立调用。

| 函数和阶段 | 本帧 Stack size | 链接器 Max Depth |
| --- | --- | --- |
| `control_task`，改前 | 160 B | `2164 + Unknown Stack Size` |
| `control_task`，改后 | 24 B | `2028 + Unknown Stack Size` |
| `update_vofa`，改后 | 152 B | `784 + Unknown Stack Size` |

这些数值保留了链接器的未知项。实机栈余量和耗时仍需测量。

#### 覆盖限制和回退

主机桩覆盖诊断边界和可观察调用顺序。真实 DMA、UART8 上线时序、控制计算、实机栈与任务耗时尚未运行。本轮沿用底盘 `navigation_debug_mode=true`（`CHASSIS/RtosTask/chassis_config.hpp:80`），正式配置的目标构建仍未执行。无设备接入、调试下载或烧录。

本批允许变更为 `GIMBAL/RtosTask/control_task.cpp`、`docs/ARCHITECTURE.md`、`docs/SENTRY_ARCHITECTURE_REFACTOR_PLAN.md`。新增白名单为本报告、`tools/check_vofa.ps1`、`tests/vofa/control_task_vofa.cpp`、`tests/vofa/vofa_stubs.hpp`。回退仅反向应用本批三个现有文件的增量，再移除四个本批新增文件，先确认这些文件未承载其他并行改动。对应三个原文件已存放在临时根目录。

交办提供的外部基线返回 `PermissionError [Errno 13]`，本轮使用自己在写入前采集的 `before.json` 复核。清单共 1,939 条，含 1,921 个跟踪路径、12 个未忽略未跟踪文件及两板的 6 个忽略启动汇编、HEX 和 AXF。另针对板级、共用层、测试及其他工程的 2,041 个原有物理文件核对字节，原有物理文件中只有本批控制任务源文件发生变化。HEAD、索引、549 条删除、P0 历史报告、两份 JLink 日志和既有构建产物均与执行前一致。

### P1b ChassisCmd

以下记录保留 ChassisCmd 独立批次当时的回归及复核证据。

执行日期 2026-12-03（Asia/Shanghai）。分支 `main`，HEAD `56b05af5f619fec9e92d00defb414a8cf76b13db`。本轮基线包含已复核的 P1a。见 [架构方案](SENTRY_ARCHITECTURE_REFACTOR_PLAN.md)、[维护索引](ARCHITECTURE.md) 和 [P1a 历史记录](#p1a)。

#### 生产改动和职责

在 `CHASSIS/RtosTask/chassis_command.cpp:122–165` 提取私有 `apply_manual_command`。它处理手动轴死区与滚轮归属，按原条件读取 yaw 反馈并计算跟随或普通手动转速。`Update`（第 59–120 行）继续组织输入采集、任务状态更新、来源选择、限幅标志和单次运动指令发布。头文件第 42 行仅增加私有方法声明，公开入口和数据成员保持现有定义。四次主机执行的 `sizeof(ChassisCmd)` 均为 64 字节。

时间与发布顺序保持现有实现。`readInputs` 先取 HAL tick，再读遥控和主机快照（第 222–229 行）。各新鲜度检查继续自行取时钟。第 77–80 行以更新前的 `task_changed_ms_` 检查主机零速，第 88–94 行按更新后的状态判断新主机样本。手动方法依次执行滚轮归属、有限值检查和条件性 yaw 采样。非法轴值复位 PID 并从私有方法返回，`Update` 仍发布原先构造的停止指令。跟随反馈无效或过期时的复位、普通手动复位和各来源的其余复位仍在各自调用点。

| 文件 | 改前 SHA-256 | 改后 SHA-256 |
| --- | --- | --- |
| `CHASSIS/RtosTask/chassis_command.cpp` | `f90324c4eb6180e5d490cdf753bae558f15f807a62566e96c6aaaade4c30031e` | `5b51e75e0f6b56b1234d43ad786655416fc85947dc43d1161578509bfad61e7f` |
| `CHASSIS/RtosTask/chassis_command.hpp` | `89e369c77ea4a985722c54d5b48d3f47c97d631116e0fd56d92a54dfd899cdd0` | `dc20b75ab56eacfc91214e1d8b485457a5da5da4605537dcf4d9d54da613873e` |

#### 主机运行回归

测试入口为 `tools/check_chassis_command.ps1`。脚本以相同选项编译改前或改后的 `chassis_command.cpp/.hpp` 字节副本，实际编译和链接 `robot_state.cpp`，使用真实底盘配置、`robot_data.hpp`、`MatchTaskFSM`、`TimePid` 和控制数学。主机 `tests/chassis_command/main.h` 只提供 HAL 时钟和 CMSIS 中断掩码声明。固定输入、断言和桩实现保留于 `tests/chassis_command/chassis_command_test.cpp:63–296`。

默认配置中跟随 `kd=0`，另外用 `-ObserveFollowReset` 在临时 include 目录将这一项设为 0.01，以便从输出验证 PID 历史在复位后清除。其他配置及 `navigation_debug_mode=true` 保持原值。临时配置改前、改后 SHA-256 均为 `ff0e6594f9060d5ef7786d2d7645dc9eea80424959c39b1100d2c67a7a06815f`。Keil 两板构建使用原仓库配置。

执行工具为 Visual Studio Community 2022 17.14.16、x64 MSVC 19.44.35217。ChassisCmd 每次使用 `/std:c++17 /permissive- /utf-8 /W4 /EHsc /Od /fp:precise`。两种配置均在生产文件改动前先实跑通过。改前、改后共四次编译链接退出码为 0，各有 1 条既有 MSVC `C4127`（`chassis_command.cpp:21` 的常量条件），0 错误。四次执行均退出 0。

| 固定输入 | 预期和观测 |
| --- | --- |
| 手动轴、滚轮和限幅（测试第 136–158 行） | 横纵与转速符号、0.05 死区、滚轮归属、非法滚轮和对角限幅。例：常规手动输出约 `(1.5, 1.5, -3)`，flags 为 1。对角饱和输出 `(-3, -3, -6)`，flags 为 9。禁用、无样本和 300 ms 过期发出 Stop，299 ms 仍有效。 |
| 自动请求及接管（第 160–195 行） | 第一次切换时拒绝同 tick 的主机样本，下一份有效样本得到 `(0.75, -0.25, 1.5)` 和 flags 7。主机年龄从 299 到 300 ms、各轴 NaN 或 Inf、手动接管、重新自动接管和 `drive_initialized=false` 均有对应指令与任务状态断言。 |
| 跟随反馈和恢复（第 197–240 行） | 验证跟随与普通手动切换、无效 yaw、100 ms 过期、非法轴、`Stop` 和恢复。临时 D 增益下连续反馈变化产生约 2.2 rad/s，失效后第一拍恢复到由比例项决定的值，下一拍再出现微分项。 |
| 独立时钟与采样（第 87–99、154–156、172–174、242–253 行） | 固定一个周期内 HAL tick 的跃迁，验证标志检查可成功而之后的遥控选择可过期。通过快照完成时注入宿主或 yaw 样本，验证遥控先于主机读取、yaw 晚于里程计读取，并记录整个时钟与快照序列。 |

每次记录 47 条输出，含 4 次 `Init`、42 次 `Update` 和 1 次 `Stop`。断言对照来源、flags、指令和任务时间戳、任务状态及浮点期望，日志另外保留浮点原始位型和时钟／快照事件。两种配置各自的改前改后日志逐字节一致。

| 运行日志 | 改前、改后共同 SHA-256 |
| --- | --- |
| 默认 | `90873de51f903f17457a52db506a26bc06e4db5d1e214f0ff0651c932a4111c1` |
| 临时复位观测 | `9e84a40c9ec154940ba081090dcc087a37c5bf2110bda70018f75fb4510d5e6a` |

##### 实际命令与日志

从仓库根目录运行。 `$p` 下保存了改前的两份源码，名称同仓库文件。若需从基线 Git 对象重建这两份源文件，按原始检出使用 CRLF，再对照上表 SHA-256。本轮验证 Git 对象经 LF 到 CRLF 转换后与改前副本字节一致。复跑时为每次调用使用一个尚不存在的输出目录。

```powershell
$p = 'C:\Users\wuhailin\AppData\Local\Temp\sentry-p1b-cmd-worker-253f5fbd'
$vc = '"C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"'
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_chassis_command.ps1 -SourceDirectory $p -OutputDirectory $p\host-before-default"
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_chassis_command.ps1 -SourceDirectory $p -OutputDirectory $p\host-before-observe -ObserveFollowReset"
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_chassis_command.ps1 -OutputDirectory $p\host-after-default"
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_chassis_command.ps1 -OutputDirectory $p\host-after-observe -ObserveFollowReset"
cmd.exe /d /c "$vc && cl /nologo /std:c++17 /permissive- /utf-8 /W4 /c /I CHASSIS /I GIMBAL tests\control_checks.cpp /Fo$p\control_checks.obj"
cmd.exe /d /c "$vc && pwsh -NoProfile -File tools\check_vofa.ps1 -OutputDirectory $p\host-vofa"
```

各 ChassisCmd 输出目录有 `compile.log`、`run.log` 和 `exit.log`，外层合并输出为 `host-<阶段>-<配置>-command.log`。既有 `tests/control_checks.cpp` 原样通过编译（退出 0，0 错误、0 警告），日志为 `control_checks.log` 和 `control-check-exit.log`。P1a VOFA 复跑编译和执行均退出 0，0 编译警告，12 项均通过，日志为 `host-vofa/compile.log`、`host-vofa/run.log`、`host-vofa/exit.log`。

#### 双板全量构建和静态栈

使用 MDK 5.39、Arm Compiler 6.21 及现有 STM32F4xx DFP 2.13.0。预先核对两份项目第 52–92 行的输出路径及前后置动作，构建动作均关闭。保留两板和 `shared` 的相对结构，核对来源及启动文件后分别在 `$p/src`、`$p/src-after` 中执行。改后副本只替换本批两个生产文件。以下命令在各临时 MDK-ARM 目录按两个阶段及两个目标执行。

```powershell
$source = if ($stage -eq 'before') { 'src' } else { 'src-after' }
# 底盘使用 CHASSIS 与 Board_C_F407，云台使用 GIMBAL 与 Hero_gimbal。
$working = "$p\$source\$board\MDK-ARM"
$log = "$p\$name-$stage.log"
$uv = Start-Process -FilePath 'D:\UV4\UV4.exe' -ArgumentList '-r',"$working\$name.uvprojx",'-t',$name,'-o',$log -WorkingDirectory $working -WindowStyle Hidden -Wait -PassThru
$uv.ExitCode
```

| 目标 | 改前和改后退出码及诊断 | Code / RO / RW / ZI（字节，前后一致） | 日志 |
| --- | --- | --- | --- |
| `Board_C_F407` | 0 / 0，均 0 错误、0 警告 | 120196 / 2520 / 252 / 39380 | `Board_C_F407-before.log`、`Board_C_F407-after.log` |
| `Hero_gimbal` | 0 / 0，均 0 错误、0 警告 | 173648 / 3492 / 536 / 61120 | `Hero_gimbal-before.log`、`Hero_gimbal-after.log` |

`keil-exits.txt` 汇总退出码。临时底盘 HEX 改前、改后不同，云台 HEX 前后逐字节一致。所有原工作区 HEX/AXF 均保留。底盘链接映射显示 `Update` 独立调用 `apply_manual_command`。两板目标目录下的链接器 HTML 提供以下静态估计。

| 链接器符号 | 本帧，改前 → 改后 | Max Depth，改前 → 改后 |
| --- | --- | --- |
| 底盘 `ChassisCmd::Update` | 224 B → 168 B | 464 B → 408 B |
| 底盘 `apply_manual_command` | 新增 72 B | 新增 212 B |
| 底盘 `control_task` | 32 B → 32 B | 两次均为 `1224 + Unknown Stack Size` |
| 云台 `control_task` | 24 B → 24 B | 两次均为 `2028 + Unknown Stack Size` |

#### 验证边界与回退

主机运行仅覆盖 ChassisCmd 及其真实数据、PID 和 FSM 依赖。正式配置的生产入口及裁判到站、完整车辆保护、外设与实机时序未验收。既有 `control_checks.cpp` 仍提供正式 FSM 的独立编译期断言。缺少任务耗时和真实栈余量测量。未连接、调试或烧录设备。

本批变更现有文件仅为底盘 `chassis_command.cpp/.hpp` 和两份维护文档 `docs/ARCHITECTURE.md`、`docs/SENTRY_ARCHITECTURE_REFACTOR_PLAN.md`。新增白名单仅为本报告、`tools/check_chassis_command.ps1`、`tests/chassis_command/main.h` 和 `tests/chassis_command/chassis_command_test.cpp`。回退只反向应用本批四份现有文件的差异，并在确认无并行新增内容后移除本批四份新增文件。四份改前原文件副本保留于临时根目录。

因外部基线目录访问返回 `WinError 5`，本批独立采集 1,937 个 Git 已跟踪或未忽略路径，再增加两板的 6 个忽略启动源和 HEX/AXF，共 1,943 条记录。另比较了板级、共享、测试及其他工程的 2,043 个原有物理文件。HEAD、索引、549 条既有删除、两份 JLink 日志、原产物、P0/P1a 历史报告及 P1a 代码均与改前一致。
