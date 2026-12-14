# 双 Yaw V1.2 实施与验收

当前算法归属和封装验证见[双 Yaw 算法归属与验证](dual_yaw/ALGORITHM_ENCAPSULATION.md)。下文保留 5912c5f 对应的 V1.2 首轮实现与验证记录。

方案原件见 [2yaw.md](../2yaw.md)。运动球竞赛机器人使用两套云台固件。GIMBAL 的 Hero_gimbal 和 MC_02 的 tank_gimbal 均编译各自的云台应用和驱动。共享逻辑放在应用层。

## 工作树与基线

基线是实时核实的远端 main 完整 SHA e39f39a92d292486557591edf6a97c72c9f401d9。任务分支为 codex/feat-dual-yaw-v12。原工作区保留人工注释、文档差异及未跟踪方案。任务树起始索引为空，唯一未跟踪文件为逐字节复制的 2yaw.md，SHA-256 为 98712c8d27bb8046479f9e435ccfc7f63a41687c86f78c66932b99199023be9c。

外部备份位于 D:/RMCODE/SENTRY-backups/20261214-191434-650298_e39f39a9_761aa912，已验证恢复。脚本识别到桌面指定的 .codex 路径位于另一 Git 仓库，因此采用手工 git worktree add 并核对路径和固定 SHA。创建记录位于 D:/RMCODE/SENTRY-backups/dual-yaw-v12-task.json。

### 可重跑基线

统一日志目录为 D:/RMCODE/SENTRY-backups/dual-yaw-v12-verification。基线由 git archive 导出，以 Python 3.13.13 tarfile 解包到 baseline_source。Windows tar 的首次解包因中文路径失败。

| 入口与输入 | 期望 | 实际基线 |
| --- | --- | --- |
| Keil 5.39 / Arm Compiler 6.21 对 Hero_gimbal.uvprojx 使用 -r -t Hero_gimbal 及独立日志，输入归档源树 | 生成 AXF/HEX | 退出 0，0 warning，0 error |
| 同一入口对 tank_gimbal.uvprojx 使用 -r -t tank_gimbal | 生成 AXF/HEX | 退出 0，0 warning，0 error |
| 运行 Visual Studio 2022 x64 vcvars64.bat，调用实际已安装的 pwsh 执行 tools/check_controller.ps1 -Controller gimbal -OutputDirectory 临时目录 | 固定合成场景，执行实际云台控制，所有断言通过 | 编译通过，执行退出 1，t=4051 BASE PID/MIT witness 已在基线失败 |
| python yaw_id/tools/run_host_tests.py | Schema 6 回归及单轴工具测试通过 | 退出 0 |
| python -B -m unittest discover -s tests -p test_timeseries_csv.py -v | 合成 CSV 完整性和坏数据检测 | 基线无同名工具。新增入口 4 项通过 |

两个 .uvprojx 的编译前命令为空，GIMBAL 后置关闭，MC_02 的第二后置开关为 1，命令为空。只构建，不连接探针。现有云台夹具在 Windows PowerShell 首次缺 Get-FileHash，改用真实安装路径中的 PowerShell 7 后执行。

## 要求、现状、实施和验收

| 方案 | 基线 | 实施 | 验收 |
| --- | --- | --- | --- |
| §2 / Phase 1 坐标与采样 | 两路 IMU 单独发布，角度零点独立。编码器有板内零位。应用会把无效编码器读数折成零 | 编码器提供 q，双 IMU 速差只参与质量核查和协调。检查接收年龄、跨源偏斜及速度一致性 | 主机覆盖独立零点、异常角度、不同步和速度不一致。真实安装方向、采样与接收延时待测 |
| §3.2–3.3 保留控制器 | VISION 的 Small 用全局 LQR+ESO，MANUAL 用现有 PID，SENTRY 扫描用原有编码器 PID，变形独立。Base 使用反馈和 DOB | 保留各模式控制算法、时序和独立保护，单独跟踪前馈与 DOB 已知输入 | 主机生产入口回归加两板编译。台架闭环性能待测 |
| §3.4 / §6 / Phase 2–3 反作用 | 旧路径将控制请求与相对加速度转成前馈 | 由最终原码、成功提交时间、命令有效周期和独立标定构造 Small N·m，按 +Small 方向施加 Base，保留限幅、超时和停机，初始关闭 | 主机覆盖协议打包、量化、禁用和提交失败，台架确认极性、标度和响应延迟 |
| §3.5 软限位、回中及接管 | 原有位置限位、视觉分配和轨迹保留，不可信 q 可走正常路径 | 在使用前检查相对状态，故障由现有停机管道处理。共用原软区平滑权重 | 主机覆盖异常和边界，硬件机械边界待核实 |
| §4–5 / Phase 0 动力学 | 现有控制参数属于既有经验设置 | 机械和风险评估使用离线模型。偏心参数无实测接入 | 记录质量、轴距、质心、Pitch 构型和正定性，待机械测量 |
| §7 / Phase 4 辨识 | yaw_id 已实现 Schema 6，为单轴记录 | 双轴独立格式，区分命令、反馈与标定，积分辨识用时间完整性、训练和留出数据 | 合成可复现，实际参数、置信度及模型选择待测 |
| §8 双轴数据 | 两路 UART 各自从 ISR 发布单通道快照，传感器时间字段未填；CAN 任务三时隙 | 维持 Snapshot 机制，实际原码与 HAL 接受证据一起发布，诊断档位显示近似接收时间、命令持有积分和质量掩码 | 主机验证单通道样本和间断，实机检查两个链路的延迟与遥测负载 |
| §9–13 / Phase 5 | 正式参数需人工确认 | 留下测量记录、对照验收和版本字段 | 真实负载、性能、参数整定和烧录等待台架 |

## 实施顺序

先验证基线，再改共享模型、前馈、相对状态和应用接线。CAN 发送任务写命令提交快照，控制任务读。IMU 与反馈保留各自既有 ISR 发布位置。快照内仍由保存并恢复 PRIMASK 的临界区保证整笔拷贝。不同快照的时间关系通过时间字段与有效性筛选处理。随后接入显式选择的双轴遥测、离线辨识、记录模板和回归。

## 验证结果

运行日志均在上述外部验证目录，固件和主机产物只写入归档副本或独立输出目录。Windows 主机夹具使用 Visual Studio 2022 MSVC 19.44.35217.0。Python 工具验证使用 Python 3.13.13 和 NumPy 2.5.1。两个现役工程未新增编译单元，原 .uvprojx 及 Target 设置保留。

| 入口 | 退出码与覆盖 |
| --- | --- |
| baseline_controller_v2.log | 0。旧生产代码加修正夹具。纯 PID witness 明确关闭 Lag。首次无效 Lag 配置的期望包括已提交的默认 Ki。后续 Lag 场景固定 Kp 和增益比。 |
| final_controller.log | 0。沿用旧入口和修正后的输入执行原有回归。新增正常相对状态、控制源 epoch、非有限输入/接收偏斜停机，以及遥测角度与编码器快照同源的验证。 |
| checked_dual_yaw.log | 0。生产共用提交适配器加模拟总线验证逐字节 CAN/FDCAN 载荷、正反原码和 Base MIT 限幅量化、非有限值、拒收、过期输出和回绕。还覆盖反作用极性、标定启用、A/B 的一致估算、0–3 ms 持续性及机械行程输出约束。 |
| final_vofa.log | 0。通过原有 0–4 档、忙及发送失败、直接发送边界和新增 V1 的 47 float 数据长度及 20 ms 节拍。 |
| final_board_link.log | 0。CHASSIS/GIMBAL 双向编译并执行固定板间帧向量，覆盖收发、CRC、数据过期和对端重启。 |
| final_python.log | 0。7 项测试实际执行，覆盖通用 CSV 检查、V1 帧 CRC/分块/噪声/回绕、有符号命令冲量、独立力矩标定及机械筛查、中心模型与摩擦/偏心的可复现独立留出拟合。 |
| checked_Hero_gimbal.log | 0，0 错误、0 警告。Arm Compiler 6.21/Keil 5.39 构建 Hero_gimbal。代码 179576 B、RO 3808 B、RW 552 B、ZI 61488 B。 |
| checked_tank_gimbal.log | 0，0 错误、0 警告。同一工具构建 tank_gimbal。代码 152704 B、RO 2648 B、RW 568 B、ZI 257408 B。 |
| baseline_yaw_id_host.log / checked_yaw_id.log | 0 / 0。原单轴 Schema 6 主机测试与 Arm Compiler 6.21 离线构建。独立工程构建报 7 处原源码告警，涉及未用私有字段、初始化顺序及有符号比较。 |

共同基线夹具修复中，初次修正 PID witness 后有一处旧期望在 t=10031 失败，来源是随后测试期望省略了当前默认的 Ki。两处测试条件在基线和改后隔离副本共同矫正，并实际执行至全部结束。本批改动另将非法或不一致的相对状态从旧正常工况回退路径改为停止下发。

最终两板 AXF SHA-256 分别为 42fa81ededc34e3d7c3d20c6ed9ad374b9c9b3c39c360d089f090c2ef34cb641 和 b8fa325e1c066b6c86cf41e13b884dc5eb30027829a814470dcbfe454d45967a。

只用主机/构建证据验收了应用逻辑、接口和协议。实际接收对齐、CAN 入队到执行时刻、真实力矩量化与估计误差、安全裕度、方向、诊断档运行负载和控制性能仍需对照实测。Base DOB 在标定有效时使用最近一次有效 Base 量化提交和 Small 反作用的命令域估计，无法由当前遥测证明二者已与 IMU 实际采样点对齐。验证过程没有连接探针、烧录、机械测量或写入人工参数。记录形式见[实验与验收](dual_yaw/README.md)。

审查时对任务树内 26 个受影响的代码、脚本和夹具文件与隔离构建副本逐字节比对。归档原件的暂存 blob SHA-256 与源文件一致。全量默认空白检查在归档提交报告原文 CRLF、Markdown 行末空格和文档末尾空行。仅对归档原件复核时允许这些格式，其他路径使用默认空白检查。

交付前复查人工主工作区。备份清单的 228 个原始文件逐个比较 SHA-256，差异为 0。人工 main 保持 e39f39a，索引仍无暂存。主工作区的 Keil 配置、日志、人工改动及原始方案均保持原字节。
