# 板间 UART 拼包协议 v2

2026-12-01。活动实现为 [shared/boards_communication.cpp](shared/boards_communication.cpp)，两端同时升级，版本/方向固定为 **A5 31/32**，拒绝旧 21/22。USB 同步切换至 [导航协议 v2](HOST_NAVIGATION_PROTOCOL.md)，速度帧变为 16 B。

## 线上封装

云台 USART3 ↔ 底盘 USART6，230400、8N1、8 ms 固定时隙（标称 125 Hz/方向）。沿用 COBS 编码加 `00` 分隔符，CRC-16/CCITT-FALSE（初值 FFFF、多项式 1021，小端存放）覆盖公共头到最后一个数据字节。USB MODBUS CRC 不用于板间 UART。

| 原始帧偏移 | 大小 | 字段 |
|---:|---:|---|
| 0 | 1 | A5 |
| 1 | 1 | 31 云台→底盘，32 底盘→云台 |
| 2 | 2 | frame_seq，时隙序号 |
| 4 | 4 | boot_id，启动会话 |
| 8 | 4 | tx_tick_ms，发送板组帧时间 |

## 云台→底盘 A5 31

| 原始帧偏移 | 大小 | 数据 |
|---:|---:|---|
| 12 | 4 | DT7 源时间 |
| 16 | 18 | DT7 原始帧，底盘用自身驱动解析 |
| 34 | 8 | HeadingFeedback |
| 42 | 8 | GimbalYawJointFeedback |
| 50 | 8 | GimbalMotionGate |
| 58 | 20 | HostMotionRequest |
| 78 | 2 | CRC |

原始 **80 B**，COBS 加分隔符最多 **82 B**。HostMotionRequest 是 vx/vy/wz 三个 float、u32 源时间和四字节零保留区，无姿态含义。HostPoseRequest 在云台本地消费，不跨板转发。

GimbalMotionGate 偏移 50 为内部机构状态；51 为零值保留字节；52 为 tf_complete；53 为 pose_confirmed；54–57 为源时间。云台发布时，`tf_complete` 仅在 TRANSFORM 为 1，`pose_confirmed` 在 NORMAL 或 TRANSFORM 为 1，其余状态为 0。两者均来自变形状态机。此块保留线上布局，底盘不再导入或用于控制运动。USB pose_state 经显式映射生成，不直接复制内部状态。所有模式均取消云台锁车请求、云台故障触发底盘停车以及底盘锁车回执。

## 底盘→云台 A5 32

| 原始帧偏移 | 大小 | 数据 |
|---:|---:|---|
| 12 | 36 | ChassisOdometry |
| 48 | 28 | RefereeRadarTarget |
| 76 | **48** | RefereeData |
| **124** | **8** | TaskStatus |
| **132** | 2 | CRC |

原始 **134 B**，COBS 累积最多 **135 B**，加分隔符最多 **136 B**。0201 修正为 13 B 后，RefereeData 的 power 位于块内偏移 13，timestamp 位于 28；功率、热量和统计继续按该结构同步。里程计块内偏移 34、35 均为零值保留字节，不再承载锁车回执，也不承载任务。

TaskStatus：u8 state、u8 valid、u16 reserved=0、u32 timestamp，时间戳位于块内偏移 4。底盘控制周期重新评估并发布，正式模式裁判源过期时发布新鲜 IDLE，表示当前裁决；调试模式按本地导航许可发布 EXECUTE_TASK/IDLE。`chassis.match.navigation_debug_mode` 当前默认 true，修改后重新编译、刷写并重启底盘生效。两种模式共用此快照链路和有效期；源超时或控制任务停更则接收侧按样本年龄报告 IDLE。

## 源时间和重启

接收端先检查 COBS、版本、方向、精确长度、CRC，再逐块导入。源时间为零表示从未发布。同一源时间的重复转发不刷新快照有效期；用 `tx_tick-source_tick` 加线上传输耗时换算成本板时间。TaskStatus 使用独立去重槽，云台 100 ms 内没有有效任务源时 USB 上报 IDLE。

boot_id 变化清理旧快照与去重基准。云台同时清任务和 USB 旧速度/姿态请求；底盘清旧遥控、导航速度、航向/关节反馈。无云台联锁状态的缓存或恢复。新导航速度源仍受本地遥控、比赛许可、300 ms 源超时和原底盘保护约束。

发送忙跳过本时隙、保留 DMA TX 缓冲；下一时隙组最新快照。RX 使用 512 B 循环 DMA，IDLE/HT/TC 记录位置，任务保留跨事件的 COBS 半帧，溢出后按分隔符恢复。DT7 范围校验与驱动解析沿用共享适配，每个源样本只解析一次，避免鼠标增量重复累计。

## 带宽与验证

| 方向 | 最多线上字节 | 230400/8N1 串行时间 | 标称占线 |
|---|---:|---:|---:|
| 云台→底盘 | 82 B | 3.56 ms | 44.5% |
| 底盘→云台 | 136 B | 5.90 ms | 73.8% |

双向合计最多 27.25 kB/s。以上为理论预算，8 ms 时隙余量仍需满载实测。

实施期间已分别编译双板生产实现、互换实际编码帧，验证精确长度、版本/CRC、源去重、任务年龄、重启清理及 DMA 回绕；同时完成 USB、机构、底盘任务/里程计和上位机参考适配回归。验证完成后按要求删除了本次新增的临时测试代码、桩、样本及构建产物。双板 Arm Compiler 6 编译链接结果和历史回归结果见 [验收记录](HOST_NAVIGATION_VALIDATION.md)。

台架仍需记录 `Communication::board_link_stats` 的有效帧、最大间隔、缺帧、CRC/UART 错误、RX 溢出、TX 错过时隙，以及 USB 各流最大间隔和 1 ms 控制周期超期。硬件运动、驱动故障和满载保护未由主机仿真替代。
