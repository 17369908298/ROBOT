# SENTRY 控制数据依赖与采样合同

基线：`fbe222fd2022b95911e5f765cd27da241509f348`。B1 完成后已同步 ChassisCtrl 文件路径和行号；数据布局、采样、时间、协议和保护仍保持该审查基线。B7 迁移了两个板内状态的声明。B2、B3 同步更新云台分文件后的定义和发布位置。Watch 取值依赖见[板内配置声明](../GIMBAL/RtosTask/gimbal_tuning.hpp)。依赖参数化方案 B6 暂缓。总入口见[第二阶段审查](PHASE2_MAINTAINABILITY_REVIEW.md)。

## 1. 上下文与一致性边界

两板各有自己的全局 `sentry_data`，并非两个 CPU 共享内存。各自 `RobotState` 的 Snapshot 在关中断区复制单个值并恢复原 PRIMASK（底盘 `robot_data.hpp:519`、云台 `robot_data.hpp:509`）。它保护单次快照，不使多个通道成为同一帧，也不使先后两个 `.read()` 读取同一版本。

`Sentry::Time::fresh(stamp,timeout)` 先验证 stamp 非零，再通过 `now_ms()`/HAL tick 计算无符号差，条件为年龄严格小于 timeout（两板数据头第 9–26 行）。入口 `Inputs::nowMs` 不会被该函数自动使用。临界区、HAL 时钟读取数量和短路求值都属于现有时序。

| 上下文 | 现役生产/消费 |
| --- | --- |
| 云台 UART RX ISR | DT7；两路 IMU；板间事件只记录 DMA 进展并通知任务 |
| 底盘 UART RX ISR | 裁判帧解析和发布；板间事件记录 |
| 两板 CAN RX 回调 | 电机反馈分别发布；不是四轮或四轴的原子组 |
| 云台 Remote_Task | 每 2 ms 服务 USB 字节消费、会话失效和上报；BoardLink 是另一个任务 |
| BoardRun | 解码后按通道依次 Import；名义每 8 ms 发送，TX 逐通道采样 |
| 底盘 ControlTask | 每 1 ms 先 ChassisCmd 再 ChassisCtrl；里程计按 10 ms 条件在两者之后更新 |
| 云台 ControlTask | 每 1 ms 先 GimbalCtrl，再 ShooterCtrl，最后条件性 VOFA |
| CAN_Send_Task | 底盘每 1 ms 逐轮取命令；云台三槽轮转，每电机名义 3 ms；当前 ControlTask 优先级高于 CAN 任务。多个快照仍是独立读取，不能仅由 Snapshot 推定整组事务 |

依据：两板 `control_task.cpp`、`can_send_task.cpp`、`remote_task.cpp`，`shared/boards_communication.cpp` 和 `GIMBAL/communication/host_communication.cpp`。应用依赖图见[职责地图](CONTROL_RESPONSIBILITY_MAP.md)。

## 2. 活动通道的生产者和消费者

W 为本板写入者，R 为本板读取者；“对端导入/清空”表示跨板转换，不表示对端直接访问本板对象。聚合的反馈/命令行列出全部活动轴。

| 通道与板 | W：生产/失效上下文 | R：消费位置 | 时间、单位与关键约束 |
| --- | --- | --- | --- |
| 云台 `remote` | `RemoteReceive`，UART1 ISR；同时调用 `BoardStoreRemote` 留存原始 DT7 字节 | Gimbal/Shooter `readInputs` | 本板接收 tick；归一化摇杆/拨杆。发射 400 ms、云台 300 ms 连接阈值不同，不能合并。 |
| 底盘 `remote` | BoardRun 接受且去重的 DT7 帧；peer 重启清空 | ChassisCmd、ChassisCtrl 各自 `readInputs` | 本地重建的源时间；两次消费可见不同快照，保留执行层独立许可。 |
| 云台 `main_imu` / `big_imu` | `ImuReceive`，UART7 / UART6 ISR；拒绝重复时间、非有限角度/角速度/四元数 | Gimbal 输入；main_imu 还供 USB `SendVision` | 角度 deg、角速度 deg/s、加速度发布前由 g 乘 9.80665；各通道不同源时间。没有双 IMU 同步采样合同。 |
| 云台 `host` | USB Consume 的有限速度帧；HostInvalidateSession/HostUpdate 清空 | BoardRun TX；Gimbal `readInputs` 当前也读取但后续未用 | m/s、rad/s；速度消费者检查 300 ms 时效。保留这个现有采样，删除另议。 |
| 底盘 `host` | BoardRun Import；peer 重启清空 | ChassisCmd `readInputs` | 保留源年龄，重复源时间不刷新；还受任务转换后新样本约束。 |
| 云台 `host_pose` | USB Consume 写请求；HostInvalidateSession/HostUpdate 清空；Gimbal Update 在导航选择变化或未选导航时清空 | Gimbal 在清理之后立刻重新读取，再传给 ModeRequest | **会话内锁存**，不是速度的 300 ms 超时。多个写者职责有意不同。时间戳不是当前代码的周期失效条件。 |
| 云台 `vision` | USB Consume，任务上下文 | Gimbal `readInputs`；GetVofaData 在诊断时重读 | 目标角 rad、速度 rad/s、加速度 rad/s²；云台 100 ms。发射没有直接重读此通道，不能为了接口统一改掉。 |
| 云台 [visionTrackingStatus](../GIMBAL/communication/control_status.hpp#L31-L41)（RobotState 外） | Gimbal 每次输出发布末尾，含它采样的原始 vision、误差和门控结果 | Shooter `readInputs`；tracking VOFA 用类内缓存 | 通过同一值绑定目标帧和资格；status 通常 10 ms、IMU feedback 20 ms。这是同任务顺序保证，不是跨所有传感器的全局同步。 |
| 云台 [gimbalMotionStatus](../GIMBAL/communication/control_status.hpp#L12-L18)（RobotState 外） | Gimbal `publish_control`，含本轮大 yaw 实际/目标速度 | Shooter `update_base_fire_gate` | rad/s，100 ms 新鲜度；短路条件不满足时本轮不会调用门函数。该值不进入板间帧。 |
| 云台 `base/yaw/pitch/roll_fb` | CAN1/2 回调，逐帧发布 | Gimbal `readInputs`；base_fb 还供 Host `SendNavigation` | 编码器角/速度与 IMU 角分开。`yaw_joint` 的生产输入实际为 base_fb。 |
| 云台 `base/pitch/roll_status` | CAN_Send 的各槽中，电机恢复 FSM 消费 MIT 命令后返回状态 | Gimbal `readInputs` | enabled、fb_ts 等；与对应 feedback 是不同发布点，不假设同版本。 |
| 云台 `fric_left/right/third_fb`、`dial_fb` | CAN2 回调 | Shooter `readInputs` 和 VOFA | 摩擦轮转子 rpm；拨盘累计编码器角 deg，再除 external_reduction；速度按同一轴换算。 |
| 底盘 `wheel_fb[4]` | CAN1 回调，ID 0x203/204/202/201 对应 FL/FR/BL/BR | ChassisCtrl 的绑定指针逐轮读；ChassisOdom 另行逐轮读 | 轮输出轴速度；功率另用 rotor_speed_radps。四轮时间戳可不同。 |
| 底盘 `referee_match` | UART1 裁判解析：phase/HP/supply 按各命令更新时间并发布累计结构 | ChassisCmd `update_match_task` 中途读取 | 三个独立源时间；不能用单个最新接收时间代表所有字段新鲜。 |
| 底盘 `referee` | 裁判解析 0201/0202 分别更新 status/power、计数和总时间 | ChassisCtrl `update_power_budget`；BoardRun TX | 功率策略还用各计数变化追踪字段新鲜度；不是只看聚合 timestamp。 |
| 云台 `referee` | BoardRun Import / peer 清空 | Shooter 输入 | 热量分支检查 online、两类计数和热量上限；默认热量限制关闭不代表此逻辑无效。 |
| 底盘 `match_task` | ChassisCmd `update_match_task` | BoardRun TX | task_state/valid/timestamp；任务变化还影响主机速度接收资格。 |
| 云台 `match_task` | BoardRun Import / peer 清空 | USB `SendState` | 100 ms 有效；不据此直接更改电机控制。 |
| 云台 `heading`、`yaw_joint` | Gimbal `updateFeedback` 内条件性发布 | BoardRun TX | heading 来自 bigImu 对应轴和偏置；yaw_joint 来自 base_fb 编码器；重复传感器源时间不重新发布。 |
| 底盘 `heading`、`yaw_joint` | BoardRun Import / peer 清空 | heading：ChassisOdom Update 中段；yaw_joint：ChassisCmd 手动跟随、ChassisCtrl 手动变换 | 两者分开导入和读取；heading 属于外部航向，yaw_joint 属于基座关节，不能按名字混成小 yaw 编码器。 |
| 底盘 `odometry` | ChassisOdom，控制和指令之后按 10 ms 条件计算 | ChassisCmd 比赛/到站；ChassisCtrl 手动变换；BoardRun TX | m、m/s、rad、rad/s；同轮指令和执行通常读此前发布结果，不是本轮即将计算的结果。 |
| 云台 `odometry` | BoardRun Import / peer 清空 | USB `SendNavigation` | 上报采用里程计机体系速度与累计位姿，另读取 base_fb 关节值；两者不构成同步测量。 |
| 底盘/云台 `radar` | 底盘裁判 0301/02A0；云台 BoardRun Import/peer 清空 | 底盘 BoardRun TX；云台 USB SendNavigation | 目标字段原样传递、单独时效。与 odometry 的版本不绑定。 |
| 底盘 `motion_command` | ChassisCmd Init/Update/Stop | ChassisCtrl 输入 | 来源、flags、m/s、rad/s、50 ms 寿命；来源匹配、有限值和许可由执行层重新检查。 |
| 底盘 `wheel_cmd[4]` | ChassisCtrl 输出或 stop_all，绑定指针发布 | CAN_Send 逐轮消费 | 原始电流计数、enable；四次发布不构成原子四轮命令帧。 |
| 云台 `base/pitch/roll_mit` | Gimbal `publish_control` | 各 CAN1 槽的恢复 FSM；base_mit 还被诊断读取 | pos/vel/kp/kd/torque/enable/timestamp；发布后还回写 roll 的实际施加量估计。 |
| 云台 `yaw_cmd` | Gimbal `publish_control` | CAN2 槽 0；云台诊断 | 原始电流；量化后的力矩回写 yaw auto controller。 |
| 云台 `fric_left/right/third_cmd`、`dial_cmd` | Shooter 三种发布路径及拨盘 override | CAN2 槽 1/2；VOFA | 默认 disabled 时不必然每轴都为零：在线摩擦轮可制动，恢复分支可覆盖拨盘。不得把所有 stop 方法合并。 |
| 云台 `motion_gate` | Gimbal `publish_motion_gate`，失败路径可再次发布 false | USB SendState；BoardRun TX | 姿态状态/到位确认。底盘当前不 Import 这个板间块，也不用它控制，禁止假设存在锁车 ACK。 |
| 云台 `pitch_cmd`、`roll_cmd` | Gimbal 发布零电流镜像与 enable | 本次现役扫描未见消费者 | 真正驱动通道是 MIT。暂不删除镜像、改协议或推断未来用途。 |

两个板内快照定义于 [control_task.cpp:11–12](../GIMBAL/RtosTask/control_task.cpp#L11-L12)。运动状态在 gimbal_control.cpp:1234 发布、在 shooter_control.cpp:437 读取。视觉状态在 gimbal_control.cpp:1268 发布、在 shooter_control.cpp:765 读取。

可复核入口：`CHASSIS/RtosTask/chassis_command.cpp:59,122,167,222`，`chassis_control.cpp:100,112,133` 与 `chassis_control_motion.cpp:47,195`，`chassis_odometry.cpp:39,158,234`；`GIMBAL/RtosTask/gimbal_control.cpp:53,579,599,1022,1145,1238,1271,1296`，`shooter_control.cpp:435,759,831`；两板 `can_send_task.cpp`、云台 `remote_task.cpp:47,62`、`host_communication.cpp:45,146,182,215,262,287`；`shared/boards_communication.cpp:163,218,232,337`。

声明完整性补充：底盘 RobotState 中的 `vision/main_imu/big_imu`、`base_fb/base_cmd/base_status/base_mit`、`yaw_fb/yaw_cmd`、`pitch_fb/pitch_cmd/pitch_status/pitch_mit`、`roll_fb/roll_cmd/roll_status/roll_mit`、三摩擦轮的 fb/cmd 和 dial_fb/cmd，在本次两现役目标的应用/通信路径未见活动读写；云台 `motion_command` 和 `wheel_fb/wheel_cmd` 亦然。它们是现存声明，不构成本轮移除授权。库与历史工程不能仅按同名通道归入现役。

## 3. 必须保持的采样顺序

| 入口 | 实际先后关系 | 参数化时保留的边界 |
| --- | --- | --- |
| ChassisCmd | 入口 now→remote→host；fresh/来源和旧 task_changed 判断→中段 referee_match→odometry→各自 fresh→更新 MatchTask/任务时间→Auto 新样本资格；Manual 分支验证后才读 yaw_joint；最后 publish | `host_stopped` 使用更新前的 task_changed，导航放行使用更新后的值。yaw 不能提升到无条件入口采样。 |
| ChassisCtrl | now→remote→motion_command→referee/预算→逐轮反馈及离线变化复位→模式与执行保护→条件性 yaw_joint→odometry→轮速/前馈/电流→逐轮发布 | 功率刷新先于反馈；指令层和执行层的遥控/新鲜度保留各自采样。 |
| ChassisOdom | now/dt 并更新 last_update→逐轮读速与在线检查→解算/死区/静止门→heading→新鲜/跳变→积分→publish | 不能把 heading 前移成和轮速一起采集，不能给所有在线检查复用同一个新 now。 |
| GimbalCtrl | now→remote→host→vision→两 IMU→四轴 feedback→三轴 status；updateFeedback 内发布 heading/yaw_joint→原始 vision/IMU 跟踪误差→条件清空 host_pose→读 host_pose→模式/变形→输出与实际施加量回写→tracking 发布 | `tracking.status.vision` 与原始误差绑定；heading/yaw_joint 在模式选择之前发布；清空后必须重新读姿态请求。 |
| ShooterCtrl | now→remote→tracking（复用其中 vision）→门控新鲜度→referee→三摩擦轮 fb→拨盘 fb；流程后段才可能读 motion status→热量/参考/恢复→PID 和输出 | 不能重读 vision 替换 tracking 里的帧；转速门的短路条件保留；REINIT 发布路径的 now_ms 不能统一为入口 now。 |
| VOFA | 任务最早 now 在两个 Update 之前；getter 在两个 Update 之后另读若干快照 | 诊断显示可混合不同时间的数据；不把 getter 当作控制器本轮 Inputs 或一致性证据。 |

## 4. 板间和会话的时间语义

`BoardRun::Transmit` 按顺序 Export 各通道，最后写发送 tick。帧序号表示传输帧的顺序，不代表所有字段来自同一控制周期。`Import` 先检查源 timestamp 非零且与本通道上次源时间不同，再按 `LocalSampleTick` 重建本地 timestamp：

`age = sent - source`；若年龄合法，`local_tick = received - age - WireTimeMs(raw_size)`，结果为 0 时改为 UINT32_MAX（`shared/board_wire.hpp:44–58`）。这是现有时间映射，不是硬件时钟同步或延迟测量；不能将重复帧接收时刻重新作为字段源时间。

peer boot/回退恢复触发分通道清空，云台额外使 Host 会话失效。清理与 Import 各次快照写入仍为独立操作。USB 收包 ISR 只缓冲，Consume 的发布和会话检查在现有临界区内进行（`host_communication.cpp:80`）。这些边界不在参数化批次修改。

## 5. 显式依赖方案（待批准）

先改善计算函数可见的参数，不替换 Snapshot、不注入大型服务类、不建立通用总线。调用者与被调用者的源码位置可改变，采样在流程中的位置不改变。

| 当前隐式访问 | 拟修改后的签名/调用位置 | 保留的不变量 |
| --- | --- | --- |
| `update_match_task` 内读 referee_match、odometry | 在原调用位置，紧邻调用前依次 `.read()`，显式传 `const RefereeMatchData&`、`const ChassisOdometry&`；保持原 Inputs 和布尔入参 | 两次读取仍在旧 task_changed 的 host_stopped 计算之后，fresh 仍在原 helper 中依次调用。 |
| `update_power_budget` 内读 referee | 在 readInputs 原调用位置读 referee，传值/const 引用及原 now | 仍在轮反馈前；使用计数和原新鲜度函数，不改为重新构造裁判时钟。 |
| `apply_manual_translation` 内读 yaw/odometry | 在原手动分支、原 helper 调用处依次读 yaw/odometry，传两个 const 引用 | 条件调用不变；不能复用 ChassisCmd 的 yaw 或更早读的 odometry；所有 finite/timeout 默认路径原样。 |
| `update_base_fire_gate` 内读 motion status | 在原短路表达式的等价条件分支中才读，传 `const GimbalMotionStatus&` 和原 now | 未放行先决条件时不更新门的历史；不能把 `.read()` 提到函数入口。 |
| Gimbal 参考、控制函数已有明确入参但仍用类状态 | 文件拆分阶段保留成员；在地图中明确哪些状态是输入历史、哪些是本轮中间量 | 不为每条成员访问再造接口；必要时后续只给独立计算传轻量值，禁止本轮额外采样/缓存。 |
| host_pose 清理与读取、输出实际量回写、VOFA 取样 | 暂留原边界，依赖文档和明确方法归属 | 尚无足够收益支持引入新的快照聚合或发布事务，不强行改造。 |

以下仅为调用形态，不能直接作为可替换补丁；`Gate` 代表原有函数，名称/类型以批准批次为准：

```cpp
// 仍在原先允许执行该计算的位置，保持先后读取。
const auto yaw = sentry_data.yaw_joint.read();
const auto odometry = sentry_data.odometry.read();
apply_manual_translation(vx, vy, yaw, odometry);

// 必须保存短路：原先 allow=false 时不会采样、也不会推进门状态。
if (allow_dial_fire) {
    const auto motion = App::Onmi::gimbalMotionStatus.read();
    allow_dial_fire = update_base_fire_gate(motion, in.nowMs);
}
```

此方案不承诺跨通道强一致。若未来确需同周期或同传感帧一致性，必须先定义哪几种数据、容许年龄/偏差、通信时钟模型及停机策略，作为行为变化单独批准；不能在“显式化依赖”中附带实现。
