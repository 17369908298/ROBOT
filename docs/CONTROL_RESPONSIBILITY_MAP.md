# SENTRY 应用控制类完整职责地图

基线：`fbe222fd2022b95911e5f765cd27da241509f348`，2026-12-03。本文件是现状地图，不是重构完成声明。实施方案见[第二阶段审查](PHASE2_MAINTAINABILITY_REVIEW.md)，数据时序和公式分别见[数据合同](CONTROL_DATA_DEPENDENCIES.md)、[模型指南](CONTROL_MODEL_GUIDE.md)。

## 1. 范围与读图约定

覆盖现役两板的 GimbalCtrl、ShooterCtrl、ChassisCtrl，并完整列出相邻的 ChassisCmd、ChassisOdom。六份 cpp 共 162 个方法定义（含构造和两个嵌套类型方法），另含头内两个 mode 和 AlignPath::done，共 **165 个**；覆盖 **58 个顶层运行成员/状态组**。算法对象内部的私有状态不重复展开，仍由其本板库定义负责。

函数表列出直接同类调用边及直接成员访问；通过 helper 的间接修改沿调用列继续查。R 表示本方法只读取该成员/状态组；W 表示写字段、复位/配置/推进所拥有的算法对象，可能读取该对象旧历史；RW 表示同一组有显式读取与更新。它不是逐语句“只写不读”的承诺。指针读取为 R，经指针发布外部快照属于外部写入，见数据合同。构造的成员初始化也计入。嵌套类型方法按自身字段列出。

B1 以 `e1dbbad5a6f83482b299ca9363c0238ee19707b7` 为实施基线，已完成 12 个 ChassisCtrl 方法的文件归属整理；本地图同步更新其路径和行号，方法/成员关系不变。B7 把本板状态及 extern 声明移至 communication/control_status.hpp，并同步云台类头文件行号。B2 将 19 个既有方法集中到云台参考单元。B3 将 14 个既有方法集中到云台闭环单元。B4、B5 未实施，B6 暂缓。源码位置是本次版本的定义起点，函数表内短名都在该行所属类；重复分支、调用次数与短路条件需阅读原函数，列表不表示可任意重排。静态安全/周期常量单独列为只读；局部 Inputs、计算临时量、配置值和全局 Snapshot 不混作类成员。

## 2. 对象、任务与模块依赖

```mermaid
flowchart LR
    CTask[底盘 ControlTask] --> Cmd[ChassisCmd 指令与比赛任务]
    Cmd --> MC[motion_command]
    MC --> Ctrl[ChassisCtrl 保护与四轮执行]
    CTask --> Ctrl
    CTask --> Odom[ChassisOdom 10 ms 条件估计]
    Odom --> OD[odometry]
    OD --> Cmd
    OD --> Ctrl
    GTask[云台 ControlTask] --> Gimbal[GimbalCtrl 模式/参考/闭环/姿态]
    Gimbal --> Status[本轮视觉帧与跟踪资格 / 大 yaw 运动]
    GTask --> Shooter[ShooterCtrl 发射许可/参考/闭环/恢复]
    Status --> Shooter
    Ctrl --> CCAN[底盘 CAN 任务]
    Gimbal --> GCAN[云台 CAN 任务及恢复 FSM]
    Shooter --> GCAN
    GCAN --> Gimbal
```

图中的 CAN→Gimbal 表示 status 反馈依赖，不表示反向直接调用。各周期还受到 UART/USB/CAN 更新的输入影响；方向和时序详见数据合同。

| 类 | 外部输入/输出和配置 | 算法/运行模块依赖（各自本板 user/core） |
| --- | --- | --- |
| GimbalCtrl | 本板 RobotState；两个任务内状态快照；cfg::gimbal；Watch RAM；HAL 时间 | TimePid、FSM、SCurveVelocityPlanning、AngleLimitGuard、TorqueCurrentConverter、YawAutoLqrEsoController、RollPositionTrajectory/RollImpedanceController、PositionTrackingGate、VisionBigYawAngleHold、速度低通、alpha cache、反作用前馈/速度扰动观测；板内 GimbalModeRequest、共享 PoseFSM 的 Transform 别名 |
| ShooterCtrl | remote、tracking.vision 与资格、referee、四组电机反馈、后段 motion status；四组电机命令；shooter 配置及云台视觉门配置；时间 | 五个 TimePid、ShooterHeatLimiter；直接包含 [control_status.hpp](../GIMBAL/communication/control_status.hpp) 获取本板状态，使用 robot_config.hpp 的 AppConfig::OnmiGimbal 获取视觉门配置 |
| ChassisCtrl | remote、motion_command、referee、四轮反馈及中途 yaw/odometry；四轮命令；chassis_cfg、几何/WHEEL_SIGN；时间 | FSM、OmniSolver、Omni_ID、三 SCurve planner、四 TimePid、PowerControl/PowerControlStrategy、惯性 FF guard、坐标变换工具 |
| ChassisCmd | remote、host、中途 referee_match/odometry、条件性 yaw；motion_command/match_task；chassis_cfg；时间 | TimePid、共享 MatchTaskFSM、导航/手动选择、平移死区与航向跟随工具 |
| ChassisOdom | 四轮反馈、后段 heading；odometry；odom_cfg 与同一几何/WHEEL_SIGN；时间 | OmniSolver、wrap、静止迟滞、本地位姿积分 |

工程引用以 CHASSIS/MDK-ARM/Board_C_F407.uvprojx 和 GIMBAL/MDK-ARM/Hero_gimbal.uvprojx 为准。用户库、生成层和历史工程不迁移。shared/boards_communication 是两板数据来源边界，不是这五个类的内存共享层。

## 3. 职责和生命周期边界

| 类/职责组 | 状态和寿命 | 谁推进/复位，为什么不能直接拆成临时对象 |
| --- | --- | --- |
| 云台轴反馈/控制 | base_/yaw_/pitch_/roll_；配置、传感状态、本轮输出、PID/滤波/观测器历史并存 | updateFeedback 更新传感量；update_control/transform/roll 推进历史；reset_pids 和 reset_control_outputs 清的集合不同；publish_control 回写实际输出。 |
| 云台模式/保护 | state_.fsm/request/stopped、在线位、navigation_selected、pose_stable_count、heading_ms/joint_ms | Update、Stop、Init、反馈与发布方法共同访问。Init 不是整对象重建，不能假设所有字段重新归零。 |
| 手动/巡逻 | manual_.planner/ready/q/raw_ref，sentry_.ready/since_ms | 模式转换和 reset 清历史；publish_stop 特别保存正在巡逻时的扫描相位；短暂不输出不等于重新起相位。 |
| 视觉参考 | vision_.planner/angle_hold、base/state/trend/q/ref、mode/lock/alignment | reset_vis_base_planner 清 planner/hold、base/trend/q，但不会把整个 vision_ 赋零；mode 去抖、loss grace、alignment 有不同寿命。alignment 首次有效后保持，当前未见其 offset 被控制消费。 |
| 跟踪资格 | tracking_.status/gate/feedback_ms | Update 保存原始目标和 IMU 误差，publish_vision_tracking_status 推进 gate 并发布，reset_pids 复位 gate；Shooter 消费发布的同一目标和资格。 |
| 变形恢复 | tf_.fsm、base/yaw/pitch PID、yaw_speed_pid、align/recovery 轨迹、sync、stable_count/since、sync_done/from_stop/external_pending | 阶段进入捕获/规划，阶段推进和到位判据在 update_tf_fsm；reset_tf_ctrls 只复位 PID，不是清整个 tf_；Stop 中途变形会锁故障；NORMAL 交还外部参考需延后同步。 |
| 模式插值 | blend_.active/since/yaw/pitch | begin 捕获对应模式反馈角，update 逐步改变参考，正常模式间的复位有单独规则。 |
| 发射电机闭环 | 五 PID；dial_ref_deg_/ref_synced_、反馈上线/发射边沿、滚轮按住时间 | Update 检测模式/反馈变化；sync/update_dial_ref 同步或推进；停止摩擦轮可能闭环制动而不是全部禁用。 |
| 发射视觉/基座门 | vis_state_/last_vis_lock_ms_；base_fire_gate_open_/clear_since | 锁定保持与转速迟滞两种历史，更新受短路条件约束；Stop 与 reset_vis_state 的范围不同。 |
| 拨盘恢复 | recovery_state/since、stall_since/start_angle、last_fb、normal_direction、retry | update_dial_recovery 检测与推进；三个发布方法也能修改恢复阶段；Stop 和超时/新反馈走不同路径。 |
| 发射热量 | heat_limiter_、heat_result_ | Init reset 估计器，Update 更新；Stop/模式复位不等同于清空热量历史。默认关闭，不能据此删除状态或合并重置。 |
| 底盘执行 | wheel_[i] 的 fb/cmd 指针、PID、fb_online/offline；mode_fsm_；三 planner；功率策略/模型；动力学/运动学 | Init 绑定；先预算再反馈；离线变化只复位对应 PID；模式/保护调用 reset_control；stop_all 逐轮发布；动力学对象在一次前馈内两次复用。 |
| 底盘指令 | follow_pid_、match_task_、match_started_ms_、task_changed_ms_ | Update 对新旧 task_changed 各有一次用途；Stop 清 follow PID/指令，不重建比赛任务。 |
| 底盘估计 | state_、last_update_ms_、ready_、stationary_lock_、wheel_sub_、kinematics_ | Init 绑定/清位姿；每次 readInputs 推进 last_update；Stop 只清速度并发布，保留位姿、时基和 ready/静止锁历史。 |

## 4. 全部方法与成员访问

### 嵌套状态字段索引

下表补足 GimbalCtrl 的组内字段，读写方法对应后面的同名组。`motor` 的四字段固定为 angle_rad、speed_radps、online、status_ok；TransformAxis 固定为 angle_pid、ref_rad、integral_separation_rad、integral_reset_rad；AlignPath 固定为 base/yaw/pitch 三轨迹及 roll_hold_rad。这些是现有嵌套结构，不是拟新增模块。

| 成员组 | 组内字段（按当前声明） | 人工审查时特别区分 |
| --- | --- | --- |
| base_ | speed_pid、speed_lpf、disturbance、angle_rad、motor；loop.{raw_ref_radps,ref_radps,speed_radps,torque_nm,dist_torque_nm} | IMU 角/速度、编码器反馈、参考与扰动/输出历史不是同一个量。 |
| yaw_ | angle_pid、speed_pid、sentry_angle_pid、sentry_speed_pid、limit、auto_ctrl、torque_converter；ref_rad、aim_rad、offset_rad、ref_offset_rad、angle_rad、motor；loop.{raw_ref_radps,ref_radps,speed_radps,torque_nm,auto_torque_nm,manual_torque_nm,cmd_raw,ref_ready} | 角度参考/原始目标、相对角/相对参考、IMU/编码器和量化命令分开；auto_ctrl 实际施加量在发布阶段回写。 |
| pitch_ | angle_pid、sentry_angle_pid、limit、gravity_cosine；ref_rad、angle_rad、speed_radps、motor；loop.{ref_radps,gravity_nm} | 限位参考、角速度输出、重力缓存和传感反馈分别有更新时点。 |
| roll_ | ctrl、ref_rad、planned_rad、ref_radps、fb_ms、motor | ctrl 同时含轨迹/阻抗/观测历史；planned 不等于最终目标；fb_ms 是反馈源时间。 |
| manual_ | planner、ready、q_rad、raw_ref_radps | ready 控制首次规划同步，不能逐轮重建 planner。 |
| vision_ | planner、angle_hold、state；base.{ready,centering,acquire_ms,hold_ms,init_rad,raw_ref_radps}；trend.{angle_rad,speed_radps,accel_radps2,base_speed_radps}；q.{center_speed_radps,error_rad,center_weight,request_rad,predicted_rad}；ref.{speed_radps,accel_radps2}；mode.{active,rising,rising_ms,falling,falling_ms}；lock.{active,loss_ms,loss_hold}；alignment.{offset_rad,valid} | reset_vis_base_planner 清 base/trend/q，reset_control_outputs 另清 ref；mode/lock/alignment 不能归入同一个“视觉重置”。 |
| tracking_ | gate、status、feedback_ms | status 含原始 vision、两轴误差、gate 状态/原因/资格/时间；feedback_ms 单独保留 IMU 时间。 |
| dual_ | alpha_cache、reaction_ff；state.{raw_speed_radps,speed_radps,reaction_nm} | 未滤波相对速度、滤波后相对速度、反作用输出分别用于不同计算。 |
| tf_ | base/yaw/pitch 三 TransformAxis；base_planned_rad、roll_ref_rad、yaw_speed_pid、fsm；sync.{base_rad,yaw_rad,pitch_rad}；align/recovery 两 AlignPath；stable_count、since_ms、sync_done、from_stop、external_pending | 进入目标、恢复目标、路径状态、PID 与控制权分开；reset_tf_ctrls 只清 PID 历史。 |
| blend_ | active、since_ms、yaw_rad、pitch_rad | 进入时捕获的起始角与当前不断生成的目标分开。 |
| sentry_ | since_ms、ready | 扫描相位跨特定停止发布保留。 |
| state_ | request、fsm、navigation_selected、pose_stable_count、stopped；remote_online、main_imu_online、base_imu_online、motors_ready、fb_stale；s1、s2、heading_ms、joint_ms | 资格、模式、姿态确认、源时间去重各有职责，不合成一个总状态布尔值。 |

其余类在反向索引逐个列出运行成员；ChassisCtrl 的 wheel_[i] 内含 fb/cmd 两指针、pid、fb_online、offline。Inputs、FeedforwardTorques 是本次调用的局部值，不是长期状态。ShooterCtrl 的 dial_last_angle_deg_ 只有声明初始化，本次未找到读写；表中两列均为“—”表示这一事实，不代表遗漏。

### 4.1 GimbalCtrl

定义：[GIMBAL/RtosTask/gimbal_control.hpp](../GIMBAL/RtosTask/gimbal_control.hpp)、[主流程实现](../GIMBAL/RtosTask/gimbal_control.cpp)、[参考生成实现](../GIMBAL/RtosTask/gimbal_reference.cpp)和[闭环实现](../GIMBAL/RtosTask/gimbal_loops.cpp)。

| 方法（定义起点） | 直接调用的同类方法 | 直接成员/状态访问 |
| --- | --- | --- |
| `update_control` [11](../GIMBAL/RtosTask/gimbal_loops.cpp#L11) | `reset_control_outputs`、`active_control_mode`、`current_yaw_offset_rad`、`clamp_speed_radps`、`update_vis_base_planner`、`measured_yaw_torque_nm`、`slew_limit`、`update_roll_control` | R `roll_`；RW `base_`、`dual_`、`manual_`、`pitch_`、`vision_`、`yaw_` |
| `read_yaw_rad` [240](../GIMBAL/RtosTask/gimbal_loops.cpp#L240) | — | — |
| `read_pitch_rad` [245](../GIMBAL/RtosTask/gimbal_loops.cpp#L245) | — | — |
| `read_motor_rad` [250](../GIMBAL/RtosTask/gimbal_loops.cpp#L250) | — | — |
| `angle_error_rad` [264](../GIMBAL/RtosTask/gimbal_loops.cpp#L264) | — | — |
| `measured_yaw_torque_nm` [269](../GIMBAL/RtosTask/gimbal_loops.cpp#L269) | — | R `yaw_` |
| `reset_pids` [282](../GIMBAL/RtosTask/gimbal_loops.cpp#L282) | `reset_vis_base_planner`、`reset_tf_ctrls`、`reset_roll_reference`、`reset_control_outputs` | R `roll_`；W `dual_`、`manual_`、`pitch_`、`sentry_`、`tracking_`、`yaw_`；RW `base_` |
| `set_roll_mode_ref` [306](../GIMBAL/RtosTask/gimbal_loops.cpp#L306) | — | R `tf_`；W `roll_` |
| `configure_roll_ctrl` [312](../GIMBAL/RtosTask/gimbal_loops.cpp#L312) | — | W `roll_` |
| `update_roll_control` [322](../GIMBAL/RtosTask/gimbal_loops.cpp#L322) | — | R `tf_`；RW `roll_` |
| `reset_roll_reference` [346](../GIMBAL/RtosTask/gimbal_loops.cpp#L346) | — | W `roll_` |
| `reset_control_outputs` [353](../GIMBAL/RtosTask/gimbal_loops.cpp#L353) | `reset_vis_base_planner` | W `base_`、`dual_`、`manual_`、`pitch_`、`roll_`、`vision_`、`yaw_` |
| `Update` [53](../GIMBAL/RtosTask/gimbal_control.cpp#L53) | `readInputs`、`updateFeedback`、`angle_error_rad`、`read_yaw_rad`、`read_pitch_rad`、`update_vis_yaw_alignment`、`vis_lock_active`、`update_vis_mode_debounce`、`switch_selected`、`remote_allows_enable`、`select_mode`、`sentry_roll_angle_in_range`、`system_safe_for_tf_output`、`update_mode_transition`、`update_tf_fsm`、`publish_motion_gate`、`publish_stop`、`set_ref`、`update_control`、`publish_control`、`system_safe_for_external_output`、`update_tf_control`、`sync_refs_from_imus`、`begin_mode_switch_blend`、`update_mode_switch_blend` | W `tracking_`；RW `state_`、`tf_`、`vision_` |
| `update_mode_transition` [283](../GIMBAL/RtosTask/gimbal_control.cpp#L283) | `begin_mode_switch_blend`、`reset_vis_base_planner`、`active_control_mode`、`reset_pids` | W `blend_`、`manual_`、`sentry_`、`state_`、`vision_` |
| `Stop` [334](../GIMBAL/RtosTask/gimbal_control.cpp#L334) | `reset_pids`、`publish_stop` | RW `state_`、`tf_` |
| `remote_channel_normalized` [350](../GIMBAL/RtosTask/gimbal_control.cpp#L350) | — | — |
| `dt7_switch` [378](../GIMBAL/RtosTask/gimbal_control.cpp#L378) | — | — |
| `remote_connected` [389](../GIMBAL/RtosTask/gimbal_control.cpp#L389) | — | — |
| `remote_allows_enable` [395](../GIMBAL/RtosTask/gimbal_control.cpp#L395) | `remote_connected`、`dt7_switch` | — |
| `switch_selected` [401](../GIMBAL/RtosTask/gimbal_control.cpp#L401) | — | — |
| `active_control_mode` [407](../GIMBAL/RtosTask/gimbal_control.cpp#L407) | — | — |
| `vis_lock_active` [413](../GIMBAL/RtosTask/gimbal_control.cpp#L413) | — | — |
| `update_vis_mode_debounce` [420](../GIMBAL/RtosTask/gimbal_control.cpp#L420) | — | RW `vision_` |
| `sentry_roll_angle_in_range` [475](../GIMBAL/RtosTask/gimbal_control.cpp#L475) | `mode`、`angle_error_rad` | R `roll_` |
| `select_mode` [484](../GIMBAL/RtosTask/gimbal_control.cpp#L484) | `dt7_switch`、`remote_allows_enable` | — |
| `system_safe_for_external_output` [517](../GIMBAL/RtosTask/gimbal_control.cpp#L517) | `remote_allows_enable` | — |
| `system_safe_for_tf_output` [526](../GIMBAL/RtosTask/gimbal_control.cpp#L526) | `remote_allows_enable` | — |
| `apply_deadband` [533](../GIMBAL/RtosTask/gimbal_control.cpp#L533) | — | — |
| `clamp_speed_radps` [542](../GIMBAL/RtosTask/gimbal_control.cpp#L542) | — | — |
| `slew_limit` [547](../GIMBAL/RtosTask/gimbal_control.cpp#L547) | — | — |
| `wrap_angle_rad` [574](../GIMBAL/RtosTask/gimbal_control.cpp#L574) | — | — |
| `readInputs` [579](../GIMBAL/RtosTask/gimbal_control.cpp#L579) | — | — |
| `updateFeedback` [599](../GIMBAL/RtosTask/gimbal_control.cpp#L599) | `publish_heading`、`publish_yaw_joint`、`remote_connected`、`dt7_switch`、`update_motor_feedback`、`read_yaw_rad`、`read_pitch_rad` | RW `base_`、`pitch_`、`roll_`、`state_`、`yaw_` |
| `update_motor_feedback` [370](../GIMBAL/RtosTask/gimbal_loops.cpp#L370) | `read_motor_rad` | — |
| `GimbalCtrl` [654](../GIMBAL/RtosTask/gimbal_control.cpp#L654) | — | — |
| `Init` [656](../GIMBAL/RtosTask/gimbal_control.cpp#L656) | `configure_gimbal_ctrls`、`reset_pids` | W `state_`、`tf_` |
| `configure_gimbal_ctrls` [381](../GIMBAL/RtosTask/gimbal_loops.cpp#L381) | `update_tf_tuning`、`configure_roll_ctrl` | W `base_`、`dual_`、`manual_`、`pitch_`、`tracking_`、`vision_`、`yaw_` |
| `set_ref` [11](../GIMBAL/RtosTask/gimbal_reference.cpp#L11) | `set_idle_ref`、`set_manual_ref`、`set_vis_ref`、`set_sentry_ref` | — |
| `set_idle_ref` [39](../GIMBAL/RtosTask/gimbal_reference.cpp#L39) | `current_yaw_offset_rad`、`reset_control_outputs` | W `roll_`；RW `pitch_`、`yaw_` |
| `set_manual_ref` [53](../GIMBAL/RtosTask/gimbal_reference.cpp#L53) | `sync_refs_from_imus`、`apply_deadband`、`remote_channel_normalized`、`set_yaw_ref_from_global`、`set_roll_mode_ref` | R `roll_`、`state_`；RW `pitch_`、`yaw_` |
| `set_vis_ref` [86](../GIMBAL/RtosTask/gimbal_reference.cpp#L86) | `sync_refs_from_imus`、`set_roll_mode_ref`、`vis_lock_active`、`current_yaw_offset_rad`、`angle_error_rad`、`wrap_angle_rad`、`clamp_speed_radps`、`set_yaw_ref_from_global`、`begin_vis_init_lock_centering` | R `roll_`、`state_`；RW `pitch_`、`vision_`、`yaw_` |
| `set_sentry_ref` [160](../GIMBAL/RtosTask/gimbal_reference.cpp#L160) | `sync_refs_from_imus`、`set_roll_mode_ref`、`current_yaw_offset_rad`、`set_sentry_yaw_ref_from_offset` | R `roll_`、`state_`；RW `pitch_`、`sentry_`、`yaw_` |
| `begin_mode_switch_blend` [206](../GIMBAL/RtosTask/gimbal_reference.cpp#L206) | — | R `pitch_`、`yaw_`；W `blend_` |
| `update_mode_switch_blend` [235](../GIMBAL/RtosTask/gimbal_reference.cpp#L235) | `angle_error_rad` | RW `blend_`、`pitch_`、`yaw_` |
| `current_yaw_offset_rad` [266](../GIMBAL/RtosTask/gimbal_reference.cpp#L266) | `encoder_rel_yaw_rad` | — |
| `set_sentry_yaw_ref_from_offset` [272](../GIMBAL/RtosTask/gimbal_reference.cpp#L272) | `current_yaw_offset_rad` | RW `yaw_` |
| `encoder_rel_yaw_rad` [289](../GIMBAL/RtosTask/gimbal_reference.cpp#L289) | `angle_error_rad`、`wrap_angle_rad` | R `yaw_` |
| `set_yaw_ref_from_global` [300](../GIMBAL/RtosTask/gimbal_reference.cpp#L300) | `current_yaw_offset_rad`、`angle_error_rad` | R `base_`；RW `yaw_` |
| `set_yaw_ref_from_offset` [318](../GIMBAL/RtosTask/gimbal_reference.cpp#L318) | `current_yaw_offset_rad` | RW `yaw_` |
| `set_refs_from_imus` [336](../GIMBAL/RtosTask/gimbal_reference.cpp#L336) | `read_yaw_rad`、`read_pitch_rad`、`current_yaw_offset_rad` | W `pitch_`；RW `roll_`、`yaw_` |
| `sync_refs_from_imus` [361](../GIMBAL/RtosTask/gimbal_reference.cpp#L361) | `set_refs_from_imus`、`reset_pids` | W `state_` |
| `AlignPath::advance` [689](../GIMBAL/RtosTask/gimbal_control.cpp#L689) | — | RW `base`、`yaw`、`pitch` |
| `TransformAxis::update_integral_separation` [696](../GIMBAL/RtosTask/gimbal_control.cpp#L696) | — | RW `angle_pid`、`integral_separation_rad`、`integral_reset_rad` |
| `update_tf_tuning` [708](../GIMBAL/RtosTask/gimbal_control.cpp#L708) | — | W `tf_` |
| `update_tf_control` [724](../GIMBAL/RtosTask/gimbal_control.cpp#L724) | `reset_control_outputs`、`update_tf_tuning`、`clamp_speed_radps`、`update_roll_control` | RW `base_`、`dual_`、`pitch_`、`roll_`、`tf_`、`yaw_` |
| `update_tf_fsm` [847](../GIMBAL/RtosTask/gimbal_control.cpp#L847) | `reset_tf_ctrls`、`capture_normal_sync_refs`、`tf_axes_reached`、`tf_roll_reached`、`normal_roll_ref_reached`、`angle_error_rad`、`capture_tf_refs`、`capture_normal_recovery_refs`、`AlignPath::advance`、`AlignPath::done` | R `base_`、`pitch_`、`state_`、`yaw_`；RW `roll_`、`tf_` |
| `publish_motion_gate` [1022](../GIMBAL/RtosTask/gimbal_control.cpp#L1022) | `normal_roll_ref_reached`、`tf_axes_reached`、`tf_roll_reached` | R `tf_`；RW `state_` |
| `capture_tf_refs` [1065](../GIMBAL/RtosTask/gimbal_control.cpp#L1065) | — | R `base_`、`pitch_`、`yaw_`；RW `roll_`、`tf_` |
| `capture_normal_sync_refs` [1082](../GIMBAL/RtosTask/gimbal_control.cpp#L1082) | — | R `base_`、`pitch_`、`roll_`、`yaw_`；W `tf_` |
| `capture_normal_recovery_refs` [1092](../GIMBAL/RtosTask/gimbal_control.cpp#L1092) | — | R `base_`、`pitch_`、`roll_`、`yaw_`；RW `tf_` |
| `tf_axes_reached` [1104](../GIMBAL/RtosTask/gimbal_control.cpp#L1104) | `angle_error_rad` | R `base_`、`pitch_`、`tf_`、`yaw_` |
| `tf_roll_reached` [1120](../GIMBAL/RtosTask/gimbal_control.cpp#L1120) | `angle_error_rad` | R `roll_` |
| `normal_roll_ref_reached` [1128](../GIMBAL/RtosTask/gimbal_control.cpp#L1128) | `angle_error_rad` | R `roll_` |
| `reset_tf_ctrls` [1137](../GIMBAL/RtosTask/gimbal_control.cpp#L1137) | — | W `tf_` |
| `update_vis_base_planner` [380](../GIMBAL/RtosTask/gimbal_reference.cpp#L380) | `record_vis_base_state_switch`、`angle_error_rad`、`clamp_speed_radps`、`wrap_angle_rad` | R `yaw_`；RW `base_`、`vision_` |
| `record_vis_base_state_switch` [491](../GIMBAL/RtosTask/gimbal_reference.cpp#L491) | — | RW `vision_` |
| `reset_vis_base_planner` [500](../GIMBAL/RtosTask/gimbal_reference.cpp#L500) | — | W `vision_` |
| `update_vis_yaw_alignment` [510](../GIMBAL/RtosTask/gimbal_reference.cpp#L510) | `current_yaw_offset_rad`、`wrap_angle_rad` | R `base_`、`state_`、`yaw_`；RW `vision_` |
| `begin_vis_init_lock_centering` [528](../GIMBAL/RtosTask/gimbal_reference.cpp#L528) | `record_vis_base_state_switch` | R `yaw_`；W `vision_` |
| `publish_control` [1145](../GIMBAL/RtosTask/gimbal_control.cpp#L1145) | `clamp_speed_radps`、`publish_vision_tracking_status` | R `base_`、`pitch_`、`state_`、`tf_`；RW `roll_`、`yaw_` |
| `publish_vision_tracking_status` [1238](../GIMBAL/RtosTask/gimbal_control.cpp#L1238) | `vis_lock_active` | R `blend_`、`state_`、`tf_`、`vision_`；RW `tracking_` |
| `publish_heading` [1271](../GIMBAL/RtosTask/gimbal_control.cpp#L1271) | `wrap_angle_rad` | RW `state_` |
| `publish_yaw_joint` [1296](../GIMBAL/RtosTask/gimbal_control.cpp#L1296) | — | RW `state_` |
| `publish_stop` [1311](../GIMBAL/RtosTask/gimbal_control.cpp#L1311) | `reset_pids`、`publish_control` | R `state_`；RW `sentry_` |
| `GetVofaData` [1326](../GIMBAL/RtosTask/gimbal_control.cpp#L1326) | `wrap_angle_rad` | R `base_`、`dual_`、`pitch_`、`state_`、`tf_`、`tracking_`、`vision_`、`yaw_` |
| `GetTrackingVofaData` [1390](../GIMBAL/RtosTask/gimbal_control.cpp#L1390) | — | R `tracking_` |
| `mode` [53](../GIMBAL/RtosTask/gimbal_control.hpp#L53) | — | R `state_` |
| `AlignPath::done` [127](../GIMBAL/RtosTask/gimbal_control.hpp#L127) | — | R `base`、`yaw`、`pitch` |

顶层成员反向索引（不展开间接调用）：

| 成员/组 | 直接只读方法 | 直接写入或推进方法 |
| --- | --- | --- |
| `base_` | `set_yaw_ref_from_global`、`update_tf_fsm`、`capture_tf_refs`、`capture_normal_sync_refs`、`capture_normal_recovery_refs`、`tf_axes_reached`、`update_vis_yaw_alignment`、`publish_control`、`GetVofaData` | `update_control`、`reset_pids`、`reset_control_outputs`、`updateFeedback`、`configure_gimbal_ctrls`、`update_tf_control`、`update_vis_base_planner` |
| `blend_` | `publish_vision_tracking_status` | `update_mode_transition`、`begin_mode_switch_blend`、`update_mode_switch_blend` |
| `dual_` | `GetVofaData` | `update_control`、`reset_pids`、`reset_control_outputs`、`configure_gimbal_ctrls`、`update_tf_control` |
| `manual_` | — | `update_control`、`reset_pids`、`reset_control_outputs`、`update_mode_transition`、`configure_gimbal_ctrls` |
| `pitch_` | `begin_mode_switch_blend`、`update_tf_fsm`、`capture_tf_refs`、`capture_normal_sync_refs`、`capture_normal_recovery_refs`、`tf_axes_reached`、`publish_control`、`GetVofaData` | `update_control`、`reset_pids`、`reset_control_outputs`、`updateFeedback`、`configure_gimbal_ctrls`、`set_idle_ref`、`set_manual_ref`、`set_vis_ref`、`set_sentry_ref`、`update_mode_switch_blend`、`set_refs_from_imus`、`update_tf_control` |
| `roll_` | `update_control`、`reset_pids`、`sentry_roll_angle_in_range`、`set_manual_ref`、`set_vis_ref`、`set_sentry_ref`、`capture_normal_sync_refs`、`capture_normal_recovery_refs`、`tf_roll_reached`、`normal_roll_ref_reached` | `set_roll_mode_ref`、`configure_roll_ctrl`、`update_roll_control`、`reset_roll_reference`、`reset_control_outputs`、`updateFeedback`、`set_idle_ref`、`set_refs_from_imus`、`update_tf_control`、`update_tf_fsm`、`capture_tf_refs`、`publish_control` |
| `sentry_` | — | `reset_pids`、`update_mode_transition`、`set_sentry_ref`、`publish_stop` |
| `state_` | `set_manual_ref`、`set_vis_ref`、`set_sentry_ref`、`update_tf_fsm`、`update_vis_yaw_alignment`、`publish_control`、`publish_vision_tracking_status`、`publish_stop`、`GetVofaData`、`mode` | `Update`、`update_mode_transition`、`Stop`、`updateFeedback`、`Init`、`sync_refs_from_imus`、`publish_motion_gate`、`publish_heading`、`publish_yaw_joint` |
| `tf_` | `set_roll_mode_ref`、`update_roll_control`、`publish_motion_gate`、`tf_axes_reached`、`publish_control`、`publish_vision_tracking_status`、`GetVofaData` | `Update`、`Stop`、`Init`、`update_tf_tuning`、`update_tf_control`、`update_tf_fsm`、`capture_tf_refs`、`capture_normal_sync_refs`、`capture_normal_recovery_refs`、`reset_tf_ctrls` |
| `tracking_` | `GetVofaData`、`GetTrackingVofaData` | `reset_pids`、`Update`、`configure_gimbal_ctrls`、`publish_vision_tracking_status` |
| `vision_` | `publish_vision_tracking_status`、`GetVofaData` | `update_control`、`reset_control_outputs`、`Update`、`update_mode_transition`、`update_vis_mode_debounce`、`configure_gimbal_ctrls`、`set_vis_ref`、`update_vis_base_planner`、`record_vis_base_state_switch`、`reset_vis_base_planner`、`update_vis_yaw_alignment`、`begin_vis_init_lock_centering` |
| `yaw_` | `measured_yaw_torque_nm`、`begin_mode_switch_blend`、`encoder_rel_yaw_rad`、`update_tf_fsm`、`capture_tf_refs`、`capture_normal_sync_refs`、`capture_normal_recovery_refs`、`tf_axes_reached`、`update_vis_base_planner`、`update_vis_yaw_alignment`、`begin_vis_init_lock_centering`、`GetVofaData` | `update_control`、`reset_pids`、`reset_control_outputs`、`updateFeedback`、`configure_gimbal_ctrls`、`set_idle_ref`、`set_manual_ref`、`set_vis_ref`、`set_sentry_ref`、`update_mode_switch_blend`、`set_sentry_yaw_ref_from_offset`、`set_yaw_ref_from_global`、`set_yaw_ref_from_offset`、`set_refs_from_imus`、`update_tf_control`、`publish_control` |

静态只读常量及直接使用者：

| 常量 | 直接读取方法 |
| --- | --- |
| `DT_SEC` | `update_control`、`update_roll_control`、`set_manual_ref`、`AlignPath::advance`、`update_tf_control` |
| `SAFETY_YAW_MECH_LIMIT_RAD` | `configure_gimbal_ctrls` |
| `SAFETY_PITCH_MIN_RAD` | `configure_gimbal_ctrls`、`set_vis_ref` |
| `SAFETY_PITCH_MAX_RAD` | `configure_gimbal_ctrls`、`set_vis_ref` |
| `SAFETY_REMOTE_TIMEOUT_MS` | `remote_connected` |
| `SAFETY_MAIN_IMU_TIMEOUT_MS` | `updateFeedback` |
| `SAFETY_BASE_IMU_TIMEOUT_MS` | `updateFeedback`、`publish_heading` |
| `SAFETY_MOTOR_FB_TIMEOUT_MS` | `update_motor_feedback` |
| `SAFETY_YAW_FB_TIMEOUT_MS` | `publish_yaw_joint` |
| `SAFETY_VIS_TIMEOUT_MS` | `Update`、`vis_lock_active` |
| `SAFETY_HOST_TIMEOUT_MS` | — |

### 4.2 ShooterCtrl

定义：[GIMBAL/RtosTask/shooter_control.hpp](../GIMBAL/RtosTask/shooter_control.hpp)、[实现](../GIMBAL/RtosTask/shooter_control.cpp)。

| 方法（定义起点） | 直接调用的同类方法 | 直接成员/状态访问 |
| --- | --- | --- |
| `Update` [30](../GIMBAL/RtosTask/shooter_control.cpp#L30) | `readInputs`、`fb_online`、`is_finite`、`sync_dial_ref`、`remote_connected`、`friction_wheel_stopped`、`remote_allows_output`、`select_mode`、`friction_ready`、`reset_vis_state`、`reset_pids`、`update_dial_recovery`、`update_heat_control`、`publish_stop`、`publish_zero_control`、`vis_control_active`、`update_vis_state`、`vis_dial_should_fire`、`update_base_fire_gate`、`update_dial_ref`、`requested_fire_rate_hz`、`publish_control` | R `dial_ref_deg_`；W `heat_result_`、`last_dial_fire_allowed_`、`scroll_active_since_ms_`；RW `last_dial_fb_online_`、`mode_` |
| `update_dial_ref` [137](../GIMBAL/RtosTask/shooter_control.cpp#L137) | `sync_dial_ref`、`right_scroll_active`、`angle_per_tick_deg` | R `ref_synced_`；W `dial_angle_pid_`、`dial_speed_pid_`；RW `dial_ref_deg_`、`last_dial_fire_allowed_`、`last_scroll_active_`、`scroll_active_since_ms_` |
| `publish_control` [188](../GIMBAL/RtosTask/shooter_control.cpp#L188) | `fb_online`、`clamp_fric_current`、`publish_dial_override`、`clamp_dial_current` | R `dial_normal_direction_`、`dial_ref_deg_`；W `dial_angle_pid_`、`dial_last_fb_ms_`、`dial_recovery_state_since_ms_`、`dial_speed_pid_`、`fric_left_pid_`、`fric_right_pid_`、`fric_third_pid_`；RW `dial_recovery_state_` |
| `Stop` [271](../GIMBAL/RtosTask/shooter_control.cpp#L271) | `reset_vis_state`、`publish_zero_control` | W `base_fire_gate_clear_since_ms_`、`base_fire_gate_open_`、`dial_recovery_retry_count_`、`dial_recovery_state_`、`dial_stall_since_ms_`、`dial_stall_start_angle_deg_`、`last_dial_fb_online_`、`mode_`、`ref_synced_`、`scroll_active_since_ms_` |
| `is_finite` [287](../GIMBAL/RtosTask/shooter_control.cpp#L287) | — | — |
| `dt7_switch` [292](../GIMBAL/RtosTask/shooter_control.cpp#L292) | — | — |
| `remote_connected` [303](../GIMBAL/RtosTask/shooter_control.cpp#L303) | — | — |
| `remote_allows_output` [309](../GIMBAL/RtosTask/shooter_control.cpp#L309) | `remote_connected`、`dt7_switch` | — |
| `select_mode` [316](../GIMBAL/RtosTask/shooter_control.cpp#L316) | `dt7_switch` | — |
| `right_scroll_active` [334](../GIMBAL/RtosTask/shooter_control.cpp#L334) | — | R `last_scroll_active_` |
| `angle_per_tick_deg` [342](../GIMBAL/RtosTask/shooter_control.cpp#L342) | — | — |
| `fb_online` [348](../GIMBAL/RtosTask/shooter_control.cpp#L348) | — | — |
| `friction_wheel_stopped` [353](../GIMBAL/RtosTask/shooter_control.cpp#L353) | — | — |
| `friction_ready` [358](../GIMBAL/RtosTask/shooter_control.cpp#L358) | `fb_online` | — |
| `clamp_fric_current` [374](../GIMBAL/RtosTask/shooter_control.cpp#L374) | — | — |
| `clamp_dial_current` [379](../GIMBAL/RtosTask/shooter_control.cpp#L379) | — | — |
| `requested_fire_rate_hz` [384](../GIMBAL/RtosTask/shooter_control.cpp#L384) | — | — |
| `commanded_friction_speed_rpm` [399](../GIMBAL/RtosTask/shooter_control.cpp#L399) | — | — |
| `referee_shooter_heat` [406](../GIMBAL/RtosTask/shooter_control.cpp#L406) | — | — |
| `vis_control_active` [411](../GIMBAL/RtosTask/shooter_control.cpp#L411) | `is_finite` | — |
| `vis_lock_detected` [419](../GIMBAL/RtosTask/shooter_control.cpp#L419) | `vis_control_active` | — |
| `vis_fire_requested` [425](../GIMBAL/RtosTask/shooter_control.cpp#L425) | `vis_lock_detected` | — |
| `vis_dial_should_fire` [430](../GIMBAL/RtosTask/shooter_control.cpp#L430) | — | — |
| `update_base_fire_gate` [435](../GIMBAL/RtosTask/shooter_control.cpp#L435) | — | RW `base_fire_gate_clear_since_ms_`、`base_fire_gate_open_` |
| `update_vis_state` [482](../GIMBAL/RtosTask/shooter_control.cpp#L482) | `vis_lock_detected`、`vis_fire_requested` | RW `last_vis_lock_ms_`、`vis_state_` |
| `reset_vis_state` [506](../GIMBAL/RtosTask/shooter_control.cpp#L506) | — | W `last_vis_lock_ms_`、`vis_state_` |
| `update_heat_control` [512](../GIMBAL/RtosTask/shooter_control.cpp#L512) | `commanded_friction_speed_rpm`、`referee_shooter_heat` | W `heat_limiter_` |
| `sync_dial_ref` [552](../GIMBAL/RtosTask/shooter_control.cpp#L552) | `is_finite` | W `dial_ref_deg_`、`last_scroll_active_`、`ref_synced_` |
| `publish_dial_override` [561](../GIMBAL/RtosTask/shooter_control.cpp#L561) | — | — |
| `update_dial_recovery` [567](../GIMBAL/RtosTask/shooter_control.cpp#L567) | `fb_online`、`is_finite`、`sync_dial_ref` | R `dial_last_fb_ms_`、`dial_ref_deg_`；W `dial_angle_pid_`、`dial_normal_direction_`、`dial_speed_pid_`；RW `dial_recovery_retry_count_`、`dial_recovery_state_`、`dial_recovery_state_since_ms_`、`dial_stall_since_ms_`、`dial_stall_start_angle_deg_` |
| `publish_stop` [674](../GIMBAL/RtosTask/shooter_control.cpp#L674) | `fb_online`、`friction_wheel_stopped`、`clamp_fric_current`、`publish_dial_override` | R `dial_normal_direction_`；W `dial_angle_pid_`、`dial_recovery_state_since_ms_`、`dial_speed_pid_`、`fric_left_pid_`、`fric_right_pid_`、`fric_third_pid_`；RW `dial_recovery_state_` |
| `publish_zero_control` [724](../GIMBAL/RtosTask/shooter_control.cpp#L724) | `reset_pids`、`publish_dial_override` | R `dial_normal_direction_`；W `dial_recovery_state_since_ms_`；RW `dial_recovery_state_` |
| `reset_pids` [749](../GIMBAL/RtosTask/shooter_control.cpp#L749) | — | W `dial_angle_pid_`、`dial_speed_pid_`、`fric_left_pid_`、`fric_right_pid_`、`fric_third_pid_`、`last_dial_fire_allowed_` |
| `readInputs` [759](../GIMBAL/RtosTask/shooter_control.cpp#L759) | — | — |
| `ShooterCtrl` [780](../GIMBAL/RtosTask/shooter_control.cpp#L780) | — | — |
| `Init` [782](../GIMBAL/RtosTask/shooter_control.cpp#L782) | `reset_pids` | W `dial_angle_pid_`、`dial_speed_pid_`、`fric_left_pid_`、`fric_right_pid_`、`fric_third_pid_`、`heat_limiter_` |
| `GetVofaData` [831](../GIMBAL/RtosTask/shooter_control.cpp#L831) | `fb_online` | R `dial_ref_deg_`、`dial_speed_pid_`、`heat_result_`、`mode_` |

顶层成员反向索引（不展开间接调用）：

| 成员/组 | 直接只读方法 | 直接写入或推进方法 |
| --- | --- | --- |
| `base_fire_gate_clear_since_ms_` | — | `Stop`、`update_base_fire_gate` |
| `base_fire_gate_open_` | — | `Stop`、`update_base_fire_gate` |
| `dial_angle_pid_` | — | `update_dial_ref`、`publish_control`、`update_dial_recovery`、`publish_stop`、`reset_pids`、`Init` |
| `dial_last_angle_deg_` | — | — |
| `dial_last_fb_ms_` | `update_dial_recovery` | `publish_control` |
| `dial_normal_direction_` | `publish_control`、`publish_stop`、`publish_zero_control` | `update_dial_recovery` |
| `dial_recovery_retry_count_` | — | `Stop`、`update_dial_recovery` |
| `dial_recovery_state_` | — | `publish_control`、`Stop`、`update_dial_recovery`、`publish_stop`、`publish_zero_control` |
| `dial_recovery_state_since_ms_` | — | `publish_control`、`update_dial_recovery`、`publish_stop`、`publish_zero_control` |
| `dial_ref_deg_` | `Update`、`publish_control`、`update_dial_recovery`、`GetVofaData` | `update_dial_ref`、`sync_dial_ref` |
| `dial_speed_pid_` | `GetVofaData` | `update_dial_ref`、`publish_control`、`update_dial_recovery`、`publish_stop`、`reset_pids`、`Init` |
| `dial_stall_since_ms_` | — | `Stop`、`update_dial_recovery` |
| `dial_stall_start_angle_deg_` | — | `Stop`、`update_dial_recovery` |
| `fric_left_pid_` | — | `publish_control`、`publish_stop`、`reset_pids`、`Init` |
| `fric_right_pid_` | — | `publish_control`、`publish_stop`、`reset_pids`、`Init` |
| `fric_third_pid_` | — | `publish_control`、`publish_stop`、`reset_pids`、`Init` |
| `heat_limiter_` | — | `update_heat_control`、`Init` |
| `heat_result_` | `GetVofaData` | `Update` |
| `last_dial_fb_online_` | — | `Update`、`Stop` |
| `last_dial_fire_allowed_` | — | `Update`、`update_dial_ref`、`reset_pids` |
| `last_scroll_active_` | `right_scroll_active` | `update_dial_ref`、`sync_dial_ref` |
| `last_vis_lock_ms_` | — | `update_vis_state`、`reset_vis_state` |
| `mode_` | `GetVofaData` | `Update`、`Stop` |
| `ref_synced_` | `update_dial_ref` | `Stop`、`sync_dial_ref` |
| `scroll_active_since_ms_` | — | `Update`、`update_dial_ref`、`Stop` |
| `vis_state_` | — | `update_vis_state`、`reset_vis_state` |

静态只读常量及直接使用者：

无独立 static constexpr 成员；配置来自既有配置头。

### 4.3 ChassisCtrl

定义：[CHASSIS/RtosTask/chassis_control.hpp](../CHASSIS/RtosTask/chassis_control.hpp)（接口/布局未改）；[入口、保护和生命周期](../CHASSIS/RtosTask/chassis_control.cpp)保留 15 个定义，[运动执行](../CHASSIS/RtosTask/chassis_control_motion.cpp)承载 12 个定义。原 701 行实现变为入口 284 行、运动执行 421 行，含复制到新单元的必要 include。

| 方法（定义起点） | 直接调用的同类方法 | 直接成员/状态访问 |
| --- | --- | --- |
| `ChassisCtrl` [8](../CHASSIS/RtosTask/chassis_control.cpp#L8) | `make_dynamics` | W `kinematics_`、`dynamics_` |
| `Init` [17](../CHASSIS/RtosTask/chassis_control.cpp#L17) | `power_control_config_valid`、`reset_control` | W `mode_fsm_`、`power_control_`、`power_strategy_`、`wheel_` |
| `Update` [54](../CHASSIS/RtosTask/chassis_control.cpp#L54) | `readInputs`、`select_mode`、`make_linear_planner_config`、`make_angular_planner_config`、`reset_control`、`stop_all`、`system_safe_for_output`、`run_motion_command` | R `power_output_allowed_`；W `planner_vx_`、`planner_vy_`、`planner_wz_`；RW `mode_fsm_` |
| `Stop` [89](../CHASSIS/RtosTask/chassis_control.cpp#L89) | `reset_control`、`stop_all` | W `mode_fsm_` |
| `readInputs` [100](../CHASSIS/RtosTask/chassis_control.cpp#L100) | `update_power_budget`、`read_wheel_feedback` | — |
| `read_wheel_feedback` [112](../CHASSIS/RtosTask/chassis_control.cpp#L112) | `feedback_hard_offline`、`reset_wheel_control` | RW `wheel_` |
| `run_motion_command` [13](../CHASSIS/RtosTask/chassis_control_motion.cpp#L13) | `apply_manual_translation`、`calculate_wheel_targets`、`calculate_feedforward`、`run_wheel_speed_control` | — |
| `apply_manual_translation` [47](../CHASSIS/RtosTask/chassis_control_motion.cpp#L47) | — | — |
| `calculate_wheel_targets` [85](../CHASSIS/RtosTask/chassis_control_motion.cpp#L85) | — | R `kinematics_`、`wheel_` |
| `calculate_feedforward` [134](../CHASSIS/RtosTask/chassis_control_motion.cpp#L134) | `force_ff_config_valid` | R `kinematics_`；RW `dynamics_`、`planner_vx_`、`planner_vy_`、`planner_wz_` |
| `run_wheel_speed_control` [195](../CHASSIS/RtosTask/chassis_control_motion.cpp#L195) | `reset_wheel_control`、`torque_to_raw_unclamped`、`clamp_current` | R `power_strategy_`；RW `power_control_`、`wheel_` |
| `make_dynamics` [283](../CHASSIS/RtosTask/chassis_control_motion.cpp#L283) | — | — |
| `make_linear_planner_config` [308](../CHASSIS/RtosTask/chassis_control_motion.cpp#L308) | — | — |
| `make_angular_planner_config` [323](../CHASSIS/RtosTask/chassis_control_motion.cpp#L323) | — | — |
| `force_ff_config_valid` [337](../CHASSIS/RtosTask/chassis_control_motion.cpp#L337) | — | — |
| `power_control_config_valid` [372](../CHASSIS/RtosTask/chassis_control_motion.cpp#L372) | — | — |
| `update_power_budget` [133](../CHASSIS/RtosTask/chassis_control.cpp#L133) | — | W `power_output_allowed_`、`power_strategy_` |
| `torque_to_raw_unclamped` [392](../CHASSIS/RtosTask/chassis_control_motion.cpp#L392) | — | — |
| `remote_allows_enable` [150](../CHASSIS/RtosTask/chassis_control.cpp#L150) | — | — |
| `select_mode` [162](../CHASSIS/RtosTask/chassis_control.cpp#L162) | `remote_allows_enable` | — |
| `command_matches_mode` [193](../CHASSIS/RtosTask/chassis_control.cpp#L193) | — | — |
| `system_safe_for_output` [217](../CHASSIS/RtosTask/chassis_control.cpp#L217) | `remote_allows_enable`、`command_matches_mode` | — |
| `feedback_hard_offline` [233](../CHASSIS/RtosTask/chassis_control.cpp#L233) | — | — |
| `clamp_current` [412](../CHASSIS/RtosTask/chassis_control_motion.cpp#L412) | — | — |
| `reset_wheel_control` [247](../CHASSIS/RtosTask/chassis_control.cpp#L247) | — | W `wheel_` |
| `reset_control` [259](../CHASSIS/RtosTask/chassis_control.cpp#L259) | `reset_wheel_control` | W `planner_vx_`、`planner_vy_`、`planner_wz_`、`power_control_` |
| `stop_all` [274](../CHASSIS/RtosTask/chassis_control.cpp#L274) | `reset_wheel_control` | R `wheel_` |
| `mode` [37](../CHASSIS/RtosTask/chassis_control.hpp#L37) | — | R `mode_fsm_` |

顶层成员反向索引（不展开间接调用）：

| 成员/组 | 直接只读方法 | 直接写入或推进方法 |
| --- | --- | --- |
| `dynamics_` | — | `ChassisCtrl`、`calculate_feedforward` |
| `kinematics_` | `calculate_wheel_targets`、`calculate_feedforward` | `ChassisCtrl` |
| `mode_fsm_` | `mode` | `Init`、`Update`、`Stop` |
| `planner_vx_` | — | `Update`、`calculate_feedforward`、`reset_control` |
| `planner_vy_` | — | `Update`、`calculate_feedforward`、`reset_control` |
| `planner_wz_` | — | `Update`、`calculate_feedforward`、`reset_control` |
| `power_control_` | — | `Init`、`run_wheel_speed_control`、`reset_control` |
| `power_output_allowed_` | `Update` | `update_power_budget` |
| `power_strategy_` | `run_wheel_speed_control` | `Init`、`update_power_budget` |
| `wheel_` | `calculate_wheel_targets`、`stop_all` | `Init`、`read_wheel_feedback`、`run_wheel_speed_control`、`reset_wheel_control` |

静态只读常量及直接使用者：

| 常量 | 直接读取方法 |
| --- | --- |
| `WHEEL_COUNT` | `Init`、`read_wheel_feedback`、`run_motion_command`、`calculate_wheel_targets`、`calculate_feedforward`、`run_wheel_speed_control`、`make_dynamics`、`reset_wheel_control`、`reset_control`、`stop_all` |
| `DT_SEC` | `calculate_feedforward`、`run_wheel_speed_control` |
| `WHEEL_PID_DEFAULT` | `Init` |

### 4.4 ChassisCmd

定义：[CHASSIS/RtosTask/chassis_command.hpp](../CHASSIS/RtosTask/chassis_command.hpp)、[实现](../CHASSIS/RtosTask/chassis_command.cpp)。

| 方法（定义起点） | 直接调用的同类方法 | 直接成员/状态访问 |
| --- | --- | --- |
| `ChassisCmd` [35](../CHASSIS/RtosTask/chassis_command.cpp#L35) | — | — |
| `Init` [41](../CHASSIS/RtosTask/chassis_command.cpp#L41) | `make_stop` | W `follow_pid_` |
| `Update` [59](../CHASSIS/RtosTask/chassis_command.cpp#L59) | `readInputs`、`remote_connected`、`make_stop`、`select`、`update_match_task`、`apply_manual_command` | R `match_task_`、`task_changed_ms_`；W `follow_pid_` |
| `apply_manual_command` [122](../CHASSIS/RtosTask/chassis_command.cpp#L122) | `shooter_owns_scroll`、`follow_selected` | W `follow_pid_` |
| `update_match_task` [167](../CHASSIS/RtosTask/chassis_command.cpp#L167) | — | RW `match_started_ms_`、`match_task_`、`task_changed_ms_` |
| `Stop` [212](../CHASSIS/RtosTask/chassis_command.cpp#L212) | `make_stop` | W `follow_pid_` |
| `readInputs` [222](../CHASSIS/RtosTask/chassis_command.cpp#L222) | — | — |
| `remote_connected` [236](../CHASSIS/RtosTask/chassis_command.cpp#L236) | — | — |
| `remote_allows_enable` [246](../CHASSIS/RtosTask/chassis_command.cpp#L246) | `remote_connected` | — |
| `auto_selected` [258](../CHASSIS/RtosTask/chassis_command.cpp#L258) | `remote_allows_enable` | — |
| `follow_selected` [270](../CHASSIS/RtosTask/chassis_command.cpp#L270) | `remote_allows_enable` | — |
| `shooter_owns_scroll` [286](../CHASSIS/RtosTask/chassis_command.cpp#L286) | `remote_allows_enable` | — |
| `select` [297](../CHASSIS/RtosTask/chassis_command.cpp#L297) | `remote_allows_enable`、`auto_selected` | — |
| `make_stop` [316](../CHASSIS/RtosTask/chassis_command.cpp#L316) | — | — |

顶层成员反向索引（不展开间接调用）：

| 成员/组 | 直接只读方法 | 直接写入或推进方法 |
| --- | --- | --- |
| `follow_pid_` | — | `Init`、`Update`、`apply_manual_command`、`Stop` |
| `match_started_ms_` | — | `update_match_task` |
| `match_task_` | `Update` | `update_match_task` |
| `task_changed_ms_` | `Update` | `update_match_task` |

静态只读常量及直接使用者：

| 常量 | 直接读取方法 |
| --- | --- |
| `DT_SEC` | `apply_manual_command` |

### 4.5 ChassisOdom

定义：[CHASSIS/RtosTask/chassis_odometry.hpp](../CHASSIS/RtosTask/chassis_odometry.hpp)、[实现](../CHASSIS/RtosTask/chassis_odometry.cpp)。

| 方法（定义起点） | 直接调用的同类方法 | 直接成员/状态访问 |
| --- | --- | --- |
| `ChassisOdom` [13](../CHASSIS/RtosTask/chassis_odometry.cpp#L13) | — | W `kinematics_` |
| `Init` [21](../CHASSIS/RtosTask/chassis_odometry.cpp#L21) | — | W `last_update_ms_`、`ready_`、`state_`、`stationary_lock_`、`wheel_sub_` |
| `Update` [39](../CHASSIS/RtosTask/chassis_odometry.cpp#L39) | `readInputs`、`apply_stationary_gate`、`wrap_angle`、`publish` | R `kinematics_`；W `stationary_lock_`；RW `ready_`、`state_` |
| `Stop` [146](../CHASSIS/RtosTask/chassis_odometry.cpp#L146) | `publish` | W `state_` |
| `readInputs` [158](../CHASSIS/RtosTask/chassis_odometry.cpp#L158) | — | R `wheel_sub_`；RW `last_update_ms_` |
| `wrap_angle` [182](../CHASSIS/RtosTask/chassis_odometry.cpp#L182) | — | — |
| `apply_stationary_gate` [201](../CHASSIS/RtosTask/chassis_odometry.cpp#L201) | — | RW `stationary_lock_` |
| `publish` [234](../CHASSIS/RtosTask/chassis_odometry.cpp#L234) | — | RW `state_` |

顶层成员反向索引（不展开间接调用）：

| 成员/组 | 直接只读方法 | 直接写入或推进方法 |
| --- | --- | --- |
| `kinematics_` | `Update` | `ChassisOdom` |
| `last_update_ms_` | — | `Init`、`readInputs` |
| `ready_` | — | `Init`、`Update` |
| `state_` | — | `Init`、`Update`、`Stop`、`publish` |
| `stationary_lock_` | — | `Init`、`Update`、`apply_stationary_gate` |
| `wheel_sub_` | `readInputs` | `Init` |

静态只读常量及直接使用者：

| 常量 | 直接读取方法 |
| --- | --- |
| `WHEEL_COUNT` | `Init`、`Update`、`readInputs` |

## 5. 类外工具、符号和文件拆分的实际依赖

| 定义位置 | 工具/对象 | 依赖、状态或拆分约束 |
| --- | --- | --- |
| [gimbal_tuning.hpp](../GIMBAL/RtosTask/gimbal_tuning.hpp#L7)、[gimbal_control.cpp](../GIMBAL/RtosTask/gimbal_control.cpp#L20) | GimbalTransformTuning、volatile gimbal_tf_tuning、valid_tuning_value、read_tf_target_rad、两个 apply_tf_pid_config 重载 | 板内头提供 Watch 结构、extern 和取值助手声明。主文件定义 Watch 与取值助手；roll、publish_control 共享取值助手。变形辅助与 PID 配置重载留在主文件。 |
| gimbal_control.cpp:676–686 | plan_tf_axis | 修改传入轨迹，依赖 roll trajectory 配置；随变形捕获方法一起归属。 |
| gimbal_reference.cpp:376 | kVisionInitialAcquireMaxMs=300 | 编译期捕获最长时限；随视觉参考规划使用者移动，数值不变。 |
| gimbal_control.hpp 的 OnmiGimbalDetail | DT7_CH_*、clamp_by_abs_limit、shortest_setpoint_rad | 现有内联数值助手；前者用于 Update/反馈/参考/选择，后两者用于闭环、参考和输出。无新运行对象。 |
| shooter_control.cpp:10–26 | 三个 kDt7Ch 常量、dial_output_angle_deg、dial_output_speed_rpm | 无持久状态；拨盘反馈轴换算被 Update、参考/PID、恢复和诊断共用。若拆文件，用一个板内声明/定义，不复制公式，不添加新的控制类。 |
| chassis_command.cpp:7–29 | apply_remote_deadband | 仅读取 chassis_cfg 参数，对输入按原有死区重新缩放。 |
| chassis_kinematics_config.hpp | WHEEL_SIGN、make_kinematics_config | ChassisCtrl 与 ChassisOdom 共用几何/轮序；构造中读取，不能只改一端坐标或解算器。 |
| chassis_odometry.cpp:5–8 | PI | wrap_angle 使用的局部只读常量。 |
| 两板 control_task.cpp | 全局控制对象；云台另定义两个状态 Snapshot、VOFA volatile 与静态 DMA 缓冲 | 生命周期从静态初始化到任务运行，拆分时保持唯一定义；诊断和发送不新增任务。 |

库方法不属于上表“直接同类调用”。可沿第 2 节依赖表和具体实现查询：例如 update_control 会调用所拥有的 PID/observer/planner，AlignPath::advance 会推进 base/yaw/pitch 三个轨迹，AlignPath::done 查询三个 done；update_motor_feedback 写入通过引用传入的 MotorState。零成员访问不等于纯函数，可能读取全局配置、时钟或 Snapshot，也可能写入引用参数。

## 6. 保留与后续判断

文件组织可独立推进的核心是同一职责的方法归拢，同时显式说明共享状态；不能把“方法移入不同 cpp”描述成对象职责已解耦。最集中且值得先改善的是云台参考/变形/常规闭环的阅读路径；底盘已有指令/执行/估计三个对象，收益主要来自公式链路和中途输入可见性。

现有静态快照结构、板级库、算法及参数不因本地图改变。未见调用的私有方法、未消费的 alignment 或输入、未活动的数据声明只记录，删除必须另行确认。对调用顺序、短路、复位、时间、新鲜度或实际施加量反馈不能证明等价时，缩小批次并交人工确认。
