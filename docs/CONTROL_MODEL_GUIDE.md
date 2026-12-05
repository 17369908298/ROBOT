# SENTRY 控制模型与人工维护指南

基线：`fbe222fd2022b95911e5f765cd27da241509f348`。本说明同步 B1 的底盘职责分文件、B2 的[云台参考生成单元](../GIMBAL/RtosTask/gimbal_reference.cpp)、B3 的[云台闭环实现](../GIMBAL/RtosTask/gimbal_loops.cpp)，以及 B7 的[云台板内状态声明](../GIMBAL/communication/control_status.hpp#L9-L43)。模型和参数沿用原实现。本说明从当前实现复述数学关系，用于人工追踪，不替换算法，不证明机械模型准确或闭环稳定。公式用精简符号表达；分支、异常、限幅及浮点求值顺序仍以所引源码为准。库文件均只读。

## 1. 先确定轴、单位和坐标

| 量/名称 | 当前代码实际含义 | 不可自行推断的部分 |
| --- | --- | --- |
| 底盘 `vx/vy/wz` | 机体平面两个分量 m/s、绕竖直方向角速度 rad/s；轮序 FL/FR/BL/BR | 机械“前/左”和正旋转方向需用安装记录确认，不能只凭右手系习惯重命名。 |
| `base_` / bigImu | CAN1 J6006 大 yaw 基座；UART6 IMU 的配置轴（当前 index 2） | IMU 安装、航向零位与地面坐标的物理方向待确认。它不是底盘四轮的 wz 状态。 |
| `yaw_` / mainImu | CAN2 GM6020 小 yaw；正常 yaw 用主 IMU angle_deg[2]/gyro_dps[2]；SENTRY 用编码器 | `gimbal_config.hpp` 中 Yaw 注释“大 yaw”与此不符；以实际 CAN/控制调用为准。 |
| `pitch_` | 正常控制角度来自主 IMU angle_deg[1]，角速度使用 gyro_dps[0]；变形用编码器 | 角度 index 1 与陀螺 index 0 并不一致，禁止未经安装/驱动核实改成同一 index。 |
| `roll_` | 编码器角 rad、速度 rad/s，经轨迹及阻抗控制发布 MIT 速度/阻尼/前馈 | 参考角 2.83/4.675 rad 是编码器系目标，不能直接作为地面 roll 角。 |
| `yaw_joint` | Gimbal 由 **base_fb** 生成的基座关节反馈，供底盘手动方向变换与跟随 | 不是 `yaw_.motor` 的小 yaw 相对角 q；两套零点不能互换。 |
| `q` | 小 yaw 编码器相对 `gimbal.yaw.encoder.zero_rad` 的折叠角 | 与 `yaw_.angle_rad - base_.angle_rad` 可能有安装/零点差；代码保留 alignment 状态但当前未见其 offset 控制消费。 |
| `heading` | bigImu 配置轴角度转 rad，加 heading_offset，折叠至 ±π | 不等于小 yaw 瞄准角，也不是由轮速积分出的角。 |
| 拨盘 | 位置 `total_angle_deg / external_reduction`；速度 `rotor_speed_radps * 60/(2π) / external_reduction` | reduction_ratio=10 用于每槽目标行程，external_reduction=1 用于反馈轴换算；不能重复除减速比。 |
| 摩擦轮 | 驱动转子 rpm；三目标分别 8000/-8000/8000 | 轮旋转方向来自安装映射，不将负目标改成绝对值闭环。 |
| 原始电流 raw | 协议/驱动命令计数，不是 A 或 N·m | 数值相同不代表不同电机同力矩；需各自电流标度和 Kt。 |

依据：两板 `can_send_task.cpp`，`GIMBAL/RtosTask/gimbal_loops.cpp:240–280,370–379`，`GIMBAL/RtosTask/gimbal_control.cpp:599–653,1271–1309`，`GIMBAL/RtosTask/gimbal_reference.cpp:266–334`，`GIMBAL/RtosTask/shooter_control.cpp:16–26`。IMU 通用快照保留 deg、deg/s、m/s²；控制入口按所用轴转为 rad/rad/s。

### 角度与时间约定

- `angle_error_rad(ref,fb)` 使用最短角差；不同辅助函数分别折叠到 ±π 或 0～2π，不统一替换。`shortest_setpoint_rad=fb+wrap(ref-fb)` 用于避免跨周跳变。
- 底盘/云台控制数学步长通常固定 0.001 s；Shooter 使用配置 dt_sec=0.001；里程计使用实际 HAL 间隔。任务抖动不会自动改成实际 dt。改变这一点属于算法行为变化。
- 以周期数 `stable_cycles=30` 确认的条件，不等同于不受调度影响的 30 ms。视觉 gate 的 hold 则按毫秒时间戳计时，两者不能统一。

## 2. 共用基础控制关系

### PID 与规划器

两板实际使用本板 `Alg/Omni/time_pid.hpp`。基本关系为 `e=ref-fb`，`I+=e*dt`，`D=(e-e_prev)/dt`（首次不求导），`u=Kp*e+Ki*I+Kd*D`，再执行既有输出限幅和 anti-windup。积分分离可暂停积分或清零；reset 清 I、上一误差和首次更新标志，**不重置配置或 ref 字段**。不能用库中另一个同名 PID 替换。

| 环路 | 误差单位 | 输出单位 | Kp / Ki / Kd 量纲；积分上限 |
| --- | --- | --- | --- |
| 底盘轮速 | rad/s | raw | raw·s/rad，raw/rad，raw·s²/rad；积分 rad |
| 底盘跟随角 | rad | rad/s | 1/s，1/s²，无量纲；积分 rad·s |
| 云台角度环 | rad | rad/s | 1/s，1/s²，无量纲；积分 rad·s |
| 云台速度环 | rad/s | N·m | N·m·s/rad，N·m/rad，N·m·s²/rad；积分 rad |
| 摩擦轮/拨盘速度 | rpm | raw | raw/rpm，raw/(rpm·s)，raw·s/rpm；积分 rpm·s |
| 拨盘角度 | deg | rpm | rpm/deg，rpm/(deg·s)，rpm·s/deg；积分 deg·s |

S 曲线速度规划器实际维护速度与加速度：按加/减速限值计算目标加速度，再按 `j_max*dt` 限制加速度变化，积分速度，并在越过目标时直接吸附目标/清加速度（`speed_planner.hpp:223–305`）。这是当前离散规划器，不是可随意替换为解析七段式 S 曲线的接口。底盘这组 planner 用于前馈估计；轮速闭环目标仍取 `calculate_wheel_targets`，不能宣称所有速度输出都已被该 S 曲线平滑。

## 3. 底盘模型与数据链

### 3.1 手动方向变换和跟随

指令层：`vx=max_speed*left_y`，`vy=-max_speed*left_x`，各轴先去死区和限幅。执行层重构归一化摇杆后调用 `calculate_translation_xy`。令 `theta=normalize(yaw_angle-yaw_zero+phi)`，`raw=(gain*joystick_y,-gain*joystick_x)`，则参考平移为 `R(theta+psi)*raw`；动态项为 `k=dynamic_k_base*abs(actual_wz)`，`v_out=v_ref+k*(v_ref-v_actual)`，最后限制平面速度。当前 dynamic_k_base=0，动态项不生效。按此表达式的量纲分析，为使 k 无量纲，dynamic_k_base 应对应 s/rad；源码未标此单位，实际整定解释待人工确认。

跟随辅助把 `yaw_zero-yaw_feedback` 按 `2*half_range` 折返后去死区，但调用是 `follow_pid.update(0,follow_error,dt)`，PID 内部误差因此为 `-follow_error`。维护时不能仅按外层变量名把符号改掉。实际零点 4.845 rad、sign=1、half_range=π/2（`chassis_command.cpp:122`、`control_math.hpp:72–130`）。

### 3.2 全向轮运动学

现役求解器是 `OmniSolver`，不是同头内其他车型。定义轮安装方位 `a_i`、驱动方向 `d_i`、底盘半径 R、轮半径 r，则代码逆解轮速为：

`omega_i = [cos(d_i)*vx + sin(d_i)*vy + R*sin(a_i-d_i)*wz] / r`。

库接口以 rpm 输出/输入，应用用 `2π/60` 转 rad/s。反馈另乘 `WHEEL_SIGN[i]`，当前全为 -1；求解器自身 direction 参数为全 +1。当前几何 r=0.06 m、R=0.275 m，轮序由 `chassis_kinematics_config.hpp` 给定。轮速上限 420 rpm；离线轮目标先置零，再按剩余目标峰值等比例缩放轮速与对应机体量。极大有限输入另有避免溢出的分支，文件整理保持原式。

现有正解按当前对称布局采用固定求和权重：`vx=(r/2)*sum(omega_i*cos(d_i))`、`vy=(r/2)*sum(omega_i*sin(d_i))`、`wz=(r/(4R))*sum(omega_i*sin(a_i-d_i))`。改变安装几何后，不能假设它自动成为任意几何的最小二乘逆矩阵。（`kinematics_solvers.hpp:71–145`）

### 3.3 前馈、力矩与功率

令 Jacobian 第 i 行为 `J_i=[cos(d_i),sin(d_i),R*sin(a_i-d_i)]`，库的分配为 `tau=r*J*(J^T*J)^-1*[Fx,Fy,Mz]^T`，奇异时标记分配无效。应用分两次调用：

- 惯性项：`Fx=m*ax`、`Fy=m*ay`、`Mz=Iz*alpha`，并加轮等效惯量 `Jwheel*wheel_alpha`。
- 转动平移项：同时存在平移和转动请求时 `Fx=-m*wz_planned*vy_planned`、`Fy=m*wz_planned*vx_planned`；再加 `b*omega+Tc*tanh(omega/smooth)` 摩擦项。
- 惯性保护：力矩与速度误差同号且非零才乘 `min(abs(error)/fade_error,1)`，否则为零。**当前配置注释的“误差增大时衰减”与实际函数相反**；本说明记录实际值，不据此改公式。是否改注释或算法需分别确认。

应用把轮端力矩用 `raw=tau/Kt * raw_max/I_max` 转换，Kt=0.24628237 N·m/A、Imax=20 A、rawmax=16384。轮速 PID 与前馈先按轮符号合成、限幅，再转换为功率输入电流；该路径包含 trunc、round，不能交换量化和限幅顺序。

六项单电机模型为 `P=c0+c1*I+c2*abs(omega_rotor)+c3*I*omega_rotor+c4*I²+c5*omega_rotor²`（一次速度项受 absolute_speed_loss 控制）。系数的量纲依次为 W、W/A、W/(rad/s)、W/(A·rad/s)、W/A²、W/(rad/s)²。功率库选公共电流缩放 eta，并核查量化后的总功率、valid/feasible；不能简单视为固定线性降额。裁判策略检查各类计数的更新时间，预算由有效功率上限减裕量、低缓冲迟滞/比例、失效回退和输出禁用分支决定。

来源：`chassis_control_motion.cpp:85–301,392–405`、`chassis_control.cpp:133–143`；`chassis_kinematics.hpp:162–276`、`chassis_ff.hpp`、`power_control.hpp:18,134,170,275,454`（均为只读依据）。质量 16 kg、Iz=0.43 kg·m²、Jwheel=0.002 kg·m²、六项功率系数的实验来源待人工确认。当前摩擦两系数为 0，不能据此判定物理摩擦不存在。

### 3.4 里程计

四轮全新鲜才正解，随后有限值/速度上限、死区和静止迟滞。外部 heading 有效且无跳变、积分 dt 合法、此前已初始化、运动学有效且未被静止门抑制时：

`x+= (vx*cos(yaw_mid)-vy*sin(yaw_mid))*dt`；`y+=(vx*sin(yaw_mid)+vy*cos(yaw_mid))*dt`。

`yaw_mid=wrap(yaw_old+0.5*wrap(yaw_new-yaw_old))` 用于正常相邻航向更新；heading 跳变时更新朝向但本轮不积分。Stop 清机体速度并发布，保留累计位姿；Init 才清完整状态。该估计不是含滑移观测的融合定位器，轮滑和外部航向不同步的误差仍需人工评估（`chassis_odometry.cpp:21–175,201–241`）。

## 4. 云台模型与模式差异

### 4.1 参考与常规闭环

手动 yaw/pitch 参考以摇杆角速度乘固定 dt 积分，并使用当前编码器相对角限制机械行程；VISION 使用传入的绝对 yaw、pitch 角与 yaw 速度/加速度；SENTRY 用 `center+amplitude*sin(2π*f*elapsed)`，限于配置区间。三种模式之间参考 blend 使用 alpha=clip(elapsed/blend_ms,0,1)，yaw 用最短角差插值。STOP、ARMING 的处理与闭环有效性分支保持独立。

大 yaw：手动基座速度由小 yaw 偏差去死区乘 q_kp 后规划；SENTRY 使用固定巡航速度；VISION 先计算 q 预测、趋势和居中速度，经既有 planner/角度保持器更新参考。VISION 的 `q_pred=q_request+omega_ref*T+0.5*alpha_ref*T²`；居中权重在 soft_start/full 之间用 `x²(3-2x)`。趋势状态满足离散二阶关系 `acc=wn²*angle_error-2*zeta*wn*speed` 后限幅积分。角度保持器还有锚点、运动权重与积分释放状态，不能用这一段二阶式替代整体参考算法。（`gimbal_reference.cpp:53–371,380–544`，库 `vision_base_angle_hold.hpp`）

正常小 yaw/pitch 的参考和反馈用 IMU；巡逻 yaw 改用编码器，pitch 由 use_imu_fb 选择。普通 yaw 为角度→速度→力矩串级 PID，VISION 才走下述自动控制器。pitch 角度环输出速度，通过电机 MIT Kd 闭合速度关系，另加 `gravity=k*cos(angle+offset)`。变形时改用编码器角度，不能把各模式反馈源统一。

### 4.2 小 yaw VISION 自动控制

代码所用名义单轴模型可写作 `J*theta_ddot+B*theta_dot=tau+d`。当前 J=0.012706 kg·m²、B=0.00749 N·m·s/rad。它是算法中的名义模型，负载、姿态和真实闭环适用范围待确认。

按 `yaw_auto_lqr_eso_ctrl.hpp:234–334`，这里误差定义为 **反馈减参考**，并带既有 deadband：

`tau_ff=ff_gain*(J*alpha_ref+B*omega_ref+Coulomb(omega_ref))`；

`tau_lqr=tau_ff-k_theta*e_theta-k_omega*e_omega-k_i*integral(e_theta*dt)`。

Coulomb 对参考速度先去 reference_speed_deadband，再以 Tc*tanh(effective_speed/smooth) 计算。ESO 使用上一轮实际施加的命令；令 e=theta_meas-z1，b0=1/J，beta=(3*w0,3*w0²,w0³)，则：

`z1_dot=z2+beta1*e`；`z2_dot=-(B/J)*z2+b0*tau_applied+z3+beta2*e`；`z3_dot=beta3*e`。

扰动补偿为 `clip(-gain*z3/b0,limit)`，还有速度/加速度门；偏置积分使用 `tau_without_bias-filtered_measured_torque`；最终执行软/硬限幅及力矩变化率限制，再转原始电流。`publish_control` 把量化后的实际命令转回力矩，写入 auto_ctrl，不能改成回写未限幅浮点目标。

当前 k_theta=13.70298 N·m/rad、k_omega=0.90 N·m·s/rad、k_i=2.5 N·m/(rad·s)；ESO带宽 60 rad/s，Kt=0.741 N·m/A，电流 ±3 A 对应 ±16384。**这些值不等同于已验证的最优设计或标定结果。** 库内 `YAW_Auto_Controller-main/yaw_auto_lqr_tune.m:38–54` 使用 J=0.039、B=0.30、K=(12,3.4)、Q=diag(330,10)、R=1，与现配置不同；其示例和配套说明不能直接认证当前参数。当前 Q/R、辨识原始数据、拟合工况、滤波/时延及人工调参版本待确认。

### 4.3 双 yaw 反作用与大 yaw 扰动

相对速度首先为两 IMU 陀螺之差；reaction_ff 的目标可概括为 `comp_gain*tau_small + inertia_gain*J_coupled*filtered_relative_accel`，随后限幅、低通、变化率限制。代码在 VISION/SENTRY 启用，其他模式复位。补偿符号由现实现决定，不能凭“反作用”一词整体取负。（`dual_yaw_control.hpp:593–715`）

大 yaw 扰动观测使用速度误差及名义惯量/阻尼推进，输出 `-comp_gain*estimated_disturbance`；调用时 known_dist 为反作用量的负值，先前基座 PID/反作用已各有位置。两种补偿不是可合并的同一个“扰动项”。其增益、耦合惯量、滤波带宽和极性依据待确认。（`gimbal_loops.cpp:175–208`，`dual_yaw_control.hpp:507–580`）

### 4.4 roll 阻抗与变形

roll 轨迹输出位置/速度/加速度。阻抗合成包括 `K*angle_error(ref,encoder)`、重力 `G*cos(angle+offset)`、惯性项、扰动补偿和固定偏置；阻尼项为 `D*(ref_speed-feedback_speed)`。库先限制总力矩，再扣回阻尼得到 MIT 前馈，驱动负责速度阻尼部分，所以不能再次把完整阻尼力矩重复加到 FF。正常姿态下还有刚度恢复斜率及观测器历史。（`roll_control.hpp:245–315`）

变形并非一个统一位置 PID：base 角度 PID→MIT 速度/Kd；小 yaw 编码器角度 PID→速度 PID→电流；pitch 编码器角度 PID→MIT 速度/Kd+重力；roll 按既有轨迹/阻抗执行。到位要求轨迹、角误差、速度以及稳定计数，阶段超时 3000 ms 进入故障。手动正常恢复与导航正常恢复的到位判据不同，机械路径和保护不可在“归一接口”时消除。（`gimbal_control.cpp:724–1143`）

## 5. 发射模型、许可与生命周期

每轮拨盘参考增量为 `direction*(360*reduction_ratio/gear_count)*fire_rate_hz*dt`，实际从 ref 中减去。当前 reduction=10、gear_count=9、dt=0.001，手动 10 Hz、视觉 15 Hz；“Hz”是请求发弹率，不是电机 rpm。位置 PID 输出 rpm，再经速度 PID 输出 raw（`shooter_control.cpp:137–269,342–346`）。

允许发射需综合摩擦轮就绪、反馈、视觉请求/锁定及位置门资格、大 yaw 速度迟滞和可选热量；不是一个总 enable 能替代的条件。大 yaw 达到 1.2 rad/s 关闭门，降到 1.0 rad/s 及以下持续 60 ms 才放行，区间内保留原状态。VISION 撤销发射会同步当前拨盘角并在边沿复位 PID，避免恢复后补走旧目标。

默认关闭的热量模块仍有现存计算：电流检测窗口是 `sum(max(abs(I_left)+abs(I_right)-noise,0))`，**没有乘 dt**，阈值不能当 A·s；检测发弹给估计热量加 per_shot，再按 cooling_rate*dt 冷却；裁判数据有效时采用外部热量并同步本地估计。余量高于 free_margin 使用请求射速，低于 stop_margin 禁发，中间按请求率与 `cooling_rate/per_shot` 加权并限幅。默认 heat.enabled=false，属于现状，不在本轮启用。

默认 recovery.enabled=false。现存恢复按误差、转速、电流和持续进展检测堵转，然后 REVERSE→SETTLE→REINIT→WAIT_FEEDBACK→NORMAL；等待超时进入 BACKOFF 重试。REINIT→WAIT_FEEDBACK 实际写入发生在输出发布路径，更新函数的第二个 float 形参当前未用。Stop、零输出、摩擦轮制动及恢复覆盖不是等价路径，不合并。

Init 设置 PID/热量配置并复位热量估计；Stop 复位许可/参考/恢复的指定字段但不等同于重新 Init；热量历史不应因模式切换随意清空。具体成员关系见[职责地图](CONTROL_RESPONSIBILITY_MAP.md)。

## 6. 待人工确认清单

### 参数的使用和生效位置

| 参数族 | 使用/生效位置 | 人工维护边界 |
| --- | --- | --- |
| 底盘几何、轮符号、Kt | 几何在构造 solver/dynamics 时使用；方向、换算还在控制/里程计计算中使用 | 编译期配置；同板指令/执行/估计要一起核对，但本轮不改值。 |
| 轮速 PID、功率策略配置 | 轮 PID 与 referee 策略由 ChassisCtrl::Init 装载；前馈、功率模型和预算在既有计算处使用 | 不把重建配置当普通 reset，不让 PID 运行期丢历史。 |
| 云台常规 PID、LQR/ESO、planner/hold/gate | configure_gimbal_ctrls/Init 装载；常量限制和模式阈值还在各计算点消费 | 配置生效和算法状态复位是两件事；修改参数需要重新构建，不凭 Watch 同名字段认定可在线改。 |
| 云台固定安全上限/时效 | [gimbal_control.hpp:56–66](../GIMBAL/RtosTask/gimbal_control.hpp#L56-L66) 的 SAFETY_*：yaw ±0.481799388 rad、pitch ±0.436332313 rad，遥控/电机 300 ms、IMU 200 ms、视觉 100 ms 等 | 独立保护，不迁到在线可写结构。算法参考限幅、反馈资格与物理机械限位不可混同。 |
| Watch PID/roll/MIT | update_tf_tuning、update_roll_control、publish_control 在原分支逐字段读取 | volatile 不提供整组调参事务；保持读取条件与时点，不能全周期统一缓存。 |
| Watch 变形目标 | capture_tf_refs 在进入动作时读取并锁存；正常恢复目标有自己的配置/测量来源 | 动作中修改 Watch target 不等于立即重规划；不能改变进入/恢复的捕获规则。 |
| 发射 PID、热量检测配置 | Shooter::Init 装载；许可阈值、请求率、超时按现有流程使用 | 当前 heat/recovery 开关为 false，变更开关属功能/参数变化，需要单独批准。 |
| VOFA enable/profile | 两个 Update 之后从 volatile 读取，周期门使用任务提前采集的 now | 保留热更新、采样档位和 DMA 静态缓冲寿命，不与配置常量统一。 |

### 来源与标定缺口

| 编号 | 需要补充的事实 | 现有线索与本轮结论 |
| --- | --- | --- |
| M1 | 机体 X/Y 正向、正旋转方向、轮序/电机 ID、安装角与 sign 的实物记录 | 有完整源码映射，缺少与当前装配版绑定的签收。 |
| M2 | 两 IMU 轴映射、欧拉/陀螺轴定义、零位和时间关系 | 可追踪 UART6/7 及数组 index；不能据欧拉和陀螺 index 差异自行修复。 |
| M3 | 三套 yaw 零点含义：小 yaw 5.235、底盘手动/导航基座 4.845、变形目标基座 4.848 rad | 它们处于不同轴/用途，不因数值相近合并。安装/标定版本待确认。 |
| M4 | m、Iz、轮惯量、Kt、功率六项系数的试验数据、拟合脚本/误差及适用范围 | 代码可定位全部系数；未建立当前配置到原始实验的一一对应。 |
| M5 | 当前自动控制 J/B/摩擦模型、LQR Q/R 与增益生成、Ki/ESO/偏置人工整定记录 | `yaw_id/README.md` 和 `yaw_id/tools/identify_yaw_6020.m` 提供 GM6020 辨识路径；不能证明本机现值来自某次有效试验。库内整定脚本数值不同。 |
| M6 | roll/pitch 重力相位、刚度/阻尼、机械行程、安全裕度和姿态载荷 | 有公式及默认值，无足够证据宣称全姿态稳定/无碰撞。只形成维护问题清单，本轮不做设备操作。 |
| M7 | 视觉角度全局坐标定义、符号和 reference 生成时延；视觉捕获/失锁/开火阈值整定 | 有协议单位和实现门槛；与上位机版本、传感器坐标的一致性待维护者确认。 |
| M8 | 热量检测阈值与物理发弹记录、摩擦轮就绪阈值、拨盘传动及堵转各阈值 | 默认关闭部分必须标记；不以旁路结果证明启用后正确。 |
| M9 | 任务抖动/耗时、CAN/UART 负载、栈高水位和失效响应 | 第一阶段只提供软件轨迹和含 Unknown 项的链接器栈估计；不能替代实时性测量。 |

以上确认项不要求在纯文件组织批次中修改参数。涉及改变模型、符号、超时、保护或运行节拍时，另立行为变更方案。

## 7. 人工维护操作顺序

1. 从任务入口找到该板 Update，先定位模式/保护和使用的反馈轴，再沿职责地图找到公式及状态组。
2. 区分指令、规划参考、测量、实际发布量和回写历史。对照数据合同找采样点，检查是否与同周期资格绑定。
3. 修改任何参数前记录名称、旧值、单位、使用模式、初始化/周期读取/进入时锁存、生效配置和来源；来源未知保持待确认，不据公式自动整定。
4. 查看该状态何时 Init、模式切换、Stop、故障或恢复，确认是否保留热量、扫描相位、旧参考或观察器状态。不能以统一 reset 方法代替具体恢复合同。
5. 按[批次表](PHASE2_MAINTAINABILITY_REVIEW.md#4-待批准的独立批次)选择最小验收集；保留原期望，不做无关全量回归。记录本批结果，和第一阶段证据分开。
