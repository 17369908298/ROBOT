# 双 Yaw V1.2 实验与验收

本文适用于 Hero_gimbal 和 tank_gimbal。两个工程分别核实机械接线、传感器方向、载荷和驱动版本。控制算法默认关闭新增反作用前馈，偏心模型仅用于离线分析。既有 VISION 全局 Small LQR+ESO、Base 反馈和 DOB，MANUAL 控制及 SENTRY 编码器扫描保持各自的任务入口。

## 机械与坐标记录

两套工程分别从本板 `user/core/Alg/Omni/dual_yaw_algorithm.hpp` 使用 `ALG::Omni::DualYawAlgorithm`。命令时效、报文、提交记录和遥测 CRC 归属 `shared/dual_yaw_transport.hpp`。封装前后验证见[算法归属和验证](ALGORITHM_ENCAPSULATION.md)。

复制 [机械记录表](mechanical.csv) 为实际批次文件。按 Pitch 角、零件布置和线束走向为每个不同构型单独记录质量、轴线的垂直距离、Small 轴至合成质心的距离及其平面方向。多组件合成时可先测各组件质量和相对 Small 轴的二维位置，分别对 X、Y 加权求和再除以总质量。保留测量原始记录、单位及不确定度。

| 项目 | 代码采用量 | 台架记录 |
| --- | --- | --- |
| Base 与 Small 角度 | 各自的 IMU yaw，rad，量值彼此独立，主控不通过两个 IMU 角之差构造 q | 待核实正向运动与 IMU 轴投影，分别记录上电零点 |
| Base 与 Small 角速度 | 两路各自的 gyro，现有配置用 Base 对应轴与 Small Z 轴。相减得到相对速度 rad/s | 待测静止偏差、单轴正反转的正负极性、共转时两轴速差 |
| Small 相对角 q | Small 编码器与本板零位的短弧差，rad | 待测机械零点、方向以及独立机械限位的余量 |
| 相对速度校验 | 同周期读取的两路 IMU 与编码器独立快照，接收时间筛选值是 30 ms、12 ms、5 rad/s | 待测真实采样偏斜、滤波滞后和噪声，再复查阈值是否适用 |
| Base 与 Small 提交时间 | 两总线驱动接受请求后的本地 HAL 毫秒 tick | 待测实际帧发送、电流环与力矩响应延迟和抖动 |

无法确认相对状态时走现有输出停止管道，正常工况中的机械边界禁止继续向外驱动，允许返回有效行程。变形流程仍用原编码器和独立安全门。视觉参考的回中权重保留原软区参数，Small 的全局参考通过当前可用相对行程限制。该控制层的命令约束应与独立机械限位一起实测。

机械筛查以 h=m·r·l、h/J_s、h/J_b、h·ω_b,max²/τ_s,scale 和全角度正定性汇总。构型明显变化时应分别筛查。此处速度项取全相位上界。

    python tools/dual_yaw_analysis.py screen path/to/mechanical.csv

## 力矩标定与实验有效性

复制 [标定记录表](calibration.csv)。使用独立切向力计和测过的有效力臂，分别记录正反方向多档力矩、重复编号和温度。符号采用统一的关节正向。记录 DM 的 MIT 标度针对电机轴还是关节轴，记录 GM6020 传动比、效率、原码范围、温度及斜率。原码的命令转换、独立力参考及驱动反馈分别存档。拟合截距用于检查偏置与未知静态作用，力矩控制采用独立核查后的比例。

    python tools/dual_yaw_analysis.py calibrate path/to/calibration.csv

从 [标定配置模板](calibration.json) 复制实测副本。Base 标度是 gamma_b。Small 标度为带符号的关节输出力矩每原始计数 N·m/raw。嵌入板级配置前独立确认驱动方向、传动、数据版本、延迟和前馈余量。单靠双轴动态数据不能确定两轴绝对力矩比例。

关闭前馈时，若已确认标定，DOB 仍使用相同的 Small 已知力矩和最近的有效 Base MIT 原码估计。前馈输出受独立开关、限幅、斜率与当前力矩余量限制。没有标定时维持原反馈与 DOB 控制结构，新增反作用力矩为零。运行前馈只支持配置的 0–3 ms 提交至实际力矩的近似延迟，时间跨度更大时保持关闭。0–3 ms 是现有发送历史和软件门支持的范围，真实延迟待测。

## 采集与导出

调试时显式选择 vofa_profile=5 后记录二进制字节流。采集完成后恢复所需的普通观察档位。GIMBAL 使用 UART8 115200，MC_02 使用非阻塞 RTT VOFA 通道 1。两板新档为 50 Hz，47 个 little-endian float32 加 4 字节 JustFloat 帧尾，共 192 字节。GIMBAL 8N1 名义约 96 kb/s。主机夹具验证数据长度和忙时丢帧，实际负载、时延和采样质量待测。

| 索引（从 0） | V1 数据 |
| --- | --- |
| 0–5 | 魔数 22012、版本 1、HAL tick 和序号的 16 位低/高分词 |
| 6–11 | Base/Small 各自角度和角速度，编码器相对角和速度 |
| 12–17 | Small IMU、Base IMU、Small 编码器、Base 电机反馈接收年龄，Base 和 Small 命令提交年龄 |
| 18–24 | Base MIT 实际提交 12 bit 力矩原码、Small 最终有符号原码、Base 和 Small 力矩反馈估计及反馈原码、模式 |
| 25–28 | 状态掩码、相对状态故障、Base 请求 Nm、Base 反作用前馈 Nm |
| 29–38 | Base/Small 采集端点累计 raw·ms、Base/Small 断点计数、epoch 的 16 位低/高分词 |
| 39–45 | Base 请求速度、Kp、Kd、位置，前馈请求开关，Base/Small 提交所消费的控制命令源年龄 |
| 46 | 前 46 个 float32 原始字节的 CRC32 低 24 位 |
| 帧尾 | 00 00 80 7f |

Base 原码字段指已提交的 12 bit MIT 力矩字段。位置、速度、Kp、Kd 为请求物理值。V1 可以用于纯力矩辨识和力矩通道诊断，完整 MIT 帧回放所需的其余原始位未包含。

状态掩码的 bit0/1 为 Base/Small 是否由驱动接受，bit2/3 为两路有效且新鲜，bit4/5 为相对状态与有限数校验，bit6 为 Base 控制请求允许，bit7/8 为 Base/Small 上限到达，bit9 为姿态故障。相对状态故障码依次为 0 有效、1 缺少、2 过期、3 偏斜、4 非有限、5 速度差超限。时间源为 HAL tick，输出 CSV 的 timestamp_us 由毫秒时钟展开后乘以 1000。传感器的实际时间戳尚未接入，精度为毫秒。

CAN 发送任务把已接受帧的最终原码、消费的命令发布时间、HAL 提交时间与状态一起发布。控制与 CAN 发送任务共享的各个快照仍由各自的 PRIMASK 临界区保证单通道完整。跨通道按采集端点补齐最近一次有效命令的名义保持区间，超过时效、提交失败、停止和 epoch 切换会切断积分连续性。总线接受仅表示入队，原码区间均用零阶保持估算。传感器状态端点使用约 50 Hz 接收近似，力矩冲量使用约 1 ms 的提交/保持近似。

    python tools/dual_yaw_analysis.py decode path/to/profile5.bin path/to/run.csv

解码器验证 CRC 并按魔数重同步，保留遥测缺帧和 MCU 命令间断。通用检查器可核对非回绕区间的 CSV 形式，双轴工具本身处理 32 位序号回绕。yaw_id 保留其既有单轴 Schema 6、16 float 和 4 字节帧尾，用作独立单轴实验资料。

## 参数辨识

每个连续采集单独建立一份 [实验元数据](experiment.json)。训练和独立留出使用不同实验编号，但要使用同一板、构型、固件和标定版本。标记 time_alignment_confirmed 前，记录时基、采样与接收延迟、执行器响应的检查结果和数据对齐依据。未确认的数据可用于质量诊断。Base 纯力矩辨识拒绝有效样本中的非零 MIT Kp/Kd，不能从扭矩域原码直接还原驱动内环总力矩。

    python tools/dual_yaw_analysis.py fit --training path/to/train.json --validation path/to/holdout.json --calibration path/to/calibration.json
    python tools/dual_yaw_analysis.py fit --training path/to/train.json --validation path/to/holdout.json --calibration path/to/calibration.json --friction --eccentric

默认模型估计 J_b、J_s，摩擦选项加入 B_q 和库仑摩擦。偏心选项通过分部积分拟合 h cosφ 和 h sinφ，无需差分 IMU 角速度。输出含力矩冲量残差 RMS、辨识矩阵条件数、参数物理性判断及近似 95% 区间半宽。近似区间基于普通最小二乘误差模型，重复实验、闭环相关性及独立对照仍需检查。动力学结果不会自动导入固件。

## 台架对照记录

| 试验 | 固定条件 | 记录 |
| --- | --- | --- |
| Phase 0 结构 | 各 Pitch 构型、安装和线束 | 质量、轴间距、质心、机械范围、偏心比及正定性 |
| Phase 1 符号与时间 | 各轴正反慢速与两轴共转，独立采样或时间参考 | 角度方向、速度方向与静止偏差、传感器接收时差 |
| Phase 2 标度 | 正反多档、重复和温度记录 | 标度、零偏、误差、提交至力矩响应延时和抖动 |
| Phase 3 A/B | 相同的标定、激励、反馈与 DOB 设定；只切换反作用前馈 | Base 角速度峰值/RMS、角度偏移、力矩输出及限幅、振荡和高频传递 |
| Phase 4 动力学 | 同一构型的训练和独立留出；不同构型单列 | 惯量、摩擦和偏心的参数区间、残差与重复性 |
| Phase 5 控制性能 | 固定硬件和标定，一次变更一组控制参数 | Small 全局跟随、ESO 抑扰、Base 角度保持及低频刚度、接管连续性 |

每次台架记录填实验编号、固件 SHA、启用的参数版本、基准及对照文件、机械构型、环境温度、原始记录和复测结论。先确认独立急停与限位。当前记录表留空等待实测。新增参数、实际标定和台架整定采用独立提交。
