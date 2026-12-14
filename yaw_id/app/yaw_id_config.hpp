#pragma once
#include <cstdint>
#include "app/omni_reference_config.hpp"
#include "user/core/Alg/Omni/roll_control.hpp"

// 所有物理量统一使用国际单位：角度 rad、角速度 rad/s、角加速度 rad/s^2、力矩 N·m、时间 s。
// 修改本文件任意参数后必须重新编译并烧录固件。
namespace YawId::Config {

// ==================== 控制节拍与 USB CDC 遥测配置 ====================
inline constexpr unsigned control_hz = 1000;                                // 控制任务运行频率（Hz），与 TIM6 1 ms 中断严格一致
inline constexpr unsigned telemetry_divider = 1;                            // 遥测分频系数（1 = 1000 Hz 全速无抽样发送）
inline constexpr unsigned vofa_channels = 16;                               // VOFA+ JustFloat 通道数（Schema 6 固定为 16 路 float32）
inline constexpr unsigned vofa_schema = 6;                                  // 遥测协议版本号（固定为 6，供离线解码与 MATLAB 校验防混用）
inline constexpr unsigned telemetry_frame_bytes = vofa_channels * 4U + 4U;  // 单帧总字节数（16*4 B 载荷 + 4 B JustFloat 帧尾 = 68 B，避开 USB FS 64 B ZLP）
inline constexpr unsigned usb_batch_max_frames = 15U;                       // 单次 USB CDC 批量发送最大帧数（15*68 = 1020 B，1..15 帧均非 64 B 整数倍）
inline constexpr unsigned telemetry_ring_capacity = 128U;                   // 遥测环形缓冲区容量（帧数，须为 2 的幂；1 kHz 下提供 128 ms 突发抗抖余量）

// ==================== GM6020 小 Yaw 电机标度与安全保护 ====================
inline constexpr std::uint16_t yaw_feedback_id = 0x206;                     // 小 Yaw GM6020 CAN2 反馈帧 ID（对应电机 ID 2，电流控制组 0x1FE 第 2 槽）
static_assert(yaw_feedback_id >= 0x205 && yaw_feedback_id <= 0x208,
              "This current group 0x1FE supports GM6020 IDs 1..4 / feedback 0x205..0x208");
inline constexpr float torque_constant = .741f;                             // GM6020 名义转矩常数 Kt（N·m/A，仅作名义指令域力矩换算）
inline constexpr float current_max_a = 3.0f;                                // GM6020 电流控制协议满量程（A，对应原始指令 ±16384）
inline constexpr float torque_limit_nm = 2.2f;                              // 总输出力矩硬限幅（N·m），不可超过 Kt * current_max_a（2.223 N·m）
inline constexpr float torque_slew_nm_s = 160.0f;                           // 力矩指令变化率上限（N·m/s），防止指令阶跃过猛冲击机构
inline constexpr float soft_kp = 1.0f;                                      // 辨识与制动时的软回中位置刚度 Kp（N·m/rad），防止转轴漂移撞限位
inline constexpr float soft_kd = .35f;                                      // 辨识与制动时的软回中速度阻尼 Kd（N·m·s/rad）
inline constexpr float soft_limit_nm = 1.8f;                                // 软 PD 回中分量最大输出力矩（N·m）
inline constexpr float hard_angle_rad = .45f;                               // 相对起点角的硬行程停机阈值（rad，约 25.8°），必须小于机械实际剩余行程
inline constexpr float hard_speed_rad_s = 30.0f;                            // 超速硬停机阈值（rad/s），超限立即故障锁定
inline constexpr float governor_start_rad = .34f;                           // 预测行程限制器起效角（rad），预测角度超过此值开始衰减向外力矩
inline constexpr float governor_stop_rad = .42f;                            // 预测行程限制器全衰减角（rad），预测角度达此值向外力矩削减至 0
inline constexpr float governor_prediction_s = .10f;                        // 行程预测前瞻时间（s），预测角 = |相对角 + 角速度 * 前瞻时间|

// ==================== 传感器轴向、符号与超时看门狗 ====================
inline constexpr float imu_yaw_sign = 1.0f;                                 // HI12 IMU Yaw 方向符号（+1 或 -1），需与正电流加速方向同号
inline constexpr float motor_encoder_sign = 1.0f;                           // GM6020 编码器角度/速度方向符号（+1 或 -1），需与 IMU Yaw 同号
inline constexpr unsigned imu_yaw_axis = 2;                                 // HI12 IMU 用作 Yaw 的轴索引（0=X/Roll, 1=Y/Pitch, 2=Z/Yaw）
inline constexpr unsigned sensor_timeout_ms = 50;                           // GM6020 CAN 与 HI12 IMU 反馈最大允许龄期（ms），超时触发故障
inline constexpr unsigned remote_timeout_ms = 100;                          // DT7 遥控器离线判定超时（ms），超时立即解除使能归零
inline constexpr unsigned watchdog_us = 8000;                               // TIM6 硬件看门狗超时阈值（us），控制任务超过 8 ms 未完成则强制急停
inline constexpr unsigned roll_feedback_timeout_ms = 300;                   // Roll/Pitch 辅助电机 CAN1 反馈最大允许龄期（ms）
inline constexpr float startup_settle_s = .3f;                              // Roll 到位稳定后的启动等待时间（s），确认静止后再记录中心角开跑
inline constexpr float preparing_timeout_s = 20.0f;                         // 准备阶段（等待 Roll 到位等条件）最长等待时间（s），超时故障锁定

// ==================== 四步辨识实验模式选择（SOP V3.0） ====================
//   实验 0：Mode::SlowSweep (5)         - 慢速双向扫角（核查零偏、弹性回复刚度 K、陀螺/编码器比值）
//   实验 1：Mode::ConstSpeedScan (6)    - 多速度匀速往返（解耦黏性阻尼 B 与库仑摩擦 Fc）
//   实验 2：Mode::InverseRepeatPrbs (3) - 7 级反码重复零直流 PRBS（专攻惯量 J 与宽频 + 板端 prbs_isid 快检）
//   实验 3：Mode::SteppedSine (4)       - 0.5..10 Hz 分段稳态正弦（仅作独立频域验证集）
enum class Mode : unsigned {
    Sine = 1,               // 单频正弦力矩激励（调试/排查用）
    Chirp = 2,              // 扫频力矩激励（调试/排查用）
    InverseRepeatPrbs = 3,  // 实验 2：7 级反码重复零直流 PRBS（默认模式）
    SteppedSine = 4,        // 实验 3：优化分段稳态正弦（独立频域验证集）
    SlowSweep = 5,          // 实验 0：慢速双向扫角（上机首测必跑）
    ConstSpeedScan = 6      // 实验 1：多速度匀速扫描（摩擦/阻尼解耦）
};
inline constexpr Mode mode = Mode::InverseRepeatPrbs;                       // 当前编译启用的辨识模式（按实验 0 -> 1 -> 2 -> 3 依次切换编译）

// ==================== 实验 2：7 级反码重复 PRBS 激励参数 ====================
// 多项式 x^7 + x^6 + 1，半周期 127 拍 + 取反 127 拍 = 254 拍精确零直流周期，防单向漂移
inline constexpr float prbs_window_s = 0.04f;                               // PRBS 单拍保持时间 / 同步 ISID 积分窗长（s）：0.04 s 标准档（20.32 s）或 0.02 s 宽带档（10.16 s）
inline constexpr unsigned prbs_half_clocks = 127U;                          // 7 级 m 序列半周期拍数（固定 127，反码重复后完整周期为 254 拍）
inline constexpr unsigned prbs_cycles = 2U;                                 // 单轮运行的完整反码重复周期数（默认 2 周期 = 508 拍）
inline constexpr unsigned prbs_ramp_clocks = 10U;                           // 起停线性渐入/渐出拍数（默认 10 拍 = 0.4 s，抑制起停冲击）
inline constexpr std::uint8_t prbs_seeds[3] = {0x7FU, 0x55U, 0x3AU};        // 3 组独立 LFSR 初始种子（非零 7 位值），对应 2 轮训练 + 1 轮留出验证
inline constexpr unsigned prbs_seed_index = 0U;                             // 当前轮次使用的种子索引（0、1、2 分别对应 3 轮独立 PRBS 实验）
inline constexpr float prbs_loop_reserve_nm = 0.60f;                        // 为闭环软 PD 预留的力矩余量（N·m），用于计算防饱和动态幅值预算
inline constexpr float prbs_amp_min_nm = 0.10f;                             // PRBS 动态幅值下限（N·m），保证足够激励信噪比
inline constexpr float prbs_amp_max_nm = 0.70f;                             // PRBS 动态幅值上限（N·m），控制饱和窗口占比 < 5%

// ==================== 实验 0：慢速双向扫角参数 ====================
inline constexpr float slow_sweep_hz = 0.15f;                               // 慢扫正弦频率（Hz），保持极低角加速度以突出弹性刚度 K 与静摩擦
inline constexpr float slow_sweep_amp_rad = 0.30f;                          // 慢扫位置幅值（rad），须小于 governor_start_rad
inline constexpr float slow_sweep_cycles = 3.0f;                            // 慢扫完整往返周期数（默认 3 周期约 20 s）
inline constexpr float slow_sweep_kp = 6.0f;                                // 慢扫闭环位置跟踪刚度 Kp（N·m/rad）
inline constexpr float slow_sweep_kd = 0.35f;                               // 慢扫闭环速度跟踪阻尼 Kd（N·m·s/rad）

// ==================== 实验 1：多速度匀速扫描参数 ====================
inline constexpr float speed_scan_rates[] = {0.3f, 0.6f, 1.2f, 2.0f, 3.0f}; // 正反向匀速目标档位数组（rad/s），覆盖低/中/高速以解耦 B 与 Fc
inline constexpr float speed_scan_travel_rad = 0.32f;                       // 匀速扫描单侧最大往返行程（rad），须小于 governor_start_rad
inline constexpr unsigned speed_scan_repeats = 4U;                          // 每个速度档位的正反往返次数（前 3 次训练，第 4 次留作独立验证）
inline constexpr float speed_scan_accel_rad_s2 = 25.0f;                     // 梯形速度规划加减速度（rad/s^2），确保高速档在有限行程内仍有匀速平台
inline constexpr float speed_scan_kp = 10.0f;                               // 匀速扫描闭环位置增益 Kp（N·m/rad）
inline constexpr float speed_scan_kd = 0.45f;                               // 匀速扫描闭环速度增益 Kd（N·m·s/rad）

// ==================== 实验 3：分段稳态正弦参数（独立频域验证集） ====================
inline constexpr float step_hz[] = {.5f, 1.f, 2.f, 3.f, 4.f, 6.f, 8.f, 10.f}; // 验证频点数组（Hz），聚焦 0.5–10 Hz 有效工作频带
inline constexpr float step_amplitude_scale[] = {.6f, 1.f};                   // 每个频点的激励幅值档位比例（检验幅值线性度）
inline constexpr float step_min_dwell_s = 4.0f;                               // 单档最短停留时长（s），高频时保证足够样本数
inline constexpr float step_min_cycles = 6.0f;                                // 单档最少完整周期数（低频时保证稳态周期数）
inline constexpr float step_fade_cycles = 1.f;                                // 每档首尾渐入/渐出周期数（零力矩平滑切换）
inline constexpr float amplitude_low_nm = .25f;                               // 最低频点处的包络基准幅值（N·m）
inline constexpr float amplitude_high_nm = 1.8f;                              // 达到 amplitude_full_hz 时的包络满幅值（N·m）
inline constexpr float amplitude_full_hz = 8.f;                               // 幅值包络线性拉满的拐点频率（Hz）

// ==================== 备用单频正弦 / Chirp 扫频参数 ====================
inline constexpr float sine_hz = 1.0f;                                      // 单频正弦模式激励频率（Hz）
inline constexpr float sine_amplitude_nm = .3f;                             // 单频正弦模式激励幅值（N·m）
inline constexpr float duration_s = 30.f;                                   // 单频正弦 / Chirp 模式总持续时长（s）
inline constexpr float ramp_s = 2.f;                                        // 单频正弦 / Chirp 首尾渐入/渐出时长（s）
inline constexpr float chirp_start_hz = .5f;                                // Chirp 起始频率（Hz），同时用作幅值包络起点频率
inline constexpr float chirp_end_hz = 10.f;                                 // Chirp 终止频率（Hz）
inline constexpr float chirp_exponent = 2.f;                                // Chirp 频率时间幂次（>1 在低频停留更久）

// ==================== 板端 prbs_isid 6 重质量门限（小 Yaw 物理量级） ====================
inline constexpr float isid_j_min_kg_m2 = 0.003f;                           // 惯量 J 合理下界（kg·m^2），低于此值拒发（fail_reason=3）
inline constexpr float isid_j_max_kg_m2 = 0.050f;                           // 惯量 J 合理上界（kg·m^2），高于此值拒发（fail_reason=3）
inline constexpr float isid_b_min_nm_s_rad = 0.001f;                        // 阻尼 B 合理下界（N·m·s/rad，强制正阻尼，否则 fail_reason=4）
inline constexpr float isid_b_max_nm_s_rad = 0.50f;                         // 阻尼 B 合理上界（N·m·s/rad，高于此值拒发）
inline constexpr float isid_coherence_min = 0.50f;                          // Stage 2 8 频点平均相干度最低门限（0..1，低于此值 fail_reason=5）
inline constexpr float isid_sat_frac_max = 0.05f;                           // 允许的最大饱和窗口比例（0.05 = 5%，超限 fail_reason=6）
inline constexpr unsigned isid_min_fit_windows = 100U;                      // Stage 3 求解所需的最少有效非饱和积分窗口数（不足 fail_reason=1）
inline constexpr float isid_vaf_min_percent = 80.0f;                        // Stage 3 三参模型最低方差解释率 VAF 门限（%，低于此值 fail_reason=2）
inline constexpr float isid_sign_eps_rad_s = 0.10f;                         // 四参参考解中库仑摩擦 tanh(omega/eps) 固定过零平滑速度（rad/s）

// ==================== 辅助轴配置（Roll / Pitch / 大 Yaw） ====================
// 本地冻结快照，源自兄弟工程 SENTRY/GIMBAL/RtosTask/gimbal_config.hpp
inline constexpr const auto& omni = AppConfig::OnmiGimbal::gimbal;          // Omni 云台基准配置快照引用
inline constexpr bool roll_enabled = true;                                  // 是否启用 Roll J4310 水平保持（未装电机时须置 false 并机械固定）
inline constexpr bool pitch_enabled = true;                                 // 是否启用 Pitch J4310 手动调平保持（未装电机时须置 false 并机械固定）
inline constexpr bool wait_roll_settled = true;                             // 是否等待 Roll 到位稳定后再允许启动小 Yaw 激励
inline constexpr std::uint16_t roll_rx_id = 0x07;                           // Roll J4310 CAN1 反馈 ID
inline constexpr std::uint16_t roll_tx_id = 0x06;                           // Roll J4310 CAN1 MIT 控制发送 ID
inline constexpr std::uint16_t pitch_rx_id = 0x05;                          // Pitch J4310 CAN1 反馈 ID
inline constexpr std::uint16_t pitch_tx_id = 0x04;                          // Pitch J4310 CAN1 MIT 控制发送 ID
inline constexpr std::uint16_t big_yaw_tx_id = 0x02;                        // 大 Yaw J6006 CAN1 发送 ID（固件持续发失能 0xfd，实机仍须机械锁死）
inline constexpr float roll_target_rad = omni.roll.reference.normal_rad;    // Roll 常规水平保持目标角（rad，默认 2.98 rad）
inline constexpr ALG::Omni::RollImpedanceController::Config roll_controller = {
    omni.roll.impedance.stiffness_nm_per_rad,                               // Roll 阻抗控制位置刚度（N·m/rad）
    omni.roll.impedance.damping_nms_rad,                                    // Roll 阻抗控制阻尼（N·m·s/rad）
    omni.roll.impedance.transform_ratio,                                    // Roll 变形刚度缩放比例
    omni.roll.mit.speed_limit_radps,                                        // Roll MIT 速度上限（rad/s）
    omni.roll.mit.torque_limit_nm,                                          // Roll MIT 力矩上限（N·m）
    omni.roll.gravity.k_nm,                                                 // Roll 重力前馈幅值（N·m）
    omni.roll.gravity.offset_rad,                                           // Roll 重力前馈相位偏移（rad）
    omni.roll.mit.torque_offset_nm,                                         // Roll MIT 常量力矩偏置（N·m）
    omni.roll.trajectory.max_speed_radps,                                   // Roll S 曲线规划最大速度（rad/s）
    omni.roll.trajectory.max_accel_radps2,                                  // Roll S 曲线规划最大加速度（rad/s^2）
    omni.roll.trajectory.max_jerk_radps3                                    // Roll S 曲线规划最大加加速度（rad/s^3）
};

// Pitch 仅用于实验前手动调平（DT7 右摇杆 Y 轴）；正式采样前须调至 0 rad 水平并全程保持静止
inline constexpr float pitch_min_rad = -.187f;                              // Pitch 手动设定最小限位角（rad）
inline constexpr float pitch_max_rad = .678f;                               // Pitch 手动设定最大限位角（rad）
inline constexpr float pitch_manual_rate = .5f;                             // DT7 右 Y 调整 Pitch 目标角的最大速率（rad/s）
inline constexpr float pitch_kp = 20.f;                                     // Pitch 外环位置比例增益 Kp（(rad/s)/rad）
inline constexpr float pitch_kd = 1.6f;                                     // Pitch MIT 内部阻尼增益 Kd（N·m·s/rad）
inline constexpr float pitch_speed_limit = 10.f;                            // Pitch MIT 速度指令限幅（rad/s）
inline constexpr float pitch_torque_limit = 4.f;                            // Pitch 重力前馈力矩限幅（N·m）
inline constexpr float pitch_gravity_nm = 1.0f;                             // Pitch 重力余弦前馈幅值（N·m）
inline constexpr float pitch_gravity_offset_rad = 0.0f;                     // Pitch 重力余弦前馈相位偏移（rad）

// ==================== 编译期参数一致性静态断言 ====================
static_assert(control_hz == 1000 && telemetry_divider > 0, "TIM6 control period is 1 ms");
static_assert(vofa_channels == 16 && vofa_schema == 6, "USB CDC Schema 6 layout must agree");
static_assert(telemetry_frame_bytes == 68U && (telemetry_frame_bytes % 64U) != 0U,
              "Single USB CDC frame must not be a 64-byte ZLP multiple");
static_assert(usb_batch_max_frames >= 1U && usb_batch_max_frames <= 15U &&
                  usb_batch_max_frames * telemetry_frame_bytes < 2048U,
              "USB CDC batch (1..15 frames of 68 B) avoids 64 B multiples and fits APP_TX_DATA_SIZE");
static_assert((telemetry_ring_capacity & (telemetry_ring_capacity - 1U)) == 0U,
              "Ring buffer capacity must be a power of 2");
static_assert(imu_yaw_axis < 3 && (imu_yaw_sign == 1 || imu_yaw_sign == -1), "Invalid IMU axis/sign");
static_assert(motor_encoder_sign == 1 || motor_encoder_sign == -1, "Invalid encoder sign");
static_assert(torque_constant > 0 && current_max_a > 0 && torque_limit_nm <= torque_constant * current_max_a,
              "Invalid current/torque conversion or torque limit");
static_assert(0 < governor_start_rad && governor_start_rad < governor_stop_rad &&
                  governor_stop_rad < hard_angle_rad,
              "Invalid travel limits");
static_assert(prbs_half_clocks == 127U && prbs_cycles >= 1U && prbs_seed_index < 3U &&
                  prbs_window_s > 0.f && prbs_amp_min_nm > 0.f && prbs_amp_min_nm <= prbs_amp_max_nm,
              "Invalid inverse-repeat PRBS settings");
static_assert(slow_sweep_amp_rad < governor_start_rad && speed_scan_travel_rad < governor_start_rad,
              "Trajectory sweep amplitude must stay inside governor_start_rad");
static_assert(step_fade_cycles > 0 && step_min_cycles > 2 * step_fade_cycles,
              "Invalid stepped sine settings");
}
