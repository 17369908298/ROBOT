#pragma once
#include <cstdint>

namespace AppConfig::OnmiGimbal
{

// 云台各模块的可调参数。角度用 rad、角速度用 rad/s、转矩用 N·m；时间单位见字段后缀。
struct GimbalConfig
{

    // 遥控输入死区、方向、模式拨杆与 IMU 轴映射。
    struct Input
    {
        float analog_deadband{0.05f};
        float yaw_stick_sign{-1.0f};

        // 遥控器 S1/S2 档位：1 为上档、2 为下档、3 为中档。
        struct Switches
        {
            std::uint8_t disable_s1{2U};
            std::uint8_t disable_s2{2U};
            std::uint8_t auto_s1{3U};
            std::uint8_t auto_s2{3U};
            std::uint8_t manual_drive_vision_s1{2U};
            std::uint8_t manual_drive_vision_s2{1U};
            std::uint8_t tf_s1{1U};
            std::uint8_t tf_s2{1U};

            // 云台跟踪和发射机构共用手动底盘视觉档位。
            constexpr bool manual_drive_vision_selected(std::uint8_t s1, std::uint8_t s2) const
            {
                return s1 == manual_drive_vision_s1 && s2 == manual_drive_vision_s2;
            }
        } switches{};
        std::uint8_t base_imu_yaw_axis{2U}; // 大 yaw 航向角和陀螺角速度共用的 IMU 轴索引（从 0 起算）。
    } input{};

    // 大 yaw 轴的编码器、限幅、电机换算和控制器参数。
    struct Yaw
    {

        // 编码器零点，用于将反馈值换算为 yaw 角度。
        struct Encoder
        {
            float zero_rad{5.235f};
        } encoder{};

        // yaw 手动参考角速度、反馈速度和参考加速度上限。
        struct Limits
        {
            float rate_radps{3.0f};
            float speed_limit_radps{100.0f};
            float ref_accel_limit_radps2{3000.0f};
        } limits{};

        // yaw 电机转矩换算；raw 表示驱动命令的原始计数值。
        struct Motor
        {
            float torque_constant_nm_per_a{0.741f}; // 小 yaw 电机电流与转矩的换算系数（N·m/A）。
            float current_max_a{3.0f};
            float command_max_raw{16384.0f};
            float command_limit_raw{16384.0f};

            constexpr float max_torque_nm() const
            {
                return torque_constant_nm_per_a * current_max_a *
                       ((command_limit_raw > 0.0f && command_limit_raw < command_max_raw)
                            ? command_limit_raw / command_max_raw
                            : 1.0f);
            }
        } motor{};

        // yaw 角度环 PID；积分分离和清零阈值单位为 rad。
        struct AnglePid
        {
            float integral_separation_rad{0.07f};
            float integral_reset_rad{0.15f};
            float kp{20.0f};
            float ki{0.0f};
            float kd{0.0f};
            float output_max{30.0f};
            float output_min{-30.0f};
            float integral_max{1.0f};
        } angle_pid{};

        // yaw 速度环 PID，输出范围由电机最大可用转矩确定。
        struct SpeedPid
        {
            float kp{0.225f};
            float ki{0.0f};
            float kd{0.0f};
            float integral_max{0.0f};
        } speed_pid{};

        // yaw 自动控制模型、前馈、扰动观测和转矩平滑参数。
        struct Auto
        {
            float j_kg_m2{0.012706f};
            float b_nms_rad{0.00749f};
            float k_theta{13.50298f};
            float k_omega{0.85f};
            float k_i{2.5f};
            float theta_integral_limit_rad_s{5.0f};
            float ff_gain{0.8f};
            float tau_coulomb_nm{0.02226f};
            float coulomb_smooth_rad_s{0.201333942f};
            float eso_bandwidth_rad_s{60.0f};
            float eso_comp_gain{0.3f};
            float eso_comp_limit_nm{1.0f};
            float eso_omega_gate_rad_s{10.0f};
            float eso_alpha_gate_rad_s2{50.0f};
            float tau_bias_ki{0.3f};
            float tau_bias_limit_nm{0.8f};
            float tau_meas_lpf_alpha{0.2f};
            float theta_deadband_rad{0.003f};
            float omega_deadband_rad_s{0.04f};
            float reference_speed_deadband_rad_s{0.01f};
            float torque_slew_rate_nm_s{1000.0f};
            bool eso_enable{true};
            bool eso_comp_enable{true};
            bool torque_slew_enable{true};
        } auto_control{};
    } yaw{};

    // IMU 航向融合的角度修正量。
    struct Integration
    {
        float heading_offset_rad{0.0f};
    } integration{};

    // 底盘大 yaw 轴的手动跟随、速度环和扰动补偿参数。
    struct Base
    {

        // 手动跟随控制；q 表示底盘与云台的相对航向误差。
        struct Manual
        {
            float q_deadband_rad{0.08f}; // 手动跟随时，小 yaw 相对角的死区半宽（rad）。
            float q_kp_radps_per_rad{4.0f}; // 手动跟随时，将去死区后的相对角换算为大 yaw 角速度的比例增益。
            float speed_limit_radps{5.0f}; // 手动跟随的角速度参考绝对值上限（rad/s）。
            float accel_limit_radps2{50.0f}; // 手动跟随规划器的加速和减速幅值上限（rad/s²）。
            float jerk_limit_radps3{500.0f}; // 手动跟随规划器的角加速度变化率上限（rad/s³）。
        } manual{};

        // 底盘角速度反馈的低通滤波参数。
        struct Feedback
        {
            float speed_lpf_cutoff_hz{40.0f}; // 大 yaw IMU 角速度进入速度环前的一阶低通截止频率（Hz）。
        } feedback{};

        // 底盘电机 MIT 模式的阻尼、速度和转矩限制。
        struct Mit
        {
            float kd{0.0f}; // MIT 驱动侧将角速度误差转换为阻尼转矩的增益。
            float speed_limit_radps{100.0f}; // 巡航和变形路径使用的大 yaw 电机速度参考上限（rad/s）。
            float torque_limit_nm{12.0f}; // 叠加各补偿项后，大 yaw 转矩命令的绝对值上限（N·m）。
            float torque_offset_nm{0.0f}; // 普通控制发布 MIT 转矩命令时加上的固定偏置（N·m）。
        } mit{};

        // 底盘速度环 PID，输出限幅单位为 N·m。
        struct SpeedPid
        {
            float kp{4.2f}; // 角速度误差的比例增益（N·m/(rad/s)）。
            float ki{0.0f}; // 角速度误差积分的增益（N·m/rad）。
            float kd{0.0f}; // 角速度误差的微分增益（N·m/(rad/s²)）。
            float output_max{10.0f}; // 速度环输出转矩上限（N·m）。
            float output_min{-10.0f}; // 速度环输出转矩下限（N·m）。
            float integral_max{0.0f}; // 角速度误差累计量的绝对值上限（rad）。
        } speed_pid{};

        // 底盘 yaw 扰动观测器的名义模型和补偿限制。
        struct Observer
        {
            float nominal_inertia_kgm2{0.08f}; // 扰动观测器使用的大 yaw 名义转动惯量（kg·m²）。
            float nominal_damping_nms_rad{0.05f}; // 扰动观测器使用的名义黏性阻尼系数（N·m·s/rad）。
            float bandwidth_rad_s{60.0f}; // 用于计算观测器误差反馈系数的带宽（rad/s）。
            float comp_gain{0.2f}; // 对估计扰动转矩取反后乘以此增益，得到补偿转矩。
            float comp_limit_nm{1.0f}; // 扰动观测器输出的补偿转矩绝对值上限（N·m）。
        } observer{};
    } base{};

    // pitch 轴角速度限制、MIT 控制、角度环及重力补偿。
    struct Pitch
    {

        // pitch 手动输入的参考角速度上限。
        struct Limits
        {
            float rate_radps{3.0f};
        } limits{};

        // pitch 电机 MIT 模式的阻尼、速度和转矩限制。
        struct Mit
        {
            float kd{1.2f};
            float speed_limit_radps{29.0f};
            float torque_limit_nm{7.0f};
            float torque_offset_nm{0.0f};
        } mit{};

        // pitch 角度环 PID，输出为参考角速度 rad/s。
        struct AnglePid
        {
            float kp{23.0f};
            float ki{2.0f};
            float kd{0.0f};
            float output_max_radps{26.179938780f};
            float output_min_radps{-26.179938780f};
            float integral_max_rad_s{1.745329252f};
            float integral_separation_rad{0.087266463f};
            float integral_reset_rad{0.261799388f};
        } angle_pid{};

        // pitch 重力前馈系数及补偿相位。
        struct Gravity
        {
            float k_nm{1.1f};
            float offset_rad{0.0f};
        } gravity{};
    } pitch{};

    // 视觉跟踪、底盘运动补偿、目标捕获与丢失保持参数。
    struct Vision
    {

        // 手动与视觉模式切换后的等待时间。
        struct Mode
        {
            std::uint32_t switch_deadtime_ms{80U}; // 视觉参考有效性上升沿和下降沿的去抖时间（ms）。
        } mode{};

        // 视觉模式底盘跟随限幅及运动趋势估计参数。
        struct Base
        {
            float speed_limit_radps{4.0f}; // 视觉速度规划及角度保持修正后的角速度参考绝对值上限（rad/s）。
            float accel_limit_radps2{15.0f}; // 视觉 S 曲线规划器的加速和减速幅值上限（rad/s²）。
            float jerk_limit_radps3{150.0f}; // 视觉 S 曲线规划器的角加速度变化率上限（rad/s³）。

        // 目标居中保持的增益、运动补偿和积分抑制参数。
        struct Hold
            {
                float kp_radps_per_rad{2.0f}; // 角度保持比例增益，将加权锚点角误差换算为角速度修正。
                float speed_limit_radps{5.0f}; // 角度保持产生的附加角速度修正绝对值上限（rad/s）。
                float accel_limit_radps2{20.0f}; // 角度保持的角速度修正量每秒允许的最大变化量（rad/s²）。
                float motion_trend_cutoff_hz{1.0f}; // 从规划角速度估计运动趋势时的低通截止频率（Hz）。
                float motion_speed_start_radps{0.3f}; // 速度绝对值超过此值时，速度权重开始从 0 增加（rad/s）。
                float motion_speed_full_radps{0.8f}; // 速度绝对值达到此值时，速度权重达到 1（rad/s）。
                float motion_rise_time_sec{0.02f}; // 运动权重升高时的跟随时间常数（s）。
                float motion_release_time_sec{0.03f}; // 运动权重下降时的回落时间常数（s）。
                float anchor_follow_time_sec{0.5f}; // 保持锚点跟随目标锚点的时间常数（s）。
                float center_filter_time_sec{0.3f}; // 对居中目标角做低通滤波的时间常数（s）。
                float ki_radps_per_rad_sec{0.25f}; // 角度保持积分增益，将累计角误差换算为角速度修正。
                float integral_limit_radps{0.25f}; // 积分项贡献的角速度修正绝对值上限（rad/s）。
                float integral_release_time_sec{0.20f}; // 检测到运动时，积分项按运动权重衰减的时间常数（s）。
                float integral_speed_start_radps{0.03f}; // 实测角速度绝对值超过此值时，逐步抑制积分累加（rad/s）。
                float integral_speed_full_radps{0.12f}; // 实测角速度绝对值达到此值时，将积分累加权重降为 0（rad/s）。
            } hold{};

            // 常规底盘运动趋势估计器参数。
            struct Trend
            {
                float bandwidth_rad_s{3.0f}; // q 居中权重为 0 时，二阶运动趋势模型的带宽（rad/s）。
                float damping{1.5f}; // 二阶运动趋势模型的阻尼比（无量纲）。
                float accel_limit_radps2{10.0f}; // 积分得到趋势角速度前，趋势角加速度的绝对值上限（rad/s²）。
            } trend{};

            // 快速底盘运动趋势估计器带宽。
            struct FastTrend
            {
                float bandwidth_rad_s{3.0f}; // q 居中权重为 1 时，二阶运动趋势模型的带宽（rad/s）。
            } fast_trend{};
        } base{};

        // 目标 q 轴居中、软限幅及短时预测参数。
        struct Q
        {
            float centering_kp_radps_per_rad{4.0f}; // 将加权 q 预测偏差换算为大 yaw 居中角速度的比例增益。
            float soft_start_rad{0.32f}; // q 预测偏差绝对值超过此值时，居中权重开始从 0 增加（rad）。
            float soft_full_rad{0.42f}; // q 预测偏差绝对值达到此值时，居中权重达到 1（rad）。
            float center_rad{0.0f}; // 小 yaw 相对大 yaw 基座的目标居中角（rad）。
            float predict_time_sec{0.030f}; // 按视觉参考角速度和角加速度外推 q 的时长（s）。
        } q{};

        // 目标捕获判定阈值，以及条件持续时间。
        struct Acquire
        {
            float q_tol_rad{0.08f}; // ACQUIRE 判定允许的 q 预测角与居中角的绝对差值（rad）。
            float base_speed_tol_radps{0.25f}; // ACQUIRE 判定允许的滤波后大 yaw 角速度绝对值上限（rad/s）。
            float yaw_speed_tol_radps{0.30f}; // ACQUIRE 判定允许的小 yaw 角速度绝对值上限（rad/s）。
            std::uint32_t acquire_hold_ms{80U}; // 角度和两轴速度条件同时连续满足此时长后，切到 TRACK（ms）。
        } acquire{};

        // 本地位置跟踪门控；阈值为台架调试初值，单位 rad，时间单位 ms。
        struct FireGate
        {
            bool enabled{true}; // true 启用本地位置门控，false 跳过本地位置稳定判定。
            float yaw_enter_rad{0.025f};
            float yaw_exit_rad{0.05f};
            float pitch_enter_rad{0.02f};
            float pitch_exit_rad{0.05f};
            std::uint32_t stable_hold_ms{10U};
            std::uint32_t feedback_timeout_ms{20U};
            std::uint32_t status_timeout_ms{10U};
        } fire_gate{};

        // 目标丢失后保持锁定状态的宽限时间。
        struct Lock
        {
            std::uint32_t grace_ms{1000U}; // 触发视觉参考丢失保持后，继续请求 VISION 的宽限时间（ms）。
        } lock{};
    } vision{};

    // 双 yaw 轴相对运动滤波与反作用转矩补偿参数。
    struct DualYaw
    {

        // 双 yaw 轴相对角速度滤波时间常数。
        struct Filter
        {
            float relative_speed_tau_sec{0.025f}; // VOFA 相对角速度观测量使用的一阶低通时间常数（s）。
        } filter{};

        // 双 yaw 轴反作用转矩补偿增益、滤波及输出限制。
        struct Reaction
        {
            float comp_gain{2.0f}; // 将小 yaw 控制转矩换算为大 yaw 反作用前馈转矩的增益。
            float filter_cutoff_hz{50.0f}; // 转矩前馈与惯量补偿相加并限幅后的一阶低通截止频率（Hz）。
            float torque_limit_nm{2.0f}; // 双 yaw 反作用补偿转矩的绝对值上限（N·m）。
            float torque_slew_rate_nmps{2000.0f}; // 双 yaw 反作用补偿转矩每秒允许的最大变化量（N·m/s）。
            float coupled_inertia_kgm2{0.009f}; // 相对角加速度换算为补偿转矩时使用的耦合转动惯量（kg·m²）。
            float inertia_gain{-1.0f}; // 惯量补偿的倍率和极性，取 0 时惯量项为 0。
            float rel_speed_filter_cutoff_hz{30.0f}; // 补偿器内部对双 IMU 原始角速度差低通时的截止频率（Hz）。
            float rel_accel_filter_cutoff_hz{15.0f}; // 将滤波后的相对角速度差分后，对角加速度低通的截止频率（Hz）。
        } reaction{};
    } dual_yaw{};

    // 巡逻模式开关、底盘巡航速度和双轴扫描参数。
    struct Sentry
    {
        bool enabled{true}; // 是否启用巡逻模式。
        float base_cruise_speed_radps{2.2f}; // 底盘巡航角速度。

        // roll 角度偏差的巡航进入和退出阈值。
        float roll_enter_error_rad{0.1f};
        float roll_exit_error_rad{0.15f};

        // 巡逻 yaw 正弦扫描的中心、幅值、频率和角度范围。
        struct Yaw
        {
            float center_rad{0.0f};
            float amplitude_rad{0.209439510f};
            float frequency_hz{1.5f};
            float min_rad{-0.351799388f};
            float max_rad{0.351799388f};

            // 巡逻轴的编码器角度环 PID。
            struct EncoderAnglePid
            {
                float kp{20.0f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max{30.0f};
                float output_min{-30.0f};
                float integral_max{1.0f};
                float integral_separation_rad{0.07f};
                float integral_reset_rad{0.15f};
            } encoder_angle_pid{};

            // yaw 编码器速度环 PID，输出为转矩。
            struct EncoderSpeedPid
            {
                float kp{0.2f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max{1.223f};
                float output_min{-1.223f};
                float integral_max{0.0f};
            } encoder_speed_pid{};
        } yaw{};

        // 巡逻 pitch 正弦扫描参数及反馈源选择。
        struct Pitch
        {
            float center_rad{0.0f};
            float amplitude_rad{0.087266463f};
            float frequency_hz{2.0f};
            float min_rad{-0.35453293f};
            float max_rad{0.35453293f};
            bool use_imu_fb{true}; // true 使用 IMU，false 使用电机编码器反馈。

            // pitch 编码器角度环 PID，输出为参考角速度。
            struct EncoderAnglePid
            {
                float kp{18.0f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max_radps{26.179938780f};
                float output_min_radps{-26.179938780f};
                float integral_max_rad_s{1.745329252f};
                float integral_separation_rad{0.087266463f};
                float integral_reset_rad{0.261799388f};
            } encoder_angle_pid{};
        } pitch{};
    } sentry{};

    // roll 轴目标角、阻抗控制、驱动限制和轨迹规划参数。
    struct Roll
    {

        // 常规姿态与变形姿态的 roll 目标角。
        struct Reference
        {
            float normal_rad{2.82f};
            float transform_rad{4.675f};
        } reference{};

        // roll 阻抗控制的刚度、阻尼和变形比例。
        struct Impedance
        {
            float stiffness_nm_per_rad{32.0f};
            float damping_nms_rad{2.5f};
            float transform_ratio{0.6f};
        } impedance{};

        // roll 电机 MIT 模式速度和转矩限制。
        struct Mit
        {
            float speed_limit_radps{30.0f};
            float torque_limit_nm{12.5f};
            float torque_offset_nm{0.0f};
        } mit{};

        // roll S 曲线轨迹的速度、加速度和加加速度上限。
        struct Trajectory
        {
            float max_speed_radps{6.0f};
            float max_accel_radps2{30.0f};
            float max_jerk_radps3{250.0f};
        } trajectory{};

        // roll 重力前馈系数及补偿相位。
        struct Gravity
        {
            float k_nm{1.3f};
            float offset_rad{-1.457349925f};
        } gravity{};
    } roll{};

    // 变形动作目标、到位判定、超时保护及各轴控制参数。
    struct Transform
    {

        // 变形时底盘、yaw 和 pitch 轴的目标角。
        struct Reference
        {
            float base_rad{5.962f};
            float yaw_rad{5.275f};
            float pitch_rad{5.580f};//PITCH角度
        } reference{};

        // 判定各轴到位所需的角度误差和速度阈值。
        struct Arrival
        {
            float angle_tolerance_rad{0.08f};
            float speed_tolerance_radps{0.80f};
        } arrival{};
        std::uint16_t stable_cycles{20U};
        std::uint32_t phase_timeout_ms{2000U};

        // Base 变形时由主控闭合角度环，驱动通过 MIT Kd 闭合速度环。
        struct Base
        {
            // 角度环输入 rad，输出 rad/s。
            struct AnglePid
            {
                float kp{30.0f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max{30.0f};
                float output_min{-30.0f};
                float integral_max{5.0f};
                float integral_separation_rad{0.07f};
                float integral_reset_rad{0.15f};
            } angle_pid{};

            // 默认沿用原 PID。enable 是下次正常变形入口的启用请求。
            struct LagCompensation
            {
                bool enable{true};
                float gain_ratio{3.5f};
                float pole_hz{10.0f};
                float lag_limit_radps{2.0f};
            } lag{};

            float mit_kd{1.7f};
        } base{};

        // 变形时 yaw 轴角度环和速度环。
        struct Yaw
        {

            // yaw 变形角度环 PID。
            struct AnglePid
            {
                float kp{20.0f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max{50.0f};
                float output_min{-50.0f};
                float integral_max{1.0f};
                float integral_separation_rad{0.07f};
                float integral_reset_rad{0.15f};
            } angle_pid{};

            // yaw 变形速度环 PID，输出为转矩。
            struct SpeedPid
            {
                float kp{0.2f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max{2.223f};
                float output_min{-2.223f};
                float integral_max{0.0f};
            } speed_pid{};
        } yaw{};

        // 变形时 pitch 角度环和 MIT 阻尼。
        struct Pitch
        {

            // pitch 变形角度环 PID，输出为参考角速度。
            struct AnglePid
            {
                float kp{20.0f};
                float ki{0.0f};
                float kd{0.0f};
                float output_max_radps{26.179938780f};
                float output_min_radps{-26.179938780f};
                float integral_max_rad_s{1.745329252f};
                float integral_separation_rad{0.087266463f};
                float integral_reset_rad{0.261799388f};
            } angle_pid{};
            float mit_kd{0.9f};
        } pitch{};
    } transform{};

    // 控制模式切换时参考值的平滑过渡时间。
    struct Mode
    {
        std::uint32_t blend_ms{200U};
    } mode{};
};

inline constexpr GimbalConfig gimbal{};

static_assert(gimbal.vision.fire_gate.yaw_enter_rad > 0.0f &&
                  gimbal.vision.fire_gate.yaw_enter_rad < gimbal.vision.fire_gate.yaw_exit_rad &&
                  gimbal.vision.fire_gate.pitch_enter_rad > 0.0f &&
                  gimbal.vision.fire_gate.pitch_enter_rad < gimbal.vision.fire_gate.pitch_exit_rad,
              "VISION fire gate exit thresholds must exceed positive enter thresholds");
static_assert(gimbal.vision.fire_gate.stable_hold_ms > 0U &&
                  gimbal.vision.fire_gate.feedback_timeout_ms > 0U &&
                  gimbal.vision.fire_gate.status_timeout_ms > 0U,
              "VISION fire gate hold and timeouts must be non-zero");
static_assert(gimbal.sentry.roll_enter_error_rad > 0.0f &&
                  gimbal.sentry.roll_enter_error_rad < gimbal.sentry.roll_exit_error_rad,
              "SENTRY roll exit threshold must exceed the positive enter threshold");
static_assert(gimbal.sentry.yaw.min_rad < gimbal.sentry.yaw.max_rad, "SENTRY yaw limits must be ordered");
static_assert(gimbal.sentry.pitch.min_rad < gimbal.sentry.pitch.max_rad, "SENTRY pitch limits must be ordered");
static_assert(gimbal.transform.stable_cycles > 0U && gimbal.transform.phase_timeout_ms > 0U,
              "TRANSFORM confirmation and timeout must be non-zero");
} // namespace AppConfig::OnmiGimbal
