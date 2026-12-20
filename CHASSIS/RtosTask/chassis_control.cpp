#include "chassis_control.hpp"
#include "chassis_kinematics_config.hpp"
#include <cmath>

/**
 * @brief 构造底盘运动学求解器和逆动力学模型。
 */
ChassisCtrl::ChassisCtrl()
    : kinematics_(App::Chassis::make_kinematics_config()), dynamics_(make_dynamics())
{
}

/**
 * @brief 绑定四轮反馈与指令，配置功率限制和轮速 PID。
 * @return 初始化成功返回 true，已启用的功率限制配置无效时返回 false。
 */
bool ChassisCtrl::Init()
{
    if (chassis_cfg::chassis.power.enabled && !power_control_config_valid())
    {
        return false;
    }
    ALG::Omni::PowerControlStrategy::RefereeConfig power_config{};
    power_config.fallback_w = chassis_cfg::chassis.power.fallback_w;
    power_config.margin_w = chassis_cfg::chassis.power.margin_w;
    power_config.timeout_ms = chassis_cfg::chassis.power.referee_timeout_ms;
    power_config.buffer_low_j = chassis_cfg::chassis.power.buffer_low_j;
    power_config.buffer_recover_j = chassis_cfg::chassis.power.buffer_recover_j;
    power_config.low_buffer_scale = chassis_cfg::chassis.power.low_buffer_scale;
    if (!power_strategy_.ConfigureReferee(power_config) && chassis_cfg::chassis.power.enabled)
    {
        return false;
    }
    power_control_.configure({chassis_cfg::chassis.power.model.absolute_speed_loss, false,
                              chassis_cfg::chassis.wheel.motor.current_max_a /
                                  chassis_cfg::chassis.wheel.motor.command_max_raw});

    for (std::uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        wheel_[i].fb = &sentry_data.wheel_fb[i];
        wheel_[i].cmd = &sentry_data.wheel_cmd[i];
        wheel_[i].pid.set_config(WHEEL_PID_DEFAULT);
    }

    reset_control();
    mode_fsm_.init(OnmiChassisMode::STOP, Sentry::Time::now_ms());

    return true;
}

/**
 * @brief 读取当前周期输入，更新底盘模式并在满足输出条件时执行四轮闭环控制。
 */
void ChassisCtrl::Update()
{
    const auto in = readInputs();

    mode_fsm_.update(select_mode(in.remote), in.nowMs);
    const auto mode = mode_fsm_.state();
    if (mode_fsm_.changed())
    {
        const bool limit_body_speed = mode != OnmiChassisMode::AUTO;
        const auto linear_config = make_linear_planner_config(limit_body_speed);
        planner_vx_.configure(linear_config);
        planner_vy_.configure(linear_config);
        planner_wz_.configure(make_angular_planner_config(limit_body_speed));
        reset_control();
    }

    if (mode == OnmiChassisMode::STOP || mode == OnmiChassisMode::COUNT)
    {
        stop_all();
        return;
    }

    if (!power_output_allowed_ || !system_safe_for_output(in.remote, mode, in.command))
    {
        reset_control();
        stop_all();
        return;
    }

    run_motion_command(mode, in.command, in.feedback);
}

/**
 * @brief 将底盘切换到停止模式，复位控制状态并发布四轮零电流指令。
 */
void ChassisCtrl::Stop()
{
    mode_fsm_.force(OnmiChassisMode::STOP, Sentry::Time::now_ms());
    reset_control();
    stop_all();
}

/**
 * @brief 读取遥控器、运动指令和四轮反馈，同时刷新功率预算及轮子离线状态。
 * @return 本轮控制使用的时间戳、遥控数据、运动指令和轮速反馈。
 */
ChassisCtrl::Inputs ChassisCtrl::readInputs()
{
    Inputs in{};
    in.nowMs = Sentry::Time::now_ms();
    in.remote = sentry_data.remote.read();
    in.command = sentry_data.motion_command.read();

    update_power_budget(in.nowMs);
    read_wheel_feedback(in);
    return in;
}

void ChassisCtrl::read_wheel_feedback(Inputs &in)
{
    for (std::uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        in.feedback[i] = wheel_[i].fb->read();
        wheel_[i].fb_online = in.feedback[i].timestamp != 0U &&
                              in.feedback[i].is_online(chassis_cfg::chassis.timeouts.motor_fb_soft_ms);

        const bool was_offline = wheel_[i].offline;
        wheel_[i].offline = feedback_hard_offline(in.feedback[i], in.nowMs);
        if (wheel_[i].offline != was_offline)
        {
            reset_wheel_control(i);
        }
    }
}

/**
 * @brief 更新裁判系统功率预算与底盘输出许可。
 * @param now 当前控制周期的毫秒时间戳。
 */
void ChassisCtrl::update_power_budget(std::uint32_t now)
{
    const Sentry::RefereeCanonical ref = sentry_data.referee_canonical.read();
    const bool vitals_fresh =
        Sentry::TimestampFresh(now, ref.vitals.timestamp, chassis_cfg::chassis.power.referee_timeout_ms);
    const bool power_heat_fresh =
        Sentry::TimestampFresh(now, ref.power_heat.timestamp, chassis_cfg::chassis.power.referee_timeout_ms);
    power_strategy_.UpdateReferee(now, vitals_fresh || power_heat_fresh,
                                  ref.vitals.seq, ref.power_heat.seq,
                                  static_cast<float>(ref.vitals.chassis_power_limit_w),
                                  static_cast<float>(ref.power_heat.buffer_energy_j),
                                  ref.vitals.power_chassis_on);
    power_output_allowed_ =
        !chassis_cfg::chassis.power.enabled || power_strategy_.GetInputLimit() > 0.0f;
}

/**
 * @brief 检查遥控反馈有效期和禁用拨杆组合。
 * @param remote 遥控器数据快照。
 * @return 遥控器在线且允许底盘工作时返回 true。
 */
bool ChassisCtrl::remote_allows_enable(const Sentry::RemoteData &remote)
{
    const auto &switches = chassis_cfg::chassis.input.switches;
    return Sentry::Time::fresh(remote.timestamp, chassis_cfg::chassis.timeouts.remote_connection_ms) &&
           !(remote.s1 == switches.disable_s1 && remote.s2 == switches.disable_s2);
}

/**
 * @brief 根据遥控器在线状态和拨杆档位决定底盘控制模式。
 * @param remote 遥控器数据快照。
 * @return 停止、跟随、不跟随或自动模式。
 */
OnmiChassisMode ChassisCtrl::select_mode(const Sentry::RemoteData &remote)
{
    if (!remote_allows_enable(remote))
    {
        return OnmiChassisMode::STOP;
    }

    const std::uint8_t s1 = remote.s1;
    const std::uint8_t s2 = remote.s2;

    if (s1 == chassis_cfg::chassis.input.switches.auto_s1 && s2 == chassis_cfg::chassis.input.switches.auto_s2)
    {
        return OnmiChassisMode::AUTO;
    }
    if (s1 == chassis_cfg::chassis.input.switches.follow_s1 && s2 == chassis_cfg::chassis.input.switches.follow_s2)
    {
        return OnmiChassisMode::FOLLOW;
    }
    if (s1 >= 1U && s1 <= 3U && s2 >= 1U && s2 <= 3U)
    {
        return OnmiChassisMode::NO_FOLLOW;
    }
    return OnmiChassisMode::STOP;
}

/**
 * @brief 检查运动指令的来源是否与当前底盘模式匹配。
 * @param mode 当前底盘控制模式。
 * @param command 待执行的底盘运动指令。
 * @return 指令来源与模式匹配时返回 true。
 */
bool ChassisCtrl::command_matches_mode(OnmiChassisMode mode,
                                       const App::Chassis::ChassisMotionCommand &command)
{
    switch (mode)
    {
    case OnmiChassisMode::FOLLOW:
    case OnmiChassisMode::NO_FOLLOW:
        return command.source == App::Chassis::ChassisMotionSource::Manual;
    case OnmiChassisMode::AUTO:
        return command.source == App::Chassis::ChassisMotionSource::Navigation;
    case OnmiChassisMode::STOP:
    case OnmiChassisMode::COUNT:
        return false;
    }
    return false;
}

/**
 * @brief 检查遥控许可、指令有效期、来源及速度值是否满足控制输出条件。
 * @param remote 遥控器数据快照。
 * @param mode 当前底盘控制模式。
 * @param command 待执行的底盘运动指令。
 * @return 满足全部输出条件时返回 true。
 */
bool ChassisCtrl::system_safe_for_output(const Sentry::RemoteData &remote, OnmiChassisMode mode,
                                         const App::Chassis::ChassisMotionCommand &command)
{
    return remote_allows_enable(remote) &&
           command.is_online(chassis_cfg::chassis.timeouts.motion_command_ms) &&
           command.has_known_source() && std::isfinite(command.vx_mps) &&
           std::isfinite(command.vy_mps) && std::isfinite(command.wz_radps) &&
           command_matches_mode(mode, command);
}

/**
 * @brief 判断电机反馈是否达到硬离线条件。
 * @param feedback 当前轮电机反馈。
 * @param now 当前控制周期的毫秒时间戳。
 * @return 从未收到反馈，或反馈未通过软在线检查且达到硬超时时，返回 true。
 */
bool ChassisCtrl::feedback_hard_offline(const Sentry::MotorFeedback &feedback, std::uint32_t now)
{
    if (feedback.is_online(chassis_cfg::chassis.timeouts.motor_fb_soft_ms))
    {
        return false;
    }
    return feedback.timestamp == 0U ||
           now - feedback.timestamp >= chassis_cfg::chassis.timeouts.motor_fb_hard_ms;
}

/**
 * @brief 复位指定车轮的轮速 PID。
 * @param index 车轮索引，顺序为左前、右前、左后、右后。
 */
void ChassisCtrl::reset_wheel_control(std::uint8_t index)
{
    if (index >= WHEEL_COUNT)
    {
        return;
    }
    wheel_[index].pid.reset();
}

/**
 * @brief 复位功率控制、三个速度规划器和四轮轮速 PID。
 */
void ChassisCtrl::reset_control()
{
    power_control_.reset();
    planner_vx_.reset();
    planner_vy_.reset();
    planner_wz_.reset();
    for (std::uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        reset_wheel_control(i);
    }
}

/**
 * @brief 复位四轮轮速 PID，并向已绑定的电机指令通道发布零电流和禁用状态。
 */
void ChassisCtrl::stop_all()
{
    for (std::uint8_t i = 0U; i < WHEEL_COUNT; ++i)
    {
        reset_wheel_control(i);
        if (wheel_[i].cmd != nullptr)
        {
            wheel_[i].cmd->publish(Sentry::MotorCommand{0, false});
        }
    }
}
