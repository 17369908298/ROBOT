#include "chassis_command.hpp"
#include "RtosTask/robot_config.hpp"
#include "user/core/Alg/Omni/control_math.hpp"
#include <cmath>

namespace
{
/**
 * @brief 按配置对遥控器模拟通道进行死区处理并重新缩放。
 * @param value 归一化的遥控通道值。
 * @return 去除死区并保留方向的归一化通道值。
 */
float apply_remote_deadband(float value)
{
    const float deadband = chassis_cfg::chassis.input.analog_deadband;
    const float magnitude = std::fabs(value);
    if (deadband <= 0.0f || magnitude <= deadband)
    {
        return deadband > 0.0f ? 0.0f : value;
    }
    if (deadband >= 1.0f)
    {
        return 0.0f;
    }

    const float scaled = (magnitude - deadband) / (1.0f - deadband);
    return value < 0.0f ? -scaled : scaled;
}

} // namespace

/**
 * @brief 构造底盘运动指令生成器。
 */
ChassisCmd::ChassisCmd() = default;

/**
 * @brief 配置云台跟随 PID 并发布初始停止指令。
 * @return 初始化完成后返回 true。
 */
bool ChassisCmd::Init()
{
    follow_pid_.set_config(ALG::Omni::TimePid::Config{
        chassis_cfg::chassis.follow_yaw.angle_pid.kp,
        chassis_cfg::chassis.follow_yaw.angle_pid.ki,
        chassis_cfg::chassis.follow_yaw.angle_pid.kd,
        chassis_cfg::chassis.follow_yaw.angle_pid.output_max_radps,
        chassis_cfg::chassis.follow_yaw.angle_pid.output_min_radps,
        chassis_cfg::chassis.follow_yaw.angle_pid.integral_max_rad_s,
    });
    follow_pid_.reset();
    sentry_data.motion_command.publish(make_stop(Sentry::Time::now_ms(), 0U));
    return true;
}

/**
 * @brief 仲裁遥控和主机导航请求并发布本周期底盘指令。
 */
void ChassisCmd::Update(bool drive_initialized)
{
    const auto in = readInputs();

    const bool host_request_fresh = in.host.is_online(chassis_cfg::chassis.timeouts.host_request_ms);

    std::uint8_t flags = 0U;
    if (remote_connected(in.remote))
    {
        flags |= App::Chassis::CHASSIS_CMD_REMOTE_FRESH;
    }
    if (host_request_fresh)
    {
        flags |= App::Chassis::CHASSIS_CMD_HOST_REQUEST_FRESH;
    }

    App::Chassis::ChassisMotionCommand command = make_stop(in.nowMs, flags);
    const Selection selection = select(in.remote);
    const auto host_age = in.nowMs - in.host.timestamp;
    const bool host_stopped = host_request_fresh && host_age < in.nowMs - task_changed_ms_ &&
                              in.host.vx_mps == 0.0f && in.host.vy_mps == 0.0f && in.host.wz_radps == 0.0f;
    const bool auto_auth = drive_initialized && selection == Selection::Auto;
    auto_authorized_ = auto_auth;
    update_match_task(in, auto_auth, host_stopped);

    switch (selection)
    {
    case Selection::Auto:
        command.flags |= App::Chassis::CHASSIS_CMD_NAVIGATION_SELECTED;
        command.source = App::Chassis::ChassisMotionSource::Navigation;
        follow_pid_.reset();
        if (match_task_.navigation_allowed() && host_request_fresh && host_age < in.nowMs - task_changed_ms_ &&
            std::isfinite(in.host.vx_mps) && std::isfinite(in.host.vy_mps) && std::isfinite(in.host.wz_radps))
        {
            command.vx_mps = in.host.vx_mps;
            command.vy_mps = in.host.vy_mps;
            command.wz_radps = in.host.wz_radps;
        }
        break;

    case Selection::Manual:
        apply_manual_command(in.remote, command);
        break;
    case Selection::Stop:
        follow_pid_.reset();
        break;
    }

    const bool limited =
        command.source == App::Chassis::ChassisMotionSource::Manual &&
        (!std::isfinite(command.vx_mps) || !std::isfinite(command.vy_mps) ||
         !std::isfinite(command.wz_radps) ||
         std::fabs(command.vx_mps) > chassis_cfg::chassis.limits.max_planar_speed_mps ||
         std::fabs(command.vy_mps) > chassis_cfg::chassis.limits.max_planar_speed_mps ||
         std::hypot(command.vx_mps, command.vy_mps) > chassis_cfg::chassis.limits.max_planar_speed_mps ||
         std::fabs(command.wz_radps) > chassis_cfg::chassis.limits.max_angular_speed_radps);

    if (limited)
    {
        command.flags |= App::Chassis::CHASSIS_CMD_VALUE_LIMITED;
    }

    sentry_data.motion_command.publish(command);
}

void ChassisCmd::apply_manual_command(const Sentry::RemoteData &remote, App::Chassis::ChassisMotionCommand &command)
{
    const float left_y = apply_remote_deadband(remote.left_y);
    const float left_x = apply_remote_deadband(remote.left_x);
    const float scroll = apply_remote_deadband(remote.scroll_norm);

    const bool shooter_scroll_owned = shooter_owns_scroll(remote);
    if (!std::isfinite(left_y) || !std::isfinite(left_x) || !std::isfinite(scroll))
    {
        follow_pid_.reset();
        return;
    }

    command.vx_mps = Sentry::Utils::clamp(left_y, -1.0f, 1.0f) * chassis_cfg::chassis.limits.max_planar_speed_mps;
    command.vy_mps = -Sentry::Utils::clamp(left_x, -1.0f, 1.0f) * chassis_cfg::chassis.limits.max_planar_speed_mps;

    if (follow_selected(remote))
    {
        const auto yaw = sentry_data.yaw_joint.read();
        if (yaw.is_online(chassis_cfg::chassis.manual.gimbal_yaw_timeout_ms) &&
            std::isfinite(yaw.yaw_angle_rad))
        {
            const float sign = chassis_cfg::chassis.manual.gimbal_yaw_sign;
            command.wz_radps = Sentry::Utils::calculate_follow_wz(
                sign * chassis_cfg::chassis.manual.gimbal_yaw_zero_rad, sign * yaw.yaw_angle_rad,
                follow_pid_, DT_SEC, chassis_cfg::chassis.follow_yaw.deadband_rad,
                chassis_cfg::chassis.follow_yaw.half_range_rad);
        }
        else
        {
            follow_pid_.reset();
            command.wz_radps = 0.0f;
        }
    }
    else
    {
        follow_pid_.reset();
        command.wz_radps = shooter_scroll_owned ? 0.0f
                                                : Sentry::Utils::clamp(scroll, -1.0f, 1.0f) *
                                                      chassis_cfg::chassis.limits.max_angular_speed_radps;
    }

    command.source = App::Chassis::ChassisMotionSource::Manual;
}

void ChassisCmd::update_match_task(const Inputs &in, bool drive_ready, bool host_stopped)
{
    const auto referee = sentry_data.referee_canonical.read();
    const auto odometry = sentry_data.odometry.read();
    const auto &timeouts = chassis_cfg::chassis.timeouts;
    const auto previous_match = match_task_.match_state();
    const bool playing = referee.match.game_progress == 4U;
    const bool phase_fresh = Sentry::Time::fresh(referee.match.timestamp, timeouts.referee_phase_ms);
    // 首次确认存活使用本局开赛时或之后收到的血量。
    const bool hp_fresh = Sentry::Time::fresh(referee.vitals.timestamp, timeouts.referee_hp_ms) &&
                         (previous_match != Sentry::MatchState::LIFE_CHECK ||
                          referee.vitals.timestamp - match_started_ms_ < 0x80000000U);
    const bool supply_fresh =
        referee.rfid.valid && Sentry::Time::fresh(referee.rfid.timestamp, timeouts.referee_supply_ms);
    const bool odometry_ready = odometry.is_online() && odometry.is_valid();
    Sentry::MatchInputs match{};
    match.hp = referee.vitals.hp;
    match.phase_fresh = phase_fresh;
    match.hp_fresh = hp_fresh;
    match.match_started = playing;
    match.match_ended = !playing;
    // 进入等待复活前已收到裁判 HP=0，后续赛中裁判正 HP 表明复活完成。
    match.revive_confirmed = playing && referee.vitals.hp > 0U;
    match.new_match = referee.match.game_progress < 4U;

    Sentry::TaskInputs task{};
    task.drive_ready = drive_ready;
    task.referee_drive_enabled = referee.vitals.power_chassis_on;
    task.navigation_debug_mode = chassis_cfg::chassis.match.navigation_debug_mode;
    task.require_supply_confirmation = chassis_cfg::chassis.match.require_supply_confirmation;
    // 本次目标为己方补给区。裁判确认在区内、主机请求零速且底盘静止才算到达。
    task.arrived_and_stopped = odometry_ready && supply_fresh && referee.rfid.in_ally_supply &&
                               host_stopped &&
                               odometry.has_flag(App::Chassis::ODOM_STATIONARY_GATED);
    task.left_supply_zone = supply_fresh && !referee.rfid.in_ally_supply;

    match_task_.update(match, task);
    if (previous_match == Sentry::MatchState::PREP && match_task_.match_state() == Sentry::MatchState::LIFE_CHECK)
        match_started_ms_ = referee.match.timestamp;
    if (match_task_.task_changed())
        task_changed_ms_ = in.nowMs;
    sentry_data.match_task.publish({match_task_.task_state(), 1U, 0U, in.nowMs != 0U ? in.nowMs : UINT32_MAX});
}

/**
 * @brief 复位云台跟随 PID 并发布停止指令。
 */
void ChassisCmd::Stop()
{
    auto_authorized_ = false;
    follow_pid_.reset();
    sentry_data.motion_command.publish(make_stop(Sentry::Time::now_ms(), 0U));
}

/**
 * @brief 读取生成底盘指令所需的时间、遥控器及主机请求。
 * @return 本周期的输入快照。
 */
ChassisCmd::Inputs ChassisCmd::readInputs()
{
    Inputs in{};
    in.nowMs = Sentry::Time::now_ms();
    in.remote = sentry_data.remote.read();
    in.host = sentry_data.host.read();
    return in;
}

/**
 * @brief 按底盘遥控超时配置判断遥控器是否在线。
 * @param remote 遥控器数据快照。
 * @return 收到过反馈且反馈未超时时返回 true。
 */
bool ChassisCmd::remote_connected(const Sentry::RemoteData &remote)
{
    return Sentry::Time::fresh(remote.timestamp, chassis_cfg::chassis.timeouts.remote_connection_ms);
}

/**
 * @brief 判断遥控器是否允许生成底盘运动指令。
 * @param remote 遥控器数据快照。
 * @return 遥控器在线且拨杆未处于禁用组合时返回 true。
 */
bool ChassisCmd::remote_allows_enable(const Sentry::RemoteData &remote)
{
    const auto &switches = chassis_cfg::chassis.input.switches;
    return remote_connected(remote) &&
           !(remote.s1 == switches.disable_s1 && remote.s2 == switches.disable_s2);
}

/**
 * @brief 判断遥控器拨杆是否选择自动导航。
 * @param remote 遥控器数据快照。
 * @return 遥控器允许工作且选择自动导航时返回 true。
 */
bool ChassisCmd::auto_selected(const Sentry::RemoteData &remote)
{
    return remote_allows_enable(remote) &&
           remote.s1 == chassis_cfg::chassis.input.switches.auto_s1 &&
           remote.s2 == chassis_cfg::chassis.input.switches.auto_s2;
}

/**
 * @brief 判断遥控器拨杆是否选择底盘跟随云台。
 * @param remote 遥控器数据快照。
 * @return 遥控器允许工作且选择跟随时返回 true。
 */
bool ChassisCmd::follow_selected(const Sentry::RemoteData &remote)
{
    if (!remote_allows_enable(remote))
    {
        return false;
    }
    const std::uint8_t s1 = remote.s1;
    const std::uint8_t s2 = remote.s2;
    return (s1 == chassis_cfg::chassis.input.switches.follow_s1 && s2 == chassis_cfg::chassis.input.switches.follow_s2);
}

/**
 * @brief 判断当前拨杆档位是否将遥控滚轮分配给发射控制。
 * @param remote 遥控器数据快照。
 * @return 滚轮分配给发射控制时返回 true。
 */
bool ChassisCmd::shooter_owns_scroll(const Sentry::RemoteData &remote)
{
    return remote_allows_enable(remote) &&
           remote.s1 == chassis_cfg::chassis.input.switches.shooter_scroll_s1;
}

/**
 * @brief 根据遥控状态选择底盘运动指令来源。
 * @param remote 遥控器数据快照。
 * @return 停止、手动或自动来源。
 */
ChassisCmd::Selection ChassisCmd::select(const Sentry::RemoteData &remote)
{
    if (!remote_allows_enable(remote))
    {
        return Selection::Stop;
    }
    if (auto_selected(remote))
    {
        return Selection::Auto;
    }
    return Selection::Manual;
}

/**
 * @brief 构造带时间戳和状态标志的零速度指令。
 * @param now_ms 指令发布的毫秒时间戳。
 * @param flags 需随指令保留的状态标志位。
 * @return 底盘停止指令。
 */
App::Chassis::ChassisMotionCommand ChassisCmd::make_stop(std::uint32_t now_ms, std::uint8_t flags)
{
    App::Chassis::ChassisMotionCommand command{};
    command.timestamp = now_ms;
    command.source = App::Chassis::ChassisMotionSource::Stop;
    command.flags = flags;
    return command;
}
