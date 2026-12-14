#include "RtosTask/gimbal_control.hpp"
#include "RtosTask/gimbal_tuning.hpp"
#include "communication/robot_data.hpp"
#include <cmath>
#include <limits>

using ALG::Omni::DualYawAlgorithm;
using OnmiGimbalDetail::clamp_by_abs_limit;
using OnmiGimbalDetail::shortest_setpoint_rad;
using OnmiGimbalDetail::valid_tuning_value;

bool GimbalCtrl::update_control(OnmiGimbalMode mode, const Sentry::IMUData &main_imu,
                                const Sentry::IMUData &base_imu,
                                const Sentry::MotorFeedback &yaw_fb)
{
    // 更新双 yaw 速度，再按当前模式计算参考量和各轴输出。
    if (mode == OnmiGimbalMode::ARMING)
    {
        reset_control_outputs();
        return true;
    }
    if (!active_control_mode(mode))
    {
        reset_control_outputs();
        return false;
    }

    const float main_imu_gyro_z_radps = Sentry::Utils::deg_to_rad(main_imu.gyro_dps[2]);
    const float base_imu_gyro_radps =
        Sentry::Utils::deg_to_rad(base_imu.gyro_dps[cfg::gimbal.input.base_imu_yaw_axis]);
    if (!std::isfinite(yaw_.angle_rad) || !std::isfinite(base_.angle_rad) ||
        !std::isfinite(pitch_.angle_rad) || !std::isfinite(main_imu_gyro_z_radps) ||
        !std::isfinite(base_imu_gyro_radps))
    {
        reset_control_outputs();
        return false;
    }

    if (dual_.active_epoch == 0U)
    {
        if (++dual_.last_epoch == 0U)
            ++dual_.last_epoch;
        dual_.active_epoch = dual_.last_epoch;
    }
    yaw_.offset_rad = current_yaw_offset_rad();

    base_.loop.speed_radps = base_.speed_lpf.update(base_imu_gyro_radps, DT_SEC);
    dual_.state.raw_speed_radps = main_imu_gyro_z_radps - base_imu_gyro_radps;
    const float q_dot_alpha = dual_.alpha_cache.get(cfg::gimbal.dual_yaw.filter.relative_speed_tau_sec, DT_SEC);
    dual_.state.speed_radps +=
        q_dot_alpha * (dual_.state.raw_speed_radps - dual_.state.speed_radps);

    if (mode == OnmiGimbalMode::MANUAL)
    {

        const float q_deadband = std::fabs(cfg::gimbal.base.manual.q_deadband_rad);
        const float q_effective = std::copysign(
            std::fmax(std::fabs(yaw_.offset_rad) - q_deadband, 0.0f), yaw_.offset_rad);
        manual_.q_rad = q_effective;
        const float physical_speed_ref = clamp_speed_radps(
            cfg::gimbal.base.manual.q_kp_radps_per_rad * q_effective, cfg::gimbal.base.manual.speed_limit_radps);
        const float signed_speed_ref = physical_speed_ref;
        manual_.raw_ref_radps = signed_speed_ref;

        if (!manual_.ready)
        {
            manual_.planner.reset(base_.loop.speed_radps, 0.0f);
            manual_.ready = true;
        }
        base_.loop.raw_ref_radps = signed_speed_ref;
        base_.loop.ref_radps = manual_.planner.update(signed_speed_ref, DT_SEC);

        base_.loop.torque_nm =
            base_.speed_pid.update(base_.loop.ref_radps, base_.loop.speed_radps, DT_SEC);
    }
    else if (mode == OnmiGimbalMode::SENTRY && cfg::gimbal.sentry.enabled)
    {

        manual_.ready = false;
        manual_.q_rad = 0.0f;
        manual_.raw_ref_radps = 0.0f;
        const float physical_speed_ref =
            clamp_speed_radps(cfg::gimbal.sentry.base_cruise_speed_radps, cfg::gimbal.base.mit.speed_limit_radps);
        base_.loop.raw_ref_radps = physical_speed_ref;
        base_.loop.ref_radps = base_.loop.raw_ref_radps;
        base_.loop.torque_nm =
            base_.speed_pid.update(base_.loop.ref_radps, base_.loop.speed_radps, DT_SEC);
    }
    else if (mode == OnmiGimbalMode::VISION)
    {

        manual_.ready = false;
        manual_.q_rad = 0.0f;
        manual_.raw_ref_radps = 0.0f;
        update_vis_base_planner(DT_SEC);
        const auto hold_output = vision_.angle_hold.update(
            base_.angle_rad, base_.loop.speed_radps,
            base_.angle_rad + vision_.q.request_rad - cfg::gimbal.vision.q.center_rad, base_.loop.ref_radps,
            vision_.q.center_weight, cfg::gimbal.vision.base.speed_limit_radps, DT_SEC);
        base_.loop.ref_radps = hold_output.reference_speed_radps;
        base_.loop.torque_nm =
            base_.speed_pid.update(base_.loop.ref_radps, base_.loop.speed_radps, DT_SEC);
    }
    else
    {

        manual_.ready = false;
        manual_.q_rad = 0.0f;
        manual_.raw_ref_radps = 0.0f;
        base_.loop.raw_ref_radps = 0.0f;
        base_.loop.ref_radps = 0.0f;
        base_.loop.torque_nm = 0.0f;
        dual_.state.reaction_nm = 0.0f;
    }

    const bool sentry_yaw_encoder_fb = mode == OnmiGimbalMode::SENTRY;

    ALG::Omni::TimePid &active_yaw_angle_pid =
        sentry_yaw_encoder_fb ? yaw_.sentry_angle_pid : yaw_.angle_pid;
    ALG::Omni::TimePid &active_yaw_speed_pid =
        sentry_yaw_encoder_fb ? yaw_.sentry_speed_pid : yaw_.speed_pid;
    if (sentry_yaw_encoder_fb &&
        (!std::isfinite(yaw_.motor.angle_rad) || !std::isfinite(yaw_.motor.speed_radps)))
    {
        reset_control_outputs();
        return false;
    }
    const float yaw_fb_rad = sentry_yaw_encoder_fb ? yaw_.motor.angle_rad : yaw_.angle_rad;
    const float yaw_ref_rad = shortest_setpoint_rad(yaw_.ref_rad, yaw_fb_rad);
    const float yaw_fb_rate_radps =
        sentry_yaw_encoder_fb ? yaw_.motor.speed_radps : main_imu_gyro_z_radps;
    if (mode == OnmiGimbalMode::VISION)
    {

        const float omega_ref = DualYawAlgorithm::outward_at_stop(
                                    vision_.ref.speed_radps, yaw_.ref_offset_rad, SAFETY_YAW_MECH_LIMIT_RAD)
                                    ? 0.0f : vision_.ref.speed_radps;
        const float alpha_ref = DualYawAlgorithm::outward_at_stop(
                                    vision_.ref.accel_radps2, yaw_.ref_offset_rad, SAFETY_YAW_MECH_LIMIT_RAD)
                                    ? 0.0f : vision_.ref.accel_radps2;

        yaw_.loop.raw_ref_radps = omega_ref;
        yaw_.loop.ref_radps = omega_ref;
        yaw_.loop.speed_radps = main_imu_gyro_z_radps;
        ALG::Omni::YawAutoLqrEsoController::Feedback feedback{};
        feedback.theta_rad = yaw_fb_rad;
        feedback.omega_rad_s = main_imu_gyro_z_radps;
        feedback.tau_meas_nm = measured_yaw_torque_nm(yaw_fb);
        feedback.fb_ok = true;

        ALG::Omni::YawAutoLqrEsoController::Reference reference{};
        reference.theta_rad = yaw_ref_rad;
        reference.omega_rad_s = omega_ref;
        reference.alpha_rad_s2 = alpha_ref;

        const auto output = yaw_.auto_ctrl.update(feedback, reference, DT_SEC);
        yaw_.loop.auto_torque_nm = output.tau_cmd_nm;
        yaw_.loop.torque_nm =
            clamp_by_abs_limit(yaw_.loop.auto_torque_nm, yaw_.torque_converter.torque_limit_Nm());

        yaw_.loop.manual_torque_nm = 0.0f;
        yaw_.loop.cmd_raw = yaw_.torque_converter.torque_to_command(yaw_.loop.torque_nm);
    }
    else
    {
        yaw_.auto_ctrl.reset(yaw_fb_rad, yaw_fb_rate_radps);
        yaw_.loop.torque_nm = 0.0f;
        yaw_.loop.auto_torque_nm = 0.0f;
        const float yaw_angle_output_radps =
            clamp_speed_radps(active_yaw_angle_pid.update(yaw_ref_rad, yaw_fb_rad, DT_SEC),
                              cfg::gimbal.yaw.limits.speed_limit_radps);
        yaw_.loop.raw_ref_radps = yaw_angle_output_radps;
        if (!yaw_.loop.ref_ready)
        {
            yaw_.loop.ref_radps = 0.0f;
            yaw_.loop.ref_ready = true;
        }
        yaw_.loop.ref_radps = slew_limit(yaw_.loop.ref_radps, yaw_.loop.raw_ref_radps,
                                         cfg::gimbal.yaw.limits.ref_accel_limit_radps2 * DT_SEC);
        yaw_.loop.speed_radps = yaw_fb_rate_radps;
        yaw_.loop.manual_torque_nm =
            active_yaw_speed_pid.update(yaw_.loop.ref_radps, yaw_.loop.speed_radps, DT_SEC);
        yaw_.loop.torque_nm = yaw_.loop.manual_torque_nm;
        yaw_.loop.cmd_raw = yaw_.torque_converter.torque_to_command(yaw_.loop.manual_torque_nm);
    }

    // 正常工况中到达机械边界后禁止继续向外驱动，仍可回到有效区间。
    if (DualYawAlgorithm::outward_at_stop(yaw_.loop.cmd_raw, yaw_.offset_rad, SAFETY_YAW_MECH_LIMIT_RAD))
        yaw_.loop.cmd_raw = 0;

    if (mode == OnmiGimbalMode::VISION || mode == OnmiGimbalMode::SENTRY)
    {
        const auto &reaction_config = cfg::gimbal.dual_yaw.reaction;
        const auto &motor = cfg::gimbal.yaw.motor;
        const auto &mit = cfg::gimbal.base.mit;
        DualYawAlgorithm::ReactionOutput reaction{};
        if (reaction_config.calibration_verified)
        {
            const auto commands = sentry_data.yaw_submissions.read();
            const float feedback_nm = base_.loop.torque_nm + mit.torque_offset_nm;
            const auto now_ms = Sentry::Time::now_ms();
            const auto torque_sample = [now_ms, epoch = dual_.active_epoch](
                const Sentry::DualYawTransport::SubmittedCommand &command) -> DualYawAlgorithm::SmallTorqueCommand
            {
                return {command.raw, now_ms - command.timestamp_ms,
                        Sentry::DualYawTransport::recent(command, now_ms, epoch)};
            };
            reaction = dual_.algorithm.update_reaction(
                reaction_config, torque_sample(commands.latest), torque_sample(commands.previous),
                motor.torque_constant_nm_per_a * motor.current_max_a / motor.command_max_raw,
                -mit.torque_limit_nm - feedback_nm, mit.torque_limit_nm - feedback_nm, DT_SEC);
        }
        // DOB 原模型使用 MIT 命令力矩域。标定后的 Small 反力矩按 Base 标度换到同一域。
        const float known_dist_nm = reaction.valid ? -reaction.small_estimate_nm / reaction_config.base_gamma : 0.0f;
        float torque_before_dist = base_.loop.torque_nm;
        if (reaction.valid)
        {
            const auto base_command = sentry_data.base_submission.read();
            if (Sentry::DualYawTransport::recent(base_command, Sentry::Time::now_ms(), dual_.active_epoch))
                torque_before_dist = Sentry::DualYawTransport::base_nominal_nm(base_command.raw);
        }
        base_.loop.dist_torque_nm = base_.disturbance.update(
            base_.loop.speed_radps, torque_before_dist, known_dist_nm, DT_SEC);
        base_.loop.torque_nm += base_.loop.dist_torque_nm;
        const float with_offset_nm = base_.loop.torque_nm + mit.torque_offset_nm;
        dual_.state.reaction_nm = DualYawAlgorithm::limit_reaction_to_headroom(
            reaction.base_feedforward_nm, -mit.torque_limit_nm - with_offset_nm, mit.torque_limit_nm - with_offset_nm);
        base_.loop.torque_nm += dual_.state.reaction_nm;
    }
    else
    {
        dual_.algorithm.reset_reaction();
        dual_.state.reaction_nm = 0.0f;
        base_.disturbance.reset(std::isfinite(base_.loop.speed_radps) ? base_.loop.speed_radps : 0.0f);
        base_.loop.dist_torque_nm = 0.0f;
    }

    const bool sentry_pitch_encoder_fb =
        mode == OnmiGimbalMode::SENTRY && !cfg::gimbal.sentry.pitch.use_imu_fb;
    ALG::Omni::TimePid &active_pitch_angle_pid =
        sentry_pitch_encoder_fb ? pitch_.sentry_angle_pid : pitch_.angle_pid;
    const float pitch_fb_rad = sentry_pitch_encoder_fb ? pitch_.motor.angle_rad : pitch_.angle_rad;
    const float pitch_control_ref_rad = sentry_pitch_encoder_fb
                                            ? shortest_setpoint_rad(pitch_.ref_rad, pitch_fb_rad)
                                            : pitch_.ref_rad;
    const float pitch_reference_speed_radps =
        active_pitch_angle_pid.update(pitch_control_ref_rad, pitch_fb_rad, DT_SEC);
    pitch_.loop.ref_radps =
        clamp_speed_radps(pitch_reference_speed_radps, cfg::gimbal.pitch.mit.speed_limit_radps);
    pitch_.loop.gravity_nm =
        cfg::gimbal.pitch.gravity.k_nm == 0.0f
            ? 0.0f
            : cfg::gimbal.pitch.gravity.k_nm *
                  pitch_.gravity_cosine.get(pitch_.angle_rad + cfg::gimbal.pitch.gravity.offset_rad);

    update_roll_control();

    base_.loop.torque_nm = clamp_by_abs_limit(base_.loop.torque_nm, cfg::gimbal.base.mit.torque_limit_nm);
    return roll_.ctrl.output().valid && std::isfinite(base_.loop.raw_ref_radps) &&
           std::isfinite(yaw_.loop.raw_ref_radps) && std::isfinite(pitch_.loop.ref_radps) &&
           std::isfinite(roll_.ref_radps) && std::isfinite(dual_.state.reaction_nm) &&
           std::isfinite(base_.loop.dist_torque_nm) && std::isfinite(yaw_.loop.torque_nm) &&
           std::isfinite(yaw_.loop.auto_torque_nm) && std::isfinite(yaw_.loop.manual_torque_nm) &&
           std::isfinite(base_.loop.torque_nm) && std::isfinite(pitch_.loop.gravity_nm) &&
           std::isfinite(roll_.ctrl.output().gravity_torque_nm) &&
           std::isfinite(roll_.ctrl.output().comp_torque_nm);
}

float GimbalCtrl::read_yaw_rad(const Sentry::IMUData &imu)
{
    return Sentry::Utils::normalize_angle(Sentry::Utils::deg_to_rad(imu.angle_deg[2]));
}

float GimbalCtrl::read_pitch_rad(const Sentry::IMUData &imu)
{
    return Sentry::Utils::deg_to_rad(imu.angle_deg[1]);
}

float GimbalCtrl::read_motor_rad(const Sentry::MotorFeedback &feedback)
{

    if (std::isfinite(feedback.output_angle_rad))
    {
        return Sentry::Utils::normalize_angle_0_2pi(feedback.output_angle_rad);
    }
    if (std::isfinite(feedback.rotor_angle_rad))
    {
        return Sentry::Utils::normalize_angle_0_2pi(feedback.rotor_angle_rad);
    }
    return 0.0f;
}

float GimbalCtrl::angle_error_rad(float ref_rad, float fb_rad)
{
    return Sentry::Utils::normalize_angle_error(ref_rad - fb_rad);
}

float GimbalCtrl::measured_yaw_torque_nm(const Sentry::MotorFeedback &yaw_fb) const
{
    if (std::isfinite(yaw_fb.motor_current_A))
    {
        return yaw_.torque_converter.current_to_torque_Nm(yaw_fb.motor_current_A);
    }
    if (std::isfinite(yaw_fb.out_torque_Nm))
    {
        return yaw_fb.out_torque_Nm;
    }
    return yaw_.torque_converter.command_to_torque_Nm(yaw_fb.torque_raw);
}

void GimbalCtrl::reset_pids(bool reset_roll)
{
    tracking_.gate.reset();
    base_.speed_pid.reset();
    sentry_.ready = false;
    sentry_.since_ms = 0U;
    manual_.planner.reset(0.0f, 0.0f);
    manual_.ready = false;
    reset_vis_base_planner();
    dual_.algorithm.reset_reaction();
    base_.disturbance.reset(std::isfinite(base_.loop.speed_radps) ? base_.loop.speed_radps : 0.0f);
    yaw_.angle_pid.reset();
    yaw_.speed_pid.reset();
    yaw_.sentry_angle_pid.reset();
    yaw_.sentry_speed_pid.reset();
    yaw_.auto_ctrl.reset();
    pitch_.angle_pid.reset();
    pitch_.sentry_angle_pid.reset();
    reset_tf_ctrls();
    if (reset_roll)
        reset_roll_reference(roll_.motor.angle_rad);
    reset_control_outputs();
}

void GimbalCtrl::set_roll_mode_ref(OnmiGimbalMode mode)
{
    roll_.ref_rad =
        mode == OnmiGimbalMode::TRANSFORM ? tf_.roll_ref_rad : cfg::gimbal.roll.reference.normal_rad;
}

void GimbalCtrl::configure_roll_ctrl()
{
    roll_.ctrl.configure({cfg::gimbal.roll.impedance.stiffness_nm_per_rad, cfg::gimbal.roll.impedance.damping_nms_rad,
                          cfg::gimbal.roll.impedance.transform_ratio, cfg::gimbal.roll.mit.speed_limit_radps,
                          cfg::gimbal.roll.mit.torque_limit_nm, cfg::gimbal.roll.gravity.k_nm,
                          cfg::gimbal.roll.gravity.offset_rad, cfg::gimbal.roll.mit.torque_offset_nm,
                          cfg::gimbal.roll.trajectory.max_speed_radps, cfg::gimbal.roll.trajectory.max_accel_radps2,
                          cfg::gimbal.roll.trajectory.max_jerk_radps3});
}

void GimbalCtrl::update_roll_control(bool update_reference, float hold_ref_rad)
{
    const bool normal_owner = tf_.fsm.state() == App::Onmi::TransformState::NORMAL;
    const auto &defaults = cfg::gimbal.roll.impedance;
    auto control_config = roll_.ctrl.config();
    control_config.stiffness_nm_per_rad = normal_owner
        ? defaults.stiffness_nm_per_rad
        : valid_tuning_value(gimbal_tf_tuning.roll.stiffness_nm_per_rad, defaults.stiffness_nm_per_rad, 0.0f, 500.0f);
    control_config.damping_nms_rad = normal_owner
        ? defaults.damping_nms_rad
        : valid_tuning_value(gimbal_tf_tuning.roll.damping_nms_rad, defaults.damping_nms_rad,
                             std::numeric_limits<float>::min(), 5.0f);
    control_config.tf_stiffness_ratio = normal_owner
        ? defaults.transform_ratio
        : valid_tuning_value(gimbal_tf_tuning.roll.transform_ratio, defaults.transform_ratio, 0.0f, 1.0f);
    roll_.ctrl.configure(control_config);

    const auto &result =
        roll_.ctrl.update(update_reference ? roll_.ref_rad : hold_ref_rad, roll_.motor.angle_rad,
                          roll_.motor.speed_radps, roll_.fb_ms, DT_SEC, normal_owner);
    roll_.planned_rad = result.reference_angle_rad;
    roll_.ref_radps = result.reference_speed_radps;
}

void GimbalCtrl::reset_roll_reference(float angle_rad)
{
    roll_.planned_rad =
        std::isfinite(angle_rad) ? Sentry::Utils::normalize_angle_0_2pi(angle_rad) : 0.0f;
    roll_.ctrl.reset(roll_.planned_rad);
}

void GimbalCtrl::reset_control_outputs()
{
    base_.loop = {};
    yaw_.loop = {};
    pitch_.loop = {};
    roll_.ref_radps = 0.0f;
    manual_.q_rad = 0.0f;
    manual_.raw_ref_radps = 0.0f;
    base_.speed_lpf.clear();
    dual_.state = {};
    dual_.active_epoch = 0U;
    dual_.algorithm.reset_reaction();
    vision_.ref = {};
    manual_.planner.reset(0.0f, 0.0f);
    manual_.ready = false;
    reset_vis_base_planner();
}

void GimbalCtrl::update_motor_feedback(MotorState &motor,
                                       const Sentry::MotorFeedback &feedback)
{
    motor.online = feedback.timestamp != 0U && feedback.is_online(SAFETY_MOTOR_FB_TIMEOUT_MS);
    if (motor.online)
        motor.angle_rad = read_motor_rad(feedback);
    motor.speed_radps = std::isfinite(feedback.output_speed_radps)
                            ? feedback.output_speed_radps
                            : std::numeric_limits<float>::quiet_NaN();
}

void GimbalCtrl::configure_gimbal_ctrls()
{
    const auto &fire_gate = cfg::gimbal.vision.fire_gate;
    tracking_.gate.configure({fire_gate.yaw_enter_rad, fire_gate.yaw_exit_rad,
                              fire_gate.pitch_enter_rad, fire_gate.pitch_exit_rad,
                              fire_gate.stable_hold_ms, fire_gate.status_timeout_ms});
    vision_.angle_hold.configure({

        cfg::gimbal.vision.base.hold.kp_radps_per_rad,

        cfg::gimbal.vision.base.hold.speed_limit_radps,

        cfg::gimbal.vision.base.hold.accel_limit_radps2,

        cfg::gimbal.vision.base.hold.motion_trend_cutoff_hz,

        cfg::gimbal.vision.base.hold.motion_speed_start_radps,

        cfg::gimbal.vision.base.hold.motion_speed_full_radps,

        cfg::gimbal.vision.base.hold.motion_rise_time_sec,

        cfg::gimbal.vision.base.hold.motion_release_time_sec,

        cfg::gimbal.vision.base.hold.anchor_follow_time_sec,

        cfg::gimbal.vision.base.hold.center_filter_time_sec,

        cfg::gimbal.vision.base.hold.ki_radps_per_rad_sec,

        cfg::gimbal.vision.base.hold.integral_limit_radps,

        cfg::gimbal.vision.base.hold.integral_release_time_sec,

        cfg::gimbal.vision.base.hold.integral_speed_start_radps,

        cfg::gimbal.vision.base.hold.integral_speed_full_radps,

    });
    yaw_.limit.set_limits(-SAFETY_YAW_MECH_LIMIT_RAD, SAFETY_YAW_MECH_LIMIT_RAD);
    pitch_.limit.set_limits(SAFETY_PITCH_MIN_RAD, SAFETY_PITCH_MAX_RAD);
    base_.speed_pid.set_config(ALG::Omni::TimePid::Config{
        cfg::gimbal.base.speed_pid.kp, cfg::gimbal.base.speed_pid.ki, cfg::gimbal.base.speed_pid.kd,
        cfg::gimbal.base.speed_pid.output_max, cfg::gimbal.base.speed_pid.output_min,
        cfg::gimbal.base.speed_pid.integral_max});
    yaw_.angle_pid.set_config(
        ALG::Omni::TimePid::Config{cfg::gimbal.yaw.angle_pid.kp, cfg::gimbal.yaw.angle_pid.ki,
                                   cfg::gimbal.yaw.angle_pid.kd, cfg::gimbal.yaw.angle_pid.output_max,
                                   cfg::gimbal.yaw.angle_pid.output_min, cfg::gimbal.yaw.angle_pid.integral_max});
    yaw_.angle_pid.set_integral_separation(cfg::gimbal.yaw.angle_pid.integral_separation_rad,
                                           cfg::gimbal.yaw.angle_pid.integral_reset_rad);
    yaw_.speed_pid.set_config(
        ALG::Omni::TimePid::Config{cfg::gimbal.yaw.speed_pid.kp, cfg::gimbal.yaw.speed_pid.ki,
                                   cfg::gimbal.yaw.speed_pid.kd, cfg::gimbal.yaw.motor.max_torque_nm(),
                                   -cfg::gimbal.yaw.motor.max_torque_nm(), cfg::gimbal.yaw.speed_pid.integral_max});
    yaw_.sentry_angle_pid.set_config(ALG::Omni::TimePid::Config{
        cfg::gimbal.sentry.yaw.encoder_angle_pid.kp, cfg::gimbal.sentry.yaw.encoder_angle_pid.ki,
        cfg::gimbal.sentry.yaw.encoder_angle_pid.kd, cfg::gimbal.sentry.yaw.encoder_angle_pid.output_max,
        cfg::gimbal.sentry.yaw.encoder_angle_pid.output_min,
        cfg::gimbal.sentry.yaw.encoder_angle_pid.integral_max});
    yaw_.sentry_angle_pid.set_integral_separation(
        cfg::gimbal.sentry.yaw.encoder_angle_pid.integral_separation_rad,
        cfg::gimbal.sentry.yaw.encoder_angle_pid.integral_reset_rad);
    yaw_.sentry_speed_pid.set_config(ALG::Omni::TimePid::Config{
        cfg::gimbal.sentry.yaw.encoder_speed_pid.kp, cfg::gimbal.sentry.yaw.encoder_speed_pid.ki,
        cfg::gimbal.sentry.yaw.encoder_speed_pid.kd, cfg::gimbal.sentry.yaw.encoder_speed_pid.output_max,
        cfg::gimbal.sentry.yaw.encoder_speed_pid.output_min,
        cfg::gimbal.sentry.yaw.encoder_speed_pid.integral_max});
    pitch_.angle_pid.set_config(ALG::Omni::TimePid::Config{
        cfg::gimbal.pitch.angle_pid.kp, cfg::gimbal.pitch.angle_pid.ki, cfg::gimbal.pitch.angle_pid.kd,
        cfg::gimbal.pitch.angle_pid.output_max_radps, cfg::gimbal.pitch.angle_pid.output_min_radps,
        cfg::gimbal.pitch.angle_pid.integral_max_rad_s});
    pitch_.angle_pid.set_integral_separation(cfg::gimbal.pitch.angle_pid.integral_separation_rad,
                                             cfg::gimbal.pitch.angle_pid.integral_reset_rad);
    pitch_.sentry_angle_pid.set_config(ALG::Omni::TimePid::Config{
        cfg::gimbal.sentry.pitch.encoder_angle_pid.kp, cfg::gimbal.sentry.pitch.encoder_angle_pid.ki,
        cfg::gimbal.sentry.pitch.encoder_angle_pid.kd,
        cfg::gimbal.sentry.pitch.encoder_angle_pid.output_max_radps,
        cfg::gimbal.sentry.pitch.encoder_angle_pid.output_min_radps,
        cfg::gimbal.sentry.pitch.encoder_angle_pid.integral_max_rad_s});
    pitch_.sentry_angle_pid.set_integral_separation(
        cfg::gimbal.sentry.pitch.encoder_angle_pid.integral_separation_rad,
        cfg::gimbal.sentry.pitch.encoder_angle_pid.integral_reset_rad);
    update_tf_tuning();
    configure_roll_ctrl();
    manual_.planner.configure(
        {cfg::gimbal.base.manual.speed_limit_radps, cfg::gimbal.base.manual.accel_limit_radps2,
         cfg::gimbal.base.manual.accel_limit_radps2, cfg::gimbal.base.manual.jerk_limit_radps3});
    vision_.planner.configure({cfg::gimbal.vision.base.speed_limit_radps, cfg::gimbal.vision.base.accel_limit_radps2,
                               cfg::gimbal.vision.base.accel_limit_radps2, cfg::gimbal.vision.base.jerk_limit_radps3});
    base_.disturbance.configure({cfg::gimbal.base.observer.nominal_inertia_kgm2,
                                 cfg::gimbal.base.observer.nominal_damping_nms_rad,
                                 cfg::gimbal.base.observer.bandwidth_rad_s, cfg::gimbal.base.observer.comp_gain,
                                 cfg::gimbal.base.observer.comp_limit_nm});
    yaw_.auto_ctrl.configure({cfg::gimbal.yaw.auto_control.j_kg_m2,
                              cfg::gimbal.yaw.auto_control.b_nms_rad,
                              cfg::gimbal.yaw.auto_control.k_theta,
                              cfg::gimbal.yaw.auto_control.k_omega,
                              cfg::gimbal.yaw.auto_control.k_i,
                              cfg::gimbal.yaw.auto_control.theta_integral_limit_rad_s,
                              cfg::gimbal.yaw.auto_control.ff_gain,
                              cfg::gimbal.yaw.auto_control.tau_coulomb_nm,
                              cfg::gimbal.yaw.auto_control.coulomb_smooth_rad_s,
                              cfg::gimbal.yaw.auto_control.eso_bandwidth_rad_s,
                              cfg::gimbal.yaw.auto_control.eso_comp_gain,
                              cfg::gimbal.yaw.auto_control.eso_comp_limit_nm,
                              cfg::gimbal.yaw.auto_control.eso_omega_gate_rad_s,
                              cfg::gimbal.yaw.auto_control.eso_alpha_gate_rad_s2,
                              cfg::gimbal.yaw.auto_control.tau_bias_ki,
                              cfg::gimbal.yaw.auto_control.tau_bias_limit_nm,
                              cfg::gimbal.yaw.auto_control.tau_meas_lpf_alpha,
                              cfg::gimbal.yaw.auto_control.theta_deadband_rad,
                              cfg::gimbal.yaw.motor.max_torque_nm(),
                              -cfg::gimbal.yaw.motor.max_torque_nm(),
                              cfg::gimbal.yaw.motor.max_torque_nm(),
                              cfg::gimbal.yaw.auto_control.torque_slew_rate_nm_s,
                              cfg::gimbal.yaw.auto_control.eso_enable,
                              cfg::gimbal.yaw.auto_control.eso_comp_enable,
                              cfg::gimbal.yaw.auto_control.torque_slew_enable,
                              cfg::gimbal.yaw.auto_control.omega_deadband_rad_s,
                              cfg::gimbal.yaw.auto_control.reference_speed_deadband_rad_s});
    yaw_.torque_converter.configure({cfg::gimbal.yaw.motor.torque_constant_nm_per_a, cfg::gimbal.yaw.motor.current_max_a,
                                     cfg::gimbal.yaw.motor.command_max_raw, cfg::gimbal.yaw.motor.command_limit_raw});
}
