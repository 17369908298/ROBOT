#include "RtosTask/gimbal_control.hpp"
#include "communication/robot_data.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

using OnmiGimbalDetail::clamp_by_abs_limit;
using OnmiGimbalDetail::DT7_CH_RIGHT_X;
using OnmiGimbalDetail::DT7_CH_RIGHT_Y;

bool GimbalCtrl::set_ref(OnmiGimbalMode mode, const Sentry::RemoteData &remote,
                         const Sentry::IMUData &main_imu, const Sentry::IMUData &base_imu,
                         const App::Vision::VisionControlRequest &vision)
{
    switch (mode)
    {
    case OnmiGimbalMode::STOP:
    case OnmiGimbalMode::COUNT:
        return set_idle_ref();

    case OnmiGimbalMode::ARMING:
        return set_idle_ref();

    case OnmiGimbalMode::MANUAL:
        return set_manual_ref(remote, main_imu, base_imu);

    case OnmiGimbalMode::VISION:
        return set_vis_ref(main_imu, base_imu, vision);

    case OnmiGimbalMode::SENTRY:
        return set_sentry_ref(main_imu, base_imu);

    case OnmiGimbalMode::TRANSFORM:
        return false;
    }
    return false;
}

bool GimbalCtrl::set_idle_ref()
{
    yaw_.ref_rad = yaw_.angle_rad;
    yaw_.aim_rad = yaw_.ref_rad;
    yaw_.offset_rad = current_yaw_offset_rad();
    yaw_.limit.reset(yaw_.offset_rad);
    yaw_.ref_offset_rad = yaw_.limit.target();
    pitch_.limit.reset(pitch_.angle_rad);
    pitch_.ref_rad = pitch_.limit.target();
    roll_.ref_rad = roll_.motor.angle_rad;
    reset_control_outputs();
    return true;
}

bool GimbalCtrl::set_manual_ref(const Sentry::RemoteData &remote, const Sentry::IMUData &main_imu,
                                const Sentry::IMUData &base_imu)
{
    if (state_.stopped && !sync_refs_from_imus(main_imu, base_imu))
    {
        return false;
    }

    const float yaw_input = apply_deadband(remote_channel_normalized(remote, DT7_CH_RIGHT_X),
                                           cfg::gimbal.input.analog_deadband);
    const float pitch_input = apply_deadband(remote_channel_normalized(remote, DT7_CH_RIGHT_Y),
                                             cfg::gimbal.input.analog_deadband);

    const float yaw_delta_rad = cfg::gimbal.input.yaw_stick_sign * yaw_input * cfg::gimbal.yaw.limits.rate_radps * DT_SEC;

    const float desired_yaw_ref_rad =
        Sentry::Utils::normalize_angle_0_2pi(yaw_.aim_rad + yaw_delta_rad);
    if (!set_yaw_ref_from_global(desired_yaw_ref_rad))
    {
        return false;
    }

    yaw_.aim_rad = yaw_.ref_rad;

    const float pitch_delta_rad = pitch_input * cfg::gimbal.pitch.limits.rate_radps * DT_SEC;
    pitch_.ref_rad = pitch_.limit.update(pitch_delta_rad);

    set_roll_mode_ref(OnmiGimbalMode::MANUAL);

    return std::isfinite(yaw_.ref_rad) && std::isfinite(pitch_.ref_rad) &&
           std::isfinite(roll_.ref_rad);
}

bool GimbalCtrl::set_vis_ref(const Sentry::IMUData &main_imu, const Sentry::IMUData &base_imu,
                             const App::Vision::VisionControlRequest &vision)
{
    if (state_.stopped && !sync_refs_from_imus(main_imu, base_imu))
    {
        return false;
    }
    set_roll_mode_ref(OnmiGimbalMode::VISION);

    if (!vis_lock_active(vision))
    {

        const bool mode_glitch_hold = vision_.mode.active && vision_.mode.falling;
        const float current_offset_rad = current_yaw_offset_rad();
        const float desired_delta_rad = angle_error_rad(yaw_.aim_rad, yaw_.angle_rad);
        const bool hold = (vision_.lock.loss_hold || mode_glitch_hold) &&
                          std::isfinite(yaw_.aim_rad) && std::isfinite(pitch_.ref_rad) &&
                          std::isfinite(current_offset_rad) && std::isfinite(desired_delta_rad) &&
                          std::isfinite(roll_.ref_rad);
        vision_.ref.speed_radps = 0.0f;
        vision_.ref.accel_radps2 = 0.0f;
        if (hold)
        {
            vision_.q.request_rad = wrap_angle_rad(current_offset_rad + desired_delta_rad);
            vision_.q.predicted_rad = vision_.q.request_rad;
        }
        return hold;
    }

    const float incoming_ref_rad = Sentry::Utils::normalize_angle_0_2pi(vision.yaw_angle_rad);
    if (!vision_.base.centering)
    {
        yaw_.aim_rad = incoming_ref_rad;
        vision_.ref.speed_radps =
            clamp_speed_radps(vision.yaw_speed_radps, cfg::gimbal.yaw.limits.speed_limit_radps);
        vision_.ref.accel_radps2 =
            clamp_by_abs_limit(vision.yaw_accel_radps2, cfg::gimbal.yaw.limits.ref_accel_limit_radps2);
    }
    else
    {

        yaw_.aim_rad = vision_.base.init_rad;
        vision_.ref.speed_radps = 0.0f;
        vision_.ref.accel_radps2 = 0.0f;
    }
    const float current_offset_rad = current_yaw_offset_rad();
    const float desired_delta_rad = angle_error_rad(yaw_.aim_rad, yaw_.angle_rad);
    if (!std::isfinite(current_offset_rad) || !std::isfinite(desired_delta_rad))
    {
        return false;
    }

    vision_.q.request_rad = wrap_angle_rad(current_offset_rad + desired_delta_rad);
    vision_.q.predicted_rad =
        vision_.q.request_rad + vision_.ref.speed_radps * cfg::gimbal.vision.q.predict_time_sec +
        0.5f * vision_.ref.accel_radps2 * cfg::gimbal.vision.q.predict_time_sec * cfg::gimbal.vision.q.predict_time_sec;
    const float pitch_ref_rad =
        Sentry::Utils::clamp(vision.pitch_angle_rad, SAFETY_PITCH_MIN_RAD, SAFETY_PITCH_MAX_RAD);
    pitch_.limit.reset(pitch_ref_rad);
    pitch_.ref_rad = pitch_.limit.target();
    if (!set_yaw_ref_from_global(yaw_.aim_rad) || !std::isfinite(pitch_.ref_rad) ||
        !std::isfinite(roll_.ref_rad))
    {
        return false;
    }

    if (!vision_.lock.active)
    {
        vision_.lock.active = true;
        begin_vis_init_lock_centering();
    }
    return true;
}

bool GimbalCtrl::set_sentry_ref(const Sentry::IMUData &main_imu, const Sentry::IMUData &base_imu)
{

    const bool need_init_sync = state_.stopped && !sentry_.ready;
    if (need_init_sync && !sync_refs_from_imus(main_imu, base_imu))
    {
        return false;
    }

    if (!sentry_.ready)
    {

        sentry_.ready = true;
        sentry_.since_ms = Sentry::Time::now_ms();
    }

    set_roll_mode_ref(OnmiGimbalMode::SENTRY);
    if (!cfg::gimbal.sentry.enabled)
    {

        yaw_.ref_offset_rad = current_yaw_offset_rad();
        yaw_.ref_rad = yaw_.motor.angle_rad;
        yaw_.aim_rad = yaw_.ref_rad;
        pitch_.ref_rad = cfg::gimbal.sentry.pitch.use_imu_fb ? pitch_.angle_rad : pitch_.motor.angle_rad;
        return std::isfinite(yaw_.ref_offset_rad) && std::isfinite(pitch_.ref_rad) &&
               std::isfinite(roll_.ref_rad);
    }

    const std::uint32_t now_ms = Sentry::Time::now_ms();
    const float elapsed_sec = static_cast<float>(now_ms - sentry_.since_ms) * 0.001f;
    const float yaw_phase =
        Sentry::Utils::Constants::TWO_PI * cfg::gimbal.sentry.yaw.frequency_hz * elapsed_sec;
    const float pitch_phase =
        Sentry::Utils::Constants::TWO_PI * cfg::gimbal.sentry.pitch.frequency_hz * elapsed_sec;
    const float sentry_yaw_offset_rad = Sentry::Utils::clamp(
        cfg::gimbal.sentry.yaw.center_rad + cfg::gimbal.sentry.yaw.amplitude_rad * std::sin(yaw_phase),
        cfg::gimbal.sentry.yaw.min_rad, cfg::gimbal.sentry.yaw.max_rad);
    const float sentry_pitch_ref_rad = Sentry::Utils::clamp(
        cfg::gimbal.sentry.pitch.center_rad + cfg::gimbal.sentry.pitch.amplitude_rad * std::sin(pitch_phase),
        cfg::gimbal.sentry.pitch.min_rad, cfg::gimbal.sentry.pitch.max_rad);

    pitch_.ref_rad = sentry_pitch_ref_rad;
    return set_sentry_yaw_ref_from_offset(sentry_yaw_offset_rad) && std::isfinite(pitch_.ref_rad) &&
           std::isfinite(roll_.ref_rad);
}

void GimbalCtrl::begin_mode_switch_blend(OnmiGimbalMode current_mode, std::uint32_t now_ms)
{
    if (cfg::gimbal.mode.blend_ms == 0U)
    {
        blend_.active = false;
        return;
    }

    const bool sentry_yaw_fb = current_mode == OnmiGimbalMode::SENTRY;
    const float measured_yaw_rad = sentry_yaw_fb ? yaw_.motor.angle_rad : yaw_.angle_rad;
    const bool sentry_pitch_encoder_fb =
        current_mode == OnmiGimbalMode::SENTRY && !cfg::gimbal.sentry.pitch.use_imu_fb;
    const float measured_pitch_rad =
        sentry_pitch_encoder_fb ? pitch_.motor.angle_rad : pitch_.angle_rad;

    blend_.yaw_rad = measured_yaw_rad;
    blend_.pitch_rad = measured_pitch_rad;
    if (!std::isfinite(blend_.yaw_rad))
    {
        blend_.yaw_rad = 0.0f;
    }
    if (!std::isfinite(blend_.pitch_rad))
    {
        blend_.pitch_rad = 0.0f;
    }
    blend_.since_ms = now_ms;
    blend_.active = true;
}

void GimbalCtrl::update_mode_switch_blend(std::uint32_t now_ms)
{
    if (!blend_.active)
    {
        return;
    }

    const std::uint32_t duration_ms = cfg::gimbal.mode.blend_ms;
    const std::uint32_t elapsed_ms = now_ms - blend_.since_ms;
    const float alpha =
        duration_ms == 0U
            ? 1.0f
            : Sentry::Utils::clamp(static_cast<float>(elapsed_ms) / static_cast<float>(duration_ms),
                                   0.0f, 1.0f);

    if (std::isfinite(yaw_.ref_rad))
    {
        const float delta = angle_error_rad(yaw_.ref_rad, blend_.yaw_rad);
        yaw_.ref_rad = Sentry::Utils::normalize_angle_0_2pi(blend_.yaw_rad + delta * alpha);
    }
    if (std::isfinite(pitch_.ref_rad))
    {
        pitch_.ref_rad = blend_.pitch_rad + (pitch_.ref_rad - blend_.pitch_rad) * alpha;
    }

    if (alpha >= 1.0f)
    {
        blend_.active = false;
    }
}

float GimbalCtrl::current_yaw_offset_rad() const
{
    const float rel_rad = encoder_rel_yaw_rad();
    return std::isfinite(rel_rad) ? rel_rad : 0.0f;
}

bool GimbalCtrl::set_sentry_yaw_ref_from_offset(float ref_offset_rad)
{
    const float current_offset_rad = current_yaw_offset_rad();
    if (!std::isfinite(ref_offset_rad) || !std::isfinite(current_offset_rad))
    {
        return false;
    }

    yaw_.limit.reset(current_offset_rad);
    yaw_.ref_offset_rad = yaw_.limit.update(ref_offset_rad - current_offset_rad);
    yaw_.offset_rad = current_offset_rad;
    yaw_.ref_rad =
        Sentry::Utils::normalize_angle_0_2pi(cfg::gimbal.yaw.encoder.zero_rad + yaw_.ref_offset_rad);
    yaw_.aim_rad = yaw_.ref_rad;
    return std::isfinite(yaw_.ref_offset_rad) && std::isfinite(yaw_.ref_rad);
}

float GimbalCtrl::encoder_rel_yaw_rad() const
{
    if (!std::isfinite(yaw_.motor.angle_rad))
    {
        return std::numeric_limits<float>::quiet_NaN();
    }

    const float rel_rad = angle_error_rad(yaw_.motor.angle_rad, cfg::gimbal.yaw.encoder.zero_rad);
    return wrap_angle_rad(rel_rad);
}

bool GimbalCtrl::set_yaw_ref_from_global(float desired_ref_rad)
{
    const float current_offset_rad = current_yaw_offset_rad();
    if (!std::isfinite(desired_ref_rad) || !std::isfinite(yaw_.angle_rad) ||
        !std::isfinite(base_.angle_rad) || !std::isfinite(current_offset_rad))
    {
        return false;
    }

    const float desired_delta_rad = angle_error_rad(desired_ref_rad, yaw_.angle_rad);
    yaw_.limit.reset(current_offset_rad);
    yaw_.ref_offset_rad = yaw_.limit.update(desired_delta_rad);
    yaw_.ref_rad = Sentry::Utils::normalize_angle_0_2pi(yaw_.angle_rad +
                                                        (yaw_.ref_offset_rad - current_offset_rad));
    yaw_.offset_rad = current_offset_rad;
    return std::isfinite(yaw_.ref_offset_rad) && std::isfinite(yaw_.ref_rad);
}

bool GimbalCtrl::set_yaw_ref_from_offset(float ref_offset_rad)
{
    const float current_offset_rad = current_yaw_offset_rad();
    if (!std::isfinite(ref_offset_rad) || !std::isfinite(yaw_.angle_rad) ||
        !std::isfinite(current_offset_rad))
    {
        return false;
    }

    yaw_.limit.reset(current_offset_rad);
    yaw_.ref_offset_rad = yaw_.limit.update(ref_offset_rad - current_offset_rad);
    yaw_.ref_rad = Sentry::Utils::normalize_angle_0_2pi(yaw_.angle_rad +
                                                        (yaw_.ref_offset_rad - current_offset_rad));
    yaw_.aim_rad = yaw_.ref_rad;
    yaw_.offset_rad = current_offset_rad;
    return std::isfinite(yaw_.ref_offset_rad) && std::isfinite(yaw_.ref_rad);
}

bool GimbalCtrl::set_refs_from_imus(const Sentry::IMUData &main_imu,
                                    const Sentry::IMUData &base_imu)
{
    const float main_yaw_rad = read_yaw_rad(main_imu);
    const float base_rad = Sentry::Utils::normalize_angle_0_2pi(
        Sentry::Utils::deg_to_rad(base_imu.angle_deg[cfg::gimbal.input.base_imu_yaw_axis]));
    const float pitch_rad = read_pitch_rad(main_imu);
    const float roll_rad = roll_.motor.angle_rad;
    if (!std::isfinite(main_yaw_rad) || !std::isfinite(base_rad) || !std::isfinite(pitch_rad) ||
        !std::isfinite(roll_rad))
    {
        return false;
    }

    yaw_.ref_rad = Sentry::Utils::normalize_angle_0_2pi(main_yaw_rad);
    yaw_.aim_rad = yaw_.ref_rad;
    yaw_.offset_rad = current_yaw_offset_rad();
    yaw_.limit.reset(yaw_.offset_rad);
    yaw_.ref_offset_rad = yaw_.limit.target();
    pitch_.limit.reset(pitch_rad);
    pitch_.ref_rad = pitch_.limit.target();
    roll_.ref_rad = roll_rad;
    return true;
}

bool GimbalCtrl::sync_refs_from_imus(const Sentry::IMUData &main_imu,
                                     const Sentry::IMUData &base_imu)
{
    if (!set_refs_from_imus(main_imu, base_imu))
    {
        return false;
    }
    reset_pids(false);
    state_.stopped = false;
    return true;
}

namespace
{

constexpr std::uint32_t kVisionInitialAcquireMaxMs = 300U;

}

void GimbalCtrl::update_vis_base_planner(float dt_sec)
{

    if (!std::isfinite(dt_sec) || dt_sec <= 0.0f || !std::isfinite(base_.loop.speed_radps) ||
        !std::isfinite(vision_.q.request_rad) || !std::isfinite(vision_.q.predicted_rad) ||
        !std::isfinite(yaw_.aim_rad))
    {
        vision_.trend.accel_radps2 = 0.0f;
        vision_.q.center_speed_radps = 0.0f;
        base_.loop.raw_ref_radps = 0.0f;
        base_.loop.ref_radps = 0.0f;
        return;
    }

    const std::uint32_t dt_ms =
        std::max<std::uint32_t>(1U, static_cast<std::uint32_t>(dt_sec * 1000.0f));
    if (!vision_.base.ready)
    {
        vision_.planner.reset(base_.loop.speed_radps, 0.0f);
        vision_.base.ready = true;
        record_vis_base_state_switch(vision_.base.centering ? VisionBigYawState::ACQUIRE
                                                            : VisionBigYawState::TRACK);
        vision_.base.acquire_ms = 0U;
        vision_.base.hold_ms = 0U;
        if (!std::isfinite(vision_.trend.angle_rad))
        {
            vision_.trend.angle_rad = yaw_.aim_rad;
        }
    }

    const float q_error = vision_.q.predicted_rad - cfg::gimbal.vision.q.center_rad;
    vision_.q.error_rad = q_error;
    const float q_abs = std::fabs(q_error);
    const float q_start = std::fabs(cfg::gimbal.vision.q.soft_start_rad);
    const float q_full = std::fmax(q_start + 1.0e-4f, std::fabs(cfg::gimbal.vision.q.soft_full_rad));
    float q_weight = 0.0f;
    if (q_abs >= q_full)
    {
        q_weight = 1.0f;
    }
    else if (q_abs > q_start)
    {
        const float x = (q_abs - q_start) / (q_full - q_start);
        q_weight = x * x * (3.0f - 2.0f * x);
    }
    vision_.q.center_weight = q_weight;

    const float normal_wn = std::fmax(cfg::gimbal.vision.base.trend.bandwidth_rad_s, 0.01f);
    const float fast_wn = std::fmax(cfg::gimbal.vision.base.fast_trend.bandwidth_rad_s, normal_wn);
    const float wn = normal_wn + (fast_wn - normal_wn) * q_weight;
    const float zeta = std::fmax(cfg::gimbal.vision.base.trend.damping, 0.1f);
    const float trend_error = angle_error_rad(yaw_.aim_rad, vision_.trend.angle_rad);

    vision_.trend.accel_radps2 =
        wn * wn * trend_error - 2.0f * zeta * wn * vision_.trend.speed_radps;
    vision_.trend.accel_radps2 =
        clamp_by_abs_limit(vision_.trend.accel_radps2, cfg::gimbal.vision.base.trend.accel_limit_radps2);
    vision_.trend.speed_radps += vision_.trend.accel_radps2 * dt_sec;
    vision_.trend.speed_radps =
        clamp_speed_radps(vision_.trend.speed_radps, cfg::gimbal.vision.base.speed_limit_radps);
    vision_.trend.angle_rad =
        wrap_angle_rad(vision_.trend.angle_rad + vision_.trend.speed_radps * dt_sec);

    vision_.q.center_speed_radps = cfg::gimbal.vision.q.centering_kp_radps_per_rad * q_error * q_weight;

    const float trend_base_speed = vision_.trend.speed_radps;
    vision_.trend.base_speed_radps = trend_base_speed;
    const float unplanned_speed = clamp_speed_radps(trend_base_speed + vision_.q.center_speed_radps,
                                                    cfg::gimbal.vision.base.speed_limit_radps);
    vision_.base.raw_ref_radps = unplanned_speed;
    base_.loop.raw_ref_radps = unplanned_speed;
    base_.loop.ref_radps = vision_.planner.update(base_.loop.raw_ref_radps, dt_sec);

    vision_.base.acquire_ms =
        std::min<std::uint32_t>(0xFFFFFFFFU - dt_ms, vision_.base.acquire_ms) + dt_ms;

    if (vision_.state != VisionBigYawState::ACQUIRE)
    {
        return;
    }

    const bool q_centered = std::fabs(q_error) <= std::fabs(cfg::gimbal.vision.acquire.q_tol_rad);
    const bool base_slow =
        std::fabs(base_.loop.speed_radps) <= std::fabs(cfg::gimbal.vision.acquire.base_speed_tol_radps);
    const bool yaw_slow =
        std::fabs(yaw_.loop.speed_radps) <= std::fabs(cfg::gimbal.vision.acquire.yaw_speed_tol_radps);
    if (q_centered && base_slow && yaw_slow)
    {
        vision_.base.hold_ms =
            std::min<std::uint32_t>(0xFFFFFFFFU - dt_ms, vision_.base.hold_ms) + dt_ms;
        if (vision_.base.hold_ms >= cfg::gimbal.vision.acquire.acquire_hold_ms)
        {
            vision_.base.centering = false;
            record_vis_base_state_switch(VisionBigYawState::TRACK);
            vision_.base.acquire_ms = 0U;
            vision_.base.hold_ms = 0U;
        }
    }
    else
    {
        vision_.base.hold_ms = 0U;
    }

    if (vision_.base.acquire_ms >= kVisionInitialAcquireMaxMs)
    {
        vision_.base.centering = false;
        record_vis_base_state_switch(VisionBigYawState::TRACK);
        vision_.base.hold_ms = 0U;
    }
}

void GimbalCtrl::record_vis_base_state_switch(VisionBigYawState next)
{
    if (vision_.state == next)
    {
        return;
    }
    vision_.state = next;
}

void GimbalCtrl::reset_vis_base_planner()
{
    vision_.planner.reset(0.0f, 0.0f);
    vision_.angle_hold.clear();
    vision_.state = VisionBigYawState::ACQUIRE;
    vision_.base = {};
    vision_.trend = {};
    vision_.q = {};
}

void GimbalCtrl::update_vis_yaw_alignment()
{
    if (vision_.alignment.valid || !state_.main_imu_online || !state_.base_imu_online ||
        !yaw_.motor.online || !std::isfinite(yaw_.angle_rad) || !std::isfinite(base_.angle_rad))
    {
        return;
    }

    const float q_rad = current_yaw_offset_rad();
    if (!std::isfinite(q_rad))
    {
        return;
    }

    vision_.alignment.offset_rad = wrap_angle_rad(yaw_.angle_rad - base_.angle_rad - q_rad);
    vision_.alignment.valid = std::isfinite(vision_.alignment.offset_rad);
}

void GimbalCtrl::begin_vis_init_lock_centering()
{
    if (!std::isfinite(yaw_.angle_rad) || !std::isfinite(yaw_.aim_rad))
    {
        vision_.base.centering = false;
        return;
    }

    vision_.base.init_rad = yaw_.aim_rad;
    vision_.base.centering = true;
    record_vis_base_state_switch(VisionBigYawState::ACQUIRE);
    vision_.base.hold_ms = 0U;
    vision_.base.acquire_ms = 0U;
    vision_.trend.angle_rad = vision_.base.init_rad;
    vision_.trend.speed_radps = 0.0f;
    vision_.trend.accel_radps2 = 0.0f;
}
