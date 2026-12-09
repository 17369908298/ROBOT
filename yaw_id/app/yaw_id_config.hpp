#pragma once
#include <cstdint>
#include "app/omni_reference_config.hpp"
#include "user/core/Alg/Omni/roll_control.hpp"

// All excitation units: rad, rad/s, N*m, seconds. Rebuild after editing.
namespace YawId::Config {
inline constexpr unsigned control_hz = 1000, telemetry_divider = 1;
inline constexpr unsigned vofa_channels = 16, vofa_schema = 6;
inline constexpr unsigned telemetry_frame_bytes = vofa_channels * 4U + 4U; // 68 B
inline constexpr unsigned usb_batch_max_frames = 15U; // 15*68=1020 B; never multiple of 64 B
inline constexpr unsigned telemetry_ring_capacity = 128U; // 128 ms burst buffer at 1 kHz
inline constexpr std::uint16_t yaw_feedback_id = 0x206;
static_assert(yaw_feedback_id >= 0x205 && yaw_feedback_id <= 0x208,
              "This current group 0x1FE supports GM6020 IDs 1..4 / feedback 0x205..0x208");
inline constexpr float torque_constant = .741f, current_max_a = 3.0f;
inline constexpr float torque_limit_nm = 2.2f, torque_slew_nm_s = 160.0f;
inline constexpr float soft_kp = 1.0f, soft_kd = .35f, soft_limit_nm = 1.8f;
inline constexpr float hard_angle_rad = .45f, hard_speed_rad_s = 30.0f;
inline constexpr float governor_start_rad = .34f, governor_stop_rad = .42f;
inline constexpr float governor_prediction_s = .10f;
inline constexpr float imu_yaw_sign = 1.0f;
inline constexpr float motor_encoder_sign = 1.0f;
inline constexpr unsigned imu_yaw_axis = 2;
inline constexpr unsigned sensor_timeout_ms = 50, remote_timeout_ms = 100;
inline constexpr unsigned watchdog_us = 8000, roll_feedback_timeout_ms = 300;
inline constexpr float startup_settle_s = .3f, preparing_timeout_s = 20.0f;

// Four-step bench workflow (SOP V3.0):
//   Exp 0: Mode::SlowSweep (5)         - bias, stiffness K, gyro/encoder ratio check
//   Exp 1: Mode::ConstSpeedScan (6)    - multi-speed constant velocity (B/Fc decoupling)
//   Exp 2: Mode::InverseRepeatPrbs (3) - 7-stage zero-DC PRBS (J & wideband + onboard prbs_isid)
//   Exp 3: Mode::SteppedSine (4)       - 0.5..10 Hz independent frequency-domain validation
enum class Mode : unsigned {
    Sine = 1,
    Chirp = 2,
    InverseRepeatPrbs = 3,
    SteppedSine = 4,
    SlowSweep = 5,
    ConstSpeedScan = 6
};
inline constexpr Mode mode = Mode::InverseRepeatPrbs;

// Exp 2: 7-stage inverse-repeat LFSR PRBS (x^7 + x^6 + 1, 254 clocks zero-DC per cycle)
inline constexpr float prbs_window_s = 0.04f; // 0.04 s standard (20.32 s) or 0.02 s wideband (10.16 s)
inline constexpr unsigned prbs_half_clocks = 127U;
inline constexpr unsigned prbs_cycles = 2U;
inline constexpr unsigned prbs_ramp_clocks = 10U;
inline constexpr std::uint8_t prbs_seeds[3] = {0x7FU, 0x55U, 0x3AU};
inline constexpr unsigned prbs_seed_index = 0U; // 0, 1, 2 for 3 independent runs
inline constexpr float prbs_loop_reserve_nm = 0.60f;
inline constexpr float prbs_amp_min_nm = 0.10f, prbs_amp_max_nm = 0.70f;

// Exp 0: Slow bidirectional sweep (check stiffness K, zero bias, gyro/encoder consistency)
inline constexpr float slow_sweep_hz = 0.15f;
inline constexpr float slow_sweep_amp_rad = 0.30f;
inline constexpr float slow_sweep_cycles = 3.0f;
inline constexpr float slow_sweep_kp = 6.0f, slow_sweep_kd = 0.35f;

// Exp 1: Multi-speed constant-velocity scan (decouple B and Fc)
inline constexpr float speed_scan_rates[] = {0.3f, 0.6f, 1.2f, 2.0f, 3.0f};
inline constexpr float speed_scan_travel_rad = 0.32f;
inline constexpr unsigned speed_scan_repeats = 4U; // 3 train + 1 held-out validation
inline constexpr float speed_scan_accel_rad_s2 = 25.0f;
inline constexpr float speed_scan_kp = 10.0f, speed_scan_kd = 0.45f;

// Exp 3: Optimized stepped sine (0.5..10 Hz, independent frequency-domain validation)
inline constexpr float step_hz[] = {.5f, 1.f, 2.f, 3.f, 4.f, 6.f, 8.f, 10.f};
inline constexpr float step_amplitude_scale[] = {.6f, 1.f};
inline constexpr float step_min_dwell_s = 4.0f, step_min_cycles = 6.0f, step_fade_cycles = 1.f;
inline constexpr float amplitude_low_nm = .25f, amplitude_high_nm = 1.8f;
inline constexpr float amplitude_full_hz = 8.f;

// Legacy single-sine / chirp options
inline constexpr float sine_hz = 1.0f, sine_amplitude_nm = .3f;
inline constexpr float duration_s = 30.f, ramp_s = 2.f;
inline constexpr float chirp_start_hz = .5f, chirp_end_hz = 10.f, chirp_exponent = 2.f;

// Board-side 3-stage prbs_isid quality gates (Small Yaw GM6020 ranges)
inline constexpr float isid_j_min_kg_m2 = 0.003f, isid_j_max_kg_m2 = 0.050f;
inline constexpr float isid_b_min_nm_s_rad = 0.001f, isid_b_max_nm_s_rad = 0.50f;
inline constexpr float isid_coherence_min = 0.50f, isid_sat_frac_max = 0.05f;
inline constexpr unsigned isid_min_fit_windows = 100U;
inline constexpr float isid_vaf_min_percent = 80.0f;
inline constexpr float isid_sign_eps_rad_s = 0.10f;

// Local frozen snapshot of SENTRY/GIMBAL/RtosTask/gimbal_config.hpp.
inline constexpr const auto& omni = AppConfig::OnmiGimbal::gimbal;
inline constexpr bool roll_enabled = true, pitch_enabled = true;
inline constexpr bool wait_roll_settled = true;
inline constexpr std::uint16_t roll_rx_id = 0x07, roll_tx_id = 0x06;
inline constexpr std::uint16_t pitch_rx_id = 0x05, pitch_tx_id = 0x04;
inline constexpr std::uint16_t big_yaw_tx_id = 0x02;
inline constexpr float roll_target_rad = omni.roll.reference.normal_rad;
inline constexpr ALG::Omni::RollImpedanceController::Config roll_controller = {
    omni.roll.impedance.stiffness_nm_per_rad, omni.roll.impedance.damping_nms_rad,
    omni.roll.impedance.transform_ratio, omni.roll.mit.speed_limit_radps,
    omni.roll.mit.torque_limit_nm, omni.roll.gravity.k_nm, omni.roll.gravity.offset_rad,
    omni.roll.mit.torque_offset_nm, omni.roll.trajectory.max_speed_radps,
    omni.roll.trajectory.max_accel_radps2, omni.roll.trajectory.max_jerk_radps3};
// Pitch is a manual setup axis; level to 0 rad before capture and hold fixed.
inline constexpr float pitch_min_rad = -.187f, pitch_max_rad = .678f;
inline constexpr float pitch_manual_rate = .5f, pitch_kp = 20.f, pitch_kd = 1.6f;
inline constexpr float pitch_speed_limit = 10.f, pitch_torque_limit = 4.f;
inline constexpr float pitch_gravity_nm = 1.0f, pitch_gravity_offset_rad = 0.0f;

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
