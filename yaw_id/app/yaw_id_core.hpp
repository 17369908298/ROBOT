#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include "app/yaw_id_app.h"
#include "app/yaw_id_config.hpp"
#include "app/prbs_isid/nonparametric_id.h"
#include "app/prbs_isid/parametric_isid.h"
#include "user/core/Alg/Omni/torque_current_converter.hpp"

namespace YawId {
inline constexpr float pi = 3.14159265358979323846f;
inline float clamp(float x, float lo, float hi) { return std::max(lo, std::min(x, hi)); }
inline float angle_error(float a, float b) { return std::remainder(a - b, 2 * pi); }
inline float normalize(float x) { x = std::fmod(x, 2 * pi); return x < 0 ? x + 2 * pi : x; }
inline bool fresh(std::uint64_t now, std::uint64_t stamp, unsigned age_ms) {
    return stamp && now >= stamp && now - stamp < std::uint64_t(age_ms) * 1000;
}
inline std::uint32_t crc32(const void* data, unsigned length) {
    const auto* p = static_cast<const std::uint8_t*>(data);
    std::uint32_t crc = 0xffffffffU;
    while (length--) {
        crc ^= *p++;
        for (unsigned b = 0; b < 8; ++b) crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1U)));
    }
    return ~crc;
}
inline std::int16_t torque_command(float torque) {
    const ALG::Omni::TorqueCurrentConverter converter({Config::torque_constant, Config::current_max_a, 16384, 16384});
    return converter.torque_to_command(torque);
}
inline float command_torque(std::int16_t raw) {
    const ALG::Omni::TorqueCurrentConverter converter({Config::torque_constant, Config::current_max_a, 16384, 16384});
    return converter.command_to_torque_Nm(raw);
}

struct TelemetryPacket { float v[Config::vofa_channels]; };
static_assert(sizeof(TelemetryPacket) == 64, "Schema 6 carries sixteen float32 values (64 B + 4 B tail = 68 B)");

struct Remote {
    std::uint64_t received_us{};
    std::uint32_t sequence{};
    float right_y{};
    std::uint8_t s1{}, s2{};
    bool armed(std::uint64_t now) const {
        return fresh(now, received_us, Config::remote_timeout_ms) && s1 == 3 && s2 == 3;
    }
};
struct Imu {
    float angle[3]{}, gyro[3]{}; // rad and rad/s, gyro unfiltered
    std::uint32_t device_ms{}, sequence{};
    std::uint64_t received_us{};
};
struct Motor {
    float angle{}, unwrapped_angle{}, speed{}, torque{}, temperature{};
    std::int16_t raw_current{}; // unscaled GM6020 feedback byte 4..5
    std::uint32_t sequence{};
    std::uint64_t received_us{};
    std::uint8_t state{};
};

inline TelemetryPacket compact_packet(const float (&diagnostic)[24], const Imu& imu, const Motor& gm,
                                      float imu_time_s, unsigned mode_stage, bool usb_overflow = false) {
    const auto* v = diagnostic;
    unsigned flags = unsigned(v[7]);
    if (!imu.received_us) flags |= 516U;
    if (usb_overflow) flags |= 32768U;
    // Schema 6 (16 float32 channels):
    // I0:time_s, I1:tau_cmd_nm, I2:tau_id_nm, I3:theta_imu_rad, I4:omega_imu_rad_s,
    // I5:theta_enc_rad, I6:omega_enc_rad_s, I7:pitch_rad, I8:roll_rad, I9:imu_time_s,
    // I10:motor_raw_fb, I11:mode_stage, I12:flags, I13:frame_sequence, I14:schema_version(6), I15:frame_crc24
    TelemetryPacket packet{{
        v[0],
        v[1],
        v[5],
        Config::imu_yaw_sign * imu.angle[Config::imu_yaw_axis],
        Config::imu_yaw_sign * imu.gyro[Config::imu_yaw_axis],
        Config::motor_encoder_sign * gm.unwrapped_angle,
        Config::motor_encoder_sign * gm.speed,
        imu.angle[1],
        imu.angle[0],
        imu_time_s,
        float(gm.raw_current),
        float(mode_stage),
        float(flags),
        v[10],
        float(Config::vofa_schema),
        0.0f
    }};
    for (unsigned i = 0; i < 15; ++i) {
        if (!std::isfinite(packet.v[i])) {
            packet.v[i] = 0;
            packet.v[12] = float(unsigned(packet.v[12]) | 4U);
        }
        if (packet.v[i] == 0) packet.v[i] = 0; // canonical +0 for CSV CRC round trips
    }
    packet.v[15] = float(crc32(packet.v, 15 * sizeof(float)) & 0xffffffU);
    return packet;
}

inline TelemetryPacket status_packet(const Imu& imu, const Motor& gm, std::uint32_t sequence,
                                     float last_submitted_torque) {
    float diagnostic[24]{};
    diagnostic[1] = last_submitted_torque;
    diagnostic[7] = 8193; // idle + missing control-cycle telemetry; never a fit sample
    diagnostic[10] = float(sequence & 0xffffffU);
    return compact_packet(diagnostic, imu, gm, 0.0f, 0U, false);
}

struct Excitation {
    float torque{}, frequency{}, amplitude{};
    float theta_ref{}, omega_ref{};
    unsigned stage{};
    bool done{}, ramp{}, is_trajectory{};
};

class Exciter {
public:
    void reset(unsigned seed_index = Config::prbs_seed_index) {
        seed_ = Config::prbs_seeds[seed_index < 3U ? seed_index : 0U];
        if (seed_ == 0U) seed_ = 0x7FU;
        lfsr_ = seed_;
        prbs_clk_ = 0U;
        last_clock_idx_ = 0xffffffffU;
        current_prbs_ = 0.0f;
        last_time_ = -1.0f;
    }

    static float prbs_amplitude_budget() {
        const float raw = 0.6f * (Config::torque_limit_nm - Config::prbs_loop_reserve_nm);
        return clamp(raw, Config::prbs_amp_min_nm, Config::prbs_amp_max_nm);
    }

    static float stepped_stage_duration(float hz) {
        const float min_by_cycles = Config::step_min_cycles / hz;
        const float raw = std::max(Config::step_min_dwell_s, min_by_cycles);
        const float cycles = std::ceil(raw * hz);
        return cycles / hz;
    }

    Excitation update(float time, Config::Mode active_mode = Config::mode) {
        Excitation r{};
        float phase = 0.f, fade = 1.f;
        if (!std::isfinite(time) || time < 0.f || time < last_time_) { r.done = true; return r; }
        last_time_ = time;
        using namespace Config;

        if (active_mode == Mode::InverseRepeatPrbs) {
            const unsigned period = prbs_half_clocks * 2U;
            const unsigned total_clocks = period * prbs_cycles;
            const unsigned clk_idx = unsigned(time / prbs_window_s);
            if (clk_idx >= total_clocks) { r.done = true; return r; }
            if (clk_idx != last_clock_idx_) {
                // Advance deterministically by integer clock index (zero float drift)
                if (last_clock_idx_ == 0xffffffffU || clk_idx < last_clock_idx_) {
                    lfsr_ = seed_; prbs_clk_ = 0U; last_clock_idx_ = 0U;
                    current_prbs_ = eval_and_step_lfsr(0U, total_clocks);
                    while (last_clock_idx_ < clk_idx) {
                        ++last_clock_idx_;
                        current_prbs_ = eval_and_step_lfsr(last_clock_idx_, total_clocks);
                    }
                } else {
                    while (last_clock_idx_ < clk_idx) {
                        ++last_clock_idx_;
                        current_prbs_ = eval_and_step_lfsr(last_clock_idx_, total_clocks);
                    }
                }
            }
            r.amplitude = prbs_amplitude_budget();
            r.frequency = 1.0f / prbs_window_s;
            r.stage = clk_idx / period;
            r.torque = current_prbs_;
            r.ramp = (clk_idx < prbs_ramp_clocks) || (clk_idx + prbs_ramp_clocks >= total_clocks);
            return r;
        }

        if (active_mode == Mode::SlowSweep) {
            const float total_dur = slow_sweep_cycles / slow_sweep_hz;
            if (time >= total_dur) { r.done = true; return r; }
            const float w = 2.f * pi * slow_sweep_hz;
            const float edge = 0.5f / slow_sweep_hz;
            fade = clamp(std::min(time, total_dur - time) / edge, 0.f, 1.f);
            r.is_trajectory = true;
            r.frequency = slow_sweep_hz;
            r.amplitude = slow_sweep_amp_rad;
            r.stage = unsigned(time * slow_sweep_hz);
            r.theta_ref = fade * slow_sweep_amp_rad * std::sin(w * time);
            r.omega_ref = fade * slow_sweep_amp_rad * w * std::cos(w * time);
            r.ramp = fade < .999f;
            return r;
        }

        if (active_mode == Mode::ConstSpeedScan) {
            // Each speed tier performs speed_scan_repeats full back-and-forth cycles (+v then -v)
            float local = time;
            constexpr unsigned n_rates = sizeof(speed_scan_rates) / sizeof(float);
            for (unsigned idx = 0; idx < n_rates; ++idx) {
                const float v_req = speed_scan_rates[idx];
                const float a = speed_scan_accel_rad_s2;
                const float span = 2.f * speed_scan_travel_rad;
                const float t_acc = std::min(v_req / a, std::sqrt(0.5f * span / a));
                const float v = a * t_acc;
                const float d_acc = 0.5f * a * t_acc * t_acc;
                const float d_const = std::max(0.0f, span - 2.f * d_acc);
                const float t_const = v > 1e-6f ? (d_const / v) : 0.f;
                const float t_leg = 2.f * t_acc + t_const;
                const float t_cycle = 2.f * t_leg;
                const float t_entry = speed_scan_travel_rad / std::max(0.5f, v) + 0.3f;
                const float t_tier = t_entry + float(speed_scan_repeats) * t_cycle + t_entry;
                if (local < t_tier) {
                    r.is_trajectory = true;
                    r.frequency = v;
                    r.amplitude = speed_scan_travel_rad;
                    r.stage = idx;
                    if (local < t_entry) {
                        const float s = local / t_entry;
                        r.theta_ref = -speed_scan_travel_rad * s;
                        r.omega_ref = -speed_scan_travel_rad / t_entry;
                        r.ramp = true;
                    } else if (local >= t_tier - t_entry) {
                        const float s = (t_tier - local) / t_entry;
                        r.theta_ref = -speed_scan_travel_rad * s;
                        r.omega_ref = speed_scan_travel_rad / t_entry;
                        r.ramp = true;
                    } else {
                        const float cyc_t = std::fmod(local - t_entry, t_cycle);
                        const bool forward = cyc_t < t_leg;
                        const float lt = forward ? cyc_t : (cyc_t - t_leg);
                        float pos = 0.f, vel = 0.f;
                        if (lt < t_acc) {
                            pos = 0.5f * a * lt * lt;
                            vel = a * lt;
                            r.ramp = true;
                        } else if (lt < t_acc + t_const) {
                            const float tc = lt - t_acc;
                            pos = d_acc + v * tc;
                            vel = v;
                            r.ramp = false;
                        } else {
                            const float td = lt - t_acc - t_const;
                            pos = d_acc + d_const + v * td - 0.5f * a * td * td;
                            vel = std::max(0.f, v - a * td);
                            r.ramp = true;
                        }
                        if (forward) {
                            r.theta_ref = -speed_scan_travel_rad + pos;
                            r.omega_ref = vel;
                        } else {
                            r.theta_ref = speed_scan_travel_rad - pos;
                            r.omega_ref = -vel;
                        }
                    }
                    return r;
                }
                local -= t_tier;
            }
            r.done = true;
            return r;
        }

        if (active_mode == Mode::SteppedSine) {
            float local = time;
            bool found = false;
            constexpr unsigned nf = sizeof(step_hz) / sizeof(float);
            constexpr unsigned na = sizeof(step_amplitude_scale) / sizeof(float);
            for (unsigned f = 0; f < nf && !found; ++f) {
                const float duration = stepped_stage_duration(step_hz[f]);
                for (unsigned a = 0; a < na; ++a) {
                    if (local < duration) {
                        r.frequency = step_hz[f];
                        r.stage = f * na + a;
                        r.amplitude = envelope(r.frequency) * step_amplitude_scale[a];
                        const float edge = step_fade_cycles / r.frequency;
                        fade = clamp(std::min(local, duration - local) / edge, 0.f, 1.f);
                        phase = 2.f * pi * r.frequency * local;
                        found = true;
                        break;
                    }
                    local -= duration;
                }
            }
            if (!found) { r.done = true; return r; }
        } else {
            if (time >= duration_s) { r.done = true; return r; }
            fade = ramp_s > 0.f ? clamp(std::min(time, duration_s - time) / ramp_s, 0.f, 1.f) : 1.f;
            if (active_mode == Mode::Sine) {
                r.frequency = sine_hz; r.amplitude = sine_amplitude_nm;
                phase = 2.f * pi * sine_hz * time;
            } else if (active_mode == Mode::Chirp) {
                const float s = time / duration_s;
                r.frequency = chirp_start_hz + (chirp_end_hz - chirp_start_hz) * std::pow(s, chirp_exponent);
                phase = 2.f * pi * (chirp_start_hz * time + (chirp_end_hz - chirp_start_hz) * duration_s *
                                    std::pow(s, chirp_exponent + 1.f) / (chirp_exponent + 1.f));
                r.amplitude = envelope(r.frequency);
            }
        }
        r.ramp = fade < .999f;
        r.torque = r.amplitude * fade * std::sin(phase);
        return r;
    }

    static float envelope(float hz) {
        const float mix = clamp((hz - Config::chirp_start_hz) / (Config::amplitude_full_hz - Config::chirp_start_hz), 0.f, 1.f);
        return Config::amplitude_low_nm + (Config::amplitude_high_nm - Config::amplitude_low_nm) * mix;
    }

private:
    float eval_and_step_lfsr(unsigned run_clock, unsigned total_clocks) {
        float scale = 1.0f;
        if constexpr (Config::prbs_ramp_clocks > 0U) {
            if (run_clock < Config::prbs_ramp_clocks) {
                scale = float(run_clock) / float(Config::prbs_ramp_clocks);
            } else if (run_clock + Config::prbs_ramp_clocks >= total_clocks) {
                const unsigned rem = (run_clock < total_clocks) ? (total_clocks - 1U - run_clock) : 0U;
                scale = float(rem) / float(Config::prbs_ramp_clocks);
            }
        }
        const float s = (lfsr_ & 0x40U) ? 1.0f : -1.0f;
        const float sign = (prbs_clk_ < Config::prbs_half_clocks) ? s : -s;
        const float out = prbs_amplitude_budget() * scale * sign;
        const std::uint8_t fb = std::uint8_t(((lfsr_ >> 6U) ^ (lfsr_ >> 5U)) & 0x01U);
        lfsr_ = std::uint8_t(((std::uint32_t(lfsr_) << 1U) | fb) & 0x7FU);
        ++prbs_clk_;
        const unsigned period = Config::prbs_half_clocks * 2U;
        if (prbs_clk_ >= period) {
            prbs_clk_ = 0U;
            lfsr_ = seed_;
        } else if (prbs_clk_ == Config::prbs_half_clocks) {
            lfsr_ = seed_;
        }
        return out;
    }

    std::uint8_t seed_{0x7FU}, lfsr_{0x7FU};
    unsigned prbs_clk_{0U}, last_clock_idx_{0xffffffffU};
    float current_prbs_{0.f}, last_time_{-1.f};
};

enum class State : unsigned { Disarmed = 0, Preparing = 1, Running = 2, Done = 3, Fault = 4 };
struct ControlOutput { float torque{}, base{}, excitation{}, relative_angle{}; Excitation id{}; unsigned flags{}; };

// Platform-independent state machine, used by firmware and host regression.
class Controller {
public:
    State state{State::Disarmed};
    Config::Mode active_mode{Config::mode};
    unsigned prbs_seed_index{Config::prbs_seed_index};

    ControlOutput update(std::uint64_t now, const Remote& remote, const Imu& imu, const Motor& gm,
                         bool roll_settled, bool timing_ok = true) {
        ControlOutput out{};
        const bool remote_ok = fresh(now, remote.received_us, Config::remote_timeout_ms);
        const bool sensors = fresh(now, imu.received_us, Config::sensor_timeout_ms) &&
                             fresh(now, gm.received_us, Config::sensor_timeout_ms);
        const float angle = Config::imu_yaw_sign * imu.angle[Config::imu_yaw_axis];
        const float speed = Config::imu_yaw_sign * imu.gyro[Config::imu_yaw_axis];
        const float dt = previous_us_ ? (now > previous_us_ ? float(now - previous_us_) * 1e-6f : 0.f) : .001f;
        previous_us_ = now;
        if (remote_ok && !remote.armed(now)) release_seen_ = true;
        if (!remote.armed(now)) {
            state = State::Disarmed; last_torque_ = 0; ready_since_ = 0; start_us_ = 0;
            out.flags = 1; return out;
        }
        if (state == State::Done || state == State::Fault) {
            out.flags = 8;
            if (timing_ok && dt > 0 && dt <= .005f && sensors && std::isfinite(angle) && std::isfinite(speed)) {
                out.relative_angle = angle_error(angle, center_);
                const float brake = clamp(-Config::soft_kp * out.relative_angle - Config::soft_kd * speed,
                                          -Config::soft_limit_nm, Config::soft_limit_nm);
                const float step = 60.f * clamp(dt, 0.f, .005f);
                out.torque = clamp(brake, last_torque_ - step, last_torque_ + step);
                last_torque_ = out.torque;
            } else last_torque_ = 0;
            return out;
        }
        if (!release_seen_) { out.flags = 1; return out; }
        if (!timing_ok || dt <= 0 || dt > .005f || !sensors ||
            !std::isfinite(angle) || !std::isfinite(speed)) {
            if (state == State::Running) { state = State::Fault; release_seen_ = false; }
            last_torque_ = 0; ready_since_ = 0; out.flags = (!sensors ? 516U : 0U) | 8192U; return out;
        }
        if (state == State::Disarmed) { state = State::Preparing; prepare_us_ = now; center_ = angle; }
        if (state == State::Preparing) {
            if (now - prepare_us_ > std::uint64_t(Config::preparing_timeout_s * 1e6f)) {
                state = State::Fault; release_seen_ = false; out.flags = 8; return out;
            }
            if (!roll_settled) { ready_since_ = 0; out.flags = 1024; return out; }
            if (!ready_since_) ready_since_ = now;
            if (now - ready_since_ < std::uint64_t(Config::startup_settle_s * 1e6f)) { out.flags = 1024; return out; }
            center_ = angle; start_us_ = now; state = State::Running; exciter_.reset(prbs_seed_index);
        }
        out.relative_angle = angle_error(angle, center_);
        if (std::fabs(out.relative_angle) >= Config::hard_angle_rad || std::fabs(speed) >= Config::hard_speed_rad_s) {
            state = State::Fault; release_seen_ = false; last_torque_ = 0; out.flags = 8 | 16; return out;
        }
        out.id = exciter_.update(float(now - start_us_) * 1e-6f, active_mode);
        if (out.id.done) { state = State::Done; release_seen_ = false; last_torque_ = 0; out.flags = 8; return out; }
        if (out.id.is_trajectory) {
            const float kp = (active_mode == Config::Mode::SlowSweep) ? Config::slow_sweep_kp : Config::speed_scan_kp;
            const float kd = (active_mode == Config::Mode::SlowSweep) ? Config::slow_sweep_kd : Config::speed_scan_kd;
            out.base = clamp(kp * (out.id.theta_ref - out.relative_angle) + kd * (out.id.omega_ref - speed),
                             -Config::torque_limit_nm, Config::torque_limit_nm);
            out.excitation = 0.0f;
        } else {
            out.base = clamp(-Config::soft_kp * out.relative_angle - Config::soft_kd * speed,
                             -Config::soft_limit_nm, Config::soft_limit_nm);
            out.excitation = out.id.torque;
        }
        float requested = out.base + out.excitation;
        const float predicted = std::fabs(out.relative_angle + speed * Config::governor_prediction_s);
        if (out.relative_angle * requested > 0 && predicted > Config::governor_start_rad) {
            requested *= clamp((Config::governor_stop_rad - predicted) /
                                   (Config::governor_stop_rad - Config::governor_start_rad),
                               0.f, 1.f);
            out.flags |= 2048;
        }
        const float limited = clamp(requested, -Config::torque_limit_nm, Config::torque_limit_nm);
        if (limited != requested) out.flags |= 128;
        out.torque = clamp(limited, last_torque_ - Config::torque_slew_nm_s * dt,
                           last_torque_ + Config::torque_slew_nm_s * dt);
        if (out.torque != limited) out.flags |= 64;
        if (out.id.ramp) out.flags |= 256;
        last_torque_ = out.torque;
        return out;
    }

    float elapsed(std::uint64_t now) const { return start_us_ && now >= start_us_ ? float(now - start_us_) * 1e-6f : 0.f; }
    float sample_time(std::uint64_t stamp) const {
        if (!start_us_ || !stamp) return 0.f;
        return stamp >= start_us_ ? float(stamp - start_us_) * 1e-6f : -float(start_us_ - stamp) * 1e-6f;
    }
    bool ready_to_arm() const { return release_seen_; }

private:
    bool release_seen_{};
    std::uint64_t previous_us_{}, start_us_{}, prepare_us_{}, ready_since_{};
    float center_{}, last_torque_{};
    Exciter exciter_{};
};

// Board-side 3-stage pipeline wrapping pure C11 NonparamId (Stage 2) + ParametricIsid (Stage 3).
// Synchronized with Controller's State::Running so both Live Watch and USB Schema 6 logs agree.
class BoardIdPipeline {
public:
    void begin_run() {
        const float seg_s = float(Config::prbs_half_clocks) * Config::prbs_window_s;
        (void)nonparam_id_init(&stage2_, Config::prbs_window_s, seg_s);
        parametric_isid_reset(&stage3_);
        seeded_ = false;
        all_windows_ = 0U;
        sat_windows_ = 0U;
        window_time_ = 0.f;
        summary_.valid = 0U;
        summary_.fail_reason = 0U;
    }

    void step(float prbs_nm, float actual_torque_nm, float gyro_rad_s, float enc_rad, float dt_s, bool saturated_tick) {
        if (!std::isfinite(dt_s) || dt_s <= 0.f || dt_s > 0.01f ||
            !std::isfinite(prbs_nm) || !std::isfinite(actual_torque_nm) ||
            !std::isfinite(gyro_rad_s) || !std::isfinite(enc_rad)) {
            return;
        }
        const float sign_now = std::tanh(gyro_rad_s / Config::isid_sign_eps_rad_s);
        if (!seeded_) {
            reset_window(actual_torque_nm, gyro_rad_s, sign_now, enc_rad);
            return;
        }
        // ZOH integral on actual torque command (applied over [t_{k-1}, t_k]); trapezoidal on continuous states
        sum_delta_w_ += gyro_rad_s - last_w_;
        sum_w_dt_ += 0.5f * (gyro_rad_s + last_w_) * dt_s;
        sum_sign_dt_ += 0.5f * (sign_now + last_sign_) * dt_s;
        sum_tau_dt_ += last_tau_ * dt_s;
        sum_enc_rad_ += enc_rad - last_enc_;
        window_time_ += dt_s;
        if (saturated_tick) window_sat_ = true;

        last_tau_ = actual_torque_nm;
        last_w_ = gyro_rad_s;
        last_sign_ = sign_now;
        last_enc_ = enc_rad;

        const std::uint8_t prev_segs = stage2_.segments_completed;
        nonparam_id_push_sample(&stage2_, prbs_nm, actual_torque_nm, gyro_rad_s, dt_s);
        if (stage2_.segments_completed != prev_segs) {
            nonparam_id_finalize(&stage2_);
            sync_stage2();
        }

        if (window_time_ + 1e-5f < Config::prbs_window_s) return;

        ++all_windows_;
        const float w_avg = sum_w_dt_ / window_time_;
        nonparam_id_push_window(&stage2_, prbs_nm, w_avg, sum_enc_rad_, sum_w_dt_);
        if (window_sat_) {
            ++sat_windows_;
        } else {
            parametric_isid_push(&stage3_, sum_delta_w_, sum_w_dt_, sum_sign_dt_, window_time_, sum_tau_dt_);
            ParametricThreeResult r3{};
            if (parametric_isid_solve_three(&stage3_, Config::isid_min_fit_windows, &r3)) {
                summary_.j_live = r3.j_kg_m2;
                summary_.b_live = r3.b_nm_s_rad;
                summary_.bias_live = r3.bias_nm;
                summary_.vaf_live = r3.vaf_percent;
            }
            ParametricFourResult r4{};
            if (parametric_isid_solve_four(&stage3_, Config::isid_min_fit_windows, &r4)) {
                summary_.coulomb_live = r4.coulomb_nm;
            }
        }
        reset_window(actual_torque_nm, gyro_rad_s, sign_now, enc_rad);
    }

    void finish_run() {
        nonparam_id_finalize(&stage2_);
        sync_stage2();
        const float sat_pct = all_windows_ ? (100.f * float(sat_windows_) / float(all_windows_)) : 100.f;
        ParametricThreeResult r3{};
        ParametricFourResult r4{};
        const int s3 = parametric_isid_solve_three(&stage3_, Config::isid_min_fit_windows, &r3);
        const int s4 = parametric_isid_solve_four(&stage3_, Config::isid_min_fit_windows, &r4);
        summary_.coulomb_nm = s4 ? r4.coulomb_nm : 0.f;
        summary_.vaf_c4_percent = s4 ? r4.vaf_percent : 0.f;
        summary_.sat_pct = std::uint8_t(clamp(sat_pct + 0.5f, 0.f, 100.f));
        summary_.vaf_percent = s3 ? r3.vaf_percent : 0.f;
        summary_.fit_n = std::uint16_t(std::min<std::uint32_t>(stage3_.count, 65535U));
        summary_.frf_match_err_pct = (s3 && r3.j_kg_m2 > 0.f && r3.b_nm_s_rad >= 0.f)
            ? nonparam_id_compare_parametric_frf(&stage2_, r3.j_kg_m2, r3.b_nm_s_rad, 0.5f) : -1.f;

        const bool coh_ok = stage2_.ready != 0U && summary_.nonparam_coherence_mean >= Config::isid_coherence_min;
        const bool j_ok = r3.j_kg_m2 > Config::isid_j_min_kg_m2 && r3.j_kg_m2 < Config::isid_j_max_kg_m2;
        const bool b_ok = r3.b_nm_s_rad > Config::isid_b_min_nm_s_rad && r3.b_nm_s_rad < Config::isid_b_max_nm_s_rad;
        const bool sat_ok = sat_pct <= 100.f * Config::isid_sat_frac_max;
        const bool vaf_ok = r3.vaf_percent >= Config::isid_vaf_min_percent;

        if (!s3) summary_.fail_reason = 1U;
        else if (!coh_ok) summary_.fail_reason = 5U;
        else if (!vaf_ok) summary_.fail_reason = 2U;
        else if (!j_ok) summary_.fail_reason = 3U;
        else if (!b_ok) summary_.fail_reason = 4U;
        else if (!sat_ok) summary_.fail_reason = 6U;
        else summary_.fail_reason = 0U;

        if (summary_.fail_reason == 0U) {
            summary_.j_kg_m2 = r3.j_kg_m2;
            summary_.b_nm_s_rad = r3.b_nm_s_rad;
            summary_.bias_nm = r3.bias_nm;
            summary_.valid = 1U;
        } else {
            summary_.valid = 0U;
        }
        ++summary_.run_count;
    }

    const YawIdLiveSummary& summary() const { return summary_; }

private:
    void reset_window(float tau, float w, float sgn, float enc) {
        seeded_ = true;
        last_tau_ = tau; last_w_ = w; last_sign_ = sgn; last_enc_ = enc;
        sum_delta_w_ = 0.f; sum_w_dt_ = 0.f; sum_sign_dt_ = 0.f; sum_tau_dt_ = 0.f;
        sum_enc_rad_ = 0.f; window_time_ = 0.f; window_sat_ = false;
    }
    void sync_stage2() {
        summary_.nonparam_coherence_mean = stage2_.coherence_mean;
        summary_.nonparam_j_est = stage2_.nonparam_j_hf_est;
        summary_.nonparam_b_est = stage2_.nonparam_b_lf_est;
        summary_.nonparam_peak_lag = stage2_.peak_lag;
        summary_.gyro_scale = stage2_.gyro_scale;
        summary_.gyro_corr = stage2_.gyro_corr;
    }

    NonparamId stage2_{};
    ParametricIsid stage3_{};
    YawIdLiveSummary summary_{};
    bool seeded_{false}, window_sat_{false};
    std::uint16_t all_windows_{0U}, sat_windows_{0U};
    float last_tau_{0.f}, last_w_{0.f}, last_sign_{0.f}, last_enc_{0.f};
    float sum_delta_w_{0.f}, sum_w_dt_{0.f}, sum_sign_dt_{0.f}, sum_tau_dt_{0.f}, sum_enc_rad_{0.f};
    float window_time_{0.f};
};

}
