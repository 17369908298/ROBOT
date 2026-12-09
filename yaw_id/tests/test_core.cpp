#include "app/yaw_id_core.hpp"
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

using namespace YawId;

struct Rig {
    Controller c;
    Remote remote;
    Imu imu;
    Motor motor;
    std::uint64_t t = 1000000;
    ControlOutput tick(bool arm = true, bool roll = true, bool timing = true) {
        t += 1000;
        remote.received_us = imu.received_us = motor.received_us = t;
        remote.s1 = remote.s2 = arm ? 3 : 2;
        return c.update(t, remote, imu, motor, roll, timing);
    }
    void start() {
        tick(false);
        for (unsigned i = 0; i < 310; ++i) tick();
        assert(c.state == State::Running);
    }
};

int main() {
    assert(crc32("123456789", 9) == 0xcbf43926U);

    // Schema 6: 16 channels (64 B payload + 4 B tail = 68 B), avoiding USB FS 64 B ZLP multiples
    assert(sizeof(TelemetryPacket) == 64U);
    assert(Config::telemetry_frame_bytes == 68U);
    for (unsigned b = 1; b <= Config::usb_batch_max_frames; ++b) {
        assert((b * Config::telemetry_frame_bytes) % 64U != 0U);
    }

    float diagnostic[24];
    for (unsigned i = 0; i < 24; ++i) diagnostic[i] = float(i);
    Imu measured{};
    measured.angle[0] = 0.02f; measured.angle[1] = -0.01f; measured.angle[2] = 1.25f;
    measured.gyro[2] = -0.75f; measured.received_us = 12345;
    Motor gm{};
    gm.unwrapped_angle = 1.24f; gm.speed = -0.74f; gm.raw_current = -412; gm.received_us = 12345;

    const auto pkt = compact_packet(diagnostic, measured, gm, 0.125f, 301U, false);
    const float expected[15] = {
        0.f, 1.f, 5.f, 1.25f, -0.75f, 1.24f, -0.74f,
        -0.01f, 0.02f, 0.125f, -412.f, 301.f, 7.f, 10.f, 6.f
    };
    for (unsigned i = 0; i < 15; ++i) assert(pkt.v[i] == expected[i]);
    assert(pkt.v[15] == float(crc32(pkt.v, 60) & 0xffffffU));

    // Overflow bit (32768) & NaN sanitization
    const auto ovf = compact_packet(diagnostic, measured, gm, 0.125f, 301U, true);
    assert((unsigned(ovf.v[12]) & 32768U) == 32768U);
    diagnostic[7] = 0;
    measured.angle[2] = std::numeric_limits<float>::quiet_NaN();
    const auto invalid = compact_packet(diagnostic, measured, gm, 0.125f, 301U, false);
    assert(invalid.v[3] == 0.f && (unsigned(invalid.v[12]) & 4U) == 4U);
    measured.angle[2] = 1.25f;

    const auto status = status_packet(measured, gm, 77U, 0.3f);
    assert(status.v[1] == 0.3f && status.v[3] == 1.25f && status.v[11] == 0.f);
    assert((unsigned(status.v[12]) & 8193U) == 8193U && status.v[13] == 77.f && status.v[14] == 6.f);
    assert(status.v[15] == float(crc32(status.v, 60) & 0xffffffU));

    for (float tau = -2.2f; tau < 2.2f; tau += 0.013f)
        assert(std::fabs(command_torque(torque_command(tau)) - tau) < 0.00008f);
    assert(torque_command(std::numeric_limits<float>::quiet_NaN()) == 0);
    assert(torque_command(100) == 16384 && torque_command(-100) == -16384);

    // Arming interlock, timeouts, limits, watchdog gate
    Rig boot;
    for (unsigned i = 0; i < 500; ++i) assert(boot.tick().torque == 0.f);
    assert(boot.c.state == State::Disarmed);
    boot.start();
    assert(std::fabs(boot.c.sample_time(boot.t) - boot.c.elapsed(boot.t)) < 1e-7f);
    assert(std::fabs(boot.c.sample_time(boot.t - 2000) - (boot.c.elapsed(boot.t) - 0.002f)) < 1e-7f);
    assert(boot.tick(false).torque == 0.f && boot.c.state == State::Disarmed);

    Rig waiting; waiting.tick(false);
    for (unsigned i = 0; i < 500; ++i) waiting.tick(true, false);
    assert(waiting.c.state == State::Preparing);
    for (unsigned i = 0; i < 20010; ++i) waiting.tick(true, false);
    assert(waiting.c.state == State::Fault);

    Rig limit; limit.start(); limit.imu.angle[2] = Config::hard_angle_rad + 0.01f;
    assert(limit.tick().torque == 0.f && limit.c.state == State::Fault);
    for (unsigned i = 0; i < 30; ++i) assert(limit.tick(true, true, false).torque == 0.f);
    assert(limit.tick(false).torque == 0.f && limit.c.state == State::Disarmed);

    Rig stale; stale.start(); stale.t += 60000; stale.remote.received_us = stale.t;
    assert(stale.c.update(stale.t, stale.remote, stale.imu, stale.motor, true).torque == 0.f);
    assert(stale.c.state == State::Fault);
    Rig lost; lost.start(); lost.t += 101000;
    assert(lost.c.update(lost.t, lost.remote, lost.imu, lost.motor, true).torque == 0.f);
    assert(lost.c.state == State::Disarmed);
    Rig bad; bad.start(); bad.imu.gyro[2] = std::numeric_limits<float>::quiet_NaN();
    assert(bad.tick().torque == 0.f && bad.c.state == State::Fault);

    // Exp 2: 7-stage inverse-repeat PRBS zero-DC verification across all 3 seeds
    for (unsigned s = 0; s < 3; ++s) {
        Exciter ex; ex.reset(s);
        double sum = 0.0;
        const unsigned total_clocks = Config::prbs_half_clocks * 2U * Config::prbs_cycles;
        for (unsigned clk = 0; clk < total_clocks; ++clk) {
            const auto out = ex.update(float(clk) * Config::prbs_window_s + 0.001f, Config::Mode::InverseRepeatPrbs);
            assert(!out.done && std::isfinite(out.torque));
            if (!out.ramp) sum += out.torque;
        }
        // Full un-ramped interior clocks are near zero DC
        assert(std::fabs(sum / double(total_clocks)) < 0.02);
        assert(ex.update(float(total_clocks) * Config::prbs_window_s + 0.01f, Config::Mode::InverseRepeatPrbs).done);
    }

    // Exp 0 (SlowSweep), Exp 1 (ConstSpeedScan), Exp 3 (optimized SteppedSine)
    {
        Exciter ex; ex.reset();
        bool saw_traj = false, done = false;
        for (unsigned ms = 0; ms < 25000; ++ms) {
            auto r = ex.update(float(ms) * 0.001f, Config::Mode::SlowSweep);
            if (r.done) { done = true; break; }
            saw_traj = saw_traj || r.is_trajectory;
            assert(std::fabs(r.theta_ref) <= Config::slow_sweep_amp_rad + 1e-4f);
        }
        assert(saw_traj && done);
    }
    {
        Exciter ex; ex.reset();
        bool saw_const = false, done = false;
        for (unsigned ms = 0; ms < 120000; ++ms) {
            auto r = ex.update(float(ms) * 0.001f, Config::Mode::ConstSpeedScan);
            if (r.done) { done = true; break; }
            assert(r.is_trajectory && std::fabs(r.theta_ref) <= Config::speed_scan_travel_rad + 1e-3f);
            if (!r.ramp && std::fabs(r.omega_ref) >= 0.29f) saw_const = true;
        }
        assert(saw_const && done);
    }
    {
        Exciter ex; ex.reset();
        bool done = false; unsigned max_stage = 0;
        for (unsigned ms = 0; ms < 120000; ++ms) {
            auto r = ex.update(float(ms) * 0.001f, Config::Mode::SteppedSine);
            if (r.done) { done = true; break; }
            if (r.stage > max_stage) max_stage = r.stage;
        }
        assert(done && max_stage == 15U); // 8 freqs * 2 amp scales - 1
    }

    // Full 1 kHz closed-loop simulation: Controller + BoardIdPipeline (Stage 1 -> Stage 2 -> Stage 3)
    {
        Rig sim;
        sim.c.active_mode = Config::Mode::InverseRepeatPrbs;
        sim.c.prbs_seed_index = 0U;
        sim.start();
        BoardIdPipeline pipe;
        pipe.begin_run();

        const double J_true = 0.015, B_true = 0.035, bias_true = 0.012;
        double theta = 0.0, omega = 0.0;
        const double dt = 0.001;
        bool finished = false;
        for (unsigned ms = 0; ms < 22000; ++ms) {
            sim.imu.angle[2] = float(theta);
            sim.imu.gyro[2] = float(omega);
            sim.motor.unwrapped_angle = float(theta);
            sim.motor.speed = float(omega);
            const auto out = sim.tick();
            if (sim.c.state == State::Done) {
                pipe.finish_run();
                finished = true;
                break;
            }
            assert(sim.c.state == State::Running);
            const float actual_tau = command_torque(torque_command(out.torque));
            const bool sat = ((out.flags & 128U) != 0U) || std::fabs(actual_tau) >= 0.98f * Config::torque_limit_nm;
            pipe.step(out.excitation, actual_tau, float(omega), float(theta), float(dt), sat);
            // RK2 plant integration under ZOH torque command
            const double a1 = (actual_tau - B_true * omega - bias_true) / J_true;
            const double om_mid = omega + 0.5 * dt * a1;
            const double a2 = (actual_tau - B_true * om_mid - bias_true) / J_true;
            theta += dt * om_mid;
            omega += dt * a2;
        }
        assert(finished);
        const auto& sum = pipe.summary();
        std::printf("BOARD 3-STAGE SIM: valid=%u fail=%u J=%.5f B=%.5f VAF=%.2f%% coh=%.4f gscale=%.4f frf_err=%.2f%%\n",
                    sum.valid, sum.fail_reason, sum.j_kg_m2, sum.b_nm_s_rad, sum.vaf_percent,
                    sum.nonparam_coherence_mean, sum.gyro_scale, sum.frf_match_err_pct);
        assert(sum.valid == 1U && sum.fail_reason == 0U);
        assert(std::fabs(sum.j_kg_m2 / J_true - 1.0) < 0.03);
        assert(std::fabs(sum.b_nm_s_rad / B_true - 1.0) < 0.08);
        assert(sum.nonparam_coherence_mean > 0.95f);
        assert(std::fabs(sum.gyro_scale - 1.0f) < 0.01f && sum.gyro_corr > 0.999f);
        assert(sum.frf_match_err_pct >= 0.f && sum.frf_match_err_pct < 10.f);
    }

    assert(Config::roll_target_rad == Config::omni.roll.reference.normal_rad);
    std::puts("PASS: Schema 6 ZLP/CRC, 4-step modes, arming/fault gates, and 1 kHz BoardIdPipeline 3-stage sim");
}
