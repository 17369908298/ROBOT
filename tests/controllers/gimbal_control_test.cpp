#include "host_control.hpp"
#include "RtosTask/gimbal_control.hpp"
#include "RtosTask/gimbal_tuning.hpp"
#include <limits>

Sentry::Snapshot<App::Onmi::GimbalMotionStatus> App::Onmi::gimbalMotionStatus;
Sentry::Snapshot<App::Onmi::VisionTrackingStatus> App::Onmi::visionTrackingStatus;

namespace
{
using namespace HostControl;
using Mode = OnmiGimbalMode;
using Gate = App::Chassis::GimbalMotionGateState;

Sentry::MotorFeedback feedback(std::uint32_t stamp, float angle)
{
    Sentry::MotorFeedback motor{};
    motor.timestamp = stamp;
    motor.online = 1;
    motor.output_angle_rad = angle;
    return motor;
}

void publish_inputs(std::uint32_t stamp, std::uint8_t s1, std::uint8_t s2,
                    bool motors_ready = true, bool imu_online = true, bool valid_yaw_speed = true)
{
    remote(stamp, s1, s2);
    Sentry::IMUData imu{};
    imu.timestamp = imu_online ? stamp : stamp - 200;
    imu.quaternion[0] = 1.0f;
    sentry_data.main_imu.publish(imu);
    sentry_data.big_imu.publish(imu);
    sentry_data.base_fb.publish(feedback(stamp, cfg::gimbal.transform.reference.base_rad));
    auto yaw = feedback(stamp, cfg::gimbal.transform.reference.yaw_rad);
    if (!valid_yaw_speed)
        yaw.output_speed_radps = std::numeric_limits<float>::quiet_NaN();
    sentry_data.yaw_fb.publish(yaw);
    sentry_data.pitch_fb.publish(feedback(stamp, cfg::gimbal.transform.reference.pitch_rad));
    sentry_data.roll_fb.publish(feedback(stamp, cfg::gimbal.roll.reference.normal_rad));
    Sentry::DMMotorStatus status{};
    status.enabled = motors_ready;
    status.fb_ts = stamp;
    sentry_data.base_status.publish(status);
    sentry_data.pitch_status.publish(status);
    sentry_data.roll_status.publish(status);
}

void report(const GimbalCtrl &ctrl, const char *label, Mode expected)
{
    expect(ctrl.mode() == expected, label);
    const auto gate = sentry_data.motion_gate.read();
    const auto heading = sentry_data.heading.read();
    const auto joint = sentry_data.yaw_joint.read();
    const auto tracking = App::Onmi::visionTrackingStatus.read();
    const auto yaw = sentry_data.yaw_cmd.read();
    const auto motion = App::Onmi::gimbalMotionStatus.read();
    std::cout << label << ' ' << now << " mode=" << static_cast<unsigned>(ctrl.mode())
              << " gate=" << static_cast<unsigned>(gate.state) << ':' << unsigned(gate.pose_confirmed) << ':'
              << gate.timestamp << " yaw=" << yaw.current << ':' << yaw.enable
              << " motion=" << bits(motion.bigYawSpeed) << ':' << bits(motion.bigYawTargetSpeed) << ':' << motion.timestamp
              << " heading=" << bits(heading.yaw_rad) << ':' << heading.timestamp
              << " joint=" << bits(joint.yaw_angle_rad) << ':' << joint.timestamp
              << " tracking=" << unsigned(tracking.block_reason) << ':' << tracking.valid << ':' << tracking.timestamp;
    for (auto dm : {sentry_data.base_mit.read(), sentry_data.pitch_mit.read(), sentry_data.roll_mit.read()})
    {
        expect(dm.enable == yaw.enable, "enable state differs across channels");
        expect(std::isfinite(dm.vel_radps) && std::isfinite(dm.torque_nm), "nonfinite MIT output");
        if (!dm.enable)
            expect(dm.vel_radps == 0.0f && dm.torque_nm == 0.0f && yaw.current == 0, "stop sent nonzero output");
        std::cout << " mit=" << bits(dm.vel_radps) << ':' << bits(dm.kd) << ':'
                  << bits(dm.torque_nm) << ':' << dm.enable << ':' << dm.timestamp;
    }
    std::cout << " calls=" << calls << std::endl;
}

void update(GimbalCtrl &ctrl, const char *label, std::uint32_t stamp, Mode mode)
{
    start(stamp);
    ctrl.Update();
    finish();
    expect(!calls.empty() && calls.front() == 'T', "clock must precede input snapshots");
    report(ctrl, label, mode);
}

void check_normal(GimbalCtrl &ctrl, std::uint32_t first, const char *label)
{
    for (std::uint32_t stamp = first; stamp < first + 50; ++stamp)
    {
        publish_inputs(stamp, 3, 1);
        update(ctrl, label, stamp, Mode::MANUAL);
    }
    expect(sentry_data.motion_gate.read().state == Gate::NORMAL && sentry_data.yaw_cmd.read().enable,
           "normal recovery did not complete");
}

struct BaseRig
{
    GimbalCtrl ctrl;
    std::uint32_t time;
    static constexpr float target_rad = cfg::gimbal.transform.reference.base_rad;
    static constexpr float normal_roll_rad = cfg::gimbal.roll.reference.normal_rad;
    float base_rad{target_rad};
    float roll_rad{normal_roll_rad};

    explicit BaseRig(std::uint32_t tick) : time(tick)
    {
        now = time;
        sentry_data.vision.publish({});
        sentry_data.host_pose.publish({});
        expect(ctrl.Init(), "BASE rig init");
    }

    Sentry::DMMITCommand step(std::uint8_t s1 = 1U, std::uint8_t s2 = 1U,
                              bool ready = true, std::uint32_t base_age_ms = 0U)
    {
        ++time;
        now = time;
        publish_inputs(time, s1, s2, ready);
        sentry_data.base_fb.publish(feedback(time - base_age_ms, base_rad));
        sentry_data.roll_fb.publish(feedback(time, roll_rad));
        ctrl.Update();
        return sentry_data.base_mit.read();
    }

    Gate gate() const { return sentry_data.motion_gate.read().state; }

    void normal()
    {
        step(3, 1, false);
        for (unsigned i = 0; i < cfg::gimbal.transform.stable_cycles + 8U; ++i)
            step(3, 1);
        expect(gate() == Gate::NORMAL && ctrl.mode() == Mode::MANUAL, "BASE rig recovery");
    }

    static float error(float ref, float feedback_rad)
    {
        const auto angle = Sentry::Utils::normalize_angle_0_2pi(feedback_rad);
        return OnmiGimbalDetail::shortest_setpoint_rad(ref, angle) - angle;
    }
};

void check_base_pid_witness()
{
    constexpr auto &base = cfg::gimbal.transform.base;
    constexpr auto &p = base.angle_pid;
    const bool saved_lag_enabled = gimbal_tf_tuning.base.lag.enable;
    gimbal_tf_tuning.base.lag.enable = false;
    BaseRig rig(4000);
    rig.normal();
    rig.step();
    for (unsigned i = 0; i < cfg::gimbal.transform.stable_cycles; ++i)
        rig.step();
    expect(rig.gate() == Gate::TO_TRANSFORM && rig.ctrl.mode() == Mode::TRANSFORM,
           "BASE baseline did not start transform");

    ALG::Omni::TimePid pid({p.kp, p.ki, p.kd, p.output_max, p.output_min, p.integral_max});
    pid.set_integral_separation(p.integral_separation_rad, p.integral_reset_rad);
    for (const float bias : {0.02f, 0.02f, 0.02f, -0.02f, -0.02f, 2.9f, -2.9f})
    {
        rig.base_rad = BaseRig::target_rad - bias;
        const auto cmd = rig.step();
        const auto angle = Sentry::Utils::normalize_angle_0_2pi(rig.base_rad);
        const auto expected = pid.update(OnmiGimbalDetail::shortest_setpoint_rad(BaseRig::target_rad, angle),
                                         angle, 0.001f);
        expect(cmd.enable && bits(cmd.vel_radps) == bits(expected) && cmd.kd == base.mit_kd &&
               cmd.pos_rad == 0.0f && cmd.kp == 0.0f && cmd.torque_nm == 0.0f, "BASE PID/MIT witness");
        std::cout << "BASE PID witness " << bits(cmd.vel_radps) << ' ' << bits(cmd.kd) << '\n';
    }
    gimbal_tf_tuning.base.lag.enable = saved_lag_enabled;
}

void check_base_lag_algorithm()
{
    using Controller = ALG::Omni::LagPositionControl;
    Controller ctrl;
    Controller::Config cfg{false, 2.0f, 3.0f, 0.1f, 10.0f, -10.0f, 10.0f};
    constexpr float dt = 0.001f;
    constexpr float pi = 3.14159265358979323846f;
    expect(ctrl.set_config(cfg), "disabled P+Lag configuration rejected");
    expect(ctrl.update(-0.25f, dt).ref_radps == -0.5f && ctrl.output().lag_radps == 0.0f,
           "disabled Lag changed the P reference");

    cfg.enable = true;
    expect(ctrl.set_config(cfg), "enabled P+Lag configuration rejected");
    for (unsigned i = 0; i < 12000; ++i)
        ctrl.update(0.25f, dt);
    expect(ctrl.output().valid && std::fabs(ctrl.output().ref_radps - 1.5f) < 0.001f,
           "constant error did not converge towards beta*Kp");
    cfg.gain_ratio = 1.0f;
    expect(ctrl.set_config(cfg) && ctrl.update(-0.25f, dt).ref_radps == -0.5f &&
           ctrl.output().lag_radps == 0.0f, "unit beta leaked old Lag state");

    cfg.gain_ratio = 3.0f;
    expect(ctrl.set_config(cfg), "nonunit beta rejected");
    float lag_energy = 0.0f;
    float p_energy = 0.0f;
    for (unsigned i = 0; i < 10000; ++i)
    {
        const auto &out = ctrl.update(0.2f * std::sin(2.0f * pi * 10.0f * float(i) * dt), dt);
        if (i > 5000)
        {
            lag_energy += out.lag_radps * out.lag_radps;
            p_energy += out.p_radps * out.p_radps;
        }
    }
    expect(lag_energy < 0.03f * 0.03f * p_energy && p_energy > 1.0f, "high frequency amplified by Lag");

    cfg = {true, 1.0f, 3.0f, 1.0f, 0.8f, -0.4f, 1.2f};
    expect(ctrl.set_config(cfg), "asymmetric velocity limits rejected");
    ctrl.reset();
    for (unsigned i = 0; i < 30; ++i)
        ctrl.update(1.0f, 0.1f);
    const float history = ctrl.output().lag_radps;
    expect(std::fabs(history - 0.2f) < 1.0e-4f && ctrl.output().saturated,
           "Lag target did not respect positive velocity headroom");
    expect(ctrl.update(2.0f, 0.1f).ref_radps == 1.2f && ctrl.output().lag_radps == 0.0f &&
           ctrl.output().saturated, "same-direction compensation leaked at saturation");
    const float residual = ctrl.update(0.0f, 0.1f).lag_radps;
    expect(residual > 0.0f && residual < history, "saturated history did not decay naturally");
    expect(ctrl.update(-0.1f, 0.1f).lag_radps < 0.0f, "reverse error did not recover naturally");
    expect(ctrl.update(-2.0f, 0.1f).ref_radps == -0.4f && ctrl.output().lag_radps == 0.0f,
           "negative total limit or same-direction clamp failed");
    cfg.output_max_radps = 10.0f;
    expect(ctrl.set_config(cfg), "wide positive limit rejected");
    for (unsigned i = 0; i < 30; ++i)
        ctrl.update(1.0f, 0.1f);
    expect(std::fabs(ctrl.output().lag_radps - 0.8f) < 1.0e-4f && ctrl.output().saturated,
           "explicit compensation limit failed");

    Controller reference = ctrl;
    expect(ctrl.set_config(cfg), "repeat valid configuration rejected");
    expect(ctrl.update(0.03f, 0.009f).lag_radps == reference.update(0.03f, 0.009f).lag_radps,
           "repeat valid configuration reset history");
    auto invalid = cfg;
    invalid.kp = 3.0f;
    invalid.output_max_radps = std::numeric_limits<float>::infinity();
    expect(!ctrl.set_config(invalid) && ctrl.get_config().kp == cfg.kp &&
           ctrl.get_config().output_max_radps == cfg.output_max_radps &&
           ctrl.update(-0.1f, dt).lag_radps == reference.update(-0.1f, dt).lag_radps,
           "invalid configuration partially changed values or history");

    const auto expect_zero = [](const Controller::Output &out)
    {
        expect(out.error_rad == 0.0f && out.p_radps == 0.0f && out.lag_radps == 0.0f &&
               out.raw_ref_radps == 0.0f && out.ref_radps == 0.0f && !out.saturated && !out.valid,
               "invalid or reset output was not all zero");
    };
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    expect_zero(ctrl.update(nan, dt));
    expect_zero(ctrl.update(inf, dt));
    for (const float bad_dt : {0.0f, -dt, nan, inf})
        expect_zero(ctrl.update(0.1f, bad_dt));
    cfg.kp = std::numeric_limits<float>::max();
    expect(ctrl.set_config(cfg), "finite Kp configuration rejected");
    expect_zero(ctrl.update(2.0f, dt));   // 比例项溢出。
    expect_zero(ctrl.update(0.75f, dt)); // 比例项有效，补偿目标溢出。
    cfg.kp = 1.0f;
    cfg.pole_hz = std::numeric_limits<float>::max();
    expect(ctrl.set_config(cfg), "finite pole configuration rejected");
    expect_zero(ctrl.update(0.1f, 1.0f)); // 离散化指数溢出。
    ctrl.reset();
    expect_zero(ctrl.output());
    std::cout << "PASS standalone BASE P+Lag response, limits, history and invalid inputs\n";
}

void check_base_lag_lifecycle()
{
    auto &watch = gimbal_tf_tuning.base;
    constexpr auto &defaults = cfg::gimbal.transform.base;
    constexpr float target = BaseRig::target_rad;
    constexpr float bias = 0.02f;
    constexpr float dt = 0.001f;
    const float error = BaseRig::error(target, target - bias);

    const auto expect_mit = [](const Sentry::DMMITCommand &cmd, float velocity, float kd, const char *label)
    {
        expect(cmd.enable && std::fabs(cmd.vel_radps - velocity) < 3.0e-6f && cmd.kd == kd &&
               cmd.pos_rad == 0.0f && cmd.kp == 0.0f && cmd.torque_nm == 0.0f, label);
    };
    const auto expect_stop = [](const Sentry::DMMITCommand &cmd, const char *label)
    {
        expect(!cmd.enable && cmd.vel_radps == 0.0f && cmd.torque_nm == 0.0f, label);
    };
    const auto recover = [](BaseRig &rig)
    {
        rig.roll_rad = BaseRig::normal_roll_rad;
        for (unsigned i = 0; rig.gate() != Gate::NORMAL && i < 2000; ++i)
            rig.step(3, 1);
        expect(rig.gate() == Gate::NORMAL && rig.ctrl.mode() == Mode::MANUAL, "BASE rig did not recover");
    };

    // 首次无效配置使用有效 PID。在线修正也须等待下一次变形入口。
    watch.angle_pid.kp = std::numeric_limits<float>::quiet_NaN();
    watch.lag.enable = true;
    watch.lag.pole_hz = 0.0f;
    BaseRig rig(10000);
    rig.normal();
    expect_mit(rig.step(), 0.0f, defaults.mit_kd, "new ALIGN did not start at encoder feedback");
    rig.base_rad = target - bias;
    const auto &defaults_pid = defaults.angle_pid;
    ALG::Omni::TimePid fallback_pid({defaults_pid.kp, defaults_pid.ki, defaults_pid.kd,
                                    defaults_pid.output_max, defaults_pid.output_min, defaults_pid.integral_max});
    fallback_pid.set_integral_separation(defaults_pid.integral_separation_rad, defaults_pid.integral_reset_rad);
    fallback_pid.update(target, target, dt);
    expect_mit(rig.step(), fallback_pid.update(error, 0.0f, dt), defaults.mit_kd,
               "invalid first config did not use PID");
    watch.angle_pid.kp = defaults_pid.kp;
    watch.lag.pole_hz = 5.0f;
    expect_mit(rig.step(), fallback_pid.update(error, 0.0f, dt), defaults.mit_kd,
               "corrected request applied mid-ALIGN");
    rig.step(3, 1);
    recover(rig);

    watch.angle_pid.kp = 6.0f;
    watch.lag.gain_ratio = 2.0f;
    rig.base_rad = target;
    expect_mit(rig.step(), 0.0f, defaults.mit_kd, "new Lag transaction did not start at feedback");
    rig.base_rad = target - bias;
    double lag = 0.0;
    const auto advance = [&](float kp, float beta, float pole_hz, float kd, const char *label)
    {
        const double proportional_radps = kp * error;
        lag += -std::expm1(-6.283185307179586 * pole_hz * dt) * ((beta - 1.0) * proportional_radps - lag);
        expect_mit(rig.step(), float(proportional_radps + lag), kd, label);
    };
    advance(6.0f, 2.0f, 5.0f, defaults.mit_kd, "first enabled update did not produce P+Lag");
    watch.lag.enable = false;
    for (unsigned i = 1; i < cfg::gimbal.transform.stable_cycles; ++i)
        advance(6.0f, 2.0f, 5.0f, defaults.mit_kd, "ALIGN or disable request reset Lag");
    expect(sentry_data.roll_mit.read().vel_radps != 0.0f && rig.gate() == Gate::TO_TRANSFORM,
           "fixture did not cross ALIGN into moving Roll");

    watch.angle_pid.kp = 9.0f;
    watch.angle_pid.output_max = std::numeric_limits<float>::infinity();
    watch.lag.gain_ratio = 3.0f;
    watch.lag.pole_hz = 2.0f;
    watch.mit_kd = 1.1f;
    advance(6.0f, 2.0f, 5.0f, 1.1f, "invalid Watch candidate partially changed Lag");
    watch.angle_pid.output_max = defaults.angle_pid.output_max;
    watch.angle_pid.kp = 7.0f;
    rig.roll_rad = cfg::gimbal.roll.reference.transform_rad;
    for (unsigned i = 0; rig.gate() != Gate::TRANSFORM && i < 2500; ++i)
        advance(7.0f, 3.0f, 2.0f, 1.1f, "numeric tuning or ROLL to TRANSFORM lost Lag state");
    expect(rig.gate() == Gate::TRANSFORM, "fixture failed to complete current transform");
    advance(7.0f, 3.0f, 2.0f, 1.1f, "holding the same target reset Lag");

    watch.angle_pid.kp = 50.0f;
    watch.angle_pid.output_max = 80.0f;
    watch.angle_pid.output_min = -25.0f;
    rig.base_rad = target - 1.0f;
    expect_mit(rig.step(), 30.0f, 1.1f, "Lag ignored J6006 encoder upper range");
    rig.base_rad = target + 1.0f;
    expect_mit(rig.step(), -25.0f, 1.1f, "Lag ignored tighter asymmetric lower limit");

    watch.angle_pid.kp = 7.0f;
    // 仅在主机模拟中增大 Ki，区分恢复 PID 与新控制器的首轮输出。
    watch.angle_pid.ki = 250.0f;
    const float first_pid = 7.0f * error + 250.0f * error * dt;
    rig.base_rad = target;
    expect_mit(rig.step(3, 1), 0.0f, 1.1f, "recovery inherited a nonzero transform command");
    expect(rig.gate() == Gate::TO_NORMAL, "current cancellation did not start recovery");
    rig.base_rad = target - bias;
    expect_mit(rig.step(3, 1), first_pid, 1.1f, "recovery did not use TimePid");
    recover(rig);

    rig.base_rad = target;
    rig.step();
    rig.base_rad = target - bias;
    expect_mit(rig.step(), first_pid, 1.1f, "deferred disable did not apply at the next entry");

    watch.angle_pid.ki = defaults.angle_pid.ki;
    watch.lag.enable = true;
    BaseRig fault(18000);
    fault.normal();
    fault.step();
    fault.base_rad = target - bias;
    fault.step();
    watch.lag.enable = false;
    watch.angle_pid.kp = std::numeric_limits<float>::max();
    fault.base_rad = target - 2.0f;
    expect_stop(fault.step(), "invalid Lag computation issued an active command");
    watch.angle_pid.kp = 7.0f;
    fault.base_rad = target - bias;
    const float first_lag = 7.0f * error * (1.0f + 2.0f * -std::expm1(-6.2831853f * 2.0f * dt));
    expect_mit(fault.step(), first_lag, 1.1f, "same phase after stop switched to PID or retained history");
    expect_stop(fault.step(1, 1, true, 300U), "expired BASE feedback did not stop");
    expect(fault.ctrl.mode() == Mode::STOP && fault.gate() == Gate::FAULT, "expired feedback did not latch pose FAULT");
    const auto arming = fault.step(3, 1, false);
    expect(fault.ctrl.mode() == Mode::ARMING && fault.gate() == Gate::FAULT &&
           arming.vel_radps == 0.0f && arming.torque_nm == 0.0f, "ARMING reused control output or cleared FAULT");
    expect_mit(fault.step(3, 1), 0.0f, 1.1f, "FAULT recovery retained Lag state");
    recover(fault);

    watch.lag.enable = true;
    fault.base_rad = target;
    fault.step();
    fault.base_rad = target - bias;
    expect_mit(fault.step(), first_lag, 1.1f, "transform after FAULT did not start with a zero Lag state");
    fault.ctrl.Stop();
    expect_stop(sentry_data.base_mit.read(), "public Stop retained an active command");

    BaseRig timeout(25000);
    timeout.normal();
    timeout.step();
    timeout.time += cfg::gimbal.transform.phase_timeout_ms - 2U;
    expect_mit(timeout.step(), 0.0f, 1.1f, "transform phase timed out early");
    expect_stop(timeout.step(), "transform phase exceeded current timeout without stop");
    expect(timeout.gate() == Gate::FAULT, "phase timeout did not latch FAULT");

    watch.angle_pid.kp = defaults.angle_pid.kp;
    watch.angle_pid.output_min = defaults.angle_pid.output_min;
    watch.angle_pid.output_max = defaults.angle_pid.output_max;
    watch.mit_kd = defaults.mit_kd;
    watch.lag.enable = defaults.lag.enable;
    watch.lag.gain_ratio = defaults.lag.gain_ratio;
    watch.lag.pole_hz = defaults.lag.pole_hz;
    std::cout << "PASS production BASE P+Lag selection, continuity, bounds, recovery and fault\n";
}
#if __has_include("user/core/Alg/Omni/dual_yaw_algorithm.hpp")
void check_relative_output_and_capture()
{
    GimbalCtrl ctrl;
    now = 33000U;
    expect(ctrl.Init(), "dual yaw test init");
    check_normal(ctrl, 33001U, "dual-yaw-normal");
    const auto yaw = sentry_data.yaw_cmd.read();
    expect(yaw.enable && yaw.yaw_epoch != 0U, "MANUAL output has no valid experiment session");

    constexpr std::uint32_t issue = 33051U;
    publish_inputs(issue, 3, 1);
    auto imu = sentry_data.big_imu.read();
    imu.timestamp = issue - 20U;
    sentry_data.big_imu.publish(imu);
    update(ctrl, "disagreeing-receive-times", issue, Mode::MANUAL);
    expect(!sentry_data.yaw_cmd.read().enable && sentry_data.yaw_cmd.read().yaw_epoch == 0U,
           "cross-channel receive skew did not stop the output");

    publish_inputs(issue + 1U, 3, 1);
    update(ctrl, "relative-states-recover", issue + 1U, Mode::MANUAL);
    expect(sentry_data.yaw_cmd.read().enable && sentry_data.yaw_cmd.read().yaw_epoch != yaw.yaw_epoch,
           "relative-input recovery reused the motion epoch");

    publish_inputs(issue + 2U, 3, 1);
    const float encoder_zero = cfg::gimbal.yaw.encoder.zero_rad;
    sentry_data.yaw_fb.publish(feedback(issue + 2U, encoder_zero + 0.15f));
    float fields[GimbalCtrl::kDualYawFields]{};
    now = issue + 2U;
    const auto count = ctrl.GetDualYawVofaData(fields);
    expect(count == GimbalCtrl::kDualYawFields && fields[0] == 22012.0f && fields[1] == 1.0f,
           "dual yaw experiment format header");
    expect(std::fabs(fields[10] - 0.15f) < 1e-5f && fields[14] == 0.0f,
           "relative angle does not belong to the captured encoder sample");
    const auto crc = Sentry::DualYawTransport::telemetry_crc24(fields, count - 1U);
    expect(fields[count - 1U] == static_cast<float>(crc), "dual yaw experiment CRC");
    std::cout << "PASS dual yaw integrated relative validity and experiment sample\n";
}
#endif
}

int main()
{
    GimbalCtrl ctrl;
    now = 100;
    expect(ctrl.Init(), "Init");
    update(ctrl, "no-input", 101, Mode::STOP);
    expect(!sentry_data.yaw_cmd.read().enable, "no remote did not stop");
    publish_inputs(400, 3, 1, false);
    update(ctrl, "arming", 400, Mode::ARMING);
    check_normal(ctrl, 401, "arming-to-manual");

    publish_inputs(451, 3, 3);
    sentry_data.host_pose.publish({2, 1, 0, 451});
    update(ctrl, "manual-to-auto-clears-previous-request", 451, Mode::SENTRY);
    expect(sentry_data.host_pose.read().valid == 0, "old host pose survived takeover");
    publish_inputs(452, 3, 1);
    update(ctrl, "manual-takeover", 452, Mode::MANUAL);
    expect(sentry_data.yaw_cmd.read().enable, "manual takeover disabled valid output");

    publish_inputs(453, 3, 1, true, true, false);
#if __has_include("user/core/Alg/Omni/dual_yaw_algorithm.hpp")
    update(ctrl, "nonfinite-yaw-motor-speed-blocked", 453, Mode::MANUAL);
    expect(!sentry_data.yaw_cmd.read().enable, "unverified relative speed allowed output");
#else
    update(ctrl, "nonfinite-yaw-motor-speed-fallback", 453, Mode::MANUAL);
    expect(sentry_data.yaw_cmd.read().enable, "existing normal-mode speed fallback did not remain active");
#endif
    publish_inputs(454, 3, 1);
    update(ctrl, "feedback-recovers", 454, Mode::MANUAL);
    expect(sentry_data.yaw_cmd.read().enable, "valid feedback did not recover");
    publish_inputs(700, 3, 1, true, false);
    update(ctrl, "imu-age-200", 700, Mode::STOP);
    expect(!sentry_data.yaw_cmd.read().enable, "stale IMUs did not stop");
    check_normal(ctrl, 701, "recover-after-stale-imu");
    publish_inputs(751, 2, 2);
    update(ctrl, "switch-disabled", 751, Mode::STOP);
    expect(!sentry_data.yaw_cmd.read().enable, "disabled remote did not stop");
    check_normal(ctrl, 752, "recover-after-disable");

    start(802);
    ctrl.Stop();
    finish();
    report(ctrl, "public-stop", Mode::STOP);
    expect(!sentry_data.yaw_cmd.read().enable, "public Stop did not disable output");
    check_normal(ctrl, 803, "recover-after-public-stop");

    App::Vision::VisionControlRequest vision{};
    vision.vis_ready = 1;
    vision.timestamp = 900;
    sentry_data.vision.publish(vision);
    const auto visual_step = [&](std::uint32_t stamp, const char *label, Mode mode)
    {
        publish_inputs(stamp, 2, 1);
        update(ctrl, label, stamp, mode);
    };
    visual_step(900, "vision-acquisition-debounce", Mode::MANUAL);
    vision.timestamp = 980;
    sentry_data.vision.publish(vision);
    visual_step(980, "vision-enter", Mode::VISION);
    visual_step(1080, "vision-stale-debounce", Mode::VISION);
    visual_step(1160, "vision-loss-grace-start", Mode::VISION);
    visual_step(2159, "vision-loss-grace-last", Mode::VISION);
    visual_step(2160, "vision-loss-grace-expired", Mode::MANUAL);
    std::cout << "PASS GimbalCtrl production entry points\n";
    check_base_pid_witness();
    check_base_lag_algorithm();
    check_base_lag_lifecycle();
#if __has_include("user/core/Alg/Omni/dual_yaw_algorithm.hpp")
    check_relative_output_and_capture();
#endif
}
