#include "host_control.hpp"
#include "RtosTask/gimbal_control.hpp"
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
    update(ctrl, "nonfinite-yaw-motor-speed-fallback", 453, Mode::MANUAL);
    expect(sentry_data.yaw_cmd.read().enable, "existing normal-mode speed fallback did not remain active");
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
}
