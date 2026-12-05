#include "host_control.hpp"
#include "RtosTask/chassis_command.hpp"
#include "RtosTask/chassis_control.hpp"
#include <array>
#include <limits>

namespace
{
using namespace HostControl;
using Mode = OnmiChassisMode;
using Source = App::Chassis::ChassisMotionSource;
using Outputs = std::array<int, 4>;

void publish_feedback(std::uint32_t stamp, bool bad_first = false, bool leave_first = false)
{
    Sentry::MotorFeedback feedback{};
    feedback.timestamp = stamp;
    feedback.online = 1;
    feedback.rotor_speed_radps = 3.0f;
    if (!leave_first)
    {
        auto first = feedback;
        if (bad_first)
            first.output_speed_radps = std::numeric_limits<float>::quiet_NaN();
        sentry_data.wheel_fb[0].publish(first);
    }
    for (unsigned i = 1; i < 4; ++i)
        sentry_data.wheel_fb[i].publish(feedback);
}

void command(std::uint32_t stamp, Source source, float vx = 2.0f)
{
    App::Chassis::ChassisMotionCommand value{};
    value.timestamp = stamp;
    value.source = source;
    value.vx_mps = vx;
    sentry_data.motion_command.publish(value);
}

Outputs report(const char *label, const ChassisCtrl &ctrl, Mode mode, unsigned ready)
{
    expect(ctrl.mode() == mode, label);
    Outputs outputs{};
    std::cout << label << ' ' << now << " mode=" << static_cast<unsigned>(mode) << " commands=";
    for (unsigned i = 0; i < outputs.size(); ++i)
    {
        const auto motor = sentry_data.wheel_cmd[i].read();
        const bool expected = (ready & (1U << i)) != 0;
        std::cout << motor.current << ':' << motor.enable << ':' << motor.reinitialize << ',';
        expect(motor.enable == expected && !motor.reinitialize, label);
        expect(expected || motor.current == 0, "disabled wheel did not publish zero");
        outputs[i] = motor.current;
    }
    std::cout << " calls=" << calls << '\n';
    return outputs;
}

Outputs update(ChassisCtrl &ctrl, const char *label, std::uint32_t stamp, Mode mode, unsigned ready)
{
    start(stamp);
    ctrl.Update();
    finish();
    expect(!calls.empty() && calls.front() == 'T', "clock must precede snapshots");
    return report(label, ctrl, mode, ready);
}

bool nonzero(const Outputs &outputs)
{
    for (int output : outputs)
        if (output != 0)
            return true;
    return false;
}

void check_wheels()
{
    ChassisCtrl ctrl;
    now = 1;
    expect(ctrl.Init(), "Init");
    update(ctrl, "no-input", 10, Mode::STOP, 0);
    Outputs first{};
    Outputs last{};
    for (std::uint32_t stamp = 20; stamp < 52; ++stamp)
    {
        remote(stamp, 2, 1);
        publish_feedback(stamp);
        command(stamp, Source::Manual, 0.01f);
        last = update(ctrl, "manual-no-referee", stamp, Mode::NO_FOLLOW, 15);
        if (stamp == 20)
            first = last;
    }
    expect(nonzero(last) && last != first, "fallback or velocity planner did not produce evolving output");
    remote(52, 3, 1);
    command(52, Source::Manual, 0.01f);
    expect(update(ctrl, "follow-mode-change", 52, Mode::FOLLOW, 15) == first, "planner did not restart with mode");
    remote(53, 3, 3);
    update(ctrl, "takeover-rejects-manual-source", 53, Mode::AUTO, 0);
    command(54, Source::Navigation);
    update(ctrl, "takeover-accepts-navigation-source", 54, Mode::AUTO, 15);
    update(ctrl, "stale-command", 104, Mode::AUTO, 0);
    command(105, Source::Navigation, std::numeric_limits<float>::quiet_NaN());
    update(ctrl, "nonfinite-command", 105, Mode::AUTO, 0);

    command(106, Source::Navigation);
    publish_feedback(106, true);
    update(ctrl, "invalid-wheel-feedback", 106, Mode::AUTO, 14);
    publish_feedback(107);
    command(107, Source::Navigation);
    update(ctrl, "wheel-recovered", 107, Mode::AUTO, 15);
    remote(357, 3, 3);
    command(357, Source::Navigation);
    publish_feedback(357, false, true);
    update(ctrl, "hard-offline-wheel", 357, Mode::AUTO, 14);
    publish_feedback(358);
    update(ctrl, "hard-offline-recovered", 358, Mode::AUTO, 15);

    Sentry::RefereeData referee;
    referee.is_online = true;
    referee.timestamp = 359;
    referee.robot_status_count = 1;
    referee.power_heat_count = 1;
    referee.power.buffer_energy = 5;
    referee.status.chassis_power_limit = 60;
    sentry_data.referee.publish(referee);
    update(ctrl, "fresh-referee-disables-output", 359, Mode::AUTO, 0);
    referee.status.power_management_chassis_output = 1;
    ++referee.robot_status_count;
    sentry_data.referee.publish(referee);
    update(ctrl, "fresh-referee-low-buffer", 360, Mode::AUTO, 15);
    remote(859, 3, 3);
    publish_feedback(859);
    command(859, Source::Navigation);
    update(ctrl, "referee-expired-use-fallback", 859, Mode::AUTO, 15);
    start(860);
    ctrl.Stop();
    finish();
    report("public-stop", ctrl, Mode::STOP, 0);
    remote(861, 2, 1);
    publish_feedback(861);
    command(861, Source::Manual, 0.01f);
    expect(update(ctrl, "after-public-stop", 861, Mode::NO_FOLLOW, 15) == first, "restart differs from startup");
    remote(862, 2, 2);
    update(ctrl, "remote-disabled", 862, Mode::STOP, 0);
}

void check_task_permission()
{
    ChassisCmd cmd;
    ChassisCtrl ctrl;
    sentry_data.referee.publish({});
    now = 900;
    expect(cmd.Init() && ctrl.Init(), "permission chain Init");
    const bool debug = chassis_cfg::chassis.match.navigation_debug_mode;
    const auto step = [&](std::uint32_t stamp, const char *label, bool ready, bool allowed, Sentry::TaskState task)
    {
        remote(stamp, 3, 3);
        publish_feedback(stamp);
        sentry_data.host.publish({1.0f, 0.0f, 0.0f, stamp, 0});
        start(stamp);
        cmd.Update(ready);
        const auto motion = sentry_data.motion_command.read();
        const auto status = sentry_data.match_task.read();
        ctrl.Update();
        finish();
        expect(motion.source == Source::Navigation && motion.timestamp == stamp, "permission command metadata");
        expect(motion.vx_mps == (allowed ? 1.0f : 0.0f) && status.state == task, label);
        std::cout << label << " cmd=" << motion.vx_mps << " flags=" << unsigned(motion.flags)
                  << " task=" << unsigned(status.state) << " task-tick=" << status.timestamp << '\n';
        report(label, ctrl, Mode::AUTO, 15);
    };
    using Task = Sentry::TaskState;
    step(910, "startup-without-referee", true, false, debug ? Task::ROUTINE : Task::IDLE);
    step(911, "second-without-referee", true, debug, debug ? Task::ROUTINE : Task::IDLE);
    if (!debug)
    {
        Sentry::RefereeMatchData referee;
        referee.phase = 4;
        referee.phase_timestamp = 912;
        referee.hp = 100;
        referee.hp_timestamp = 912;
        referee.drive_power_enabled = true;
        sentry_data.referee_match.publish(referee);
        step(912, "official-life-check", true, false, Task::IDLE);
        step(913, "official-new-task-same-tick", true, false, Task::ROUTINE);
        step(914, "official-accepts-next-host", true, true, Task::ROUTINE);
        referee.drive_power_enabled = false;
        sentry_data.referee_match.publish(referee);
        step(915, "official-suppresses-nav-with-referee-disabled", true, false, Task::IDLE);
    }
    step(916, "drive-uninitialized", false, false, Task::IDLE);
}
}

int main()
{
    std::cout << "sizeof ChassisCtrl=" << sizeof(ChassisCtrl) << " debug="
              << chassis_cfg::chassis.match.navigation_debug_mode << '\n';
    check_wheels();
    check_task_permission();
    std::cout << "PASS ChassisCtrl and ChassisCmd permission chain\n";
}
