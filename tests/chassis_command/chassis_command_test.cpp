#include "chassis_command.hpp"
#include "RtosTask/robot_config.hpp"
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>

namespace
{
using namespace App::Chassis;
using Source = ChassisMotionSource;
using Task = Sentry::TaskState;
constexpr auto remote_fresh = CHASSIS_CMD_REMOTE_FRESH;
constexpr auto host_fresh = CHASSIS_CMD_HOST_REQUEST_FRESH;
constexpr auto nav = CHASSIS_CMD_NAVIGATION_SELECTED;
constexpr auto limited = CHASSIS_CMD_VALUE_LIMITED;
constexpr auto auto_fresh = remote_fresh | host_fresh | nav;
constexpr float nan = std::numeric_limits<float>::quiet_NaN();
constexpr float inf = std::numeric_limits<float>::infinity();
constexpr auto never_advance = std::numeric_limits<unsigned>::max();
const char *scenario = "startup";
std::uint32_t tick = 0;
std::uint32_t irq_mask = 0;
std::string events;
bool recording = false;
unsigned tick_calls = 0;
unsigned snapshots = 0;

struct Timing
{
    unsigned advance_after = never_advance;
    unsigned inject_after_snapshot = 0;
    void (*inject)() = nullptr;
};
Timing timing;

struct Expected
{
    Source source;
    unsigned flags;
    float vx = 0;
    float vy = 0;
    float wz = 0;
    Task task = Task::IDLE;
};

void Require(bool condition, const char *reason)
{
    if (condition)
        return;
    std::cerr << "FAIL " << scenario << ": " << reason << '\n';
    std::exit(EXIT_FAILURE);
}

std::uint32_t Bits(float value)
{
    std::uint32_t bits{};
    static_assert(sizeof(bits) == sizeof(value));
    std::memcpy(&bits, &value, sizeof(bits));
    return bits;
}

void CheckCommand(std::uint32_t now, const Expected &expected, bool publishes_task)
{
    const auto command = sentry_data.motion_command.read();
    const auto task = sentry_data.match_task.read();
    std::cout << scenario << " t=" << command.timestamp << " source=" << static_cast<unsigned>(command.source)
              << " flags=" << static_cast<unsigned>(command.flags) << " task=" << static_cast<unsigned>(task.state)
              << ':' << task.timestamp << " f32=" << std::hex << std::setfill('0')
              << std::setw(8) << Bits(command.vx_mps) << ',' << std::setw(8) << Bits(command.vy_mps) << ','
              << std::setw(8) << Bits(command.wz_radps) << std::dec << " calls=" << events << std::endl;
    Require(command.source == expected.source, "source");
    Require(command.flags == expected.flags, "flags");
    Require(command.timestamp == now && command.reserved == 0, "command timestamp or reserved");
    Require(std::fabs(command.vx_mps - expected.vx) < 0.00002f, "vx");
    Require(std::fabs(command.vy_mps - expected.vy) < 0.00002f, "vy");
    Require(std::fabs(command.wz_radps - expected.wz) < 0.00002f, "wz");
    if (publishes_task)
        Require(task.state == expected.task && task.valid == 1 && task.timestamp == now, "published match task");
    Require(irq_mask == 0, "interrupt mask not restored");
}

void Update(ChassisCmd &cmd, const char *name, std::uint32_t now, const Expected &expected,
            bool drive_initialized = true, Timing clock = {})
{
    scenario = name;
    tick = now;
    timing = clock;
    snapshots = tick_calls = 0;
    events.clear();
    recording = true;
    cmd.Update(drive_initialized);
    recording = false;
    CheckCommand(now, expected, true);
}

void Remote(std::uint32_t stamp, std::uint8_t s1, std::uint8_t s2, float x = 0, float y = 0, float scroll = 0)
{
    Sentry::RemoteData sample{};
    sample.timestamp = stamp;
    sample.s1 = s1;
    sample.s2 = s2;
    sample.left_x = x;
    sample.left_y = y;
    sample.scroll_norm = scroll;
    sentry_data.remote.publish(sample);
}

void Host(std::uint32_t stamp, float vx = 0.75f, float vy = -0.25f, float wz = 1.5f)
{
    sentry_data.host.publish({vx, vy, wz, stamp, 0});
}

void Yaw(std::uint32_t stamp, float offset)
{
    sentry_data.yaw_joint.publish({chassis_cfg::chassis.manual.gimbal_yaw_zero_rad + offset, stamp});
}

void Init(ChassisCmd &cmd, const char *name)
{
    scenario = name;
    tick = 10;
    events.clear();
    sentry_data.remote.publish({});
    sentry_data.host.publish({});
    sentry_data.yaw_joint.publish({});
    sentry_data.match_task.publish({});
    Require(cmd.Init(), "Init must succeed");
    CheckCommand(tick, {Source::Stop, 0}, false);
}

void CheckManual()
{
    ChassisCmd cmd;
    Init(cmd, "manual:init");
    Remote(20, 2, 1, -0.525f, 0.525f, -0.525f);
    Update(cmd, "manual:translation-rotation", 20, {Source::Manual, remote_fresh, 1.5f, 1.5f, -3});
    Remote(21, 2, 1, 0.05f, -0.05f, -0.04f);
    Update(cmd, "manual:deadband", 21, {Source::Manual, remote_fresh});
    Remote(22, 1, 1, 0, 0.525f, 1);
    Update(cmd, "manual:scroll-owned", 22, {Source::Manual, remote_fresh, 1.5f});
    Remote(23, 1, 1, 0, 0.525f, inf);
    Update(cmd, "manual:owned-scroll-still-must-be-finite", 23, {Source::Stop, remote_fresh});
    Remote(24, 2, 1, 2, -2, -2);
    Update(cmd, "manual:diagonal-limit-flag", 24, {Source::Manual, remote_fresh | limited, -3, -3, -6});
    Remote(25, 2, 2, 0, 1, 1);
    Update(cmd, "manual:remote-disabled", 25, {Source::Stop, remote_fresh});
    Remote(100, 2, 1, 0, 1);
    Update(cmd, "manual:age-299", 399, {Source::Manual, remote_fresh, 3});
    Update(cmd, "manual:age-300", 400, {Source::Stop, 0});
    Update(cmd, "manual:expires-between-flag-and-selection", 399, {Source::Stop, remote_fresh}, true, {2});
    Remote(0, 2, 1, 0, 1);
    Update(cmd, "manual:never-received", 401, {Source::Stop, 0});
}

void CheckNavigation()
{
    ChassisCmd cmd;
    Init(cmd, "nav:init");
    Remote(1000, 3, 3);
    Host(1000);
    Update(cmd, "nav:transition-rejects-same-tick", 1000, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Update(cmd, "nav:old-sample-not-reused", 1001, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Host(1002);
    const Expected accepted{Source::Navigation, auto_fresh, 0.75f, -0.25f, 1.5f, Task::ROUTINE};
    Update(cmd, "nav:new-request", 1002, accepted);
    Remote(1301, 3, 3);
    Update(cmd, "nav:host-age-299", 1301, accepted);
    Update(cmd, "nav:freshness-uses-later-hal-clock", 1301,
           {Source::Navigation, remote_fresh | nav, 0, 0, 0, Task::ROUTINE}, true, {1});
    Update(cmd, "nav:host-age-300", 1302, {Source::Navigation, remote_fresh | nav, 0, 0, 0, Task::ROUTINE});
    Host(1303, nan);
    Update(cmd, "nav:reject-vx-nan", 1303, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Host(1304, 0.75f, inf);
    Update(cmd, "nav:reject-vy-inf", 1304, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Host(1305, 0.75f, -0.25f, nan);
    Update(cmd, "nav:reject-wz-nan", 1305, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Host(1306);
    Remote(1306, 2, 1, 0, -1, 1);
    Update(cmd, "nav:manual-takeover", 1306, {Source::Manual, remote_fresh | host_fresh, -3, 0, 6});
    Remote(1307, 3, 3);
    Host(1307);
    Update(cmd, "nav:auto-takeover-rejects-same-tick", 1307, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Host(1308);
    Update(cmd, "nav:auto-after-new-sample", 1308, accepted);
    Update(cmd, "nav:drive-not-initialized", 1309, {Source::Navigation, auto_fresh}, false);
    Host(1310);
    Update(cmd, "nav:drive-restored-rejects-same-tick", 1310, {Source::Navigation, auto_fresh, 0, 0, 0, Task::ROUTINE});
    Host(1311);
    Update(cmd, "nav:drive-restored-with-new-request", 1311, accepted);
}

void CheckFollow(float derivative)
{
    ChassisCmd cmd;
    Init(cmd, "follow:init");
    Remote(100, 3, 1, 0, 0.525f, -1);
    Yaw(100, 0.2f);
    Update(cmd, "follow:initial", 100, {Source::Manual, remote_fresh, 1.5f, 0, 0.8f});
    Yaw(101, 0.3f);
    Update(cmd, "follow:tracked-change", 101, {Source::Manual, remote_fresh, 1.5f, 0, 1.2f + derivative});
    Yaw(102, nan);
    Update(cmd, "follow:invalid-yaw", 102, {Source::Manual, remote_fresh, 1.5f});
    Yaw(103, 0.4f);
    Update(cmd, "follow:after-invalid-yaw", 103, {Source::Manual, remote_fresh, 1.5f, 0, 1.6f});
    Yaw(104, 0.3f);
    Update(cmd, "follow:after-invalid-next-change", 104, {Source::Manual, remote_fresh, 1.5f, 0, 1.2f - derivative});
    Yaw(105, 0.3f);
    Update(cmd, "follow:yaw-age-100", 205, {Source::Manual, remote_fresh, 1.5f});
    Yaw(206, 0.2f);
    Update(cmd, "follow:after-timeout", 206, {Source::Manual, remote_fresh, 1.5f, 0, 0.8f});
    Yaw(207, 0.3f);
    Update(cmd, "follow:after-timeout-next-change", 207, {Source::Manual, remote_fresh, 1.5f, 0, 1.2f + derivative});
    Remote(208, 2, 1, 0, 0, 0.525f);
    Update(cmd, "follow:manual-scroll-takes-over", 208, {Source::Manual, remote_fresh, 0, 0, 3});
    Remote(209, 3, 1);
    Yaw(209, 0.2f);
    Update(cmd, "follow:after-ordinary-manual", 209, {Source::Manual, remote_fresh, 0, 0, 0.8f});
    Yaw(210, 0.3f);
    Update(cmd, "follow:before-invalid-stick", 210, {Source::Manual, remote_fresh, 0, 0, 1.2f + derivative});
    Remote(211, 3, 1, nan);
    Update(cmd, "follow:invalid-stick", 211, {Source::Stop, remote_fresh});
    Require(snapshots == 6, "invalid axes must not read a yaw snapshot");
    Remote(212, 3, 1);
    Yaw(212, 0.2f);
    Update(cmd, "follow:after-invalid-stick", 212, {Source::Manual, remote_fresh, 0, 0, 0.8f});
    Yaw(213, 0.3f);
    Update(cmd, "follow:before-stop", 213, {Source::Manual, remote_fresh, 0, 0, 1.2f + derivative});
    scenario = "follow:public-stop";
    tick = 214;
    events.clear();
    cmd.Stop();
    CheckCommand(214, {Source::Stop, 0}, false);
    Yaw(215, 0.2f);
    Update(cmd, "follow:after-public-stop", 215, {Source::Manual, remote_fresh, 0, 0, 0.8f});
}

void CheckSampling()
{
    ChassisCmd cmd;
    Init(cmd, "sampling:init");
    Remote(500, 2, 1, 0, 1);
    Update(cmd, "sampling:remote-read-precedes-host-read", 500, {Source::Manual, remote_fresh | host_fresh, 3},
           true, {never_advance, 1, [] { Host(500); }});
    sentry_data.host.publish({});
    Remote(501, 3, 1);
    Yaw(501, 0);
    Update(cmd, "sampling:yaw-read-after-odometry", 501, {Source::Manual, remote_fresh, 0, 0, 0.8f},
           true, {never_advance, 4, [] { Yaw(501, 0.2f); }});
    Require(!events.empty() && events.front() == 'T', "HAL tick must precede snapshot reads");
}
}

std::uint32_t HAL_GetTick()
{
    if (!recording)
        return tick;
    events += 'T';
    return tick + (tick_calls++ >= timing.advance_after ? 1U : 0U);
}

std::uint32_t __get_PRIMASK() { return irq_mask; }
void __disable_irq() { irq_mask = 1; }

void __set_PRIMASK(std::uint32_t mask)
{
    irq_mask = mask;
    if (!recording)
        return;
    events += 'S';
    if (++snapshots == timing.inject_after_snapshot && timing.inject)
    {
        recording = false;
        timing.inject();
        recording = true;
    }
}

int main(int argc, char **argv)
{
    Require(argc == 2, "pass default or observe-reset");
    const std::string_view mode = argv[1];
    Require(mode == "default" || mode == "observe-reset", "unknown host test config");
    const bool observe_reset = mode == "observe-reset";
    const float expected_kd = observe_reset ? 0.01f : 0.0f;
    Require(chassis_cfg::chassis.follow_yaw.angle_pid.kd == expected_kd, "unexpected D gain");
    Require(chassis_cfg::chassis.match.navigation_debug_mode, "expected current debug mode");
    std::cout << "config=" << mode << " sizeof ChassisCmd=" << sizeof(ChassisCmd) << '\n';
    CheckManual();
    CheckNavigation();
    CheckFollow(observe_reset ? 1.0f : 0.0f);
    CheckSampling();
    std::cout << "PASS ChassisCmd production entry points\n";
}
