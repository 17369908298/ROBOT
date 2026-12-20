#include "communication/wire_protocol.hpp"
#include "feeder_fsm/transform_fsm.hpp"
#include <initializer_list>
using namespace Communication;
constexpr uint8_t digits[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
static_assert(Crc16Ccitt(digits, 9) == 0x29b1, "board CRC");
static_assert(Crc16Reflected(digits, 9, 0xa001) == 0x4b37, "navigation CRC");
static_assert(Crc16Reflected(digits, 9, 0x8408) == 0x6f91, "vision CRC");
constexpr uint8_t heading[] = {0xa5, 0x0f, 0, 8, 0, 0, 0x80, 0x3f, 0xd2, 4, 0, 0, 9, 0xc8};
constexpr uint8_t heading_cobs[] = {3, 0xa5, 0x0f, 2, 8, 1, 5, 0x80, 0x3f, 0xd2, 4, 1, 3, 9, 0xc8};
static_assert(Crc16Ccitt(heading, 12) == ReadU16(heading + 12), "heading sample");
constexpr uint8_t nav[] = {0xa5, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x09, 0xe6};
static_assert(Crc16Reflected(nav, 14, 0xa001) == ReadU16(nav + 14), "v2 nav sample");
constexpr uint8_t vision[] = {0x52, 0x4d, 0x02, 0x00, 0x00, 0x60, 0xbf, 0x00, 0x00, 0xa0,
                              0x3f, 0x00, 0x00, 0x90, 0xc0, 0x00, 0x00, 0x80, 0x3e, 0x00,
                              0x00, 0x00, 0xbf, 0x00, 0x00, 0x00, 0x40, 0xa5, 0x32};
static_assert(Crc16Reflected(vision, 27, 0x8408) == ReadU16(vision + 27), "vision RM downlink sample");
constexpr uint8_t vision_a[] = {
    0x52, 0x4d, 0x01, 0x78, 0x56, 0x34, 0x12, 0x01, 0x07, 0xd7, 0xb3, 0x5d, 0x3f, 0x00, 0x00, 0x80,
    0xbe, 0xf3, 0x04, 0xb5, 0x3e, 0x00, 0x00, 0x80, 0xbe, 0x19, 0x04, 0x9e, 0xbf, 0x00, 0x00, 0x20,
    0x40, 0x00, 0x00, 0xa0, 0x3e, 0x00, 0x00, 0x40, 0xbf, 0x00, 0x00, 0xa0, 0x41, 0x83, 0x0a};
static_assert(sizeof(vision_a) == 47 && Crc16Reflected(vision_a, 45, 0x8408) == ReadU16(vision_a + 45),
              "vision RM uplink A sample");
constexpr uint8_t vision_b[] = {
    0x52, 0x4d, 0x02, 0x7a, 0x56, 0x34, 0x12, 0x03, 0xf3, 0x04, 0x35, 0x3f, 0x00, 0x00, 0x00,
    0x00, 0xf3, 0x04, 0x35, 0xbf, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xbe, 0x00, 0x00,
    0x80, 0x3e, 0x00, 0x00, 0xc0, 0xbf, 0x00, 0x00, 0x00, 0x3f, 0x00, 0x00, 0x80, 0xbe, 0x0a,
    0xe8, 0x1c, 0x41, 0x00, 0x00, 0x08, 0xc0, 0x00, 0x00, 0xe0, 0x3f, 0x22, 0x5c};
static_assert(sizeof(vision_b) == 58 && Crc16Reflected(vision_b, 56, 0x8408) == ReadU16(vision_b + 56),
              "vision RM uplink B sample");
constexpr bool CheckCobs()
{
    uint8_t encoded[32]{}, decoded[32]{};
    const auto n = CobsEncode(heading, sizeof(heading), encoded, sizeof(encoded));
    if (n != sizeof(heading_cobs))
        return false;
    for (size_t i = 0; i < n; ++i)
        if (encoded[i] != heading_cobs[i])
            return false;
    const auto m = CobsDecode(encoded, n, decoded, sizeof(decoded));
    if (m != sizeof(heading))
        return false;
    for (size_t i = 0; i < m; ++i)
        if (decoded[i] != heading[i])
            return false;
    const uint8_t bad[] = {4, 1, 2};
    if (CobsDecode(bad, 3, decoded, sizeof(decoded)) != 0)
        return false;
    if (CobsEncode(heading, sizeof(heading), encoded, 4) != 0)
        return false;
    return true;
}
static_assert(CheckCobs(), "COBS sample, malformed input and capacity");
using App::Onmi::TransformFSM;
using App::Onmi::TransformState;
constexpr bool CheckTransform()
{
    TransformFSM f;
    if (f.owns_control())
        return false;
    f.update(true, false, false, false, false, false, false);
    if (f.state() != TransformState::TO_TRANSFORM_ALIGN || !f.owns_control())
        return false;
    f.update(true, false, false, true, false, false, false);
    if (f.state() != TransformState::TO_TRANSFORM_ALIGN)
        return false; // roll cannot skip axis alignment
    f.update(true, false, true, false, false, false, false);
    if (f.state() != TransformState::TO_TRANSFORM_ROLL)
        return false;
    f.update(true, false, true, true, false, false, false);
    if (f.state() != TransformState::TRANSFORM)
        return false;
    f.update(false, false, false, false, false, false, false);
    if (f.state() != TransformState::TO_NORMAL_SYNC)
        return false;
    f.update(true, false, true, true, false, true, true);
    if (f.state() != TransformState::TO_NORMAL_SYNC)
        return false; // new commands cannot take ownership during exit
    f.update(false, false, false, false, true, false, false);
    if (f.state() != TransformState::TO_NORMAL_ALIGN)
        return false;
    f.update(false, false, false, false, true, true, false);
    if (f.state() != TransformState::TO_NORMAL_ROLL)
        return false;
    f.update(false, false, false, false, true, true, true);
    if (f.state() != TransformState::NORMAL || f.owns_control())
        return false;
    f.force_fault();
    f.update(true, true, true, true, true, true, true);
    if (!f.faulted() || !f.owns_control())
        return false;
    f.reset();
    return !f.faulted() && !f.owns_control();
}
static_assert(CheckTransform(), "transform stages, ownership and latched fault");
constexpr bool CheckModeRequest()
{
    App::Onmi::GimbalModeRequest mode;
    if (!mode.update(false, true, true, 1)) return false;
    if (!mode.update(false, true, false, 0, true)) return false;
    if (mode.update(false, true, false, 1, false)) return false;
    if (mode.update(false, true, true, 0, true)) return false;
    if (mode.update(false, false, true, 1, true)) return false;
    return mode.update(true, false, false, 0);
}
static_assert(CheckModeRequest(), "session validity, hold without request, local ownership");
constexpr bool CheckMatchTask()
{
    using Sentry::TaskState;
    using Sentry::MatchState;
    Sentry::MatchTaskFSM fsm;
    Sentry::MatchInputs match{};
    Sentry::TaskInputs task{true};
    task.referee_drive_enabled=true;
    match.match_started=true; match.hp=25;
    fsm.update(match,task);
    if (fsm.match_state()!=MatchState::PREP) return false;
    match.phase_fresh=true; fsm.update(match,task);
    if (fsm.match_state()!=MatchState::LIFE_CHECK || fsm.navigation_allowed()) return false;
    match.hp_fresh=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::HOME || !fsm.navigation_allowed()) return false;
    for (unsigned hp : {50U, 89U})
    {
        match.hp=static_cast<std::uint16_t>(hp); fsm.update(match,task);
        if (fsm.task_state()!=TaskState::HOME) return false;
    }
    match.hp_fresh=false; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::IDLE || fsm.navigation_allowed() ||
        fsm.retained_task_state()!=TaskState::HOME) return false;
    match.hp_fresh=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::HOME) return false;
    task.drive_ready=false; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::IDLE) return false;
    task.drive_ready=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::HOME) return false;
    match.hp=90; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::ROUTINE) return false;
    match.hp=30; fsm.update(match,task);
    match.hp=0; fsm.update(match,task);
    if (fsm.match_state()!=MatchState::DEAD || fsm.task_state()!=TaskState::IDLE) return false;
    match.hp=50; match.revive_confirmed=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::ROUTINE) return false;
    match.hp=25; fsm.update(match,task);
    task.require_supply_confirmation=true; task.arrived_and_stopped=true;
    fsm.update(match,task);
    if (fsm.task_state()!=TaskState::HEAL || fsm.navigation_allowed()) return false;
    task.left_supply_zone=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::HOME) return false;
    match.match_ended=true; fsm.update(match,task);
    if (fsm.match_state()!=MatchState::MATCH_END || fsm.task_state()!=TaskState::IDLE) return false;
    match.match_ended=false; match.new_match=true; fsm.update(match,task);
    match.new_match=false; fsm.update(match,task); match.hp=50; fsm.update(match,task);
    return fsm.task_state()==TaskState::ROUTINE;
}
static_assert(CheckMatchTask(), "HP hysteresis, pause, death, end, new match and optional RFID");

constexpr bool CheckNavigationDebug()
{
    using Sentry::TaskState;
    Sentry::MatchTaskFSM fsm;
    Sentry::MatchInputs match{};
    Sentry::TaskInputs task{true};
    task.navigation_debug_mode=true;
    // 没有裁判帧也能生成任务；任务和执行许可使用同一个本地条件。
    fsm.update(match,task);
    if (fsm.task_state()!=TaskState::ROUTINE || !fsm.navigation_allowed() || !fsm.task_changed())
        return false;
    for (unsigned hp : {0U, 25U, 50U, 90U})
    {
        match.hp=static_cast<std::uint16_t>(hp);
        match.phase_fresh=true; match.hp_fresh=true; match.match_ended=true;
        task.require_supply_confirmation=true; task.arrived_and_stopped=true;
        fsm.update(match,task);
        if (fsm.task_state()!=TaskState::ROUTINE || !fsm.navigation_allowed() || fsm.task_changed())
            return false;
    }
    task.drive_ready=false; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::IDLE || fsm.navigation_allowed()) return false;
    task.drive_ready=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::ROUTINE || !fsm.navigation_allowed()) return false;

    // 正式模式不沿用调试任务；从无数据冷启动，等待有效赛况、HP 和裁判输出许可。
    task.navigation_debug_mode=false; match={}; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::IDLE || fsm.navigation_allowed()) return false;
    match.phase_fresh=true; match.match_started=true; match.hp_fresh=true; match.hp=25;
    fsm.update(match,task); fsm.update(match,task);
    if (fsm.task_state()!=TaskState::IDLE || fsm.navigation_allowed()) return false;
    task.referee_drive_enabled=true; task.require_supply_confirmation=false; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::HOME || !fsm.navigation_allowed()) return false;
    task.navigation_debug_mode=true; fsm.update(match,task);
    if (fsm.task_state()!=TaskState::ROUTINE || !fsm.navigation_allowed() ||
        fsm.retained_task_state()!=TaskState::IDLE) return false;
    // 调试期间清比赛锁存，恢复正式判定时 HP 50 按冷启动选择常规任务。
    task.navigation_debug_mode=false; match.hp=50;
    fsm.update(match,task); fsm.update(match,task);
    if (fsm.task_state()!=TaskState::ROUTINE || !fsm.navigation_allowed()) return false;
    match.phase_fresh=false; fsm.update(match,task);
    return fsm.task_state()==TaskState::IDLE && !fsm.navigation_allowed();
}
static_assert(CheckNavigationDebug(), "debug permission, referee bypass and cleared match latch");

constexpr bool CheckPoseFaultRecovery()
{
    Sentry::PoseFSM fsm;
    Sentry::PoseInputs pose{};
    pose.want_transform = true;
    fsm.update(pose);
    if (fsm.state() != Sentry::PoseState::NORMAL)
        return false;
    pose.pose_ready = true;
    fsm.update(pose);
    if (fsm.state() != Sentry::PoseState::TO_TRANSFORM_ALIGN)
        return false;
    pose.want_transform = false;
    pose.transform_aligned = true;
    pose.switch_fault = true;
    fsm.update(pose);
    if (!fsm.faulted())
        return false;
    pose.switch_fault = false;
    fsm.update(pose);
    if (!fsm.faulted())
        return false;
    pose.fault_cleared_and_reenabled = true;
    pose.pose_ready = false;
    fsm.update(pose);
    if (!fsm.faulted())
        return false;
    pose.pose_ready = true;
    fsm.update(pose);
    return fsm.state() == Sentry::PoseState::TO_NORMAL_SYNC;
}
static_assert(CheckPoseFaultRecovery(), "pose readiness, fault priority and explicit re-enable");
