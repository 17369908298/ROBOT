#pragma once

#include <cstdint>
#include <cstddef>

namespace Sentry
{
enum class MatchState : std::uint8_t
{
    PREP,
    LIFE_CHECK,
    ALIVE,
    DEAD,
    MATCH_END,
};

enum class TaskState : std::uint8_t
{
    IDLE = 0U,
    ROUTINE = 1U,
    HOME = 2U,
    HEAL = 3U,
};

struct TaskStatus
{
    TaskState state{TaskState::IDLE};
    std::uint8_t valid{};
    std::uint16_t reserved{};
    std::uint32_t timestamp{};
};
static_assert(sizeof(TaskStatus) == 8 && offsetof(TaskStatus, timestamp) == 4);

// 会话内锁存，不使用速度请求的 300 ms 超时。
struct HostPoseRequest
{
    std::uint8_t mode{};
    std::uint8_t valid{};
    std::uint16_t reserved{};
    std::uint32_t timestamp{};
};
static_assert(sizeof(HostPoseRequest) == 8 && offsetof(HostPoseRequest, timestamp) == 4);

struct MatchInputs
{
    std::uint16_t hp{};
    bool phase_fresh{};
    bool hp_fresh{};
    bool match_started{};
    bool match_ended{};
    bool revive_confirmed{};
    bool new_match{};
};

struct TaskInputs
{
    // 本地自动档与底盘初始化许可，不包含裁判门控或主机速度新鲜度。
    bool drive_ready{};
    bool arrived_and_stopped{};
    bool left_supply_zone{};
    bool require_supply_confirmation{};
    bool referee_drive_enabled{};
    bool navigation_debug_mode{};
};

/** @brief 比赛和任务由底盘板按此顺序更新，每层每周期最多转换一次。 */
class MatchTaskFSM final
{
  public:
    constexpr void update(const MatchInputs &match, const TaskInputs &task)
    {
        previous_task_ = reported_task_;
        if (task.navigation_debug_mode)
        {
            // 调试任务不继承比赛阶段、存活状态或回家/补血锁存。
            match_ = MatchState::PREP;
            task_ = TaskState::IDLE;
            reported_task_ = task.drive_ready ? TaskState::ROUTINE : TaskState::IDLE;
            navigation_allowed_ = task.drive_ready;
            return;
        }

        update_match(match);
        const bool alive = match_ == MatchState::ALIVE;
        const bool ready = alive && match.phase_fresh && match.hp_fresh && task.drive_ready &&
                           task.referee_drive_enabled;
        if (!alive)
        {
            task_ = TaskState::IDLE;
        }
        else if (ready)
        {
            update_task(match.hp, task);
        }
        reported_task_ = ready ? task_ : TaskState::IDLE;
        navigation_allowed_ = ready && (task_ == TaskState::ROUTINE || task_ == TaskState::HOME);
    }

    constexpr MatchState match_state() const { return match_; }
    constexpr TaskState task_state() const { return reported_task_; }
    constexpr TaskState retained_task_state() const { return task_; }
    constexpr bool task_changed() const { return reported_task_ != previous_task_; }
    constexpr bool navigation_allowed() const { return navigation_allowed_; }

  private:
    constexpr void update_match(const MatchInputs &in)
    {
        if (in.phase_fresh && in.new_match)
        {
            match_ = MatchState::PREP;
            task_ = TaskState::IDLE;
            return;
        }
        const bool in_match = match_ == MatchState::LIFE_CHECK || match_ == MatchState::ALIVE ||
                              match_ == MatchState::DEAD;
        // 同一周期判定到结束和死亡时，比赛结束优先。
        if (in_match && in.phase_fresh && in.match_ended)
        {
            match_ = MatchState::MATCH_END;
            return;
        }

        switch (match_)
        {
        case MatchState::PREP:
            if (in.phase_fresh && in.match_started)
                match_ = MatchState::LIFE_CHECK;
            break;
        case MatchState::LIFE_CHECK:
            if (in.hp_fresh)
                match_ = in.hp == 0U ? MatchState::DEAD : MatchState::ALIVE;
            break;
        case MatchState::ALIVE:
            if (in.hp_fresh && in.hp == 0U)
                match_ = MatchState::DEAD;
            break;
        case MatchState::DEAD:
            if (in.phase_fresh && in.revive_confirmed && in.hp_fresh && in.hp > 0U)
                match_ = MatchState::ALIVE;
            break;
        case MatchState::MATCH_END:
            if (in.phase_fresh && in.new_match)
                match_ = MatchState::PREP;
            break;
        }
    }

    constexpr void update_task(std::uint16_t hp, const TaskInputs &in)
    {
        const bool hp_low = hp > 0U && hp <= 30U;
        switch (task_)
        {
        case TaskState::IDLE:
            if (hp_low)
                task_ = TaskState::HOME;
            else if (hp > 30U)
                task_ = TaskState::ROUTINE;
            break;
        case TaskState::ROUTINE:
            if (hp_low)
                task_ = TaskState::HOME;
            break;
        case TaskState::HOME:
            if (hp >= 90U)
                task_ = TaskState::ROUTINE;
            else if (in.require_supply_confirmation && in.arrived_and_stopped)
                task_ = TaskState::HEAL;
            break;
        case TaskState::HEAL:
            if (hp >= 90U)
                task_ = TaskState::ROUTINE;
            else if (in.left_supply_zone)
                task_ = TaskState::HOME;
            break;
        }
    }

    MatchState match_{MatchState::PREP};
    TaskState task_{TaskState::IDLE};
    TaskState reported_task_{TaskState::IDLE};
    TaskState previous_task_{TaskState::IDLE};
    bool navigation_allowed_{};
};

enum class PoseState : std::uint8_t
{
    NORMAL,
    TO_TRANSFORM_ALIGN,
    TO_TRANSFORM_ROLL,
    TRANSFORM,
    TO_NORMAL_SYNC,
    TO_NORMAL_ALIGN,
    TO_NORMAL_ROLL,
    FAULT,
};

struct PoseInputs
{
    bool want_transform{};
    bool pose_ready{};
    bool transform_aligned{};
    bool transform_roll_done{};
    bool normal_sync_done{};
    bool normal_aligned{};
    bool normal_roll_done{};
    bool switch_fault{};
    bool fault_cleared_and_reenabled{};
};

/** @brief 云台板按本地执行许可和机构反馈更新姿态。 */
class PoseFSM final
{
  public:
    constexpr void reset() { state_ = previous_state_ = PoseState::NORMAL; }

    constexpr void force_fault()
    {
        previous_state_ = state_;
        state_ = PoseState::FAULT;
    }

    constexpr void update(const PoseInputs &in, bool recover_normal_from_stop = false)
    {
        previous_state_ = state_;
        // 同一周期判定到故障和撤销请求时，锁存故障。
        if (in.switch_fault && switching())
        {
            state_ = PoseState::FAULT;
            return;
        }
        if (!in.pose_ready)
            return;

        switch (state_)
        {
        case PoseState::NORMAL:
            if (in.want_transform)
                state_ = PoseState::TO_TRANSFORM_ALIGN;
            else if (recover_normal_from_stop)
                state_ = PoseState::TO_NORMAL_SYNC;
            break;
        case PoseState::TO_TRANSFORM_ALIGN:
            if (!in.want_transform)
                state_ = PoseState::TO_NORMAL_SYNC;
            else if (in.transform_aligned)
                state_ = PoseState::TO_TRANSFORM_ROLL;
            break;
        case PoseState::TO_TRANSFORM_ROLL:
            if (!in.want_transform)
                state_ = PoseState::TO_NORMAL_SYNC;
            else if (in.transform_roll_done)
                state_ = PoseState::TRANSFORM;
            break;
        case PoseState::TRANSFORM:
            if (!in.want_transform)
                state_ = PoseState::TO_NORMAL_SYNC;
            break;
        case PoseState::TO_NORMAL_SYNC:
            if (in.normal_sync_done)
                state_ = PoseState::TO_NORMAL_ALIGN;
            break;
        case PoseState::TO_NORMAL_ALIGN:
            if (in.normal_aligned)
                state_ = PoseState::TO_NORMAL_ROLL;
            break;
        case PoseState::TO_NORMAL_ROLL:
            if (in.normal_roll_done)
                state_ = PoseState::NORMAL;
            break;
        case PoseState::FAULT:
            if (in.fault_cleared_and_reenabled)
                state_ = PoseState::TO_NORMAL_SYNC;
            break;
        }
    }

    // 保留云台板原有的上电和解除 STOP 后常态同步入口。
    constexpr void update(bool tf_requested, bool normal_recovery_requested, bool tf_axes_reached,
                          bool tf_roll_reached, bool normal_sync_done, bool normal_recovery_ready,
                          bool normal_roll_reached)
    {
        update({tf_requested, true, tf_axes_reached, tf_roll_reached, normal_sync_done,
                normal_recovery_ready, normal_roll_reached}, normal_recovery_requested);
    }

    constexpr PoseState state() const { return state_; }
    constexpr PoseState previous_state() const { return previous_state_; }
    constexpr bool changed() const { return state_ != previous_state_; }
    constexpr bool external_control_allowed() const { return state_ == PoseState::NORMAL; }
    constexpr bool owns_control() const { return !external_control_allowed(); }
    constexpr bool faulted() const { return state_ == PoseState::FAULT; }
    constexpr bool switching() const
    {
        return state_ != PoseState::NORMAL && state_ != PoseState::TRANSFORM && !faulted();
    }

  private:
    PoseState state_{PoseState::NORMAL};
    PoseState previous_state_{PoseState::NORMAL};
};
} // namespace Sentry
