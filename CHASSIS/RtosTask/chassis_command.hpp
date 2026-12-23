#pragma once

#include "communication/robot_data.hpp"
#include "user/core/Alg/Omni/time_pid.hpp"
#include <cstdint>

/** @brief 仲裁遥控与主机导航请求，生成底盘运动指令。 */
class ChassisCmd
{
  public:
    ChassisCmd();

    bool Init();
    void Update(bool drive_initialized);
    void Stop();

    /** @brief 查询遥控器与初始化是否已授权自动导航模式。 @return 允许自动导航时返回 true。 */
    bool auto_authorized() const { return auto_authorized_; }
    /** @brief 查询当前比赛/调试状态机是否允许执行上位机速度指令。 @return 允许导航时返回 true。 */
    bool navigation_allowed() const { return match_task_.navigation_allowed(); }
    /** @brief 获取兼容旧 A5 12 的任务状态。 @return 当前 TaskState。 */
    Sentry::TaskState task_state() const { return match_task_.task_state(); }

  private:
    static constexpr float DT_SEC = 0.001f;

    enum class Selection : std::uint8_t
    {
        Stop = 0U,
        Manual,
        Auto,
    };

    struct Inputs
    {
        std::uint32_t nowMs{0U};
        Sentry::RemoteData remote{};
        App::Chassis::HostMotionRequest host{};
    };

    Inputs readInputs();

    ALG::Omni::TimePid follow_pid_{};
    Sentry::MatchTaskFSM match_task_{};
    std::uint32_t match_started_ms_{};
    std::uint32_t task_changed_ms_{};
    bool auto_authorized_{false}; /**< 遥控处于自动档且底盘驱动已完成初始化。 */

    void update_match_task(const Inputs &in, bool drive_ready, bool host_stopped);
    void apply_manual_command(const Sentry::RemoteData &remote, App::Chassis::ChassisMotionCommand &command);

    static bool remote_connected(const Sentry::RemoteData &remote);
    static bool remote_allows_enable(const Sentry::RemoteData &remote);
    static bool auto_selected(const Sentry::RemoteData &remote);
    static bool follow_selected(const Sentry::RemoteData &remote);
    static bool shooter_owns_scroll(const Sentry::RemoteData &remote);
    static Selection select(const Sentry::RemoteData &remote);
    static App::Chassis::ChassisMotionCommand make_stop(std::uint32_t now_ms, std::uint8_t flags);
};
