#pragma once

#include "communication/robot_data.hpp"
#include "user/core/Alg/Omni/position_tracking_gate.hpp"

#include <cstdint>

namespace App::Onmi
{

/** @brief 发布给底盘的云台转速和目标转速。 */
struct GimbalMotionStatus
{
    float bigYawSpeed{}, bigYawTargetSpeed{};
    std::uint32_t timestamp{};
};

extern Sentry::Snapshot<GimbalMotionStatus> gimbalMotionStatus;

enum class VisionTrackingBlockReason : std::uint8_t
{
    NONE = 0U,
    INACTIVE,
    INVALID_INPUT,
    TRANSITION,
    POSITION_ERROR,
    CONFIRMING,
};

/** @brief 位置门控与其实际使用的视觉帧，供同周期发射控制读取。 */
struct VisionTrackingStatus
{
    App::Vision::VisionControlRequest vision{};
    float yaw_error_rad{}, pitch_error_rad{};
    ALG::Omni::PositionTrackingGate::State state{ALG::Omni::PositionTrackingGate::State::BLOCKED};
    VisionTrackingBlockReason block_reason{VisionTrackingBlockReason::INACTIVE};
    bool valid{}, ready{};
    std::uint32_t stable_elapsed_ms{}, timestamp{};
};

extern Sentry::Snapshot<VisionTrackingStatus> visionTrackingStatus;

} // namespace App::Onmi
