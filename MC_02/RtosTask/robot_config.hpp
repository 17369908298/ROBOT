#pragma once
#include "RtosTask/shooter_config.hpp"
#include "RtosTask/gimbal_config.hpp"

// Keep these navigation-frame settings aligned with CHASSIS/RtosTask/chassis_config.hpp.
namespace AppConfig::NavHostComm
{
inline constexpr float gimbal_yaw_zero_rad = 2.792f;//* 导航上行坐标系对齐 *//
inline constexpr float gimbal_yaw_sign = 1.0f;
}
namespace nav_cfg = AppConfig::NavHostComm;

namespace AppConfig::VisionHostComm
{
inline constexpr std::uint32_t frame_a_period_ms = 5U;       // A 包目标 200 Hz
inline constexpr std::uint32_t frame_b_period_ms = 5U;       // B 包目标 200 Hz（压力降档改 10U -> 100 Hz）
inline constexpr std::uint32_t frame_b_phase_offset_ms = 2U; // B 包相对 A 包错相 2 ms，降低同拍竞争
inline constexpr float default_bullet_speed_mps = 20.0f;     // A 包弹速常量（沿用现有口径）
inline constexpr std::uint8_t default_mode = 0U;             // A 包模式（沿用现有口径）
}
namespace vision_cfg = AppConfig::VisionHostComm;
