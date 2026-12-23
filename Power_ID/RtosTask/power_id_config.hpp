#pragma once

/**
 * @file power_id_config.hpp
 * @brief A 板独立底盘功率辨识工程可调参数（与 CHASSIS 几何/轮向/PID 参数保持一致）。
 */

#include <cstdint>

namespace PowerIdCfg
{

inline constexpr uint8_t kWheelCount = 4U;
inline constexpr float kDtSec = 0.001f;

// 遥控器（USART1, DT7 DBUS 100000 9B EVEN）
inline constexpr float kRemoteDeadband = 0.05f;
inline constexpr uint32_t kRemoteTimeoutMs = 300U;
inline constexpr uint8_t kDisableS1 = 2U;
inline constexpr uint8_t kDisableS2 = 2U;

// 功率计（UART8, 115200 8N1, 12 B 裸三 float）
inline constexpr uint32_t kMeterTimeoutUs = 100000U; // 100 ms 未更新判定为无效

// 底盘手动速度上限（m/s, rad/s, rpm）
inline constexpr float kMaxPlanarSpeedMps = 3.0f;
inline constexpr float kMaxAngularSpeedRadps = 6.0f;
inline constexpr float kMaxWheelSpeedRpm = 420.0f;

// 四轮全向底盘几何参数（顺序：FL, FR, BL, BR）
inline constexpr float kWheelRadiusM = 0.06f;
inline constexpr float kChassisRadiusM = 0.275f;
inline constexpr float kWheelAzimuthRad[kWheelCount] = {
    0.78539816339f,
    -0.78539816339f,
    2.35619449019f,
    -2.35619449019f,
};
inline constexpr float kWheelDirectionRad[kWheelCount] = {
    2.35619449019f,
    0.78539816339f,
    -2.35619449019f,
    -0.78539816339f,
};
inline constexpr float kWheelSign[kWheelCount] = {-1.0f, -1.0f, -1.0f, -1.0f};

// GM3508 / C620 映射（CAN1 发送 0x200，反馈 ID {0x203, 0x204, 0x202, 0x201}）
inline constexpr uint8_t kCanMotorIds[kWheelCount] = {3U, 4U, 2U, 1U};
inline constexpr uint16_t kCanFeedbackIds[kWheelCount] = {0x203U, 0x204U, 0x202U, 0x201U};
inline constexpr float kGearRatio = 268.0f / 17.0f;
inline constexpr float kCurrentMaxA = 20.0f;
inline constexpr float kCommandMaxRaw = 16384.0f;

// 轮端速度环 PID（输入 rad/s，输出原始电流计数）
inline constexpr float kSpeedPidKp = 1800.0f;
inline constexpr float kSpeedPidKi = 0.0f;
inline constexpr float kSpeedPidKd = 0.0f;
inline constexpr float kSpeedPidOutputMax = 16384.0f;
inline constexpr float kSpeedPidOutputMin = -16384.0f;
inline constexpr float kSpeedPidIntegralMax = 104.71976f;

// 电机反馈超时
inline constexpr uint32_t kMotorTimeoutMs = 150U;

// 架空自动扫频保护阈值（max_current_a <= 0 表示不额外施加软限流，仅受电机 [-16384, 16384] 限幅）
inline constexpr float kBenchMaxCurrentA = 0.0f;
inline constexpr float kBenchMaxRotorSpeedRadps = 750.0f;
inline constexpr float kBenchMaxOutputSpeedRadps = 45.0f;
inline constexpr uint8_t kBenchMaxTempC = 70U;

} // namespace PowerIdCfg
