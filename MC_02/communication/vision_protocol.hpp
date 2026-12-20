#pragma once

#include "wire_protocol.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace Communication
{
inline constexpr uint8_t kVisionHead0 = 0x52U; // 'R'
inline constexpr uint8_t kVisionHead1 = 0x4DU; // 'M'
inline constexpr uint8_t kVisionTypeA = 0x01U;
inline constexpr uint8_t kVisionTypeB = 0x02U;
inline constexpr uint16_t kVisionCrcPoly = 0x8408U;

inline constexpr size_t kVisionUplinkHeaderSize = 7U; // head[2] + type[1] + mcu_tx_ms[4]
inline constexpr size_t kVisionCrcSize = 2U;
inline constexpr size_t kVisionAPayloadSize = 38U;
inline constexpr size_t kVisionBPayloadSize = 49U;
inline constexpr size_t kVisionAFrameSize = kVisionUplinkHeaderSize + kVisionAPayloadSize + kVisionCrcSize;
inline constexpr size_t kVisionBFrameSize = kVisionUplinkHeaderSize + kVisionBPayloadSize + kVisionCrcSize;
inline constexpr size_t kVisionDownlinkFrameSize = 29U;
inline constexpr size_t kVisionMaxFrameSize = kVisionBFrameSize;

static_assert(kVisionAFrameSize == 47U, "Vision A frame must be 47 bytes");
static_assert(kVisionBFrameSize == 58U, "Vision B frame must be 58 bytes");
static_assert(kVisionDownlinkFrameSize == 29U, "Vision downlink frame must be 29 bytes");
static_assert(kVisionMaxFrameSize <= 64U, "Vision frames must fit within 64-byte USB FS bulk packet");

inline constexpr uint8_t kVisionAStatusSmallQ = 1U << 0U;
inline constexpr uint8_t kVisionAStatusSmallPose = 1U << 1U;
inline constexpr uint8_t kVisionAStatusBulletSpeed = 1U << 2U;
inline constexpr uint8_t kVisionAStatusMask =
    kVisionAStatusSmallQ | kVisionAStatusSmallPose | kVisionAStatusBulletSpeed;

inline constexpr uint8_t kVisionBStatusBigImu = 1U << 0U;
inline constexpr uint8_t kVisionBStatusBigEncoder = 1U << 1U;
inline constexpr uint8_t kVisionBStatusMask = kVisionBStatusBigImu | kVisionBStatusBigEncoder;

constexpr uint32_t ReadU32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8U) | (uint32_t(p[2]) << 16U) |
           (uint32_t(p[3]) << 24U);
}

constexpr void WriteU32(uint8_t *p, uint32_t v)
{
    p[0] = uint8_t(v & 0xFFU);
    p[1] = uint8_t((v >> 8U) & 0xFFU);
    p[2] = uint8_t((v >> 16U) & 0xFFU);
    p[3] = uint8_t((v >> 24U) & 0xFFU);
}

inline float ReadF32(const uint8_t *p)
{
    float value = 0.0f;
    std::memcpy(&value, p, sizeof(value));
    return value;
}

inline void WriteF32(uint8_t *p, float value)
{
    std::memcpy(p, &value, sizeof(value));
}

inline bool IsFiniteF32Array(const float *values, size_t count)
{
    if (values == nullptr)
        return false;
    for (size_t i = 0; i < count; ++i)
    {
        if (!std::isfinite(values[i]))
            return false;
    }
    return true;
}

inline bool IsValidQuaternion(const float q[4])
{
    if (!IsFiniteF32Array(q, 4U))
        return false;
    const float norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    return std::isfinite(norm_sq) && norm_sq > 1e-6f;
}

struct VisionAPayload
{
    uint32_t mcu_tx_ms{};
    uint8_t mode{};
    uint8_t status{};
    float small_q[4]{};
    float yaw{};
    float yaw_vel{};
    float pitch{};
    float pitch_vel{};
    float bullet_speed{};
};

struct VisionBPayload
{
    uint32_t mcu_tx_ms{};
    uint8_t status{};
    float big_q[4]{};
    float big_gyro[3]{};
    float big_acc[3]{};
    float big_yaw{};
    float big_yaw_vel{};
};

struct VisionDownlinkCommand
{
    uint8_t raw_mode{};
    uint8_t effective_mode{};
    float yaw{};
    float yaw_vel{};
    float yaw_acc{};
    float pitch{};
    float pitch_vel{};
    float pitch_acc{};
};

inline void EncodeVisionAFrame(const VisionAPayload &in, uint8_t out[kVisionAFrameSize])
{
    std::memset(out, 0, kVisionAFrameSize);
    out[0] = kVisionHead0;
    out[1] = kVisionHead1;
    out[2] = kVisionTypeA;
    WriteU32(out + 3, in.mcu_tx_ms);
    out[7] = in.mode;
    out[8] = uint8_t(in.status & kVisionAStatusMask);
    for (size_t i = 0; i < 4U; ++i)
        WriteF32(out + 9 + 4U * i, in.small_q[i]);
    WriteF32(out + 25, in.yaw);
    WriteF32(out + 29, in.yaw_vel);
    WriteF32(out + 33, in.pitch);
    WriteF32(out + 37, in.pitch_vel);
    WriteF32(out + 41, in.bullet_speed);
    WriteU16(out + 45, Crc16Reflected(out, kVisionAFrameSize - kVisionCrcSize, kVisionCrcPoly));
}

inline bool DecodeVisionAFrame(const uint8_t frame[kVisionAFrameSize], VisionAPayload &out)
{
    if (frame[0] != kVisionHead0 || frame[1] != kVisionHead1 || frame[2] != kVisionTypeA)
        return false;
    const uint16_t expected_crc =
        Crc16Reflected(frame, kVisionAFrameSize - kVisionCrcSize, kVisionCrcPoly);
    if (ReadU16(frame + 45) != expected_crc)
        return false;

    out = {};
    out.mcu_tx_ms = ReadU32(frame + 3);
    out.mode = frame[7];
    out.status = frame[8];
    for (size_t i = 0; i < 4U; ++i)
        out.small_q[i] = ReadF32(frame + 9 + 4U * i);
    out.yaw = ReadF32(frame + 25);
    out.yaw_vel = ReadF32(frame + 29);
    out.pitch = ReadF32(frame + 33);
    out.pitch_vel = ReadF32(frame + 37);
    out.bullet_speed = ReadF32(frame + 41);
    return true;
}

inline void EncodeVisionBFrame(const VisionBPayload &in, uint8_t out[kVisionBFrameSize])
{
    std::memset(out, 0, kVisionBFrameSize);
    out[0] = kVisionHead0;
    out[1] = kVisionHead1;
    out[2] = kVisionTypeB;
    WriteU32(out + 3, in.mcu_tx_ms);
    out[7] = uint8_t(in.status & kVisionBStatusMask);
    for (size_t i = 0; i < 4U; ++i)
        WriteF32(out + 8 + 4U * i, in.big_q[i]);
    for (size_t i = 0; i < 3U; ++i)
        WriteF32(out + 24 + 4U * i, in.big_gyro[i]);
    for (size_t i = 0; i < 3U; ++i)
        WriteF32(out + 36 + 4U * i, in.big_acc[i]);
    WriteF32(out + 48, in.big_yaw);
    WriteF32(out + 52, in.big_yaw_vel);
    WriteU16(out + 56, Crc16Reflected(out, kVisionBFrameSize - kVisionCrcSize, kVisionCrcPoly));
}

inline bool DecodeVisionBFrame(const uint8_t frame[kVisionBFrameSize], VisionBPayload &out)
{
    if (frame[0] != kVisionHead0 || frame[1] != kVisionHead1 || frame[2] != kVisionTypeB)
        return false;
    const uint16_t expected_crc =
        Crc16Reflected(frame, kVisionBFrameSize - kVisionCrcSize, kVisionCrcPoly);
    if (ReadU16(frame + 56) != expected_crc)
        return false;

    out = {};
    out.mcu_tx_ms = ReadU32(frame + 3);
    out.status = frame[7];
    for (size_t i = 0; i < 4U; ++i)
        out.big_q[i] = ReadF32(frame + 8 + 4U * i);
    for (size_t i = 0; i < 3U; ++i)
        out.big_gyro[i] = ReadF32(frame + 24 + 4U * i);
    for (size_t i = 0; i < 3U; ++i)
        out.big_acc[i] = ReadF32(frame + 36 + 4U * i);
    out.big_yaw = ReadF32(frame + 48);
    out.big_yaw_vel = ReadF32(frame + 52);
    return true;
}

inline void EncodeVisionDownlinkFrame(const VisionDownlinkCommand &in,
                                      uint8_t out[kVisionDownlinkFrameSize])
{
    std::memset(out, 0, kVisionDownlinkFrameSize);
    out[0] = kVisionHead0;
    out[1] = kVisionHead1;
    out[2] = in.raw_mode;
    WriteF32(out + 3, in.yaw);
    WriteF32(out + 7, in.yaw_vel);
    WriteF32(out + 11, in.yaw_acc);
    WriteF32(out + 15, in.pitch);
    WriteF32(out + 19, in.pitch_vel);
    WriteF32(out + 23, in.pitch_acc);
    WriteU16(out + 27,
             Crc16Reflected(out, kVisionDownlinkFrameSize - kVisionCrcSize, kVisionCrcPoly));
}

inline bool DecodeVisionDownlinkFrame(const uint8_t frame[kVisionDownlinkFrameSize],
                                      VisionDownlinkCommand &out)
{
    if (frame[0] != kVisionHead0 || frame[1] != kVisionHead1)
        return false;
    const uint16_t expected_crc =
        Crc16Reflected(frame, kVisionDownlinkFrameSize - kVisionCrcSize, kVisionCrcPoly);
    if (ReadU16(frame + 27) != expected_crc)
        return false;

    const float yaw = ReadF32(frame + 3);
    const float yaw_vel = ReadF32(frame + 7);
    const float yaw_acc = ReadF32(frame + 11);
    const float pitch = ReadF32(frame + 15);
    const float pitch_vel = ReadF32(frame + 19);
    const float pitch_acc = ReadF32(frame + 23);
    const float values[] = {yaw, yaw_vel, yaw_acc, pitch, pitch_vel, pitch_acc};
    if (!IsFiniteF32Array(values, 6U))
        return false;

    out.raw_mode = frame[2];
    out.effective_mode = frame[2] <= 2U ? frame[2] : 0U;
    out.yaw = yaw;
    out.yaw_vel = yaw_vel;
    out.yaw_acc = yaw_acc;
    out.pitch = pitch;
    out.pitch_vel = pitch_vel;
    out.pitch_acc = pitch_acc;
    return true;
}
} // namespace Communication
