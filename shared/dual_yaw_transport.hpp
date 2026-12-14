#pragma once

#include <cmath>
#include <cstdint>

namespace Sentry::DualYawTransport
{
inline std::uint32_t telemetry_crc24(const float *values, std::uint32_t count)
{
    const auto *bytes = reinterpret_cast<const unsigned char *>(values);
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::uint32_t i = 0; i < count * sizeof(float); ++i)
    {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8U; ++bit)
            crc = (crc >> 1U) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
    return (~crc) & 0xFFFFFFU;
}
struct SubmittedCommand
{
    std::uint32_t timestamp_ms = 0U;
    std::uint32_t epoch = 0U;
    std::uint32_t sequence = 0U;
    std::uint32_t discontinuities = 0U;
    std::uint32_t impulse_raw_ms = 0U;
    std::int16_t raw = 0;
    bool accepted = false;
    bool enabled = false;
    std::uint32_t source_ms = 0U;
};

inline constexpr std::uint32_t kMaxCommandAgeMs = 6U; // 两个 3 ms 时隙，超过即失效。

// 每个发送任务只有一个写入者。积分为已接受、有效命令的零阶保持原码·ms，模 2^32。
inline SubmittedCommand record_submission(const SubmittedCommand &previous, std::uint32_t now_ms,
                                         std::uint32_t epoch, std::int16_t raw,
                                         bool accepted, bool enabled, std::uint32_t source_ms = 0U)
{
    const std::uint32_t interval_ms = now_ms - previous.timestamp_ms;
    const bool continuous = previous.accepted && previous.enabled && accepted && enabled &&
                            previous.epoch == epoch && interval_ms < kMaxCommandAgeMs;
    const auto impulse = continuous ? std::int32_t(previous.raw) * std::int32_t(interval_ms) : 0;
    return {now_ms, epoch, previous.sequence + 1U, previous.discontinuities + (continuous ? 0U : 1U),
            previous.impulse_raw_ms + static_cast<std::uint32_t>(impulse), raw, accepted, enabled, source_ms};
}

inline bool recent(const SubmittedCommand &command, std::uint32_t now_ms, std::uint32_t epoch)
{
    return command.accepted && command.enabled && epoch != 0U && command.epoch == epoch &&
           now_ms - command.timestamp_ms < kMaxCommandAgeMs;
}

template<class Frame> void encode_small_frame(Frame &frame, std::int16_t final_raw)
{
    // GM6020 ID 2，占组帧 0x1FE 的第 2/3 字节。上游已经限幅量化。
    const auto bits = static_cast<std::uint16_t>(final_raw);
    frame.id = 0x1FEU;
    frame.dlc = 8U;
    frame.data[2] = static_cast<std::uint8_t>(bits >> 8U);
    frame.data[3] = static_cast<std::uint8_t>(bits);
}

template<class Frame, class Bus, class Clock>
SubmittedCommand submit_small(Bus &bus, Clock now_ms, const SubmittedCommand &previous,
                             bool enabled, std::int16_t raw, std::uint32_t epoch,
                             std::uint32_t source_ms)
{
    const std::uint32_t age = now_ms() - source_ms;
    enabled = enabled && source_ms != 0U && age < kMaxCommandAgeMs;
    const std::int16_t final_raw = enabled ? raw : 0;
    Frame frame{};
    encode_small_frame(frame, final_raw);
    const bool accepted = bus.send(frame);
    return record_submission(previous, now_ms(), epoch, final_raw, accepted, enabled, source_ms);
}

template<class Frame> void encode_mit_frame(Frame &frame, std::uint32_t id, std::uint16_t position,
                                           std::uint16_t speed, std::uint16_t kp, std::uint16_t kd,
                                           std::uint16_t torque)
{
    frame.id = id;
    frame.dlc = 8U;
    frame.data[0] = static_cast<std::uint8_t>(position >> 8U);
    frame.data[1] = static_cast<std::uint8_t>(position);
    frame.data[2] = static_cast<std::uint8_t>(speed >> 4U);
    frame.data[3] = static_cast<std::uint8_t>((speed << 4U) | (kp >> 8U));
    frame.data[4] = static_cast<std::uint8_t>(kp);
    frame.data[5] = static_cast<std::uint8_t>(kd >> 4U);
    frame.data[6] = static_cast<std::uint8_t>((kd << 4U) | (torque >> 8U));
    frame.data[7] = static_cast<std::uint8_t>(torque);
}

struct MitSubmission
{
    std::int16_t raw = 0;
    bool accepted = false;
    bool pure_torque = false;
};

template<class Frame, class Bus, class Parameters, class Encoder>
MitSubmission submit_base(Bus &bus, std::uint32_t id, const Parameters &parameters, Encoder encode,
                          float position, float speed, float kp, float kd, float torque)
{
    if (!std::isfinite(position) || !std::isfinite(speed) || !std::isfinite(kp) ||
        !std::isfinite(kd) || !std::isfinite(torque))
        position = speed = kp = kd = torque = 0.0f;
    const auto &p = parameters;
    const auto position_raw = static_cast<std::uint16_t>(encode(position, p.P_MIN, p.P_MAX, 16));
    const auto speed_raw = static_cast<std::uint16_t>(encode(speed, p.V_MIN, p.V_MAX, 12));
    const auto kp_raw = static_cast<std::uint16_t>(encode(kp, p.KP_MIN, p.KP_MAX, 12));
    const auto kd_raw = static_cast<std::uint16_t>(encode(kd, p.KD_MIN, p.KD_MAX, 12));
    const auto torque_raw = static_cast<std::int16_t>(encode(torque, p.T_MIN, p.T_MAX, 12));
    Frame frame{};
    encode_mit_frame(frame, id, position_raw, speed_raw, kp_raw, kd_raw, torque_raw);
    return {torque_raw, bus.send(frame), kp_raw == 0 && kd_raw == 0};
}

// J6006_2EC 的 MIT 12 bit 转矩字段，两个板级驱动目前均声明 ±12 N·m。
inline constexpr float base_nominal_nm(std::int16_t raw)
{
    return float(raw) * (24.0f / 4095.0f) - 12.0f;
}
} // namespace Sentry::DualYawTransport
