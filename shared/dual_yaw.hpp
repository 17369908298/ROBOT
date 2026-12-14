#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Sentry::DualYaw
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

inline bool outward_at_stop(float value, float q_rad, float limit_rad)
{
    return (q_rad >= limit_rad && value > 0.0f) || (q_rad <= -limit_rad && value < 0.0f);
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

struct ReactionConfig
{
    bool enabled = false;
    bool calibration_verified = false;
    std::uint32_t calibration_revision = 0U;
    float small_gamma = 0.0f;
    float base_gamma = 0.0f;
    float small_gear_ratio = 0.0f;
    float small_efficiency = 0.0f;
    int small_direction = 0;
    float limit_nm = 0.0f;
    float slew_nmps = 0.0f;
    std::uint32_t compared_delay_ms = 0U; // 名义提交至力矩响应的已确认延迟，首版仅支持 0–3 ms。
};

struct ReactionOutput
{
    float small_estimate_nm = 0.0f; // 标定后的关节电磁力矩估计。
    float base_feedforward_nm = 0.0f; // MIT 命令力矩域，已经按 Base 标度换算。
    bool valid = false;
};

inline bool positive(float value)
{
    return std::isfinite(value) && value > 0.0f;
}

class ReactionFeedforward
{
public:
    void reset() { applied_nm_ = 0.0f; }

    ReactionOutput update(const ReactionConfig &config, const SubmittedCommand &small,
                          const SubmittedCommand &previous_small, std::uint32_t now_ms,
                          std::uint32_t epoch, float nominal_nm_per_raw, float min_nm,
                          float max_nm, float dt_sec)
    {
        const bool calibrated = config.calibration_verified &&
            config.calibration_revision != 0U && positive(config.small_gamma) &&
            positive(config.base_gamma) && positive(config.small_gear_ratio) &&
            positive(config.small_efficiency) && config.small_efficiency <= 1.0f &&
            (config.small_direction == 1 || config.small_direction == -1) &&
            config.compared_delay_ms <= 3U;
        if (!calibrated || !recent(small, now_ms, epoch) || !positive(nominal_nm_per_raw))
        {
            reset();
            return {};
        }

        const auto &effective = now_ms - small.timestamp_ms >= config.compared_delay_ms
                                    ? small : previous_small;
        if (!recent(effective, now_ms, epoch) ||
            now_ms - effective.timestamp_ms < config.compared_delay_ms)
        {
            reset();
            return {};
        }

        const float estimated_nm = float(effective.raw) * nominal_nm_per_raw *
            config.small_gear_ratio * config.small_efficiency * config.small_gamma *
            float(config.small_direction);
        const float requested_nm = estimated_nm / config.base_gamma;
        if (!std::isfinite(requested_nm))
        {
            reset();
            return {};
        }

        if (!config.enabled || !positive(config.limit_nm) || !positive(config.slew_nmps) ||
            !positive(dt_sec) || !std::isfinite(min_nm) || !std::isfinite(max_nm) || min_nm > max_nm)
        {
            reset();
            return {estimated_nm, 0.0f, true};
        }

        const float bound = config.limit_nm;
        const float step = config.slew_nmps * dt_sec;
        const float target = std::clamp(requested_nm, -bound, bound);
        applied_nm_ += std::clamp(target - applied_nm_, -step, step);
        // 留出执行器余量。允许区间包含零，因此不会为抵达区间而改变前馈极性。
        applied_nm_ = std::clamp(applied_nm_, std::min(min_nm, 0.0f), std::max(max_nm, 0.0f));
        return {estimated_nm, applied_nm_, true};
    }

private:
    float applied_nm_ = 0.0f;
};

struct RelativeState
{
    float speed_radps = 0.0f;
    bool valid = false;
};

enum class RelativeFault : std::uint8_t
{
    none, missing, stale, skew, nonfinite, speed_disagreement,
};

struct RelativeCheck
{
    RelativeState state{};
    RelativeFault fault = RelativeFault::missing;
};

inline RelativeCheck check_relative(float q_rad, float encoder_radps, float small_radps, float base_radps,
                                    std::uint32_t encoder_ms, std::uint32_t small_ms,
                                    std::uint32_t base_ms, std::uint32_t now_ms,
                                    std::uint32_t max_age_ms, std::uint32_t max_skew_ms,
                                    float max_speed_error_radps)
{
    if (encoder_ms == 0U || small_ms == 0U || base_ms == 0U)
        return {};
    const auto encoder_age = now_ms - encoder_ms;
    const auto small_age = now_ms - small_ms;
    const auto base_age = now_ms - base_ms;
    const auto oldest = std::max(encoder_age, std::max(small_age, base_age));
    const auto newest = std::min(encoder_age, std::min(small_age, base_age));
    if (oldest > max_age_ms)
        return {{}, RelativeFault::stale};
    if (oldest - newest > max_skew_ms)
        return {{}, RelativeFault::skew};
    const float speed_radps = small_radps - base_radps;
    if (!std::isfinite(q_rad) || !std::isfinite(encoder_radps) || !std::isfinite(speed_radps) ||
        !positive(max_speed_error_radps))
        return {{}, RelativeFault::nonfinite};
    if (std::fabs(speed_radps - encoder_radps) > max_speed_error_radps)
        return {{speed_radps, false}, RelativeFault::speed_disagreement};
    return {{speed_radps, true}, RelativeFault::none};
}

inline float recenter_weight(float q_error_rad, float soft_start_rad, float soft_full_rad)
{
    const float start = std::fabs(soft_start_rad);
    const float full = std::max(start + 1.0e-4f, std::fabs(soft_full_rad));
    const float weight = std::clamp((std::fabs(q_error_rad) - start) / (full - start), 0.0f, 1.0f);
    return weight * weight * (3.0f - 2.0f * weight);
}
} // namespace Sentry::DualYaw
