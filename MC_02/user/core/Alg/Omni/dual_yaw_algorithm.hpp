#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ALG::Omni
{
// 双 Yaw 数值算法。采样、提交有效性和参数由应用提供。
class DualYawAlgorithm
{
public:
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

    struct SmallTorqueCommand
    {
        std::int16_t raw = 0;       // Small 最终电流命令原码。
        std::uint32_t age_ms = 0U; // 同一控制时刻减该命令提交时刻，无符号毫秒差。
        bool valid = false; // 调用方已检查提交结果、时效与控制会话。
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

    // 停机和控制会话切换时由调用方复位，算法拒绝输入时也清空状态。
    void reset_reaction() { applied_nm_ = 0.0f; }

    // min_nm、max_nm 和输出 base_feedforward_nm 均使用 Base 命令力矩域 N·m。
    ReactionOutput update_reaction(const ReactionConfig &config, const SmallTorqueCommand &small,
                                   const SmallTorqueCommand &previous_small, float nominal_nm_per_raw,
                                   float min_nm, float max_nm, float dt_sec)
    {
        const bool calibrated = config.calibration_verified &&
            config.calibration_revision != 0U && positive(config.small_gamma) &&
            positive(config.base_gamma) && positive(config.small_gear_ratio) &&
            positive(config.small_efficiency) && config.small_efficiency <= 1.0f &&
            (config.small_direction == 1 || config.small_direction == -1) &&
            config.compared_delay_ms <= 3U;
        if (!calibrated || !small.valid || !positive(nominal_nm_per_raw))
        {
            reset_reaction();
            return {};
        }

        const auto &effective = small.age_ms >= config.compared_delay_ms ? small : previous_small;
        if (!effective.valid || effective.age_ms < config.compared_delay_ms)
        {
            reset_reaction();
            return {};
        }

        const float estimated_nm = float(effective.raw) * nominal_nm_per_raw *
            config.small_gear_ratio * config.small_efficiency * config.small_gamma *
            float(config.small_direction);
        const float requested_nm = estimated_nm / config.base_gamma;
        if (!std::isfinite(requested_nm))
        {
            reset_reaction();
            return {};
        }

        if (!config.enabled || !positive(config.limit_nm) || !positive(config.slew_nmps) ||
            !positive(dt_sec) || !std::isfinite(min_nm) || !std::isfinite(max_nm) || min_nm > max_nm)
        {
            reset_reaction();
            return {estimated_nm, 0.0f, true};
        }

        const float bound = config.limit_nm;
        const float step = config.slew_nmps * dt_sec;
        const float target = std::clamp(requested_nm, -bound, bound);
        applied_nm_ += std::clamp(target - applied_nm_, -step, step);
        // 留出执行器余量。允许区间包含零，因此不会为抵达区间而改变前馈极性。
        applied_nm_ = limit_reaction_to_headroom(applied_nm_, min_nm, max_nm);
        return {estimated_nm, applied_nm_, true};
    }

    static float limit_reaction_to_headroom(float reaction_nm, float min_nm, float max_nm)
    {
        return std::clamp(reaction_nm, std::min(min_nm, 0.0f), std::max(max_nm, 0.0f));
    }

    // q_rad 来自 Small 编码器。两路 IMU 绝对角速度采用统一正向，单位 rad/s。
    static RelativeCheck check_relative(float q_rad, float encoder_radps, float small_radps, float base_radps,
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

    static bool outward_at_stop(float value, float q_rad, float limit_rad)
    {
        return (q_rad >= limit_rad && value > 0.0f) || (q_rad <= -limit_rad && value < 0.0f);
    }

    static float recenter_weight(float q_error_rad, float soft_start_rad, float soft_full_rad)
    {
        const float start = std::fabs(soft_start_rad);
        const float full = std::max(start + 1.0e-4f, std::fabs(soft_full_rad));
        const float weight = std::clamp((std::fabs(q_error_rad) - start) / (full - start), 0.0f, 1.0f);
        return weight * weight * (3.0f - 2.0f * weight);
    }

private:
    static bool positive(float value)
    {
        return std::isfinite(value) && value > 0.0f;
    }

    float applied_nm_ = 0.0f;
};
} // namespace ALG::Omni
