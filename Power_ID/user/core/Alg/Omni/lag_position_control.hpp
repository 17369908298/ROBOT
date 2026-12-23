#pragma once

#include <algorithm>
#include <cmath>

namespace ALG::Omni
{

/**
 * @brief 角度误差到速度参考的 P+Lag 控制器。
 *
 * 用于电机驱动闭合速度环的机构位置保持。相对同 Kp 的纯 P，增加有限的
 * 低频位置增益，用于抵抗缓慢负载扰动。传函 C(s)=Kp(Ts+β)/(Ts+1)，
 * T=1/(2πfp)，直流增益 βKp，高频增益 Kp。β>1 时极点为 fp，零点为 βfp，
 * 两者之间产生相位滞后，实际稳定裕度需要带载验证。
 *
 * 将补偿支路视作一阶低通，用零阶保持离散化。alpha=1-exp(-2πfp·dt)，
 * 补偿按 alpha 向 (β-1)P 收敛。总速度限幅和补偿限幅会改变大信号响应。
 *
 * 整定先以 β=1 确认位置 P 和驱动速度环稳定，再逐步提高 β 并复核极点
 * 与补偿限幅。机械间隙、弹性和驱动高频速度反馈可能引起抖动或改变相位，
 * 这一级补偿无法修正这些问题。与实际带积分的 PID 需用相同工况实测比较。
 * 调用方负责最短角误差、保护、控制权和复位时机。
 */
class LagPositionControl final
{
  public:
    /** @brief 有效配置。速度双限须包含零，倍率不得低于 1。 */
    struct Config
    {
        bool enable{};                ///< 启用低频补偿支路。
        float kp{};                   ///< 位置比例增益，单位 1/s。
        float gain_ratio{1.0f};       ///< 直流增益与 Kp 的比值 β。
        float pole_hz{0.1f};          ///< 补偿低通极点，单位 Hz。
        float lag_limit_radps{};      ///< 补偿速度绝对上限，单位 rad/s。
        float output_min_radps{};     ///< 合成速度下限，单位 rad/s。
        float output_max_radps{};     ///< 合成速度上限，单位 rad/s。
    };

    /** @brief 最近一次计算结果。输入或计算失效时各字段清零。 */
    struct Output
    {
        float error_rad{};            ///< 调用方提供的角度误差。
        float p_radps{};              ///< 未限幅的比例速度。
        float lag_radps{};            ///< 本轮实际加到比例项的补偿速度。
        float raw_ref_radps{};        ///< 总限幅前的合成速度。
        float ref_radps{};            ///< 总限幅后的速度参考。
        bool saturated{};             ///< 补偿目标、补偿输出或合成速度受限。
        bool valid{};                 ///< 可交给后级使用。
    };

    /** @brief 校验并替换配置，非法候选保留全部配置和历史。 */
    bool set_config(const Config &config)
    {
        if (!(std::isfinite(config.kp) && config.kp >= 0.0f &&
              std::isfinite(config.gain_ratio) && config.gain_ratio >= 1.0f &&
              std::isfinite(config.pole_hz) && config.pole_hz > 0.0f &&
              std::isfinite(config.lag_limit_radps) && config.lag_limit_radps >= 0.0f &&
              std::isfinite(config.output_min_radps) && config.output_min_radps <= 0.0f &&
              std::isfinite(config.output_max_radps) && config.output_max_radps >= 0.0f))
        {
            return false;
        }
        config_ = config;
        if (!lag_enabled())
            lag_state_radps_ = 0.0f;
        return true;
    }

    /** @brief 返回最近接受的配置。 */
    const Config &get_config() const { return config_; }

    /** @brief 清除补偿历史和输出，保留配置及已计算的离散系数。 */
    void reset()
    {
        lag_state_radps_ = 0.0f;
        output_ = {};
    }

    /** @brief 用角度误差（rad）及采样间隔（秒）计算一轮速度参考。 */
    const Output &update(float error_rad, float dt_sec)
    {
        if (!std::isfinite(error_rad) || !std::isfinite(dt_sec) || dt_sec <= 0.0f)
            return invalidate();

        const float p_radps = config_.kp * error_rad;
        if (!std::isfinite(p_radps))
            return invalidate();

        float lag_radps = 0.0f;
        bool lag_limited = false;
        if (lag_enabled())
        {
            if (!update_alpha(dt_sec))
                return invalidate();

            const float wanted_radps = (config_.gain_ratio - 1.0f) * p_radps;
            const float min_headroom_radps = config_.output_min_radps - p_radps;
            const float max_headroom_radps = config_.output_max_radps - p_radps;
            if (!std::isfinite(wanted_radps) || !std::isfinite(min_headroom_radps) ||
                !std::isfinite(max_headroom_radps))
                return invalidate();

            // 比例项到达某侧限幅时，同向补偿目标和可用空间均为零。
            const float limit = config_.lag_limit_radps;
            const float lower = std::clamp(min_headroom_radps, -limit, 0.0f);
            const float upper = std::clamp(max_headroom_radps, 0.0f, limit);
            const float target_radps = std::clamp(wanted_radps, lower, upper);
            const float bounded_state_radps = std::clamp(lag_state_radps_, -limit, limit);
            const float next_radps = bounded_state_radps + alpha_ * (target_radps - bounded_state_radps);
            if (!std::isfinite(next_radps))
                return invalidate();

            // 滤波状态限制在补偿幅值内。速度余量只限制其本轮贡献，
            // 让同向饱和时的历史状态朝零衰减，反向时也保持自然过渡。
            lag_state_radps_ = std::clamp(next_radps, -limit, limit);
            lag_radps = std::clamp(lag_state_radps_, lower, upper);
            lag_limited = wanted_radps != target_radps || lag_radps != lag_state_radps_;
        }

        const float raw_radps = p_radps + lag_radps;
        if (!std::isfinite(raw_radps))
            return invalidate();
        const float ref_radps = std::clamp(raw_radps, config_.output_min_radps, config_.output_max_radps);
        output_ = {error_rad, p_radps, lag_radps, raw_radps, ref_radps,
                   lag_limited || raw_radps != ref_radps, true};
        return output_;
    }

    /** @brief 返回最近一轮计算结果，reset 后为无效全零。 */
    const Output &output() const { return output_; }

  private:
    // 关闭补偿和单位倍率均旁路滤波支路。
    bool lag_enabled() const { return config_.enable && config_.gain_ratio > 1.0f; }

    // 按极点和步长缓存 ZOH 系数，用 expm1 保留小步长精度。
    bool update_alpha(float dt_sec)
    {
        if (cached_pole_hz_ != config_.pole_hz || cached_dt_sec_ != dt_sec)
        {
            constexpr float two_pi = 6.283185307179586f;
            const float exponent = -two_pi * (config_.pole_hz * dt_sec);
            if (!std::isfinite(exponent))
                return false;
            alpha_ = -std::expm1(exponent);
            cached_pole_hz_ = config_.pole_hz;
            cached_dt_sec_ = dt_sec;
        }
        return true;
    }

    // 任何无效输入或计算溢出都清掉积存的补偿，并显式标记输出无效。
    const Output &invalidate()
    {
        reset();
        return output_;
    }

    Config config_{};
    Output output_{};
    float lag_state_radps_{};  // 一阶低通的内部速度状态。
    float alpha_{}, cached_pole_hz_{}, cached_dt_sec_{};  // 最近一次离散化输入及结果。
};

} // namespace ALG::Omni
