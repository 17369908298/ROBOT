#pragma once

/**
 * @file power_id_scenario.hpp
 * @brief 双模式功率辨识情景管理器（零 HAL/RTOS 依赖）。
 *
 * 支持两种清晰解耦的模式：
 * 1. ManualGuided（下地整车速度情景）：
 *    绝不生成或覆盖底盘速度指令，完全交由遥控器操控；本模块仅维护情景编号 (S0..S7)、
 *    阶段/重复次序、录制开关及安全守门告警。
 * 2. AutoCurrentSweep（架空单轮/多轮台架电流扫频）：
 *    按确定性时间轴原语（Rest/Hold/Step/Ramp/Sine/Chirp）输出受限电流目标，支持
 *    单轮逐个激励或全部电机同步激励，内建超温/超速/超流/超时保护。
 */

#include "power_id_frame.hpp"
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace Sentry::PowerId
{

/** @brief 标准整车动态情景编号（下地由遥控器可控执行，S7 留作独立验证集）。 */
enum class ChassisScenario : uint8_t
{
    S0_StaticIdle = 0U,     /**< 静止零输出：静态功耗与功率计零偏。 */
    S1_FreeSpinSweep = 1U,  /**< 架空空载正反扫速：摩擦与铁损。 */
    S2_LowSpeedCurrent = 2U,/**< 低速受阻/脉冲负载：分离铜损与一次项。 */
    S3_Linear0Deg = 3U,     /**< 0° 往返加减速与急刹：驱动/制动双象限。 */
    S4_Linear45Deg = 4U,    /**< 45° 斜向往返：全向轮非均载泛化检验。 */
    S5_SpinSteps = 5U,      /**< 原地正反小陀螺多档阶跃与换向。 */
    S6_CoupledMotion = 6U,  /**< 边走边转/8字耦合：贴近赛场工况。 */
    S7_HoldoutLoad = 7U,    /**< 独立留出验证：坡道/持续推阻稳态负载。 */
    Count = 8U,
};

/** @brief 台架电流扫频原语类型。 */
enum class WaveKind : uint8_t
{
    Rest = 0U,
    Hold = 1U,
    Ramp = 2U,
    Sine = 3U,
    Chirp = 4U,
};

/** @brief 单段架空电流扫频定义。 */
struct BenchStage
{
    uint8_t phase_id{0U};
    WaveKind kind{WaveKind::Rest};
    uint32_t duration_ms{1000U};
    float start_current_a{0.0f}; /**< Hold/Ramp/Sine/Chirp 的基准或起始电流 [A]。 */
    float end_current_a{0.0f};   /**< Ramp 结束电流 [A]；Sine/Chirp 为幅值 [A]。 */
    float start_freq_hz{0.2f};   /**< Sine/Chirp 起始频率 [Hz]。 */
    float end_freq_hz{2.0f};     /**< Chirp 结束频率 [Hz]。 */
    int8_t motor_mask{-1};       /**< -1 表示所有电机同步；0..N-1 表示仅激励指定单轮。 */
};

/** @brief 单段架空四轮速度环闭环工况定义（目标单位：输出轴 rad/s）。 */
struct SpeedStage
{
    uint8_t phase_id{0U};
    WaveKind kind{WaveKind::Rest};
    uint32_t duration_ms{1000U};
    float start_speed_radps{0.0f}; /**< Hold/Ramp 起始转速；Sine/Chirp 偏置转速 [rad/s]。 */
    float end_speed_radps{0.0f};   /**< Ramp 结束转速；Sine/Chirp 幅值 [rad/s]。 */
    float start_freq_hz{0.5f};     /**< Sine/Chirp 起始频率 [Hz]。 */
    float end_freq_hz{2.0f};       /**< Chirp 结束频率 [Hz]。 */
    float wheel_scale[4]{1.0f, 1.0f, 1.0f, 1.0f}; /**< 四轮方向/比例系数（如 1,-1,0 实现差速或对角激励）。 */
};

/** @brief 运行期安全守门阈值。 */
struct SafetyLimits
{
    float max_current_a{0.0f};            /**< 架空电流扫频额外上限 [A]；<= 0 表示不额外限流（仍受电机硬件限幅）。 */
    float max_speed_radps{750.0f};        /**< 转子角速度绝对值上限 [rad/s]（约 454 rpm 输出端 @15.76:1）。 */
    float max_output_speed_radps{45.0f};  /**< 速度环目标输出轴角速度上限 [rad/s]（约 430 rpm）。 */
    uint8_t max_temp_c{70U};              /**< 最高电机温度保护阈值 [℃]。 */
};

/** @brief 情景播放器单周期输出元数据及可选台架目标。 */
template <uint8_t N> struct ScenarioOutput
{
    CaptureMode mode{CaptureMode::Idle};
    uint8_t scenario_id{0U};
    uint8_t phase_id{0U};
    uint8_t repeat_idx{0U};
    bool recording{false};
    bool active{false};              /**< true 表示自动模式正在输出有效激励（Rest 时为 false）。 */
    bool safety_abort{false};        /**< 触发超温/超速/遥控接管等中止。 */
    bool finished{false};            /**< 自动模式已完成全部阶段与重复。 */
    float target_current_a[N]{};     /**< 仅 AutoCurrentSweep 模式有效；其它模式恒为 0。 */
    float target_speed_radps[N]{};   /**< 仅 AutoSpeedSweep 模式有效（输出轴 rad/s）；其它模式恒为 0。 */
};

/**
 * @brief 双模式情景播放器。
 * @tparam N 电机数量（CHASSIS 全向轮为 4）。
 */
template <uint8_t N> class ScenarioPlayer
{
    static_assert(N >= 1U && N <= kMaxMotors, "ScenarioPlayer supports 1..8 motors");
    static constexpr float kTwoPi = 6.2831853071795864769f;

  public:
    /** @brief 配置安全护栏并回到空闲状态。 */
    void set_safety(const SafetyLimits &limits) noexcept { safety_ = limits; }

    /** @brief 回到空闲状态并清除中止标志。 */
    void stop() noexcept
    {
        mode_ = CaptureMode::Idle;
        recording_ = false;
        safety_abort_ = false;
        finished_ = false;
        stage_idx_ = 0U;
        stage_elapsed_ms_ = 0U;
        repeat_idx_ = 0U;
        repeat_target_ = 1U;
    }

    /**
     * @brief 进入下地整车遥控引导模式（绝不自动输出速度/电流激励）。
     * @param scenario 初始情景标签（S0..S7）。
     * @param start_recording 是否立即置 recording 标志。
     */
    void enter_manual_guided(ChassisScenario scenario = ChassisScenario::S0_StaticIdle,
                             bool start_recording = false) noexcept
    {
        stop();
        mode_ = CaptureMode::ManualGuided;
        scenario_id_ = static_cast<uint8_t>(scenario);
        phase_id_ = 0U;
        repeat_idx_ = 0U;
        recording_ = start_recording;
    }

    /** @brief 下地模式：切换情景标签（切换时重置阶段计数）。 */
    void select_scenario(ChassisScenario scenario) noexcept
    {
        const uint8_t next = static_cast<uint8_t>(scenario);
        if (next != scenario_id_)
        {
            scenario_id_ = next;
            phase_id_ = 0U;
            repeat_idx_ = 0U;
        }
    }

    /** @brief 下地模式：顺移到下一个情景标签（S0->...->S7->S0）。 */
    void next_scenario() noexcept
    {
        const uint8_t next =
            static_cast<uint8_t>((scenario_id_ + 1U) % static_cast<uint8_t>(ChassisScenario::Count));
        scenario_id_ = next;
        phase_id_ = 0U;
        repeat_idx_ = 0U;
    }

    /** @brief 下地模式：手工打阶段标记（例如标记第几次往返/换向）。 */
    void advance_phase() noexcept { ++phase_id_; }

    /** @brief 下地模式：启停录制标志；开启新一轮录制时递增 repeat_idx。 */
    void set_recording(bool enable) noexcept
    {
        if (enable && !recording_ && mode_ == CaptureMode::ManualGuided)
            ++repeat_idx_;
        recording_ = enable && !safety_abort_;
    }

    /**
     * @brief 进入架空单轮/多轮自动电流扫频模式。
     * @param stages 静态或常驻内存的阶段数组指针（本类不接管生命周期）。
     * @param count 阶段数。
     * @param repeats 重复执行轮数（>=1）。
     * @param scenario_id 写入采集帧的识别号。
     */
    bool start_bench_sweep(const BenchStage *stages, size_t count, uint8_t repeats = 1U,
                           uint8_t scenario_id = static_cast<uint8_t>(ChassisScenario::S1_FreeSpinSweep)) noexcept
    {
        stop();
        if (stages == nullptr || count == 0U || repeats == 0U)
            return false;
        mode_ = CaptureMode::AutoCurrentSweep;
        stages_ = stages;
        speed_stages_ = nullptr;
        stage_count_ = count;
        repeat_target_ = repeats;
        scenario_id_ = scenario_id;
        phase_id_ = stages[0].phase_id;
        recording_ = true;
        return true;
    }

    /**
     * @brief 进入架空四轮速度环闭环多工况扫频模式。
     * @param stages 常驻内存的速度阶段数组指针（本类不接管生命周期）。
     * @param count 阶段数。
     * @param repeats 重复执行轮数（>=1）。
     * @param scenario_id 写入采集帧的识别号。
     */
    bool start_bench_speed_sweep(const SpeedStage *stages, size_t count, uint8_t repeats = 1U,
                                 uint8_t scenario_id = static_cast<uint8_t>(ChassisScenario::S1_FreeSpinSweep)) noexcept
    {
        stop();
        if (stages == nullptr || count == 0U || repeats == 0U)
            return false;
        mode_ = CaptureMode::AutoSpeedSweep;
        stages_ = nullptr;
        speed_stages_ = stages;
        stage_count_ = count;
        repeat_target_ = repeats;
        scenario_id_ = scenario_id;
        phase_id_ = stages[0].phase_id;
        recording_ = true;
        return true;
    }

    /** @brief 外部急停/遥控接管触发中止（清空激励并停止录制）。 */
    void abort() noexcept
    {
        safety_abort_ = true;
        recording_ = false;
    }

    /**
     * @brief 周期更新（典型 1 kHz）。
     * @param dt_ms 距上次更新的毫秒数。
     * @param w_rotor_radps 各轮实时转子角速度（用于安全护栏检查）。
     * @param temp_max_c 当前最高电机温度 [℃]。
     * @param remote_allows_enable 遥控器是否允许输出；false 时立即中止。
     */
    ScenarioOutput<N> update(uint32_t dt_ms, const float *w_rotor_radps, uint8_t temp_max_c,
                             bool remote_allows_enable) noexcept
    {
        ScenarioOutput<N> out{};
        out.mode = mode_;
        out.scenario_id = scenario_id_;
        out.phase_id = phase_id_;
        out.repeat_idx = repeat_idx_;

        if (mode_ == CaptureMode::Idle)
            return out;

        if (!remote_allows_enable || check_thermal_violation(temp_max_c))
        {
            abort();
        }
        if ((mode_ == CaptureMode::AutoCurrentSweep || mode_ == CaptureMode::AutoSpeedSweep) &&
            check_speed_violation(w_rotor_radps))
        {
            abort();
        }

        out.safety_abort = safety_abort_;
        if (safety_abort_)
        {
            out.recording = false;
            out.active = false;
            return out;
        }

        if (mode_ == CaptureMode::ManualGuided)
        {
            // 下地模式永不覆盖遥控器输出：active=false, 目标全 0。
            out.recording = recording_;
            out.active = false;
            return out;
        }

        if (mode_ == CaptureMode::AutoSpeedSweep)
        {
            if (finished_ || speed_stages_ == nullptr || stage_idx_ >= stage_count_)
            {
                finished_ = true;
                recording_ = false;
                out.finished = true;
                out.recording = false;
                out.active = false;
                return out;
            }
            const SpeedStage &st = speed_stages_[stage_idx_];
            out.phase_id = st.phase_id;
            out.repeat_idx = repeat_idx_;
            out.recording = recording_;
            out.active = st.kind != WaveKind::Rest;

            const float raw_w =
                eval_wave(st.kind, st.duration_ms, st.start_speed_radps, st.end_speed_radps,
                          st.start_freq_hz, st.end_freq_hz, stage_elapsed_ms_);
            const float limit_w = safety_.max_output_speed_radps;
            const float clamped_w =
                std::isfinite(raw_w) ? std::clamp(raw_w, -limit_w, limit_w) : 0.0f;

            for (uint8_t i = 0U; i < N; ++i)
            {
                const float scale = (i < 4U) ? st.wheel_scale[i] : 1.0f;
                const float scaled_w = clamped_w * scale;
                out.target_speed_radps[i] =
                    (out.active && std::isfinite(scaled_w))
                        ? std::clamp(scaled_w, -limit_w, limit_w)
                        : 0.0f;
            }
            advance_stage_timer(dt_ms);
            return out;
        }

        // AutoCurrentSweep 模式
        if (finished_ || stages_ == nullptr || stage_idx_ >= stage_count_)
        {
            finished_ = true;
            recording_ = false;
            out.finished = true;
            out.recording = false;
            out.active = false;
            return out;
        }

        const BenchStage &st = stages_[stage_idx_];
        out.phase_id = st.phase_id;
        out.repeat_idx = repeat_idx_;
        out.recording = recording_;
        out.active = st.kind != WaveKind::Rest;

        const float raw_i =
            eval_wave(st.kind, st.duration_ms, st.start_current_a, st.end_current_a,
                      st.start_freq_hz, st.end_freq_hz, stage_elapsed_ms_);
        const float clamped_i =
            std::isfinite(raw_i)
                ? (safety_.max_current_a > 0.0f
                       ? std::clamp(raw_i, -safety_.max_current_a, safety_.max_current_a)
                       : raw_i)
                : 0.0f;

        for (uint8_t i = 0U; i < N; ++i)
        {
            const bool selected = st.motor_mask < 0 || static_cast<uint8_t>(st.motor_mask) == i;
            out.target_current_a[i] = (selected && out.active) ? clamped_i : 0.0f;
        }
        advance_stage_timer(dt_ms);
        return out;
    }

  private:
    void advance_stage_timer(uint32_t dt_ms) noexcept
    {
        stage_elapsed_ms_ += dt_ms;
        while (stage_idx_ < stage_count_)
        {
            const uint32_t dur =
                (mode_ == CaptureMode::AutoSpeedSweep) ? speed_stages_[stage_idx_].duration_ms
                                                       : stages_[stage_idx_].duration_ms;
            if (stage_elapsed_ms_ < dur)
                break;
            stage_elapsed_ms_ -= dur;
            ++stage_idx_;
            if (stage_idx_ >= stage_count_)
            {
                if (static_cast<uint32_t>(repeat_idx_) + 1U < repeat_target_)
                {
                    ++repeat_idx_;
                    stage_idx_ = 0U;
                }
                else
                {
                    finished_ = true;
                    recording_ = false;
                    break;
                }
            }
        }
        if (!finished_ && stage_idx_ < stage_count_)
        {
            phase_id_ = (mode_ == CaptureMode::AutoSpeedSweep) ? speed_stages_[stage_idx_].phase_id
                                                               : stages_[stage_idx_].phase_id;
        }
    }

    bool check_thermal_violation(uint8_t temp_max_c) const noexcept
    {
        return safety_.max_temp_c > 0U && temp_max_c >= safety_.max_temp_c;
    }

    bool check_speed_violation(const float *w_rotor_radps) const noexcept
    {
        if (w_rotor_radps == nullptr || safety_.max_speed_radps <= 0.0f)
            return false;
        for (uint8_t i = 0U; i < N; ++i)
        {
            if (!std::isfinite(w_rotor_radps[i]) ||
                std::fabs(w_rotor_radps[i]) > safety_.max_speed_radps)
                return true;
        }
        return false;
    }

    static float eval_wave(WaveKind kind, uint32_t duration_ms, float start_val, float end_val,
                           float start_freq_hz, float end_freq_hz, uint32_t elapsed_ms) noexcept
    {
        if (duration_ms == 0U || kind == WaveKind::Rest)
            return 0.0f;
        const float t = static_cast<float>(elapsed_ms) * 0.001f;
        const float T = static_cast<float>(duration_ms) * 0.001f;
        const float u = std::clamp(t / T, 0.0f, 1.0f);
        switch (kind)
        {
        case WaveKind::Hold:
            return start_val;
        case WaveKind::Ramp:
            return start_val + (end_val - start_val) * u;
        case WaveKind::Sine:
            return start_val + end_val * std::sin(kTwoPi * start_freq_hz * t);
        case WaveKind::Chirp:
        {
            const float f0 = start_freq_hz;
            const float f1 = end_freq_hz;
            const float phase = kTwoPi * (f0 * t + 0.5f * (f1 - f0) * t * t / T);
            return start_val + end_val * std::sin(phase);
        }
        case WaveKind::Rest:
        default:
            return 0.0f;
        }
    }

    SafetyLimits safety_{};
    CaptureMode mode_{CaptureMode::Idle};
    uint8_t scenario_id_{0U};
    uint8_t phase_id_{0U};
    uint8_t repeat_idx_{0U};
    uint8_t repeat_target_{1U};
    bool recording_{false};
    bool safety_abort_{false};
    bool finished_{false};

    const BenchStage *stages_{nullptr};
    const SpeedStage *speed_stages_{nullptr};
    size_t stage_count_{0U};
    size_t stage_idx_{0U};
    uint32_t stage_elapsed_ms_{0U};
};

/** @brief rpm 转 rad/s 常量（2*pi/60）。 */
inline constexpr float kRpmToRadps = 0.10471975511965977f;

/** @brief 默认架空单轮电流扫频表（电流限幅 1.0 A，覆盖静止零偏、单轮轻载与全轮低幅扫频）。 */
inline constexpr BenchStage kDefaultBenchSweep[] = {
    {0U, WaveKind::Rest, 1500U, 0.0f, 0.0f, 0.0f, 0.0f, -1},
    {1U, WaveKind::Ramp, 1500U, 0.0f, 0.8f, 0.0f, 0.0f, 0},
    {2U, WaveKind::Hold, 1000U, 0.8f, 0.8f, 0.0f, 0.0f, 0},
    {3U, WaveKind::Ramp, 2000U, 0.8f, -0.8f, 0.0f, 0.0f, 0},
    {4U, WaveKind::Hold, 1000U, -0.8f, -0.8f, 0.0f, 0.0f, 0},
    {5U, WaveKind::Rest, 1500U, 0.0f, 0.0f, 0.0f, 0.0f, -1},
    {6U, WaveKind::Chirp, 4000U, 0.0f, 1.0f, 0.3f, 2.5f, -1},
    {7U, WaveKind::Rest, 1500U, 0.0f, 0.0f, 0.0f, 0.0f, -1},
};

/**
 * @brief 默认架空四轮速度环闭环多工况扫频表（总时长 54.0 s，输出轴转速单位 rad/s）。
 *
 * 覆盖：
 * - S0 静止零输出（phase 0 / 11 / 20）
 * - 正/反向四档稳态阶梯 60/150/250/350 rpm 与斜坡减速（phase 1..10）
 * - 全速范围连续斜坡扫掠 0 -> +400 -> -400 -> 0 rpm（phase 12..14）
 * - 正弦与变频 Chirp 动态加减速/双向回馈（phase 15..16）
 * - 四轮差速、±45° 对角双轮独立工况（phase 17..19）
 */
inline constexpr SpeedStage kDefaultBenchSpeedSweep[] = {
    {0U, WaveKind::Rest, 2000U, 0.0f, 0.0f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f, 0.0f}},
    {1U, WaveKind::Hold, 2000U, 60.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {2U, WaveKind::Hold, 2000U, 150.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {3U, WaveKind::Hold, 2000U, 250.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {4U, WaveKind::Hold, 2000U, 350.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {5U, WaveKind::Ramp, 3000U, 350.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {6U, WaveKind::Hold, 2000U, -60.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {7U, WaveKind::Hold, 2000U, -150.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {8U, WaveKind::Hold, 2000U, -250.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {9U, WaveKind::Hold, 2000U, -350.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {10U, WaveKind::Ramp, 3000U, -350.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {11U, WaveKind::Rest, 1500U, 0.0f, 0.0f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f, 0.0f}},
    {12U, WaveKind::Ramp, 4000U, 0.0f, 400.0f * kRpmToRadps, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {13U, WaveKind::Ramp, 4000U, 400.0f * kRpmToRadps, -400.0f * kRpmToRadps, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {14U, WaveKind::Ramp, 2000U, -400.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {15U, WaveKind::Sine, 4000U, 0.0f, 300.0f * kRpmToRadps, 0.5f, 0.5f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {16U, WaveKind::Chirp, 5000U, 0.0f, 260.0f * kRpmToRadps, 0.3f, 2.0f, {1.0f, 1.0f, 1.0f, 1.0f}},
    {17U, WaveKind::Hold, 2500U, 250.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, -1.0f, -1.0f, 1.0f}},
    {18U, WaveKind::Hold, 2500U, 250.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {1.0f, 0.0f, 0.0f, -1.0f}},
    {19U, WaveKind::Hold, 2500U, 250.0f * kRpmToRadps, 0.0f, 0.0f, 0.0f, {0.0f, 1.0f, -1.0f, 0.0f}},
    {20U, WaveKind::Rest, 2000U, 0.0f, 0.0f, 0.0f, 0.0f, {0.0f, 0.0f, 0.0f, 0.0f}},
};

} // namespace Sentry::PowerId
