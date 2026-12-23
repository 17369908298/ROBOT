#pragma once

/**
 * @file power_id_data.hpp
 * @brief A 板独立采集工程的线程安全快照原语、数据结构与 Keil Watch 控标结构体。
 */

#include "main.h"
#include <cstdint>

namespace PowerIdApp
{

/** @brief 短时关中断保护任务与中断间的结构体快照。 */
template <class T> class Snapshot
{
    T value_{};

  public:
    T read() const
    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        T copy = value_;
        __set_PRIMASK(mask);
        return copy;
    }

    void publish(const T &value)
    {
        const uint32_t mask = __get_PRIMASK();
        __disable_irq();
        value_ = value;
        __set_PRIMASK(mask);
    }
};

struct MotorFeedback
{
    uint32_t timestamp_ms{0U};
    bool online{false};
    float output_speed_rpm{0.0f};
    float output_speed_radps{0.0f};
    float rotor_speed_radps{0.0f};
    float motor_current_a{0.0f};
    uint8_t temperature_c{0U};
};

struct MotorCommand
{
    int16_t current_raw{0};
    bool enable{false};
};

struct RemoteSnapshot
{
    uint32_t timestamp_ms{0U};
    float left_x{0.0f};
    float left_y{0.0f};
    float right_x{0.0f};
    float scroll{0.0f};
    uint8_t s1{2U};
    uint8_t s2{2U};
    bool valid{false};
};

/** @brief Keil Watch 全局控标与状态观测结构体。 */
struct WatchState
{
    // --- 控制输入（在 Keil Watch 中手动修改）---
    uint8_t cmd_mode{0U};          /**< 0=Idle, 1=ManualGuided(下地遥控), 2=AutoCurrentSweep(架空电流), 3=AutoSpeedSweep(架空4轮速度环)。 */
    uint8_t cmd_scenario_id{0U};   /**< 0..7 对应 S0_StaticIdle..S7_HoldoutLoad。 */
    uint8_t cmd_recording{0U};     /**< 0/1 启停录制；ManualGuided 下 0->1 自动递增 repeat_idx。 */
    uint8_t cmd_advance_phase{0U}; /**< 写非 0 触发 phase_id++ 后自动清 0。 */
    uint8_t cmd_clear_abort{0U};   /**< 写非 0 清除 safety_abort 并复位状态机后自动清 0。 */
    uint16_t cmd_divider{1U};      /**< 采样分频：1=1 kHz，5=200 Hz。 */

    // --- 运行状态观测（只读）---
    uint8_t active_mode{0U};
    uint8_t scenario_id{0U};
    uint8_t phase_id{0U};
    uint8_t repeat_idx{0U};
    uint8_t recording{0U};
    uint8_t safety_abort{0U};
    uint8_t finished{0U};
    uint8_t remote_online{0U};
    uint8_t meter_valid{0U};
    uint8_t temp_max_c{0U};
    uint8_t offline_wheels{4U};

    uint32_t remote_rx_count{0U};
    uint32_t meter_seq{0U};
    uint32_t meter_errors{0U};
    uint32_t meter_tick_ms{0U};
    float v_bus_v{0.0f};
    float i_bus_a{0.0f};
    float p_meas_w{0.0f};

    uint32_t rec_pushed{0U};
    uint32_t rec_sent{0U};
    uint32_t rec_dropped{0U};
    uint32_t rec_tx_busy{0U};
    uint32_t rec_pending{0U};

    float i_applied_a[4]{};
    float i_fb_a[4]{};
    float w_rotor_radps[4]{};
};

} // namespace PowerIdApp
