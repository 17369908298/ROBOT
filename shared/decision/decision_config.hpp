#pragma once

#include <cstdint>

namespace Sentry::Decision
{

/** @brief 状态机判断参数总表（对应设计方案 V3.4 第 4 章 P01~P35，P29 已随 PERM_LOCKED 移除）。 */
struct DecisionConfig
{
    // P01~P09: 新鲜度、链路超时与事件保持时间 (ms)
    uint32_t match_timeout_ms{2500U};        // P01
    uint32_t vitals_timeout_ms{500U};        // P02
    uint32_t power_heat_timeout_ms{500U};    // P03
    uint32_t rfid_timeout_ms{500U};          // P04
    uint32_t ammo_timeout_ms{500U};          // P05
    uint32_t chassis_link_timeout_ms{100U};  // P06
    uint32_t host_vel_timeout_ms{300U};      // P07
    uint32_t under_fire_hold_ms{1500U};      // P08
    uint32_t yellow_card_hold_ms{2500U};     // P09

    // P10~P12: 比赛阶段划分 (s)
    uint16_t rmul_match_total_s{300U};       // P10 (RMUL 3V3 5 min)
    uint16_t opening_elapsed_s{45U};         // P11
    uint16_t endgame_remain_s{60U};          // P12

    // P13~P20: 生命状态滞回与极简虚弱锁存
    uint8_t hp_injured_enter_pct{65U};       // P13
    uint8_t hp_healthy_recover_pct{75U};     // P14
    uint8_t hp_critical_enter_pct{30U};      // P15
    uint8_t hp_injured_recover_pct{45U};     // P16
    uint8_t revive_weak_hp_max_pct{30U};     // P17
    uint32_t revive_shooter_on_confirm_ms{200U}; // P18
    uint32_t revive_weak_timeout_ms{30000U}; // P19
    uint32_t healing_detect_window_ms{1500U}; // P20

    // P21~P30: 机动与火力性能阈值（P29 已移除）
    uint16_t buffer_low_enter_j{20U};        // P21
    uint16_t buffer_low_recover_j{30U};      // P22
    uint16_t power_degraded_max_w{65U};      // P23
    uint16_t power_boosted_min_w{115U};      // P24
    uint8_t heat_conserve_enter_pct{25U};    // P25
    uint8_t heat_ready_recover_pct{35U};     // P26
    uint16_t ammo_low_enter_cnt{50U};        // P27
    uint16_t ammo_ready_recover_cnt{80U};    // P28
    uint32_t wheel_hard_offline_ms{250U};    // P30

    // P31~P35: 局势判定阈值
    int16_t ctrl_diff_ahead{30};             // P31
    int16_t ctrl_diff_behind{-30};           // P32
    int16_t ctrl_diff_critical{-200};        // P33
    uint16_t hp_ratio_ahead_pct{115U};       // P34
    uint16_t hp_ratio_behind_pct{85U};       // P35
};

inline constexpr DecisionConfig kDefaultDecisionConfig{};

} // namespace Sentry::Decision
