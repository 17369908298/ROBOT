/**
 * @file decision_config.hpp
 * @brief 哨兵状态翻译与性能评估参数总表（对应方案 V3.4 第 4 章 P01~P35）。
 *
 * 所有超时、滞回、阶段划分与局势阈值均集中于此结构体中，
 * 调整参数无需修改状态机判定代码。
 */

#pragma once

#include <cstdint>

namespace Sentry::Decision
{

/** @brief 状态机判断参数配置结构体（P29 已随 PERM_LOCKED 移除，保留编号空位）。 */
struct DecisionConfig
{
    // P01~P09: 新鲜度、链路超时与事件保持时间 (ms)
    uint32_t match_timeout_ms{2500U};       /**< P01：0x0001 赛况（1 Hz）超时阈值，单位 ms。 */
    uint32_t vitals_timeout_ms{500U};       /**< P02：0x0201 本机状态（10 Hz）超时阈值，单位 ms。 */
    uint32_t power_heat_timeout_ms{500U};   /**< P03：0x0202 功率热量（10 Hz）超时阈值，单位 ms。 */
    uint32_t rfid_timeout_ms{500U};         /**< P04：0x0209 RFID（3 Hz）超时阈值，单位 ms。 */
    uint32_t ammo_timeout_ms{500U};         /**< P05：0x0208 允许发弹量（10 Hz）超时阈值，单位 ms。 */
    uint32_t chassis_link_timeout_ms{100U}; /**< P06：底盘到云台 A5 32 板间链路超时阈值，单位 ms。 */
    uint32_t host_vel_timeout_ms{300U};     /**< P07：上位机 A5 02 速度指令超时阈值，单位 ms。 */
    uint32_t under_fire_hold_ms{1500U};     /**< P08：受击或非补给区掉血标志保持时间，单位 ms。 */
    uint32_t yellow_card_hold_ms{2500U};    /**< P09：黄牌 2 s 底盘断电保持窗口（含余量），单位 ms。 */

    // P10~P12: 比赛阶段划分 (s)
    uint16_t rmul_match_total_s{300U}; /**< P10：RMUL 3V3 单局总时长，单位 s（用于计算开局已过时间）。 */
    uint16_t opening_elapsed_s{45U};   /**< P11：开局抢点期时长，单位 s；超过后进入 MIDGAME。 */
    uint16_t endgame_remain_s{60U};    /**< P12：残局决胜期剩余时间阈值，单位 s。 */

    // P13~P20: 生命状态滞回与极简虚弱锁存
    uint8_t hp_injured_enter_pct{65U};          /**< P13：HEALTHY 跌入 INJURED 的血量百分比阈值，单位 %。 */
    uint8_t hp_healthy_recover_pct{85U};        /**< P14：INJURED 恢复至 HEALTHY 的血量百分比阈值，单位 %。 */
    uint8_t hp_critical_enter_pct{25U};         /**< P15：进入 CRITICAL 的血量百分比阈值，单位 %。 */
    uint8_t hp_injured_recover_pct{45U};        /**< P16：CRITICAL 恢复至 INJURED 的血量百分比阈值，单位 %。 */
    uint8_t revive_weak_hp_max_pct{30U};        /**< P17：DEAD->ALIVE 时判定复活虚弱的血量上限，单位 %。 */
    uint32_t revive_shooter_on_confirm_ms{200U}; /**< P18：发射电源恢复开启后确认解除虚弱的持续时间，单位 ms。 */
    uint32_t revive_weak_timeout_ms{30000U};    /**< P19：复活虚弱锁存兜底自动解除时间，单位 ms。 */
    uint32_t healing_detect_window_ms{1500U};   /**< P20：非补给区检测到涨血后的 HEALING 保持窗口，单位 ms。 */

    // P21~P30: 机动与火力性能阈值（P29 已随 PERM_LOCKED 移除）
    uint16_t buffer_low_enter_j{20U};     /**< P21：缓冲能量进入 DEGRADED 的阈值，单位 J。 */
    uint16_t buffer_low_recover_j{30U};   /**< P22：缓冲能量恢复 NORMAL 的阈值，单位 J。 */
    uint16_t power_degraded_max_w{65U};   /**< P23：功率上限低于或等于该值时判 DEGRADED，单位 W。 */
    uint16_t power_boosted_min_w{115U};   /**< P24：功率上限高于或等于该值时判 BOOSTED，单位 W。 */
    uint8_t heat_conserve_enter_pct{25U}; /**< P25：剩余热量比例低于该值时进入 CONSERVE，单位 %。 */
    uint8_t heat_ready_recover_pct{35U};  /**< P26：剩余热量比例高于或等于该值时恢复 READY，单位 %。 */
    uint16_t ammo_low_enter_cnt{30U};     /**< P27：允许发弹量低于或等于该值时进入 CONSERVE，单位 发。 */
    uint16_t ammo_ready_recover_cnt{50U}; /**< P28：允许发弹量高于该值时恢复 READY，单位 发。 */
    uint32_t wheel_hard_offline_ms{250U}; /**< P30：单轮硬离线判定阈值（对齐底盘配置），单位 ms。 */

    // P31~P35: 局势判定阈值
    int16_t ctrl_diff_ahead{30};       /**< P31：控制度差高于或等于该值时判 AHEAD，单位 分。 */
    int16_t ctrl_diff_behind{-30};     /**< P32：控制度差低于或等于该值时判 BEHIND，单位 分。 */
    int16_t ctrl_diff_critical{-200};  /**< P33：控制度差低于或等于该值时判 CRITICAL_DEFENSE，单位 分。 */
    uint16_t hp_ratio_ahead_pct{115U}; /**< P34：无控制度时己方/敌方有效总血量比高于或等于该值判 AHEAD，单位 %。 */
    uint16_t hp_ratio_behind_pct{85U}; /**< P35：无控制度时己方/敌方有效总血量比低于该值判 BEHIND，单位 %。 */
};

inline constexpr DecisionConfig kDefaultDecisionConfig{}; /**< 默认判断参数实例。 */

} // namespace Sentry::Decision
