#pragma once

#include <cstdint>

namespace Sentry
{

inline constexpr bool TimestampFresh(uint32_t now_ms, uint32_t stamp, uint32_t timeout_ms)
{
    return stamp != 0U && (now_ms - stamp) < timeout_ms;
}

/** @brief 协议无关的裁判系统规范领域模型（Layer 3），所有字段使用显式单位和独立时间戳。 */
struct RefereeCanonical
{
    struct MatchInfo
    {
        uint8_t game_type{0U};       // 1=RMUC, 4=RMUL 3V3
        uint8_t game_progress{0U};   // 0=未开始, 1=准备, 2=自检, 3=5s倒计时, 4=比赛中, 5=结算
        uint16_t stage_remain_s{0xFFFFU}; // 0xFFFF 表示无效
        uint32_t timestamp{0U};
    } match{};

    struct RobotVitals
    {
        uint8_t robot_id{0U};
        uint16_t hp{0U};
        uint16_t max_hp{0U};
        uint16_t chassis_power_limit_w{0U};
        bool power_chassis_on{false};
        bool power_gimbal_on{false};
        bool power_shooter_on{false};
        uint32_t seq{0U};
        uint32_t timestamp{0U};
    } vitals{};

    struct PowerHeat
    {
        uint16_t buffer_energy_j{0U};
        uint16_t heat_17mm{0U};
        uint32_t seq{0U};
        uint32_t timestamp{0U};
    } power_heat{};

    struct ShooterLimits
    {
        uint16_t heat_limit_17mm{0U};
        uint16_t cooling_rate_17mm{0U};
        float speed_limit_mps{0.0f}; // 0 表示当前协议未提供
        uint32_t timestamp{0U};
    } shooter_limits{};

    struct AmmoAllowance
    {
        uint16_t ammo_17mm{0U};
        uint16_t fortress_ammo{0U};
        uint16_t gold_coin{0U};
        bool valid{false};
        uint32_t timestamp{0U};
    } ammo{};

    struct RfidZones
    {
        bool in_ally_supply{false};
        bool in_ally_base{false};
        bool in_ally_outpost{false};
        bool valid{false};
        uint32_t timestamp{0U};
    } rfid{};

    struct CombatEvents
    {
        uint32_t last_hurt_ts{0U};
        float last_shot_speed_mps{0.0f};
        uint32_t last_shot_ts{0U};
        uint32_t yellow_card_ts{0U};
        bool red_card_ejected{false};
    } events{};

    struct FieldSituation
    {
        int16_t ally_ctrl_deg{0};
        int16_t enemy_ctrl_deg{0};
        bool ctrl_deg_valid{false};
        uint8_t zone_states{0U};      // 预留 RMUL 3 控制区 × 2 bit
        uint8_t ally_zone_count{0U};  // 0..3
        bool zones_valid{false};
        uint16_t ally_total_hp{0U};
        uint16_t enemy_total_hp{0U};
        uint8_t ally_alive_cnt{0U};
        uint8_t enemy_alive_cnt{0U};
        bool hp_summary_valid{false};
        uint32_t timestamp{0U};
    } situation{};

    struct SentryStance
    {
        uint8_t confirmed_stance{0U};
        uint8_t tier{0U};
        bool out_of_combat{false};
        bool valid{false};
        uint32_t timestamp{0U};
    } stance{};
};

} // namespace Sentry
