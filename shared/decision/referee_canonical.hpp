/**
 * @file referee_canonical.hpp
 * @brief 协议无关的裁判系统规范领域模型定义（Layer 3）。
 *
 * 将各年度裁判通信协议中的原始字段统一映射为带明确物理单位、
 * 独立时间戳与有效标志的数据结构，隔离协议字节布局变化对上层控制与决策的影响。
 */

#pragma once

#include <cstdint>

namespace Sentry
{

/**
 * @brief 判断指定时间戳在当前时刻是否仍然新鲜。
 * @param now_ms 当前毫秒时间戳。
 * @param stamp 待判断的数据源毫秒时间戳；0 表示尚未发布过有效数据。
 * @param timeout_ms 允许的最大有效时长，单位 ms。
 * @return 若 stamp 非零且距 now_ms 的无符号差值小于 timeout_ms，则返回 true。
 */
inline constexpr bool TimestampFresh(uint32_t now_ms, uint32_t stamp, uint32_t timeout_ms)
{
    return stamp != 0U && (now_ms - stamp) < timeout_ms;
}

/**
 * @brief 协议无关的裁判系统规范领域模型（Layer 3）。
 *
 * 所有子结构均保留各自独立的时间戳或序列号，避免低频/事件帧或热量帧
 * 误刷新生命值等关键通道的有效期。
 */
struct RefereeCanonical
{
    /** @brief 比赛赛项、进程与阶段剩余时间信息。 */
    struct MatchInfo
    {
        uint8_t game_type{0U};            /**< 赛项类型：1=RMUC，4=RMUL 3V3，0=未知。 */
        uint8_t game_progress{0U};        /**< 比赛阶段：0=未开始，1=准备，2=自检，3=5s倒计时，4=比赛中，5=结算。 */
        uint16_t stage_remain_s{0xFFFFU}; /**< 当前阶段剩余时间，单位 s；0xFFFF 表示无效。 */
        uint32_t timestamp{0U};           /**< 赛况数据最近一次有效更新的本地毫秒时间戳。 */
    } match{};                            /**< 比赛信息快照。 */

    /** @brief 本机身份、生命值、底盘功率上限与三路电源开关状态。 */
    struct RobotVitals
    {
        uint8_t robot_id{0U};              /**< 本机裁判 ID（<100 为红方，>=100 为蓝方，0 表示未知）。 */
        uint16_t hp{0U};                   /**< 当前生命值。 */
        uint16_t max_hp{0U};               /**< 最大生命值。 */
        uint16_t chassis_power_limit_w{0U}; /**< 当前底盘功率上限，单位 W。 */
        bool power_chassis_on{false};      /**< 裁判系统底盘电源输出是否开启。 */
        bool power_gimbal_on{false};       /**< 裁判系统云台电源输出是否开启。 */
        bool power_shooter_on{false};      /**< 裁判系统发射机构电源输出是否开启。 */
        uint32_t seq{0U};                  /**< 机器人状态帧单调递增接收序号，供功率策略判新。 */
        uint32_t timestamp{0U};            /**< 本子结构最近一次有效更新的本地毫秒时间戳。 */
    } vitals{};                            /**< 本机核心状态快照。 */

    /** @brief 实时底盘缓冲能量与 17mm 枪口热量信息。 */
    struct PowerHeat
    {
        uint16_t buffer_energy_j{0U}; /**< 底盘当前缓冲能量，单位 J。 */
        uint16_t heat_17mm{0U};       /**< 17mm 发射机构当前枪口热量。 */
        uint32_t seq{0U};             /**< 功率热量帧单调递增接收序号，供功率策略判新。 */
        uint32_t timestamp{0U};       /**< 本子结构最近一次有效更新的本地毫秒时间戳。 */
    } power_heat{};                   /**< 实时功率缓冲与热量快照。 */

    /** @brief 发射机构热量上限、冷却速率与弹速上限。 */
    struct ShooterLimits
    {
        uint16_t heat_limit_17mm{0U};   /**< 17mm 枪口热量上限。 */
        uint16_t cooling_rate_17mm{0U}; /**< 17mm 枪口每秒冷却值。 */
        float speed_limit_mps{0.0f};    /**< 弹丸初速上限，单位 m/s；0 表示当前协议未提供。 */
        uint32_t timestamp{0U};         /**< 本子结构最近一次有效更新的本地毫秒时间戳。 */
    } shooter_limits{};                 /**< 发射机构性能约束快照。 */

    /** @brief 允许发弹量与金币经济信息。 */
    struct AmmoAllowance
    {
        uint16_t ammo_17mm{0U};     /**< 当前 17mm 允许发弹量，单位 发。 */
        uint16_t fortress_ammo{0U}; /**< 堡垒储备弹量（预留给后续 RMUC 协议），单位 发。 */
        uint16_t gold_coin{0U};     /**< 剩余可用金币数量。 */
        bool valid{false};          /**< 是否至少收到过一帧有效弹量数据。 */
        uint32_t timestamp{0U};     /**< 本子结构最近一次有效更新的本地毫秒时间戳。 */
    } ammo{};                       /**< 允许发弹量与经济快照。 */

    /** @brief RFID 区域检测状态。 */
    struct RfidZones
    {
        bool in_ally_supply{false};  /**< 是否处于己方补给区 RFID 范围内。 */
        bool in_ally_base{false};    /**< 是否处于己方基地增益区（预留）。 */
        bool in_ally_outpost{false}; /**< 是否处于己方前哨站增益区（预留）。 */
        bool valid{false};           /**< 是否至少收到过一帧有效 RFID 状态。 */
        uint32_t timestamp{0U};      /**< 本子结构最近一次有效更新的本地毫秒时间戳。 */
    } rfid{};                        /**< RFID 区域状态快照。 */

    /** @brief 离散战斗与判罚事件记录（不参与周期链路超时判定）。 */
    struct CombatEvents
    {
        uint32_t last_hurt_ts{0U};         /**< 最近一次装甲板受击或撞击事件的本地毫秒时间戳。 */
        uint8_t last_hurt_armor_id{0xFFU}; /**< 最近一次受击装甲板 ID（0..14；0xFF 表示无/未收到）。 */
        uint8_t last_hurt_reason{0xFFU};   /**< 最近一次受击扣血原因（0=弹丸击打，5=撞击；0xFF 表示无/未收到）。 */
        uint32_t last_hurt_seq{0U};        /**< 有效受击事件单调递增序号（区分连续命中同一装甲板）。 */
        float last_shot_speed_mps{0.0f};   /**< 最近一次有效实测弹速，单位 m/s。 */
        uint32_t last_shot_ts{0U};         /**< 最近一次有效射击事件的本地毫秒时间戳。 */
        uint32_t yellow_card_ts{0U};       /**< 最近一次本机相关黄牌判罚的本地毫秒时间戳。 */
        bool red_card_ejected{false};      /**< 是否收到针对本机的红牌或判负事件。 */
    } events{};                            /**< 离散事件快照。 */

    /** @brief 战场全局血量、控制度与控制区局势摘要。 */
    struct FieldSituation
    {
        int16_t ally_ctrl_deg{0};     /**< 己方控制度分值（预留给支持控制度的协议）。 */
        int16_t enemy_ctrl_deg{0};    /**< 敌方控制度分值（预留给支持控制度的协议）。 */
        bool ctrl_deg_valid{false};   /**< 控制度差字段是否有效。 */
        uint8_t zone_states{0U};      /**< RMUL 3 个控制区归属编码（每区 2 bit，预留）。 */
        uint8_t ally_zone_count{0U};  /**< 己方当前占领的控制区数量（0..3）。 */
        bool zones_valid{false};      /**< 控制区归属信息是否有效。 */
        uint16_t ally_total_hp{0U};   /**< 己方存活机器人总血量。 */
        uint16_t enemy_total_hp{0U};  /**< 敌方存活机器人总血量。 */
        uint8_t ally_alive_cnt{0U};   /**< 己方存活机器人数量。 */
        uint8_t enemy_alive_cnt{0U};  /**< 敌方存活机器人数量。 */
        bool hp_summary_valid{false}; /**< 双方总血量与存活数量统计是否有效。 */
        uint32_t timestamp{0U};       /**< 局势数据最近一次有效更新的本地毫秒时间戳。 */
    } situation{};                    /**< 战场局势快照。 */

    /** @brief 哨兵规则姿态与脱战同步状态（预留给 RMUC 2027）。 */
    struct SentryStance
    {
        uint8_t confirmed_stance{0U}; /**< 裁判确认的当前姿态编号。 */
        uint8_t tier{0U};             /**< 姿态等级（普通/弱化/强化）。 */
        bool out_of_combat{false};    /**< 是否处于脱战状态。 */
        bool valid{false};            /**< 姿态信息是否有效（RMUL 固定为 false）。 */
        uint32_t timestamp{0U};       /**< 本子结构最近一次有效更新的本地毫秒时间戳。 */
    } stance{};                       /**< 哨兵姿态快照（RMUC 预留）。 */
};

} // namespace Sentry
