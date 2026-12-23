/**
 * @file referee_protocol.cpp
 * @brief 裁判系统协议解码层实现（Layer 2，当前版本：2026 V1.1.0）。
 *
 * 所有按协议字节序定义的线格式结构体严格封死在本文件匿名命名空间内，
 * 未来升级协议时直接就地替换本文件即可，无需改动上层或工程文件清单。
 */

#include "referee_protocol.hpp"
#include "wire_protocol.hpp"
#include <cmath>
#include <cstring>

namespace Communication::RefereeProtocol
{
namespace
{
// 当前实现：RoboMaster 2026 高校系列赛通信协议 V1.1.0（所有线格式结构体严格私有于本文件）。
#pragma pack(push, 1)
/** @brief 2026 0x0001 比赛状态帧线格式（11 B）。 */
struct RawGameStatus2026
{
    uint8_t game_type : 4;      /**< 赛项类型（1=RMUC，4=RMUL 3V3）。 */
    uint8_t game_progress : 4;  /**< 当前比赛阶段（0..5）。 */
    uint16_t stage_remain_time; /**< 当前阶段剩余时间，单位 s。 */
    uint64_t sync_timestamp;    /**< UNIX 同步时间戳（当前未使用）。 */
};

/** @brief 2026 0x0003 机器人血量数据帧线格式（32 B）。 */
struct RawGameRobotHp2026
{
    uint16_t red_1_robot_hp;  /**< 红 1 英雄血量。 */
    uint16_t red_2_robot_hp;  /**< 红 2 工程血量。 */
    uint16_t red_3_robot_hp;  /**< 红 3 步兵血量。 */
    uint16_t red_4_robot_hp;  /**< 红 4 步兵血量。 */
    uint16_t reserved_1;      /**< 保留字节。 */
    uint16_t red_7_robot_hp;  /**< 红 7 哨兵血量。 */
    uint16_t red_outpost_hp;  /**< 红方前哨站血量。 */
    uint16_t red_base_hp;     /**< 红方基地血量。 */
    uint16_t blue_1_robot_hp; /**< 蓝 1 英雄血量。 */
    uint16_t blue_2_robot_hp; /**< 蓝 2 工程血量。 */
    uint16_t blue_3_robot_hp; /**< 蓝 3 步兵血量。 */
    uint16_t blue_4_robot_hp; /**< 蓝 4 步兵血量。 */
    uint16_t reserved_2;      /**< 保留字节。 */
    uint16_t blue_7_robot_hp; /**< 蓝 7 哨兵血量。 */
    uint16_t blue_outpost_hp; /**< 蓝方前哨站血量。 */
    uint16_t blue_base_hp;    /**< 蓝方基地血量。 */
};

/** @brief 2026 0x0101 场地事件数据帧线格式（4 B）。 */
struct RawEventData2026
{
    uint32_t event_data; /**< 场地事件位域。 */
};

/** @brief 2026 0x0104 裁判警告信息帧线格式（3 B）。 */
struct RawRefereeWarning2026
{
    uint8_t level;              /**< 判罚等级（1=双方黄牌，2=黄牌，3=红牌，4=判负）。 */
    uint8_t offending_robot_id; /**< 违规机器人 ID。 */
    uint8_t count;              /**< 累计判罚次数。 */
};

/** @brief 2026 0x0201 机器人性能体系数据帧线格式（13 B）。 */
struct RawRobotStatus2026
{
    uint8_t robot_id;                        /**< 本机裁判 ID。 */
    uint8_t robot_level;                     /**< 当前机器人等级。 */
    uint16_t current_hp;                     /**< 当前血量。 */
    uint16_t maximum_hp;                     /**< 血量上限。 */
    uint16_t shooter_barrel_cooling_value;   /**< 枪口每秒冷却值。 */
    uint16_t shooter_barrel_heat_limit;      /**< 枪口热量上限。 */
    uint16_t chassis_power_limit;            /**< 底盘功率上限，单位 W。 */
    uint8_t power_management_gimbal_output : 1;  /**< 云台口电源输出状态。 */
    uint8_t power_management_chassis_output : 1; /**< 底盘口电源输出状态。 */
    uint8_t power_management_shooter_output : 1; /**< 发射口电源输出状态。 */
    uint8_t reserved_bits : 5;               /**< 保留位。 */
};

/** @brief 2026 0x0202 实时底盘缓冲能量与射击热量帧线格式（14 B）。 */
struct RawPowerHeatData2026
{
    uint16_t reserved_1;             /**< 保留字节。 */
    uint16_t reserved_2;             /**< 保留字节。 */
    float reserved_3;                /**< 保留字节。 */
    uint16_t buffer_energy;          /**< 底盘缓冲能量，单位 J。 */
    uint16_t shooter_17mm_barrel_heat; /**< 17mm 枪口当前热量。 */
    uint16_t shooter_42mm_barrel_heat; /**< 42mm 枪口当前热量（哨兵不使用）。 */
};

/** @brief 2026 0x0206 伤害状态帧线格式（1 B）。 */
struct RawHurtData2026
{
    uint8_t armor_id_and_reason; /**< [3:0] 装甲板 ID，[7:4] 扣血原因。 */
};

/** @brief 2026 0x0207 实时射击信息帧线格式（7 B）。 */
struct RawShootData2026
{
    uint8_t bullet_type;         /**< 弹丸类型。 */
    uint8_t shooter_number;      /**< 发射机构编号。 */
    uint8_t launching_frequency; /**< 射频，单位 Hz。 */
    float initial_speed;         /**< 弹丸初速，单位 m/s。 */
};

/** @brief 2026 0x0208 允许发弹量与金币帧线格式（6 B）。 */
struct RawProjectileAllowance2026
{
    uint16_t projectile_allowance_17mm; /**< 17mm 允许发弹量。 */
    uint16_t projectile_allowance_42mm; /**< 42mm 允许发弹量（哨兵不使用）。 */
    uint16_t remaining_gold_coin;       /**< 剩余金币数量。 */
};

/** @brief 2026 0x0209 机器人 RFID 模块状态帧线格式（5 B）。 */
struct RawRfidStatus2026
{
    uint32_t rfid_status;  /**< 第一段 RFID 状态位域（bit 19 为己方补给区）。 */
    uint8_t rfid_status_2; /**< 第二段 RFID 状态位域。 */
};
#pragma pack(pop)

static_assert(sizeof(RawGameStatus2026) == 11U, "2026 0x0001 must be 11 bytes");
static_assert(sizeof(RawGameRobotHp2026) == 32U, "2026 0x0003 must be 32 bytes");
static_assert(sizeof(RawEventData2026) == 4U, "2026 0x0101 must be 4 bytes");
static_assert(sizeof(RawRefereeWarning2026) == 3U, "2026 0x0104 must be 3 bytes");
static_assert(sizeof(RawRobotStatus2026) == 13U, "2026 0x0201 must be 13 bytes");
static_assert(sizeof(RawPowerHeatData2026) == 14U, "2026 0x0202 must be 14 bytes");
static_assert(sizeof(RawHurtData2026) == 1U, "2026 0x0206 must be 1 byte");
static_assert(sizeof(RawShootData2026) == 7U, "2026 0x0207 must be 7 bytes");
static_assert(sizeof(RawProjectileAllowance2026) == 6U, "2026 0x0208 must be 6 bytes");
static_assert(sizeof(RawRfidStatus2026) == 5U, "2026 0x0209 must be 5 bytes");

constexpr uint16_t kCmdGameStatus = 0x0001U;          /**< 比赛状态命令 ID。 */
constexpr uint16_t kCmdGameRobotHp = 0x0003U;         /**< 全场机器人血量命令 ID。 */
constexpr uint16_t kCmdEventData = 0x0101U;           /**< 场地事件命令 ID。 */
constexpr uint16_t kCmdRefereeWarning = 0x0104U;      /**< 裁判警告命令 ID。 */
constexpr uint16_t kCmdRobotStatus = 0x0201U;         /**< 机器人性能体系命令 ID。 */
constexpr uint16_t kCmdPowerHeatData = 0x0202U;       /**< 缓冲能量与枪口热量命令 ID。 */
constexpr uint16_t kCmdHurtData = 0x0206U;            /**< 伤害事件命令 ID。 */
constexpr uint16_t kCmdShootData = 0x0207U;           /**< 实时射击命令 ID。 */
constexpr uint16_t kCmdProjectileAllowance = 0x0208U; /**< 允许发弹量命令 ID。 */
constexpr uint16_t kCmdRfidStatus = 0x0209U;          /**< RFID 状态命令 ID。 */
constexpr uint16_t kCmdRobotInteraction = 0x0301U;    /**< 机器人间交互命令 ID。 */
constexpr uint16_t kSubCmdRadarSingleTarget = 0x02A0U; /**< 雷达单目标转发子命令 ID。 */

/**
 * @brief 将系统时间戳规整为非零值，避免 0 与“未发布”哨兵冲突。
 * @param now_ms 原始毫秒时间戳。
 * @return 非零时间戳（若输入为 0 则映射为 UINT32_MAX）。
 */
inline uint32_t NonZeroStamp(uint32_t now_ms)
{
    return now_ms != 0U ? now_ms : UINT32_MAX;
}

/**
 * @brief 统计指定阵营机器人数组的总血量与存活数量。
 * @param hps 机器人血量数组首地址。
 * @param count 数组元素个数。
 * @param total_hp 输出参数，写入饱和钳位到 uint16_t 的总血量。
 * @param alive_cnt 输出参数，写入血量大于 0 的存活机器人数量。
 */
void AccumulateTeamHp(const uint16_t *hps, size_t count, uint16_t &total_hp, uint8_t &alive_cnt)
{
    uint32_t sum = 0U;
    uint8_t alive = 0U;
    for (size_t i = 0U; i < count; ++i)
    {
        sum += hps[i];
        if (hps[i] > 0U)
            ++alive;
    }
    total_hp = static_cast<uint16_t>(sum > 0xFFFFU ? 0xFFFFU : sum);
    alive_cnt = alive;
}
} // namespace

bool DecodeFrame(uint16_t cmd_id, const uint8_t *payload, uint16_t length, uint32_t now_ms,
                 Sentry::RefereeCanonical &canonical, RadarForwardPacket &radar_out,
                 bool &radar_updated)
{
    radar_updated = false;
    if (payload == nullptr)
        return false;

    const uint32_t stamp = NonZeroStamp(now_ms);
    switch (cmd_id)
    {
    case kCmdGameStatus:
    {
        if (length != sizeof(RawGameStatus2026))
            return false;
        const uint8_t game_type = payload[0] & 0x0FU;
        const uint8_t progress = static_cast<uint8_t>(payload[0] >> 4U);
        if (progress > 5U)
            return false;
        canonical.match.game_type = game_type;
        canonical.match.game_progress = progress;
        canonical.match.stage_remain_s = ReadU16(payload + 1U);
        canonical.match.timestamp = stamp;
        return true;
    }
    case kCmdGameRobotHp:
    {
        if (length != sizeof(RawGameRobotHp2026))
            return false;
        // 需先由 0x0201 得知自身 robot_id 才能区分红蓝阵营（<100 红方，>=100 蓝方）。
        if (canonical.vitals.robot_id == 0U)
            return false;
        RawGameRobotHp2026 raw{};
        std::memcpy(&raw, payload, sizeof(raw));
        const uint16_t red_robots[5] = {raw.red_1_robot_hp, raw.red_2_robot_hp, raw.red_3_robot_hp,
                                        raw.red_4_robot_hp, raw.red_7_robot_hp};
        const uint16_t blue_robots[5] = {raw.blue_1_robot_hp, raw.blue_2_robot_hp,
                                         raw.blue_3_robot_hp, raw.blue_4_robot_hp,
                                         raw.blue_7_robot_hp};
        const bool is_red = canonical.vitals.robot_id < 100U;
        AccumulateTeamHp(is_red ? red_robots : blue_robots, 5U, canonical.situation.ally_total_hp,
                         canonical.situation.ally_alive_cnt);
        AccumulateTeamHp(is_red ? blue_robots : red_robots, 5U, canonical.situation.enemy_total_hp,
                         canonical.situation.enemy_alive_cnt);
        canonical.situation.hp_summary_valid = true;
        // 2026 协议 0x0003 不含控制度差，保持 ctrl_deg_valid = false。
        canonical.situation.ctrl_deg_valid = false;
        canonical.situation.timestamp = stamp;
        return true;
    }
    case kCmdEventData:
    {
        if (length != sizeof(RawEventData2026))
            return false;
        // 2026 协议 0x0101 无 RMUL 3 控制区编码；升级 2027 8 B 后在此就地解析。
        canonical.situation.zones_valid = false;
        canonical.situation.timestamp = stamp;
        return true;
    }
    case kCmdRefereeWarning:
    {
        if (length != sizeof(RawRefereeWarning2026))
            return false;
        RawRefereeWarning2026 raw{};
        std::memcpy(&raw, payload, sizeof(raw));
        // level: 1=双方黄牌, 2=黄牌, 3=红牌, 4=判负（来源：RM 2026 协议 V1.1.0，待实机核实）。
        const bool self_warning = (raw.level == 1U) ||
                                  (canonical.vitals.robot_id != 0U &&
                                   raw.offending_robot_id == canonical.vitals.robot_id);
        if (!self_warning)
            return true;
        if (raw.level == 1U || raw.level == 2U)
            canonical.events.yellow_card_ts = stamp;
        else if (raw.level == 3U || raw.level == 4U)
            canonical.events.red_card_ejected = true;
        return true;
    }
    case kCmdRobotStatus:
    {
        if (length != sizeof(RawRobotStatus2026))
            return false;
        RawRobotStatus2026 raw{};
        std::memcpy(&raw, payload, sizeof(raw));
        canonical.vitals.robot_id = raw.robot_id;
        canonical.vitals.hp = raw.current_hp;
        canonical.vitals.max_hp = raw.maximum_hp;
        canonical.vitals.chassis_power_limit_w = raw.chassis_power_limit;
        canonical.vitals.power_gimbal_on = raw.power_management_gimbal_output != 0U;
        canonical.vitals.power_chassis_on = raw.power_management_chassis_output != 0U;
        canonical.vitals.power_shooter_on = raw.power_management_shooter_output != 0U;
        ++canonical.vitals.seq;
        canonical.vitals.timestamp = stamp;

        canonical.shooter_limits.cooling_rate_17mm = raw.shooter_barrel_cooling_value;
        canonical.shooter_limits.heat_limit_17mm = raw.shooter_barrel_heat_limit;
        canonical.shooter_limits.speed_limit_mps = 0.0f; // 2026 0x0201 无弹速上限字段
        canonical.shooter_limits.timestamp = stamp;
        return true;
    }
    case kCmdPowerHeatData:
    {
        if (length != sizeof(RawPowerHeatData2026))
            return false;
        RawPowerHeatData2026 raw{};
        std::memcpy(&raw, payload, sizeof(raw));
        canonical.power_heat.buffer_energy_j = raw.buffer_energy;
        canonical.power_heat.heat_17mm = raw.shooter_17mm_barrel_heat;
        ++canonical.power_heat.seq;
        canonical.power_heat.timestamp = stamp;
        // 严禁刷新 vitals.timestamp。
        return true;
    }
    case kCmdHurtData:
    {
        if (length != sizeof(RawHurtData2026))
            return false;
        // 仅装甲板受击 (0) 和撞击 (5) 计入受击事件；忽略超功率/超热/离线等自身扣血。
        const uint8_t armor_id = static_cast<uint8_t>(payload[0] & 0x0FU);
        const uint8_t reason = static_cast<uint8_t>((payload[0] >> 4U) & 0x0FU);
        if (reason == 0U || reason == 5U)
        {
            canonical.events.last_hurt_ts = stamp;
            canonical.events.last_hurt_armor_id = armor_id;
            canonical.events.last_hurt_reason = reason;
            ++canonical.events.last_hurt_seq;
        }
        return true;
    }
    case kCmdShootData:
    {
        if (length != sizeof(RawShootData2026))
            return false;
        RawShootData2026 raw{};
        std::memcpy(&raw, payload, sizeof(raw));
        if (std::isfinite(raw.initial_speed) && raw.initial_speed > 0.0f)
        {
            canonical.events.last_shot_speed_mps = raw.initial_speed;
            canonical.events.last_shot_ts = stamp;
        }
        return true;
    }
    case kCmdProjectileAllowance:
    {
        if (length != sizeof(RawProjectileAllowance2026))
            return false;
        RawProjectileAllowance2026 raw{};
        std::memcpy(&raw, payload, sizeof(raw));
        canonical.ammo.ammo_17mm = raw.projectile_allowance_17mm;
        canonical.ammo.gold_coin = raw.remaining_gold_coin;
        canonical.ammo.valid = true;
        canonical.ammo.timestamp = stamp;
        return true;
    }
    case kCmdRfidStatus:
    {
        if (length != sizeof(RawRfidStatus2026))
            return false;
        // 2026 0x0209 第一段 bit 19（payload[2] bit 3）为己方补给区。
        canonical.rfid.in_ally_supply = (payload[2] & (1U << 3U)) != 0U;
        canonical.rfid.valid = true;
        canonical.rfid.timestamp = stamp;
        return true;
    }
    case kCmdRobotInteraction:
    {
        if (length != 22U || ReadU16(payload) != kSubCmdRadarSingleTarget)
            return false;
        const uint8_t version = payload[6];
        const uint8_t msg_type = payload[7];
        const uint8_t confidence = payload[16];
        if (version != 1U || msg_type != 1U || confidence > 100U)
            return false;
        std::memcpy(radar_out.target_bytes, payload + 6U, 16U);
        radar_out.sender_id = ReadU16(payload + 2U);
        radar_out.receiver_id = ReadU16(payload + 4U);
        radar_out.timestamp = now_ms;
        radar_updated = true;
        return true;
    }
    default:
        return false;
    }
}

} // namespace Communication::RefereeProtocol
