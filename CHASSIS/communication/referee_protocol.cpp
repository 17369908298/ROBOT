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
struct RawGameStatus2026
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t sync_timestamp;
};

struct RawGameRobotHp2026
{
    uint16_t red_1_robot_hp;
    uint16_t red_2_robot_hp;
    uint16_t red_3_robot_hp;
    uint16_t red_4_robot_hp;
    uint16_t reserved_1;
    uint16_t red_7_robot_hp;
    uint16_t red_outpost_hp;
    uint16_t red_base_hp;
    uint16_t blue_1_robot_hp;
    uint16_t blue_2_robot_hp;
    uint16_t blue_3_robot_hp;
    uint16_t blue_4_robot_hp;
    uint16_t reserved_2;
    uint16_t blue_7_robot_hp;
    uint16_t blue_outpost_hp;
    uint16_t blue_base_hp;
};

struct RawEventData2026
{
    uint32_t event_data;
};

struct RawRefereeWarning2026
{
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
};

struct RawRobotStatus2026
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_hp;
    uint16_t maximum_hp;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
    uint8_t reserved_bits : 5;
};

struct RawPowerHeatData2026
{
    uint16_t reserved_1;
    uint16_t reserved_2;
    float reserved_3;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
};

struct RawHurtData2026
{
    uint8_t armor_id_and_reason;
};

struct RawShootData2026
{
    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;
};

struct RawProjectileAllowance2026
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
};

struct RawRfidStatus2026
{
    uint32_t rfid_status;
    uint8_t rfid_status_2;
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

constexpr uint16_t kCmdGameStatus = 0x0001U;
constexpr uint16_t kCmdGameRobotHp = 0x0003U;
constexpr uint16_t kCmdEventData = 0x0101U;
constexpr uint16_t kCmdRefereeWarning = 0x0104U;
constexpr uint16_t kCmdRobotStatus = 0x0201U;
constexpr uint16_t kCmdPowerHeatData = 0x0202U;
constexpr uint16_t kCmdHurtData = 0x0206U;
constexpr uint16_t kCmdShootData = 0x0207U;
constexpr uint16_t kCmdProjectileAllowance = 0x0208U;
constexpr uint16_t kCmdRfidStatus = 0x0209U;
constexpr uint16_t kCmdRobotInteraction = 0x0301U;
constexpr uint16_t kSubCmdRadarSingleTarget = 0x02A0U;

inline uint32_t NonZeroStamp(uint32_t now_ms)
{
    return now_ms != 0U ? now_ms : UINT32_MAX;
}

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
        const uint8_t reason = static_cast<uint8_t>((payload[0] >> 4U) & 0x0FU);
        if (reason == 0U || reason == 5U)
            canonical.events.last_hurt_ts = stamp;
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
