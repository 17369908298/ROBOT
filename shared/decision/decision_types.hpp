#pragma once

#include <cstddef>
#include <cstdint>

namespace Sentry::Decision
{

enum class MatchPhase : uint8_t
{
    NOT_STARTED = 0U,
    PREP = 1U,
    COUNTDOWN = 2U,
    OPENING = 3U,
    MIDGAME = 4U,
    ENDGAME = 5U,
    ENDED = 6U,
};

enum class LifeState : uint8_t
{
    UNKNOWN = 0U,
    HEALTHY = 1U,
    INJURED = 2U,
    CRITICAL = 3U,
    REVIVE_WEAKENED = 4U,
    DEAD = 5U,
    EJECTED = 6U,
};

enum class MobilityPerf : uint8_t
{
    UNKNOWN = 0U,
    LOCKED = 1U,
    DEGRADED = 2U,
    NORMAL = 3U,
    BOOSTED = 4U,
};

enum class FirepowerPerf : uint8_t
{
    UNKNOWN = 0U,
    UNAVAILABLE = 1U,
    CONSERVE = 2U,
    READY = 3U,
    OVERDRIVE = 4U,
};

enum class SituationState : uint8_t
{
    UNKNOWN = 0U,
    AHEAD = 1U,
    EVEN = 2U,
    BEHIND = 3U,
    CRITICAL_DEFENSE = 4U,
};

enum class StanceState : uint8_t
{
    UNSUPPORTED = 0U, // RMUL 2027 固定 0，预留 1..8 给 RMUC 2027
};

namespace LifeFlag
{
inline constexpr uint8_t REF_ONLINE = 1U << 0U;
inline constexpr uint8_t IN_SUPPLY = 1U << 1U;
inline constexpr uint8_t UNDER_FIRE = 1U << 2U;
inline constexpr uint8_t HEALING = 1U << 3U;
} // namespace LifeFlag

namespace ShooterRefFlag
{
inline constexpr uint8_t STATUS_VALID = 1U << 0U;
inline constexpr uint8_t HEAT_VALID = 1U << 1U;
inline constexpr uint8_t AMMO_VALID = 1U << 2U;
inline constexpr uint8_t SHOOTER_POWER_ON = 1U << 3U;
inline constexpr uint8_t HEAT_LOCKOUT = 1U << 4U;
inline constexpr uint8_t COOLING_BOOST = 1U << 5U;
} // namespace ShooterRefFlag

namespace ChassisBridgeFlag
{
inline constexpr uint8_t NAV_ALLOWED = 1U << 0U;
inline constexpr uint8_t NAV_DEBUG = 1U << 1U;
inline constexpr uint8_t MOB_LOCKED = 1U << 2U;
inline constexpr uint8_t MOB_DEGRADED = 1U << 3U;
inline constexpr uint8_t TASK_STATE_SHIFT = 4U;
inline constexpr uint8_t TASK_STATE_MASK = 0x03U;
inline constexpr uint8_t TASK_VALID = 1U << 6U;
} // namespace ChassisBridgeFlag

namespace ActionHint
{
inline constexpr uint8_t CHASSIS_LOCKED = 1U << 0U;
inline constexpr uint8_t CHASSIS_DEGRADED = 1U << 1U;
inline constexpr uint8_t FIRE_RULE_BLOCKED = 1U << 2U;
inline constexpr uint8_t FIRE_RESOURCE_LOW = 1U << 3U;
inline constexpr uint8_t FIRE_HW_FAULT = 1U << 4U;
inline constexpr uint8_t VISION_LOCKED = 1U << 5U;
inline constexpr uint8_t CHASSIS_LINK_OK = 1U << 6U;
} // namespace ActionHint

inline constexpr uint16_t kAmmoInvalid = 0xFFFFU;
inline constexpr uint8_t kHostSemanticHead0 = 0xA5U;
inline constexpr uint8_t kHostSemanticHead1 = 0x13U;
inline constexpr uint16_t kHostSemanticCrcPoly = 0xA001U;

constexpr uint8_t PackNibbles(uint8_t hi, uint8_t lo)
{
    return static_cast<uint8_t>(((hi & 0x0FU) << 4U) | (lo & 0x0FU));
}

constexpr uint8_t HighNibble(uint8_t byte) { return static_cast<uint8_t>((byte >> 4U) & 0x0FU); }
constexpr uint8_t LowNibble(uint8_t byte) { return static_cast<uint8_t>(byte & 0x0FU); }

#pragma pack(push, 1)
/** @brief 底盘 -> 云台 20 B 紧凑桥接载荷（替代原 48 B RefereeData + 8 B TaskStatus）。 */
struct ChassisDecisionBridge
{
    uint16_t heat_17mm{0U};
    uint16_t heat_limit{0U};
    uint16_t cooling_rate{0U};
    uint16_t ammo_17mm{kAmmoInvalid};
    uint8_t shooter_ref_flags{0U};
    uint8_t match_and_situation{0U}; // [7:4] MatchPhase | [3:0] SituationState
    uint8_t life_byte{0U};           // [7:4] LifeState  | [3:0] life_flags
    uint8_t mobility_and_stance{0U}; // [7:4] MobilityPerf | [3:0] StanceState
    uint8_t chassis_flags{0U};       // ChassisBridgeFlag
    uint8_t zone_hint{0U};
    uint16_t reserved{0U};           // 固定 0（4 字节对齐 timestamp，预留 RMUC）
    uint32_t timestamp{0U};

    MatchPhase match_phase() const { return static_cast<MatchPhase>(HighNibble(match_and_situation)); }
    SituationState situation_state() const { return static_cast<SituationState>(LowNibble(match_and_situation)); }
    LifeState life_state() const { return static_cast<LifeState>(HighNibble(life_byte)); }
    uint8_t life_flags() const { return LowNibble(life_byte); }
    MobilityPerf mobility_perf() const { return static_cast<MobilityPerf>(HighNibble(mobility_and_stance)); }
    StanceState stance_state() const { return static_cast<StanceState>(LowNibble(mobility_and_stance)); }
    bool has_flag(uint8_t flag) const { return (chassis_flags & flag) != 0U; }
    bool has_shooter_flag(uint8_t flag) const { return (shooter_ref_flags & flag) != 0U; }
    uint8_t legacy_task_state() const
    {
        return static_cast<uint8_t>((chassis_flags >> ChassisBridgeFlag::TASK_STATE_SHIFT) &
                                    ChassisBridgeFlag::TASK_STATE_MASK);
    }
};

/** @brief 云台 -> 上位机 10 B 纯语义状态帧（A5 13）。 */
struct HostSemanticFrame
{
    uint8_t header[2]{kHostSemanticHead0, kHostSemanticHead1};
    uint8_t match_and_situation{0U};
    uint8_t life_byte{0U};
    uint8_t perf_byte{0U};       // [7:4] MobilityPerf | [3:0] FirepowerPerf
    uint8_t pose_and_stance{0U}; // [7:4] StanceState | bit3 nav_debug | bit2 nav_allowed | [1:0] pose_state
    uint8_t action_hints{0U};
    uint8_t zone_hint{0U};
    uint16_t crc16{0U};
};
#pragma pack(pop)

static_assert(sizeof(ChassisDecisionBridge) == 20U, "ChassisDecisionBridge must be 20 bytes");
static_assert(offsetof(ChassisDecisionBridge, timestamp) == 16U,
              "ChassisDecisionBridge timestamp must be at offset 16");
static_assert(sizeof(HostSemanticFrame) == 10U, "HostSemanticFrame must be 10 bytes");
static_assert(offsetof(HostSemanticFrame, crc16) == 8U,
              "HostSemanticFrame crc16 must be at offset 8");

/** @brief 云台端发射机构消费的允许发弹量快照（由 A5 32 透明回填发布）。 */
struct LocalShooterAmmo
{
    uint16_t ammo_17mm{kAmmoInvalid};
    bool valid{false};
    uint32_t timestamp{0U};
};

/** @brief 底盘控制层导出的健康与授权快照。 */
struct ChassisHealthSnapshot
{
    uint8_t offline_wheel_count{0U};
    bool auto_authorized{false};
    bool nav_allowed{false};
    bool nav_debug_mode{false};
    uint8_t legacy_task_state{0U};
    bool legacy_task_valid{false};
};

/** @brief MC_02 发射控制层导出的健康快照。 */
struct LocalShooterHealth
{
    bool fric_all_online{false};
    bool dial_online{false};
    bool dial_recovering{false};
    bool heat_limiter_blocking{false};
    bool heat_limiter_valid{false};
    float est_heat{0.0f};
    float heat_limit{0.0f};
    uint32_t timestamp{0U};
};

/** @brief MC_02 云台机构与视觉状态快照。 */
struct GimbalHealth
{
    uint8_t pose_state{0U}; // 0=NORMAL, 1=SWITCH/FAULT, 2=TRANSFORM
    bool pose_blocking_fire{false};
    bool vision_locked{false};
};

} // namespace Sentry::Decision
