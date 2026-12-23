/**
 * @file decision_types.hpp
 * @brief 哨兵决策状态枚举、位标志、板间 20 B 桥接载荷与上位机 11 B 纯语义帧定义。
 */

#pragma once

#include <cstddef>
#include <cstdint>

namespace Sentry::Decision
{

/** @brief 比赛阶段纯语义枚举（占 4 bit）。 */
enum class MatchPhase : uint8_t
{
    NOT_STARTED = 0U, /**< 未开始或裁判赛况数据超时。 */
    PREP = 1U,        /**< 赛前准备或裁判系统自检阶段。 */
    COUNTDOWN = 2U,   /**< 开赛前 5 s 倒计时阶段。 */
    OPENING = 3U,     /**< 比赛中开局抢点期。 */
    MIDGAME = 4U,     /**< 比赛中常规拉锯期。 */
    ENDGAME = 5U,     /**< 比赛中残局决胜期。 */
    ENDED = 6U,       /**< 比赛结束或结算阶段。 */
};

/** @brief 机器人生命与生存状态纯语义枚举（占 4 bit）。 */
enum class LifeState : uint8_t
{
    UNKNOWN = 0U,         /**< 裁判核心状态超时或板间断联。 */
    HEALTHY = 1U,         /**< 健康状态，可积极作战。 */
    INJURED = 2U,         /**< 中低血量状态，建议择机补给或保守应对。 */
    CRITICAL = 3U,        /**< 濒死状态，强建议撤退回血。 */
    REVIVE_WEAKENED = 4U, /**< 复活后虚弱状态，需优先前往己方补给区解除。 */
    DEAD = 5U,            /**< 比赛中阵亡（HP == 0），等待复活。 */
    EJECTED = 6U,         /**< 被红牌罚下或判负，本局不再参与。 */
};

/** @brief 底盘机动性能纯语义枚举（占 4 bit）。 */
enum class MobilityPerf : uint8_t
{
    UNKNOWN = 0U,  /**< 裁判状态超时或板间断联。 */
    LOCKED = 1U,   /**< 不可移动（断电、黄牌、多轮离线或未授权自动）。 */
    DEGRADED = 2U, /**< 机动降级（单轮离线、低缓冲能量或低功率上限）。 */
    NORMAL = 3U,   /**< 正常机动能力。 */
    BOOSTED = 4U,  /**< 增强机动能力（高功率上限，预留 RMUC 移动姿态）。 */
};

/** @brief 发射机构火力性能纯语义枚举（占 4 bit；按定稿已移除 PERM_LOCKED）。 */
enum class FirepowerPerf : uint8_t
{
    UNKNOWN = 0U,     /**< 底盘板间链路超时，无法确认规则侧火力许可。 */
    UNAVAILABLE = 1U, /**< 当前不可发射（规则禁火、弹量为 0、机构故障或切换中）。 */
    CONSERVE = 2U,    /**< 弹热资源紧张，建议保守点射或控频。 */
    READY = 3U,       /**< 正常可战火力状态。 */
    OVERDRIVE = 4U,   /**< 高持续火力状态（预留 RMUC 进攻/强化进攻姿态）。 */
};

/** @brief 战场局势优势纯语义枚举（占 4 bit）。 */
enum class SituationState : uint8_t
{
    UNKNOWN = 0U,          /**< 非比赛阶段或无有效局势输入。 */
    AHEAD = 1U,            /**< 己方占优。 */
    EVEN = 2U,             /**< 双方均势胶着。 */
    BEHIND = 3U,           /**< 己方劣势。 */
    CRITICAL_DEFENSE = 4U, /**< 己方严重劣势/危急状态。 */
};

/** @brief 哨兵规则姿态枚举（占 4 bit；RMUL 2027 固定为 UNSUPPORTED）。 */
enum class StanceState : uint8_t
{
    UNSUPPORTED = 0U, /**< 当前赛项不支持姿态切换；预留 1..8 给 RMUC 2027。 */
};

/** @brief life_byte 低 4 位生存并发标志位定义。 */
namespace LifeFlag
{
inline constexpr uint8_t REF_ONLINE = 1U << 0U; /**< bit 0：底盘裁判核心状态在线。 */
inline constexpr uint8_t IN_SUPPLY = 1U << 1U;  /**< bit 1：正处于己方补给区 RFID 内。 */
inline constexpr uint8_t UNDER_FIRE = 1U << 2U; /**< bit 2：近期处于受击或非补给区掉血窗口。 */
inline constexpr uint8_t HEALING = 1U << 3U;    /**< bit 3：处于补给区或近期检测到血量上升。 */
} // namespace LifeFlag

/** @brief 桥接载荷 shooter_ref_flags 位标志定义。 */
namespace ShooterRefFlag
{
inline constexpr uint8_t STATUS_VALID = 1U << 0U;     /**< bit 0：热限、冷却与发射电源状态有效。 */
inline constexpr uint8_t HEAT_VALID = 1U << 1U;       /**< bit 1：17mm 当前热量值有效。 */
inline constexpr uint8_t AMMO_VALID = 1U << 2U;       /**< bit 2：17mm 允许发弹量有效。 */
inline constexpr uint8_t SHOOTER_POWER_ON = 1U << 3U; /**< bit 3：裁判发射机构电源输出开启。 */
inline constexpr uint8_t HEAT_LOCKOUT = 1U << 4U;     /**< bit 4：当前热量已达到或超过上限。 */
inline constexpr uint8_t COOLING_BOOST = 1U << 5U;    /**< bit 5：存在高冷却增益（预留 RMUC）。 */
} // namespace ShooterRefFlag

/** @brief 桥接载荷 chassis_flags 位标志定义。 */
namespace ChassisBridgeFlag
{
inline constexpr uint8_t NAV_ALLOWED = 1U << 0U;     /**< bit 0：底盘允许执行上位机导航速度请求。 */
inline constexpr uint8_t NAV_DEBUG = 1U << 1U;       /**< bit 1：底盘处于无裁判导航联调模式。 */
inline constexpr uint8_t MOB_LOCKED = 1U << 2U;      /**< bit 2：底盘机动性能为 LOCKED。 */
inline constexpr uint8_t MOB_DEGRADED = 1U << 3U;    /**< bit 3：底盘机动性能为 DEGRADED。 */
inline constexpr uint8_t TASK_STATE_SHIFT = 4U;      /**< bits 4..5：兼容旧 A5 12 的任务枚举左移位数。 */
inline constexpr uint8_t TASK_STATE_MASK = 0x03U;    /**< bits 4..5：兼容旧 A5 12 的任务枚举掩码（0..3）。 */
inline constexpr uint8_t TASK_VALID = 1U << 6U;      /**< bit 6：兼容旧 A5 12 的任务状态有效标志。 */
} // namespace ChassisBridgeFlag

/** @brief 上位机 A5 13 行动导向提示位（action_hints）定义。 */
namespace ActionHint
{
inline constexpr uint8_t CHASSIS_LOCKED = 1U << 0U;    /**< bit 0：底盘锁死/断电，建议原地等待。 */
inline constexpr uint8_t CHASSIS_DEGRADED = 1U << 1U;  /**< bit 1：底盘受限，建议降速并关闭小陀螺。 */
inline constexpr uint8_t FIRE_RULE_BLOCKED = 1U << 2U; /**< bit 2：规则禁火（虚弱/阵亡/罚下/断电/无弹）。 */
inline constexpr uint8_t FIRE_RESOURCE_LOW = 1U << 3U; /**< bit 3：弹热资源紧张，建议省打或撤退。 */
inline constexpr uint8_t FIRE_HW_FAULT = 1U << 4U;     /**< bit 4：发射机构硬件故障或云台切换阻塞。 */
inline constexpr uint8_t VISION_LOCKED = 1U << 5U;     /**< bit 5：视觉在线且已锁定目标。 */
inline constexpr uint8_t CHASSIS_LINK_OK = 1U << 6U;   /**< bit 6：底盘到云台的板间链路正常；为 0 须停车。 */
} // namespace ActionHint

/** @brief 受击信息字节 hurt_info 位域定义与默认值。 */
namespace HurtInfo
{
inline constexpr uint8_t ARMOR_ID_MASK = 0x0FU;        /**< [3:0] 受击装甲板 ID 掩码（0..14 有效）。 */
inline constexpr uint8_t ARMOR_ID_NONE = 0x0FU;        /**< [3:0] 无近期受击或已过期哨兵值。 */
inline constexpr uint8_t TYPE_SHIFT = 4U;              /**< [5:4] 受击类型左移位数。 */
inline constexpr uint8_t TYPE_MASK = 0x03U;            /**< [5:4] 受击类型掩码。 */
inline constexpr uint8_t TYPE_NONE = 0U;               /**< 0：无近期受击或已过期。 */
inline constexpr uint8_t TYPE_PROJECTILE = 1U;         /**< 1：装甲板被弹丸攻击（0x0206 reason=0）。 */
inline constexpr uint8_t TYPE_COLLISION = 2U;          /**< 2：装甲板受到撞击（0x0206 reason=5）。 */
inline constexpr uint8_t SEQ_SHIFT = 6U;               /**< [7:6] 事件滚动序号左移位数。 */
inline constexpr uint8_t SEQ_MASK = 0x03U;             /**< [7:6] 事件滚动序号掩码（0..3）。 */
inline constexpr uint8_t DEFAULT_NONE = ARMOR_ID_NONE; /**< 无近期受击或断联时的默认字节值（0x0F）。 */
} // namespace HurtInfo

inline constexpr uint16_t kAmmoInvalid = 0xFFFFU;     /**< 允许发弹量无效哨兵值。 */
inline constexpr uint8_t kHostSemanticHead0 = 0xA5U;  /**< A5 13 帧头第 0 字节。 */
inline constexpr uint8_t kHostSemanticHead1 = 0x13U;  /**< A5 13 帧头第 1 字节。 */
inline constexpr uint16_t kHostSemanticCrcPoly = 0xA001U; /**< A5 13 CRC-16/MODBUS 反射多项式。 */

/**
 * @brief 将受击序号低 2 位、受击类型与装甲板 ID 打包为 hurt_info 字节。
 * @param seq 受击事件滚动序号（自动截取低 2 位写入 [7:6]）。
 * @param type 受击类型 HurtInfo::TYPE_*（写入 [5:4]）。
 * @param armor_id 受击装甲板 ID（0..14；无受击传 HurtInfo::ARMOR_ID_NONE，写入 [3:0]）。
 * @return 打包后的 hurt_info 单字节值。
 */
constexpr uint8_t PackHurtInfo(uint8_t seq, uint8_t type, uint8_t armor_id)
{
    return static_cast<uint8_t>(((seq & HurtInfo::SEQ_MASK) << HurtInfo::SEQ_SHIFT) |
                                ((type & HurtInfo::TYPE_MASK) << HurtInfo::TYPE_SHIFT) |
                                (armor_id & HurtInfo::ARMOR_ID_MASK));
}

/**
 * @brief 从 hurt_info 字节提取受击装甲板 ID。
 * @param hurt_info 待解包的受击信息字节。
 * @return 装甲板 ID（0..14），无近期受击时返回 HurtInfo::ARMOR_ID_NONE（0x0F）。
 */
constexpr uint8_t HurtInfoArmorId(uint8_t hurt_info)
{
    return static_cast<uint8_t>(hurt_info & HurtInfo::ARMOR_ID_MASK);
}

/**
 * @brief 从 hurt_info 字节提取受击类型。
 * @param hurt_info 待解包的受击信息字节。
 * @return 受击类型（0=无，1=弹丸击打，2=撞击）。
 */
constexpr uint8_t HurtInfoType(uint8_t hurt_info)
{
    return static_cast<uint8_t>((hurt_info >> HurtInfo::TYPE_SHIFT) & HurtInfo::TYPE_MASK);
}

/**
 * @brief 从 hurt_info 字节提取事件滚动序号低 2 位。
 * @param hurt_info 待解包的受击信息字节。
 * @return 滚动序号（0..3）。
 */
constexpr uint8_t HurtInfoSeq(uint8_t hurt_info)
{
    return static_cast<uint8_t>((hurt_info >> HurtInfo::SEQ_SHIFT) & HurtInfo::SEQ_MASK);
}

/**
 * @brief 将两个 4 bit 数值打包为一个字节。
 * @param hi 放入高 4 位 [7:4] 的数值（仅保留低 4 bit）。
 * @param lo 放入低 4 位 [3:0] 的数值（仅保留低 4 bit）。
 * @return 打包后的单字节值。
 */
constexpr uint8_t PackNibbles(uint8_t hi, uint8_t lo)
{
    return static_cast<uint8_t>(((hi & 0x0FU) << 4U) | (lo & 0x0FU));
}

/**
 * @brief 提取字节的高 4 位。
 * @param byte 待拆分的单字节值。
 * @return 高 4 位数值（范围 0..15）。
 */
constexpr uint8_t HighNibble(uint8_t byte) { return static_cast<uint8_t>((byte >> 4U) & 0x0FU); }

/**
 * @brief 提取字节的低 4 位。
 * @param byte 待拆分的单字节值。
 * @return 低 4 位数值（范围 0..15）。
 */
constexpr uint8_t LowNibble(uint8_t byte) { return static_cast<uint8_t>(byte & 0x0FU); }

#pragma pack(push, 1)
/**
 * @brief 底盘 -> 云台 20 B 紧凑桥接载荷（A5 32 载荷）。
 *
 * 替代原 48 B RefereeData + 8 B TaskStatus；既携带底盘翻译后的纯语义摘要，
 * 也仅携带云台 1 kHz 发射控制必需的热量与允许发弹量原值（不上发上位机）。
 */
struct ChassisDecisionBridge
{
    uint16_t heat_17mm{0U};           /**< 17mm 枪口当前热量原值，仅用于云台限热与火力评估。 */
    uint16_t heat_limit{0U};          /**< 17mm 枪口热量上限原值。 */
    uint16_t cooling_rate{0U};        /**< 17mm 枪口冷却速率原值（每秒冷却值）。 */
    uint16_t ammo_17mm{kAmmoInvalid}; /**< 17mm 允许发弹量原值；kAmmoInvalid 表示无效。 */
    uint8_t shooter_ref_flags{0U};    /**< 发射相关裁判标志位（见 ShooterRefFlag）。 */
    uint8_t match_and_situation{0U};  /**< [7:4] MatchPhase | [3:0] SituationState。 */
    uint8_t life_byte{0U};            /**< [7:4] LifeState  | [3:0] LifeFlag。 */
    uint8_t mobility_and_stance{0U};  /**< [7:4] MobilityPerf | [3:0] StanceState。 */
    uint8_t chassis_flags{0U};        /**< 底盘导航许可、机动摘要及兼容旧任务位（见 ChassisBridgeFlag）。 */
    uint8_t zone_hint{0U};                     /**< [7:6] 逆风档 | [5:4] 己方占区数 | [3:2] 动作提示 | [1:0] 人数态势。 */
    uint8_t hurt_info{HurtInfo::DEFAULT_NONE}; /**< [7:6] 受击序号低2位 | [5:4] 受击类型 | [3:0] 装甲板ID(0xF=无)。 */
    uint8_t hurt_seq{0U};                      /**< 有效受击事件滚动序号低 8 位（每发生一次受击自增 1）。 */
    uint32_t timestamp{0U};                    /**< 底盘生成本快照的毫秒时间戳（非 0 表示有效）。 */

    /** @brief 解包比赛阶段枚举。 @return 当前 MatchPhase。 */
    MatchPhase match_phase() const { return static_cast<MatchPhase>(HighNibble(match_and_situation)); }
    /** @brief 解包战场局势枚举。 @return 当前 SituationState。 */
    SituationState situation_state() const { return static_cast<SituationState>(LowNibble(match_and_situation)); }
    /** @brief 解包生命状态枚举。 @return 当前 LifeState。 */
    LifeState life_state() const { return static_cast<LifeState>(HighNibble(life_byte)); }
    /** @brief 解包生存并发标志位。 @return LifeFlag 掩码（低 4 位）。 */
    uint8_t life_flags() const { return LowNibble(life_byte); }
    /** @brief 解包机动性能枚举。 @return 当前 MobilityPerf。 */
    MobilityPerf mobility_perf() const { return static_cast<MobilityPerf>(HighNibble(mobility_and_stance)); }
    /** @brief 解包哨兵姿态枚举。 @return 当前 StanceState。 */
    StanceState stance_state() const { return static_cast<StanceState>(LowNibble(mobility_and_stance)); }

    /**
     * @brief 判断 chassis_flags 中指定标志位是否置位。
     * @param flag 待检查的 ChassisBridgeFlag 位掩码。
     * @return 若所有指定位均为 1（任意匹配非零），则返回 true。
     */
    bool has_flag(uint8_t flag) const { return (chassis_flags & flag) != 0U; }

    /**
     * @brief 判断 shooter_ref_flags 中指定标志位是否置位。
     * @param flag 待检查的 ShooterRefFlag 位掩码。
     * @return 若匹配非零则返回 true。
     */
    bool has_shooter_flag(uint8_t flag) const { return (shooter_ref_flags & flag) != 0U; }

    /**
     * @brief 提取兼容旧 A5 12 的任务状态枚举值（0..3）。
     * @return 解包后的 TaskState 整数值。
     */
    uint8_t legacy_task_state() const
    {
        return static_cast<uint8_t>((chassis_flags >> ChassisBridgeFlag::TASK_STATE_SHIFT) &
                                    ChassisBridgeFlag::TASK_STATE_MASK);
    }
};

/**
 * @brief 云台 -> 上位机 11 B 纯语义状态帧（A5 13）。
 *
 * 帧内不包含任何原始裁判数值，供上位机行为树黑板直接消费。
 */
struct HostSemanticFrame
{
    uint8_t header[2]{kHostSemanticHead0, kHostSemanticHead1}; /**< 固定帧头 {0xA5, 0x13}。 */
    uint8_t match_and_situation{0U};           /**< [7:4] MatchPhase | [3:0] SituationState。 */
    uint8_t life_byte{0U};                     /**< [7:4] LifeState  | [3:0] LifeFlag。 */
    uint8_t perf_byte{0U};                     /**< [7:4] MobilityPerf | [3:0] FirepowerPerf。 */
    uint8_t pose_and_stance{0U};               /**< [7:4] StanceState | bit3 nav_debug | bit2 nav_allowed | [1:0] pose_state。 */
    uint8_t action_hints{0U};                  /**< 行动导向提示位（见 ActionHint）。 */
    uint8_t zone_hint{0U};                     /**< [7:6] 逆风档 | [5:4] 己方占区数 | [3:2] 动作提示 | [1:0] 人数态势。 */
    uint8_t hurt_info{HurtInfo::DEFAULT_NONE}; /**< [7:6] 受击序号低2位 | [5:4] 受击类型 | [3:0] 装甲板ID(0xF=无)。 */
    uint16_t crc16{0U};                        /**< CRC-16/MODBUS 校验码（覆盖偏移 0..8，小端序）。 */
};
#pragma pack(pop)

static_assert(sizeof(ChassisDecisionBridge) == 20U, "ChassisDecisionBridge must be 20 bytes");
static_assert(offsetof(ChassisDecisionBridge, hurt_info) == 14U,
              "ChassisDecisionBridge hurt_info must be at offset 14");
static_assert(offsetof(ChassisDecisionBridge, hurt_seq) == 15U,
              "ChassisDecisionBridge hurt_seq must be at offset 15");
static_assert(offsetof(ChassisDecisionBridge, timestamp) == 16U,
              "ChassisDecisionBridge timestamp must be at offset 16");
static_assert(sizeof(HostSemanticFrame) == 11U, "HostSemanticFrame must be 11 bytes");
static_assert(offsetof(HostSemanticFrame, hurt_info) == 8U,
              "HostSemanticFrame hurt_info must be at offset 8");
static_assert(offsetof(HostSemanticFrame, crc16) == 9U,
              "HostSemanticFrame crc16 must be at offset 9");

/** @brief 云台端发射机构消费的允许发弹量快照（由 A5 32 透明回填发布）。 */
struct LocalShooterAmmo
{
    uint16_t ammo_17mm{kAmmoInvalid}; /**< 17mm 允许发弹量，单位 发；kAmmoInvalid 表示无效。 */
    bool valid{false};                /**< 允许发弹量字段是否有效。 */
    uint32_t timestamp{0U};           /**< 转换后的云台本地毫秒时间戳。 */
};

/** @brief 底盘控制层导出的健康与授权快照，供 ChassisDecisionEvaluator 消费。 */
struct ChassisHealthSnapshot
{
    uint8_t offline_wheel_count{0U}; /**< 当前处于硬离线状态的轮电机数量（0..4）。 */
    bool auto_authorized{false};     /**< 遥控器是否处于允许自动导航的授权状态且底盘初始化完成。 */
    bool nav_allowed{false};         /**< 底盘当前是否允许执行上位机 A5 02 速度指令。 */
    bool nav_debug_mode{false};      /**< 底盘是否启用无裁判导航调试模式。 */
    uint8_t legacy_task_state{0U};   /**< 兼容旧 A5 12 的任务状态枚举值（0..3）。 */
    bool legacy_task_valid{false};   /**< 兼容旧 A5 12 的任务状态是否有效。 */
};

/** @brief MC_02 发射控制层导出的健康快照，供 GimbalDecisionAggregator 融合。 */
struct LocalShooterHealth
{
    bool fric_all_online{false};       /**< 三个摩擦轮电机是否全部在线。 */
    bool dial_online{false};           /**< 拨盘电机是否在线且位置反馈有效。 */
    bool dial_recovering{false};       /**< 拨盘是否处于堵转反转恢复流程中。 */
    bool heat_limiter_blocking{false}; /**< 本地热量限频器当前是否已禁止击发。 */
    bool heat_limiter_valid{false};    /**< 本地热量限频器估算值是否有效。 */
    float est_heat{0.0f};              /**< 本地估算/采用的当前热量值（无裁判热量时回退使用）。 */
    float heat_limit{0.0f};            /**< 本地热量限频器采用的热量上限。 */
    uint32_t timestamp{0U};            /**< 发布本快照的云台本地毫秒时间戳。 */
};

/** @brief MC_02 云台机构与视觉跟踪状态快照。 */
struct GimbalHealth
{
    uint8_t pose_state{0U};         /**< 机构姿态上报值：0=NORMAL，1=切换/故障，2=TRANSFORM。 */
    bool pose_blocking_fire{false}; /**< 机构当前是否处于切换或故障态从而阻塞发射。 */
    bool vision_locked{false};      /**< 视觉下行是否在线且处于有效目标锁定状态。 */
};

} // namespace Sentry::Decision
