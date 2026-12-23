/**
 * @file state_evaluator.cpp
 * @brief 底盘侧语义状态翻译器与云台侧纯语义聚合器实现。
 */

#include "state_evaluator.hpp"
#include <cmath>

namespace Sentry::Decision
{

namespace
{
/**
 * @brief 计算当前生命值占最大生命值的整数百分比（0..100）。
 * @param hp 当前生命值。
 * @param max_hp 最大生命值；为 0 时直接返回 0 防止除零。
 * @return 钳位到 [0, 100] 的生命值百分比。
 */
uint8_t ComputeHpPct(uint16_t hp, uint16_t max_hp)
{
    if (max_hp == 0U)
        return 0U;
    const uint32_t pct = (static_cast<uint32_t>(hp) * 100U) / static_cast<uint32_t>(max_hp);
    return static_cast<uint8_t>(pct > 100U ? 100U : pct);
}

/**
 * @brief 计算枪口剩余热量占热量上限的百分比。
 * @param heat 当前枪口热量。
 * @param limit 枪口热量上限，必须为正有限数。
 * @param margin_pct_out 输出参数，写入钳位到 [0, 100] 的剩余热量百分比。
 * @return 输入合法并成功计算出结果时返回 true，否则返回 false。
 */
bool ComputeHeatMarginPct(float heat, float limit, float &margin_pct_out)
{
    if (!std::isfinite(heat) || !std::isfinite(limit) || limit <= 0.0f)
        return false;
    const float margin = limit - heat;
    float pct = (margin * 100.0f) / limit;
    if (pct < 0.0f)
        pct = 0.0f;
    if (pct > 100.0f)
        pct = 100.0f;
    margin_pct_out = pct;
    return true;
}
} // namespace

uint16_t ComputeModbusCrc16(const uint8_t *data, size_t size)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0; i < size; ++i)
    {
        crc ^= static_cast<uint16_t>(data[i]);
        for (int b = 0; b < 8; ++b)
            crc = (crc & 1U) ? static_cast<uint16_t>((crc >> 1U) ^ kHostSemanticCrcPoly)
                             : static_cast<uint16_t>(crc >> 1U);
    }
    return crc;
}

void FinalizeHostSemanticFrame(HostSemanticFrame &frame)
{
    frame.header[0] = kHostSemanticHead0;
    frame.header[1] = kHostSemanticHead1;
    frame.crc16 = ComputeModbusCrc16(reinterpret_cast<const uint8_t *>(&frame),
                                     offsetof(HostSemanticFrame, crc16));
}

/**
 * @brief 判断给定阶段是否处于正式比赛进行中。
 * @param phase 待检查的比赛阶段枚举。
 * @return 若处于 OPENING、MIDGAME 或 ENDGAME，则返回 true。
 */
bool ChassisDecisionEvaluator::IsPlaying(MatchPhase phase)
{
    return phase == MatchPhase::OPENING || phase == MatchPhase::MIDGAME ||
           phase == MatchPhase::ENDGAME;
}

void ChassisDecisionEvaluator::Reset()
{
    life_state_ = LifeState::UNKNOWN;
    mob_state_ = MobilityPerf::UNKNOWN;
    sit_state_ = SituationState::UNKNOWN;
    ejected_latched_ = false;
    weak_latched_ = false;
    weak_enter_ms_ = 0U;
    shooter_on_since_ms_ = 0U;
    prev_hp_ = 0U;
    prev_hp_valid_ = false;
    last_hp_drop_ms_ = 0U;
    last_hp_rise_ms_ = 0U;
    buffer_low_latched_ = false;
}

/**
 * @brief 根据赛况信息更新比赛阶段状态机。
 * @param now_ms 当前底盘本地毫秒时间戳。
 * @param ref 裁判领域模型快照。
 * @return 判定后的比赛阶段 MatchPhase。
 */
MatchPhase ChassisDecisionEvaluator::UpdateMatchPhase(uint32_t now_ms,
                                                      const RefereeCanonical &ref) const
{
    if (!TimestampFresh(now_ms, ref.match.timestamp, cfg_.match_timeout_ms))
        return MatchPhase::NOT_STARTED;

    switch (ref.match.game_progress)
    {
    case 0U:
        return MatchPhase::NOT_STARTED;
    case 1U:
    case 2U:
        return MatchPhase::PREP;
    case 3U:
        return MatchPhase::COUNTDOWN;
    case 4U:
        if (ref.match.stage_remain_s != 0xFFFFU)
        {
            if (ref.match.stage_remain_s <= cfg_.endgame_remain_s)
                return MatchPhase::ENDGAME;
            if (cfg_.rmul_match_total_s >= ref.match.stage_remain_s &&
                (cfg_.rmul_match_total_s - ref.match.stage_remain_s) < cfg_.opening_elapsed_s)
                return MatchPhase::OPENING;
        }
        return MatchPhase::MIDGAME;
    case 5U:
        return MatchPhase::ENDED;
    default:
        return MatchPhase::NOT_STARTED;
    }
}

/**
 * @brief 更新生命状态机（含红牌锁存、阵亡判定、极简 3 条件复活虚弱锁存与血量滞回）。
 * @param now_ms 当前底盘本地毫秒时间戳。
 * @param ref 裁判领域模型快照。
 * @param phase 当前已判定出的比赛阶段。
 * @param life_flags 输出参数，写入 4 bit LifeFlag 生存并发标志位。
 * @return 判定后的生命状态 LifeState。
 */
LifeState ChassisDecisionEvaluator::UpdateLifeState(uint32_t now_ms, const RefereeCanonical &ref,
                                                    MatchPhase phase, uint8_t &life_flags)
{
    life_flags = 0U;

    const bool vitals_fresh =
        TimestampFresh(now_ms, ref.vitals.timestamp, cfg_.vitals_timeout_ms) &&
        ref.vitals.max_hp > 0U;
    const bool rfid_fresh =
        ref.rfid.valid && TimestampFresh(now_ms, ref.rfid.timestamp, cfg_.rfid_timeout_ms);
    const bool in_supply = rfid_fresh && ref.rfid.in_ally_supply;

    // 赛前或新局阶段清除跨局锁存。
    if (phase == MatchPhase::NOT_STARTED || phase == MatchPhase::PREP)
    {
        ejected_latched_ = false;
        weak_latched_ = false;
        shooter_on_since_ms_ = 0U;
    }
    if (ref.events.red_card_ejected)
        ejected_latched_ = true;

    if (!vitals_fresh)
    {
        if (in_supply)
            life_flags |= LifeFlag::IN_SUPPLY;
        prev_hp_valid_ = false;
        shooter_on_since_ms_ = 0U;
        if (ejected_latched_)
            return LifeState::EJECTED;
        return LifeState::UNKNOWN;
    }

    life_flags |= LifeFlag::REF_ONLINE;
    if (in_supply)
        life_flags |= LifeFlag::IN_SUPPLY;

    const uint16_t hp = ref.vitals.hp;
    const uint8_t hp_pct = ComputeHpPct(hp, ref.vitals.max_hp);
    const bool playing = IsPlaying(phase);

    if (prev_hp_valid_)
    {
        if (hp < prev_hp_ && !in_supply)
            last_hp_drop_ms_ = now_ms != 0U ? now_ms : UINT32_MAX;
        else if (hp > prev_hp_)
            last_hp_rise_ms_ = now_ms != 0U ? now_ms : UINT32_MAX;
    }

    const bool hurt_recent = TimestampFresh(now_ms, ref.events.last_hurt_ts, cfg_.under_fire_hold_ms);
    const bool drop_recent = TimestampFresh(now_ms, last_hp_drop_ms_, cfg_.under_fire_hold_ms);
    if (hurt_recent || drop_recent)
        life_flags |= LifeFlag::UNDER_FIRE;

    const bool rise_recent = TimestampFresh(now_ms, last_hp_rise_ms_, cfg_.healing_detect_window_ms);
    if (in_supply || rise_recent)
        life_flags |= LifeFlag::HEALING;

    const bool revived_edge = prev_hp_valid_ && prev_hp_ == 0U && hp > 0U;
    prev_hp_ = hp;
    prev_hp_valid_ = true;

    if (ejected_latched_)
    {
        weak_latched_ = false;
        shooter_on_since_ms_ = 0U;
        return LifeState::EJECTED;
    }

    // 阵亡判定严格使用绝对血量 hp == 0，避免整型百分比除法误判。
    if (hp == 0U && playing)
    {
        weak_latched_ = false;
        shooter_on_since_ms_ = 0U;
        return LifeState::DEAD;
    }

    // 极简 3 条件 REVIVE_WEAKENED 锁存。
    if (!playing)
    {
        weak_latched_ = false;
        shooter_on_since_ms_ = 0U;
    }
    else if (revived_edge && (hp_pct <= cfg_.revive_weak_hp_max_pct || !ref.vitals.power_shooter_on))
    {
        weak_latched_ = true;
        weak_enter_ms_ = now_ms;
        shooter_on_since_ms_ = 0U;
    }

    if (weak_latched_)
    {
        bool shooter_on_confirmed = false;
        if (ref.vitals.power_shooter_on)
        {
            if (shooter_on_since_ms_ == 0U)
                shooter_on_since_ms_ = now_ms != 0U ? now_ms : UINT32_MAX;
            else if ((now_ms - shooter_on_since_ms_) >= cfg_.revive_shooter_on_confirm_ms)
                shooter_on_confirmed = true;
        }
        else
        {
            shooter_on_since_ms_ = 0U;
        }

        const bool timed_out = (now_ms - weak_enter_ms_) >= cfg_.revive_weak_timeout_ms;
        if (in_supply || shooter_on_confirmed || timed_out)
        {
            weak_latched_ = false;
            shooter_on_since_ms_ = 0U;
        }
        else
        {
            return LifeState::REVIVE_WEAKENED;
        }
    }

    // 相邻存活血量区间采用双阈值滞回判定。
    if (life_state_ == LifeState::CRITICAL)
    {
        if (hp_pct >= cfg_.hp_healthy_recover_pct)
            return LifeState::HEALTHY;
        if (hp_pct >= cfg_.hp_injured_recover_pct)
            return LifeState::INJURED;
        return LifeState::CRITICAL;
    }
    if (hp_pct <= cfg_.hp_critical_enter_pct)
        return LifeState::CRITICAL;

    if (life_state_ == LifeState::INJURED)
    {
        if (hp_pct >= cfg_.hp_healthy_recover_pct)
            return LifeState::HEALTHY;
        return LifeState::INJURED;
    }
    if (life_state_ == LifeState::HEALTHY)
    {
        if (hp_pct < cfg_.hp_injured_enter_pct)
            return LifeState::INJURED;
        return LifeState::HEALTHY;
    }

    // 冷启动或刚从 UNKNOWN/DEAD/REVIVE_WEAKENED 退出时按进入线落档。
    if (hp_pct >= cfg_.hp_injured_enter_pct)
        return LifeState::HEALTHY;
    return LifeState::INJURED;
}

/**
 * @brief 结合底盘供电、黄牌窗口、轮离线数、缓冲能量与功率上限评估机动性能。
 * @param now_ms 当前底盘本地毫秒时间戳。
 * @param ref 裁判领域模型快照。
 * @param chassis 底盘健康与自动授权快照。
 * @return 判定后的机动性能 MobilityPerf。
 */
MobilityPerf ChassisDecisionEvaluator::UpdateMobilityPerf(uint32_t now_ms,
                                                          const RefereeCanonical &ref,
                                                          const ChassisHealthSnapshot &chassis)
{
    const bool vitals_fresh =
        TimestampFresh(now_ms, ref.vitals.timestamp, cfg_.vitals_timeout_ms);
    if (!vitals_fresh)
    {
        buffer_low_latched_ = false;
        return MobilityPerf::UNKNOWN;
    }

    const bool yellow_card_active =
        TimestampFresh(now_ms, ref.events.yellow_card_ts, cfg_.yellow_card_hold_ms);

    if (!ref.vitals.power_chassis_on || yellow_card_active ||
        chassis.offline_wheel_count >= 2U || !chassis.auto_authorized)
    {
        return MobilityPerf::LOCKED;
    }

    const bool power_heat_fresh =
        TimestampFresh(now_ms, ref.power_heat.timestamp, cfg_.power_heat_timeout_ms);
    if (power_heat_fresh)
    {
        if (ref.power_heat.buffer_energy_j < cfg_.buffer_low_enter_j)
            buffer_low_latched_ = true;
        else if (ref.power_heat.buffer_energy_j >= cfg_.buffer_low_recover_j)
            buffer_low_latched_ = false;
    }
    else
    {
        buffer_low_latched_ = false;
    }

    if (chassis.offline_wheel_count == 1U || buffer_low_latched_ ||
        ref.vitals.chassis_power_limit_w <= cfg_.power_degraded_max_w)
    {
        return MobilityPerf::DEGRADED;
    }

    if (ref.vitals.chassis_power_limit_w >= cfg_.power_boosted_min_w)
        return MobilityPerf::BOOSTED;

    return MobilityPerf::NORMAL;
}

/**
 * @brief 评估战场局势优势并编码 zone_hint 字节。
 * @param now_ms 当前底盘本地毫秒时间戳。
 * @param ref 裁判领域模型快照。
 * @param phase 当前已判定出的比赛阶段。
 * @param zone_hint 输出参数，写入编码后的控制区与存活态势提示字节。
 * @return 判定后的局势状态 SituationState。
 */
SituationState ChassisDecisionEvaluator::UpdateSituation(uint32_t now_ms,
                                                         const RefereeCanonical &ref,
                                                         MatchPhase phase, uint8_t &zone_hint)
{
    zone_hint = 0U;
    if (!IsPlaying(phase) ||
        !TimestampFresh(now_ms, ref.situation.timestamp, cfg_.match_timeout_ms))
    {
        return SituationState::UNKNOWN;
    }

    SituationState state = SituationState::UNKNOWN;
    uint8_t comeback_tier = 0U;
    if (ref.situation.ctrl_deg_valid)
    {
        const int32_t diff = static_cast<int32_t>(ref.situation.ally_ctrl_deg) -
                             static_cast<int32_t>(ref.situation.enemy_ctrl_deg);
        if (diff <= -400)
            comeback_tier = 2U;
        else if (diff <= -200)
            comeback_tier = 1U;

        if (diff <= cfg_.ctrl_diff_critical)
            state = SituationState::CRITICAL_DEFENSE;
        else if (diff <= cfg_.ctrl_diff_behind)
            state = SituationState::BEHIND;
        else if (diff >= cfg_.ctrl_diff_ahead)
            state = SituationState::AHEAD;
        else
            state = SituationState::EVEN;
    }
    else if (ref.situation.hp_summary_valid && ref.situation.enemy_total_hp > 0U)
    {
        const uint32_t ratio_pct = (static_cast<uint32_t>(ref.situation.ally_total_hp) * 100U) /
                                   static_cast<uint32_t>(ref.situation.enemy_total_hp);
        if (ratio_pct < cfg_.hp_ratio_behind_pct)
            state = SituationState::BEHIND;
        else if (ratio_pct >= cfg_.hp_ratio_ahead_pct)
            state = SituationState::AHEAD;
        else
            state = SituationState::EVEN;
    }

    const uint8_t ally_zone_cnt =
        ref.situation.zones_valid ? static_cast<uint8_t>(ref.situation.ally_zone_count & 0x03U)
                                  : 0U;

    uint8_t zone_action = 0U;
    if (state == SituationState::CRITICAL_DEFENSE)
        zone_action = 3U;
    else if (state == SituationState::AHEAD && ref.situation.zones_valid && ally_zone_cnt >= 2U)
        zone_action = 2U;
    else if (phase == MatchPhase::OPENING ||
             (state == SituationState::BEHIND && (!ref.situation.zones_valid || ally_zone_cnt < 2U)))
        zone_action = 1U;

    uint8_t manpower = 0U;
    if (ref.situation.hp_summary_valid)
    {
        if (ref.situation.ally_alive_cnt > ref.situation.enemy_alive_cnt)
            manpower = 1U;
        else if (ref.situation.ally_alive_cnt == ref.situation.enemy_alive_cnt)
            manpower = 2U;
        else
            manpower = 3U;
    }

    zone_hint = static_cast<uint8_t>(((comeback_tier & 0x03U) << 6U) |
                                     ((ally_zone_cnt & 0x03U) << 4U) |
                                     ((zone_action & 0x03U) << 2U) | (manpower & 0x03U));
    return state;
}

ChassisDecisionBridge ChassisDecisionEvaluator::Update(uint32_t now_ms,
                                                       const RefereeCanonical &ref,
                                                       const ChassisHealthSnapshot &chassis)
{
    ChassisDecisionBridge bridge{};
    const MatchPhase phase = UpdateMatchPhase(now_ms, ref);
    uint8_t life_flags = 0U;
    life_state_ = UpdateLifeState(now_ms, ref, phase, life_flags);
    mob_state_ = UpdateMobilityPerf(now_ms, ref, chassis);
    uint8_t zone_hint = 0U;
    sit_state_ = UpdateSituation(now_ms, ref, phase, zone_hint);

    const bool vitals_fresh =
        TimestampFresh(now_ms, ref.vitals.timestamp, cfg_.vitals_timeout_ms);
    const bool power_heat_fresh =
        TimestampFresh(now_ms, ref.power_heat.timestamp, cfg_.power_heat_timeout_ms);
    const bool ammo_fresh =
        ref.ammo.valid && TimestampFresh(now_ms, ref.ammo.timestamp, cfg_.ammo_timeout_ms);

    bridge.heat_17mm = power_heat_fresh ? ref.power_heat.heat_17mm : 0U;
    bridge.heat_limit = vitals_fresh ? ref.shooter_limits.heat_limit_17mm : 0U;
    bridge.cooling_rate = vitals_fresh ? ref.shooter_limits.cooling_rate_17mm : 0U;
    bridge.ammo_17mm = ammo_fresh ? ref.ammo.ammo_17mm : kAmmoInvalid;

    uint8_t sflags = 0U;
    if (vitals_fresh)
    {
        sflags |= ShooterRefFlag::STATUS_VALID;
        if (ref.vitals.power_shooter_on)
            sflags |= ShooterRefFlag::SHOOTER_POWER_ON;
    }
    if (power_heat_fresh)
    {
        sflags |= ShooterRefFlag::HEAT_VALID;
        if (vitals_fresh && ref.shooter_limits.heat_limit_17mm > 0U &&
            ref.power_heat.heat_17mm >= ref.shooter_limits.heat_limit_17mm)
        {
            sflags |= ShooterRefFlag::HEAT_LOCKOUT;
        }
    }
    if (ammo_fresh)
        sflags |= ShooterRefFlag::AMMO_VALID;
    bridge.shooter_ref_flags = sflags;

    bridge.match_and_situation =
        PackNibbles(static_cast<uint8_t>(phase), static_cast<uint8_t>(sit_state_));
    bridge.life_byte = PackNibbles(static_cast<uint8_t>(life_state_), life_flags);
    bridge.mobility_and_stance =
        PackNibbles(static_cast<uint8_t>(mob_state_), static_cast<uint8_t>(StanceState::UNSUPPORTED));

    uint8_t cflags = 0U;
    if (chassis.nav_allowed)
        cflags |= ChassisBridgeFlag::NAV_ALLOWED;
    if (chassis.nav_debug_mode)
        cflags |= ChassisBridgeFlag::NAV_DEBUG;
    if (mob_state_ == MobilityPerf::LOCKED)
        cflags |= ChassisBridgeFlag::MOB_LOCKED;
    if (mob_state_ == MobilityPerf::DEGRADED)
        cflags |= ChassisBridgeFlag::MOB_DEGRADED;
    if (chassis.legacy_task_valid)
    {
        cflags |= ChassisBridgeFlag::TASK_VALID;
        cflags |= static_cast<uint8_t>((chassis.legacy_task_state & ChassisBridgeFlag::TASK_STATE_MASK)
                                       << ChassisBridgeFlag::TASK_STATE_SHIFT);
    }
    bridge.chassis_flags = cflags;
    bridge.zone_hint = zone_hint;

    const bool hurt_event_fresh =
        TimestampFresh(now_ms, ref.events.last_hurt_ts, cfg_.under_fire_hold_ms);
    if (hurt_event_fresh && ref.events.last_hurt_armor_id < HurtInfo::ARMOR_ID_NONE &&
        (ref.events.last_hurt_reason == 0U || ref.events.last_hurt_reason == 5U))
    {
        const uint8_t hurt_type = (ref.events.last_hurt_reason == 0U) ? HurtInfo::TYPE_PROJECTILE
                                                                      : HurtInfo::TYPE_COLLISION;
        bridge.hurt_info = PackHurtInfo(static_cast<uint8_t>(ref.events.last_hurt_seq), hurt_type,
                                        ref.events.last_hurt_armor_id);
    }
    else
    {
        bridge.hurt_info = HurtInfo::DEFAULT_NONE;
    }
    bridge.hurt_seq = static_cast<uint8_t>(ref.events.last_hurt_seq & 0xFFU);
    bridge.timestamp = now_ms != 0U ? now_ms : UINT32_MAX;
    return bridge;
}

void GimbalDecisionAggregator::Reset()
{
    fire_state_ = FirepowerPerf::UNKNOWN;
    heat_conserve_latched_ = false;
    ammo_conserve_latched_ = false;
}

/**
 * @brief 融合规则侧发射许可、热量/弹量滞回与云台硬件健康，计算火力性能与行动提示位。
 * @param chassis_link_ok 底盘到云台的板间链路当前是否在线新鲜。
 * @param bridge 最近收到的底盘 20 B 桥接载荷。
 * @param shooter 本地发射机构健康快照。
 * @param gimbal 本地云台机构与视觉锁定快照。
 * @param action_hints 输出参数，写入 8 bit ActionHint 行动导向位掩码。
 * @return 判定后的火力性能 FirepowerPerf。
 */
FirepowerPerf GimbalDecisionAggregator::UpdateFirepower(bool chassis_link_ok,
                                                        const ChassisDecisionBridge &bridge,
                                                        const LocalShooterHealth &shooter,
                                                        const GimbalHealth &gimbal,
                                                        uint8_t &action_hints)
{
    action_hints = 0U;
    if (gimbal.vision_locked)
        action_hints |= ActionHint::VISION_LOCKED;

    if (!chassis_link_ok)
    {
        heat_conserve_latched_ = false;
        ammo_conserve_latched_ = false;
        return FirepowerPerf::UNKNOWN;
    }

    action_hints |= ActionHint::CHASSIS_LINK_OK;
    if (bridge.has_flag(ChassisBridgeFlag::MOB_LOCKED))
        action_hints |= ActionHint::CHASSIS_LOCKED;
    if (bridge.has_flag(ChassisBridgeFlag::MOB_DEGRADED))
        action_hints |= ActionHint::CHASSIS_DEGRADED;

    const LifeState life = bridge.life_state();
    const bool rule_life_block = (life == LifeState::REVIVE_WEAKENED || life == LifeState::DEAD ||
                                  life == LifeState::EJECTED);
    const bool status_valid = bridge.has_shooter_flag(ShooterRefFlag::STATUS_VALID);
    const bool shooter_pwr_off =
        status_valid && !bridge.has_shooter_flag(ShooterRefFlag::SHOOTER_POWER_ON);
    const bool ammo_valid = bridge.has_shooter_flag(ShooterRefFlag::AMMO_VALID) &&
                            bridge.ammo_17mm != kAmmoInvalid;
    const bool ammo_empty = ammo_valid && bridge.ammo_17mm == 0U;
    const bool rule_blocked = rule_life_block || shooter_pwr_off || ammo_empty;

    const bool hw_blocked = !shooter.fric_all_online || !shooter.dial_online ||
                            shooter.dial_recovering || gimbal.pose_blocking_fire;

    if (rule_blocked || hw_blocked)
    {
        if (rule_blocked)
            action_hints |= ActionHint::FIRE_RULE_BLOCKED;
        if (hw_blocked)
            action_hints |= ActionHint::FIRE_HW_FAULT;
        return FirepowerPerf::UNAVAILABLE;
    }

    // 热量余量滞回：优先采用裁判热量，缺失时回退至本地热量限频器估算值。
    float heat_margin_pct = 100.0f;
    bool have_heat_pct = false;
    if (bridge.has_shooter_flag(ShooterRefFlag::HEAT_VALID) && bridge.heat_limit > 0U)
    {
        have_heat_pct = ComputeHeatMarginPct(static_cast<float>(bridge.heat_17mm),
                                             static_cast<float>(bridge.heat_limit),
                                             heat_margin_pct);
    }
    else if (shooter.heat_limiter_valid && shooter.heat_limit > 0.0f)
    {
        have_heat_pct = ComputeHeatMarginPct(shooter.est_heat, shooter.heat_limit, heat_margin_pct);
    }

    if (have_heat_pct)
    {
        if (heat_margin_pct < static_cast<float>(cfg_.heat_conserve_enter_pct))
            heat_conserve_latched_ = true;
        else if (heat_margin_pct >= static_cast<float>(cfg_.heat_ready_recover_pct))
            heat_conserve_latched_ = false;
    }
    else
    {
        heat_conserve_latched_ = false;
    }

    if (ammo_valid)
    {
        if (bridge.ammo_17mm <= cfg_.ammo_low_enter_cnt)
            ammo_conserve_latched_ = true;
        else if (bridge.ammo_17mm > cfg_.ammo_ready_recover_cnt)
            ammo_conserve_latched_ = false;
    }
    else
    {
        ammo_conserve_latched_ = false;
    }

    if (heat_conserve_latched_ || shooter.heat_limiter_blocking || ammo_conserve_latched_)
    {
        action_hints |= ActionHint::FIRE_RESOURCE_LOW;
        return FirepowerPerf::CONSERVE;
    }

    return FirepowerPerf::READY;
}

HostSemanticFrame GimbalDecisionAggregator::Fuse(uint32_t now_ms, bool chassis_link_ok,
                                                 const ChassisDecisionBridge &bridge,
                                                 const LocalShooterHealth &shooter,
                                                 const GimbalHealth &gimbal)
{
    (void)now_ms;
    HostSemanticFrame frame{};
    uint8_t action_hints = 0U;
    fire_state_ = UpdateFirepower(chassis_link_ok, bridge, shooter, gimbal, action_hints);

    const uint8_t pose_bits = static_cast<uint8_t>(gimbal.pose_state & 0x03U);
    if (!chassis_link_ok)
    {
        frame.match_and_situation =
            PackNibbles(static_cast<uint8_t>(MatchPhase::NOT_STARTED),
                        static_cast<uint8_t>(SituationState::UNKNOWN));
        frame.life_byte = PackNibbles(static_cast<uint8_t>(LifeState::UNKNOWN), 0U);
        frame.perf_byte = PackNibbles(static_cast<uint8_t>(MobilityPerf::UNKNOWN),
                                      static_cast<uint8_t>(FirepowerPerf::UNKNOWN));
        frame.pose_and_stance =
            PackNibbles(static_cast<uint8_t>(StanceState::UNSUPPORTED), pose_bits);
        frame.action_hints = action_hints;
        frame.zone_hint = 0U;
        frame.hurt_info = HurtInfo::DEFAULT_NONE;
    }
    else
    {
        frame.match_and_situation = bridge.match_and_situation;
        frame.life_byte = bridge.life_byte;
        frame.perf_byte = PackNibbles(static_cast<uint8_t>(bridge.mobility_perf()),
                                      static_cast<uint8_t>(fire_state_));
        uint8_t pose_low = pose_bits;
        if (bridge.has_flag(ChassisBridgeFlag::NAV_ALLOWED))
            pose_low |= (1U << 2U);
        if (bridge.has_flag(ChassisBridgeFlag::NAV_DEBUG))
            pose_low |= (1U << 3U);
        frame.pose_and_stance =
            PackNibbles(static_cast<uint8_t>(bridge.stance_state()), pose_low);
        frame.action_hints = action_hints;
        frame.zone_hint = bridge.zone_hint;
        frame.hurt_info = bridge.hurt_info;
    }

    FinalizeHostSemanticFrame(frame);
    return frame;
}

} // namespace Sentry::Decision
