/**
 * @file decision_test.cpp
 * @brief 哨兵纯语义状态机（MatchPhase / LifeState / MobilityPerf / FirepowerPerf / SituationState）主机单元测试。
 */

#include "decision/decision_config.hpp"
#include "decision/decision_types.hpp"
#include "decision/referee_canonical.hpp"
#include "decision/state_evaluator.hpp"
#include <cstdio>
#include <cstring>

namespace
{
using namespace Sentry;
using namespace Sentry::Decision;

int failures = 0;

/**
 * @brief 断言测试条件并在失败时打印错误原因与累计失败数。
 * @param cond 待校验的布尔条件。
 * @param msg 断言失败时输出的问题描述字符串。
 */
void Check(bool cond, const char *msg)
{
    if (!cond)
    {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++failures;
    }
}

/**
 * @brief 构造比赛进行中且本机健康的默认 RefereeCanonical 测试输入。
 * @param now 统一写入各通道的当前毫秒时间戳。
 * @param remain_s 当前阶段剩余秒数，默认 200 s（处于 MIDGAME）。
 * @return 初始化完成的 RefereeCanonical 副本。
 */
RefereeCanonical MakeBasePlayingRef(uint32_t now, uint16_t remain_s = 200U)
{
    RefereeCanonical ref{};
    ref.match.game_type = 4U;
    ref.match.game_progress = 4U;
    ref.match.stage_remain_s = remain_s;
    ref.match.timestamp = now;

    ref.vitals.robot_id = 7U;
    ref.vitals.hp = 400U;
    ref.vitals.max_hp = 400U;
    ref.vitals.chassis_power_limit_w = 100U;
    ref.vitals.power_chassis_on = true;
    ref.vitals.power_gimbal_on = true;
    ref.vitals.power_shooter_on = true;
    ref.vitals.timestamp = now;

    ref.power_heat.buffer_energy_j = 60U;
    ref.power_heat.heat_17mm = 0U;
    ref.power_heat.timestamp = now;

    ref.shooter_limits.heat_limit_17mm = 260U;
    ref.shooter_limits.cooling_rate_17mm = 30U;
    ref.shooter_limits.timestamp = now;

    ref.ammo.ammo_17mm = 300U;
    ref.ammo.valid = true;
    ref.ammo.timestamp = now;

    ref.rfid.in_ally_supply = false;
    ref.rfid.valid = true;
    ref.rfid.timestamp = now;
    return ref;
}

/**
 * @brief 构造四轮在线且已获自动导航授权的底盘健康快照。
 * @param nav_debug 是否置位导航调试模式标志。
 * @return 初始化完成的 ChassisHealthSnapshot 副本。
 */
ChassisHealthSnapshot MakeHealthyChassis(bool nav_debug = false)
{
    ChassisHealthSnapshot ch{};
    ch.offline_wheel_count = 0U;
    ch.auto_authorized = true;
    ch.nav_allowed = true;
    ch.nav_debug_mode = nav_debug;
    return ch;
}

/**
 * @brief 构造摩擦轮/拨盘全部在线且热量正常的发射机构健康快照。
 * @return 初始化完成的 LocalShooterHealth 副本。
 */
LocalShooterHealth MakeHealthyShooter()
{
    LocalShooterHealth sh{};
    sh.fric_all_online = true;
    sh.dial_online = true;
    sh.dial_recovering = false;
    sh.heat_limiter_blocking = false;
    sh.heat_limiter_valid = true;
    sh.est_heat = 0.0f;
    sh.heat_limit = 260.0f;
    return sh;
}

/** @brief 测试比赛阶段切换及 nav_debug 无裁判联调如实上报口径。 */
void TestMatchPhaseAndDebug()
{
    ChassisDecisionEvaluator eval;
    const auto ch = MakeHealthyChassis(true);

    // nav_debug=true 无裁判时必须如实上报 NOT_STARTED / UNKNOWN，同时置 nav_debug 和 nav_allowed
    RefereeCanonical empty{};
    auto b = eval.Update(1000U, empty, ch);
    Check(b.match_phase() == MatchPhase::NOT_STARTED, "debug empty -> NOT_STARTED");
    Check(b.life_state() == LifeState::UNKNOWN, "debug empty -> UNKNOWN");
    Check(b.has_flag(ChassisBridgeFlag::NAV_DEBUG) && b.has_flag(ChassisBridgeFlag::NAV_ALLOWED),
          "debug flags set");

    auto ref = MakeBasePlayingRef(2000U, 280U); // elapsed=20 < 45 -> OPENING
    b = eval.Update(2000U, ref, MakeHealthyChassis(false));
    Check(b.match_phase() == MatchPhase::OPENING, "OPENING phase");

    ref.match.stage_remain_s = 255U; // elapsed=45 -> MIDGAME
    b = eval.Update(2010U, ref, MakeHealthyChassis(false));
    Check(b.match_phase() == MatchPhase::MIDGAME, "MIDGAME phase");

    ref.match.stage_remain_s = 60U; // remain<=60 -> ENDGAME
    b = eval.Update(2020U, ref, MakeHealthyChassis(false));
    Check(b.match_phase() == MatchPhase::ENDGAME, "ENDGAME phase");

    ref.match.game_progress = 5U;
    b = eval.Update(2030U, ref, MakeHealthyChassis(false));
    Check(b.match_phase() == MatchPhase::ENDED, "ENDED phase");
}

/** @brief 测试生命状态滞回、3 条件复活虚弱锁存/解除与红牌罚下锁存。 */
void TestLifeHysteresisAndReviveWeakened()
{
    ChassisDecisionEvaluator eval;
    const auto ch = MakeHealthyChassis();

    auto ref = MakeBasePlayingRef(1000U);
    auto b = eval.Update(1000U, ref, ch);
    Check(b.life_state() == LifeState::HEALTHY, "initial HEALTHY");
    Check((b.life_flags() & LifeFlag::REF_ONLINE) != 0U, "REF_ONLINE set");

    // 64% -> INJURED; 84% 保持 INJURED; 85% 恢复 HEALTHY
    ref.vitals.hp = 256U;
    ref.vitals.timestamp = 1050U;
    b = eval.Update(1050U, ref, ch);
    Check(b.life_state() == LifeState::INJURED, "64% -> INJURED");
    Check((b.life_flags() & LifeFlag::UNDER_FIRE) != 0U, "hp drop sets UNDER_FIRE");

    ref.vitals.hp = 336U; // 84%
    ref.vitals.timestamp = 1100U;
    b = eval.Update(1100U, ref, ch);
    Check(b.life_state() == LifeState::INJURED, "84% stays INJURED (hysteresis)");
    Check((b.life_flags() & LifeFlag::HEALING) != 0U, "hp rise sets HEALING");

    ref.vitals.hp = 340U; // 85%
    ref.vitals.timestamp = 1150U;
    b = eval.Update(1150U, ref, ch);
    Check(b.life_state() == LifeState::HEALTHY, "85% -> HEALTHY");

    // 25% -> CRITICAL; 44% 保持; 45% -> INJURED
    ref.vitals.hp = 100U;
    ref.vitals.timestamp = 1200U;
    b = eval.Update(1200U, ref, ch);
    Check(b.life_state() == LifeState::CRITICAL, "25% -> CRITICAL");

    ref.vitals.hp = 176U; // 44%
    ref.vitals.timestamp = 1250U;
    b = eval.Update(1250U, ref, ch);
    Check(b.life_state() == LifeState::CRITICAL, "44% stays CRITICAL");

    ref.vitals.hp = 180U; // 45%
    ref.vitals.timestamp = 1300U;
    b = eval.Update(1300U, ref, ch);
    Check(b.life_state() == LifeState::INJURED, "45% -> INJURED");

    // DEAD -> 20% HP 复活进入 REVIVE_WEAKENED
    ref.vitals.hp = 0U;
    ref.vitals.power_shooter_on = false;
    ref.vitals.timestamp = 2000U;
    b = eval.Update(2000U, ref, ch);
    Check(b.life_state() == LifeState::DEAD, "hp=0 -> DEAD");

    ref.vitals.hp = 80U; // 20%
    ref.vitals.timestamp = 2100U;
    b = eval.Update(2100U, ref, ch);
    Check(b.life_state() == LifeState::REVIVE_WEAKENED, "DEAD->80HP -> REVIVE_WEAKENED");

    // 踩到己方补给区 RFID 立即解除虚弱，因 hp=20% 落入 CRITICAL
    ref.rfid.in_ally_supply = true;
    ref.rfid.timestamp = 2200U;
    ref.vitals.timestamp = 2200U;
    b = eval.Update(2200U, ref, ch);
    Check(b.life_state() == LifeState::CRITICAL, "supply RFID clears weakened -> CRITICAL");
    Check((b.life_flags() & (LifeFlag::IN_SUPPLY | LifeFlag::HEALING)) ==
              (LifeFlag::IN_SUPPLY | LifeFlag::HEALING),
          "IN_SUPPLY and HEALING set");

    // 再次复活，验证发射口持续通电 200 ms 解除虚弱
    ref.rfid.in_ally_supply = false;
    ref.rfid.timestamp = 3000U;
    ref.vitals.hp = 0U;
    ref.vitals.power_shooter_on = false;
    ref.vitals.timestamp = 3000U;
    b = eval.Update(3000U, ref, ch);
    Check(b.life_state() == LifeState::DEAD, "second DEAD");

    ref.vitals.hp = 80U;
    ref.vitals.power_shooter_on = true;
    ref.vitals.timestamp = 3100U;
    b = eval.Update(3100U, ref, ch);
    Check(b.life_state() == LifeState::REVIVE_WEAKENED, "weakened starts shooter confirm");

    ref.vitals.timestamp = 3300U;
    ref.rfid.timestamp = 3300U;
    b = eval.Update(3300U, ref, ch);
    Check(b.life_state() == LifeState::CRITICAL, "shooter on 200ms clears weakened");

    // 红牌直接锁存 EJECTED
    ref.events.red_card_ejected = true;
    ref.vitals.hp = 350U;
    ref.vitals.timestamp = 3400U;
    b = eval.Update(3400U, ref, ch);
    Check(b.life_state() == LifeState::EJECTED, "red card -> EJECTED");
}

/** @brief 测试机动性能滞回、火力性能融合、无弹禁发、硬件故障与板间断联。 */
void TestMobilityAndFirepower()
{
    ChassisDecisionEvaluator eval;
    GimbalDecisionAggregator agg;
    auto ref = MakeBasePlayingRef(1000U);
    auto ch = MakeHealthyChassis();
    auto sh = MakeHealthyShooter();
    GimbalHealth gh{};

    auto b = eval.Update(1000U, ref, ch);
    Check(b.mobility_perf() == MobilityPerf::NORMAL, "100W 60J -> NORMAL");

    // 缓冲能量滞回 20 / 30
    ref.power_heat.buffer_energy_j = 19U;
    ref.power_heat.timestamp = 1050U;
    ref.vitals.timestamp = 1050U;
    b = eval.Update(1050U, ref, ch);
    Check(b.mobility_perf() == MobilityPerf::DEGRADED, "buffer<20 -> DEGRADED");
    ref.power_heat.buffer_energy_j = 29U;
    ref.power_heat.timestamp = 1100U;
    ref.vitals.timestamp = 1100U;
    b = eval.Update(1100U, ref, ch);
    Check(b.mobility_perf() == MobilityPerf::DEGRADED, "buffer=29 stays DEGRADED");
    ref.power_heat.buffer_energy_j = 30U;
    ref.power_heat.timestamp = 1150U;
    ref.vitals.timestamp = 1150U;
    b = eval.Update(1150U, ref, ch);
    Check(b.mobility_perf() == MobilityPerf::NORMAL, "buffer=30 -> NORMAL");

    // 单轮离线 DEGRADED，双轮离线 LOCKED
    ch.offline_wheel_count = 1U;
    b = eval.Update(1160U, ref, ch);
    Check(b.mobility_perf() == MobilityPerf::DEGRADED, "1 wheel offline -> DEGRADED");
    ch.offline_wheel_count = 2U;
    b = eval.Update(1170U, ref, ch);
    Check(b.mobility_perf() == MobilityPerf::LOCKED, "2 wheels offline -> LOCKED");
    ch.offline_wheel_count = 0U;

    // 火力融合：正常 -> READY
    ref.power_heat.heat_17mm = 0U;
    ref.ammo.ammo_17mm = 100U;
    ref.ammo.timestamp = 1200U;
    ref.vitals.timestamp = 1200U;
    ref.power_heat.timestamp = 1200U;
    b = eval.Update(1200U, ref, ch);
    auto f = agg.Fuse(1200U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::READY), "healthy -> READY");
    Check((f.action_hints & ActionHint::CHASSIS_LINK_OK) != 0U, "CHASSIS_LINK_OK set");

    // 热量余量 <25% -> CONSERVE，恢复 >=35%
    ref.power_heat.heat_17mm = 200U; // margin = 60/260 = 23.1%
    b = eval.Update(1210U, ref, ch);
    f = agg.Fuse(1210U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::CONSERVE),
          "heat margin <25% -> CONSERVE");
    Check((f.action_hints & ActionHint::FIRE_RESOURCE_LOW) != 0U, "FIRE_RESOURCE_LOW set");

    ref.power_heat.heat_17mm = 175U; // margin = 85/260 = 32.7%
    b = eval.Update(1220U, ref, ch);
    f = agg.Fuse(1220U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::CONSERVE),
          "heat margin 32.7% stays CONSERVE");

    ref.power_heat.heat_17mm = 160U; // margin = 100/260 = 38.5%
    b = eval.Update(1230U, ref, ch);
    f = agg.Fuse(1230U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::READY),
          "heat margin >=35% -> READY");

    // 允许发弹量滞回：<=30 进入 CONSERVE，50 保持 CONSERVE，>50 恢复 READY
    ref.ammo.ammo_17mm = 30U;
    b = eval.Update(1232U, ref, ch);
    f = agg.Fuse(1232U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::CONSERVE) &&
              (f.action_hints & ActionHint::FIRE_RESOURCE_LOW) != 0U,
          "ammo <=30 -> CONSERVE");

    ref.ammo.ammo_17mm = 50U;
    b = eval.Update(1234U, ref, ch);
    f = agg.Fuse(1234U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::CONSERVE),
          "ammo=50 stays CONSERVE");

    ref.ammo.ammo_17mm = 51U;
    b = eval.Update(1236U, ref, ch);
    f = agg.Fuse(1236U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::READY),
          "ammo >50 -> READY");

    // 允许发弹量 == 0 -> UNAVAILABLE + FIRE_RULE_BLOCKED
    ref.ammo.ammo_17mm = 0U;
    b = eval.Update(1240U, ref, ch);
    f = agg.Fuse(1240U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::UNAVAILABLE) &&
              (f.action_hints & ActionHint::FIRE_RULE_BLOCKED) != 0U,
          "ammo=0 -> UNAVAILABLE + FIRE_RULE_BLOCKED");

    // 摩擦轮离线 -> UNAVAILABLE + FIRE_HW_FAULT
    ref.ammo.ammo_17mm = 100U;
    sh.fric_all_online = false;
    b = eval.Update(1250U, ref, ch);
    f = agg.Fuse(1250U, true, b, sh, gh);
    Check(LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::UNAVAILABLE) &&
              (f.action_hints & ActionHint::FIRE_HW_FAULT) != 0U,
          "fric offline -> UNAVAILABLE + FIRE_HW_FAULT");

    // 底盘断联 -> UNKNOWN + CHASSIS_LINK_OK=0
    sh.fric_all_online = true;
    gh.vision_locked = true;
    f = agg.Fuse(1400U, false, b, sh, gh);
    Check(HighNibble(f.life_byte) == static_cast<uint8_t>(LifeState::UNKNOWN) &&
              HighNibble(f.perf_byte) == static_cast<uint8_t>(MobilityPerf::UNKNOWN) &&
              LowNibble(f.perf_byte) == static_cast<uint8_t>(FirepowerPerf::UNKNOWN) &&
              (f.action_hints & ActionHint::CHASSIS_LINK_OK) == 0U &&
              (f.action_hints & ActionHint::VISION_LOCKED) != 0U,
          "chassis link lost -> UNKNOWN");
}

/** @brief 测试受击装甲板 ID、受击类型、连续命中序号滚动、超时清零与断联清零。 */
void TestHurtInfoForwarding()
{
    ChassisDecisionEvaluator eval;
    GimbalDecisionAggregator agg;
    auto ref = MakeBasePlayingRef(1000U);
    const auto ch = MakeHealthyChassis();
    const auto sh = MakeHealthyShooter();
    const GimbalHealth gh{};

    // 无受击时 hurt_info 必须为 DEFAULT_NONE (0x0F)
    auto b = eval.Update(1000U, ref, ch);
    Check(b.hurt_info == HurtInfo::DEFAULT_NONE && b.hurt_seq == 0U, "initial hurt_info none");
    auto f = agg.Fuse(1000U, true, b, sh, gh);
    Check(f.hurt_info == HurtInfo::DEFAULT_NONE, "initial frame hurt_info none");

    // 弹丸击打装甲板 2 (reason=0, seq=1)
    ref.events.last_hurt_ts = 1100U;
    ref.events.last_hurt_armor_id = 2U;
    ref.events.last_hurt_reason = 0U;
    ref.events.last_hurt_seq = 1U;
    ref.vitals.timestamp = 1100U;
    b = eval.Update(1100U, ref, ch);
    Check(HurtInfoArmorId(b.hurt_info) == 2U &&
              HurtInfoType(b.hurt_info) == HurtInfo::TYPE_PROJECTILE &&
              HurtInfoSeq(b.hurt_info) == 1U && b.hurt_seq == 1U,
          "projectile hit armor 2 packed");

    // 连续击打同一块装甲板 2 (seq=2)：hurt_info 必须变化以触发即发
    const uint8_t prev_hurt_info = b.hurt_info;
    ref.events.last_hurt_ts = 1200U;
    ref.events.last_hurt_seq = 2U;
    ref.vitals.timestamp = 1200U;
    b = eval.Update(1200U, ref, ch);
    Check(b.hurt_info != prev_hurt_info && HurtInfoArmorId(b.hurt_info) == 2U &&
              HurtInfoSeq(b.hurt_info) == 2U && b.hurt_seq == 2U,
          "repeat hit increments hurt_info seq");

    // 撞击装甲板 3 (reason=5, seq=3)
    ref.events.last_hurt_ts = 1300U;
    ref.events.last_hurt_armor_id = 3U;
    ref.events.last_hurt_reason = 5U;
    ref.events.last_hurt_seq = 3U;
    ref.vitals.timestamp = 1300U;
    b = eval.Update(1300U, ref, ch);
    f = agg.Fuse(1300U, true, b, sh, gh);
    Check(HurtInfoArmorId(f.hurt_info) == 3U &&
              HurtInfoType(f.hurt_info) == HurtInfo::TYPE_COLLISION &&
              HurtInfoSeq(f.hurt_info) == 3U,
          "collision hit armor 3 forwarded to A5 13");

    // 板间断联时 hurt_info 必须回退到 0x0F
    const auto lost_f = agg.Fuse(1310U, false, b, sh, gh);
    Check(lost_f.hurt_info == HurtInfo::DEFAULT_NONE, "chassis link lost clears hurt_info");

    // 超过 1500 ms (1300 + 1500 = 2800) 后自动清除 hurt_info，但保留 hurt_seq
    ref.vitals.timestamp = 2800U;
    b = eval.Update(2800U, ref, ch);
    Check(b.hurt_info == HurtInfo::DEFAULT_NONE && b.hurt_seq == 3U,
          "hurt_info expires after 1500 ms");
}

/** @brief 测试局势评估优先级、zone_hint 位编码及 A5 13 帧 Golden CRC 向量。 */
void TestSituationAndFrameCrc()
{
    ChassisDecisionEvaluator eval;
    auto ref = MakeBasePlayingRef(1000U);
    ref.situation.hp_summary_valid = true;
    ref.situation.ally_total_hp = 900U;
    ref.situation.enemy_total_hp = 600U;
    ref.situation.ally_alive_cnt = 3U;
    ref.situation.enemy_alive_cnt = 2U;
    ref.situation.timestamp = 1000U;
    auto b = eval.Update(1000U, ref, MakeHealthyChassis());
    Check(b.situation_state() == SituationState::AHEAD, "HP ratio 150% -> AHEAD");
    Check((b.zone_hint & 0x03U) == 1U, "manpower ahead");

    // 控制度优先于血量比
    ref.situation.ctrl_deg_valid = true;
    ref.situation.ally_ctrl_deg = 300;
    ref.situation.enemy_ctrl_deg = 520; // diff = -220 -> CRITICAL_DEFENSE, comeback_tier=1
    b = eval.Update(1050U, ref, MakeHealthyChassis());
    Check(b.situation_state() == SituationState::CRITICAL_DEFENSE, "ctrl diff -220 -> CRITICAL_DEFENSE");
    Check(((b.zone_hint >> 6U) & 0x03U) == 1U, "comeback tier 1");

    // HostSemanticFrame 11 B MODBUS CRC 自检
    HostSemanticFrame f{};
    f.match_and_situation = PackNibbles(4U, 1U);
    f.life_byte = PackNibbles(1U, 0x03U);
    f.perf_byte = PackNibbles(3U, 3U);
    f.pose_and_stance = 0x04U;
    f.action_hints = 0x40U;
    f.zone_hint = 0x01U;
    f.hurt_info = HurtInfo::DEFAULT_NONE;
    FinalizeHostSemanticFrame(f);
    const uint8_t *raw = reinterpret_cast<const uint8_t *>(&f);
    Check(raw[0] == 0xA5U && raw[1] == 0x13U, "A5 13 header");
    const uint16_t check_crc = ComputeModbusCrc16(raw, 9U);
    Check(f.crc16 == check_crc, "A5 13 CRC16 matches");
    std::printf("SAMPLE_A513 (11 B):");
    for (size_t i = 0U; i < sizeof(f); ++i)
        std::printf(" %02X", raw[i]);
    std::printf("\n");
}
} // namespace

/**
 * @brief 主机测试入口，依次执行各状态机与协议封包测试用例。
 * @return 全部通过返回 0，否则返回 1。
 */
int main()
{
    TestMatchPhaseAndDebug();
    TestLifeHysteresisAndReviveWeakened();
    TestMobilityAndFirepower();
    TestHurtInfoForwarding();
    TestSituationAndFrameCrc();
    if (failures != 0)
    {
        std::fprintf(stderr, "decision_test FAILED (%d failures)\n", failures);
        return 1;
    }
    std::printf("decision_test PASS\n");
    return 0;
}
