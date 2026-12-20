#pragma once

#include "decision_config.hpp"
#include "decision_types.hpp"
#include "referee_canonical.hpp"
#include <cstdint>

namespace Sentry::Decision
{

class ChassisDecisionEvaluator
{
  public:
    explicit constexpr ChassisDecisionEvaluator(const DecisionConfig &cfg = kDefaultDecisionConfig)
        : cfg_(cfg)
    {
    }

    void Reset();

    ChassisDecisionBridge Update(uint32_t now_ms, const RefereeCanonical &ref,
                                 const ChassisHealthSnapshot &chassis);

    LifeState life_state() const { return life_state_; }
    MobilityPerf mobility_perf() const { return mob_state_; }
    SituationState situation_state() const { return sit_state_; }

  private:
    MatchPhase UpdateMatchPhase(uint32_t now_ms, const RefereeCanonical &ref) const;
    LifeState UpdateLifeState(uint32_t now_ms, const RefereeCanonical &ref, MatchPhase phase,
                              uint8_t &life_flags);
    MobilityPerf UpdateMobilityPerf(uint32_t now_ms, const RefereeCanonical &ref,
                                    const ChassisHealthSnapshot &chassis);
    SituationState UpdateSituation(uint32_t now_ms, const RefereeCanonical &ref, MatchPhase phase,
                                   uint8_t &zone_hint);

    static bool IsPlaying(MatchPhase phase);

    DecisionConfig cfg_{};
    LifeState life_state_{LifeState::UNKNOWN};
    MobilityPerf mob_state_{MobilityPerf::UNKNOWN};
    SituationState sit_state_{SituationState::UNKNOWN};
    bool ejected_latched_{false};
    bool weak_latched_{false};
    uint32_t weak_enter_ms_{0U};
    uint32_t shooter_on_since_ms_{0U};
    uint16_t prev_hp_{0U};
    bool prev_hp_valid_{false};
    uint32_t last_hp_drop_ms_{0U};
    uint32_t last_hp_rise_ms_{0U};
    bool buffer_low_latched_{false};
};

class GimbalDecisionAggregator
{
  public:
    explicit constexpr GimbalDecisionAggregator(const DecisionConfig &cfg = kDefaultDecisionConfig)
        : cfg_(cfg)
    {
    }

    void Reset();

    HostSemanticFrame Fuse(uint32_t now_ms, bool chassis_link_ok,
                           const ChassisDecisionBridge &bridge,
                           const LocalShooterHealth &shooter, const GimbalHealth &gimbal);

    FirepowerPerf firepower_perf() const { return fire_state_; }

  private:
    FirepowerPerf UpdateFirepower(bool chassis_link_ok, const ChassisDecisionBridge &bridge,
                                  const LocalShooterHealth &shooter, const GimbalHealth &gimbal,
                                  uint8_t &action_hints);

    DecisionConfig cfg_{};
    FirepowerPerf fire_state_{FirepowerPerf::UNKNOWN};
    bool heat_conserve_latched_{false};
    bool ammo_conserve_latched_{false};
};

/** @brief 计算 A5 13 的 CRC-16/MODBUS（初值 0xFFFF，反射多项式 0xA001）。 */
uint16_t ComputeModbusCrc16(const uint8_t *data, size_t size);

/** @brief 填充 HostSemanticFrame 末尾 CRC16。 */
void FinalizeHostSemanticFrame(HostSemanticFrame &frame);

} // namespace Sentry::Decision
