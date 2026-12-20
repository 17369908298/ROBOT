/**
 * @file state_evaluator.hpp
 * @brief 底盘侧语义状态翻译器与云台侧纯语义聚合器声明。
 *
 * 本模块为纯 C++ 实现，无任何 STM32 HAL 或 RTOS 依赖，支持主机单元测试复用。
 */

#pragma once

#include "decision_config.hpp"
#include "decision_types.hpp"
#include "referee_canonical.hpp"
#include <cstdint>

namespace Sentry::Decision
{

/** @brief 底盘侧状态翻译器：将 RefereeCanonical 与底盘健康翻译为 20 B 桥接载荷。 */
class ChassisDecisionEvaluator
{
  public:
    /**
     * @brief 构造底盘状态翻译器。
     * @param cfg 判断参数配置，默认采用 kDefaultDecisionConfig。
     */
    explicit constexpr ChassisDecisionEvaluator(const DecisionConfig &cfg = kDefaultDecisionConfig)
        : cfg_(cfg)
    {
    }

    /** @brief 复位全部内部滞回与锁存状态（用于新局或测试重置）。 */
    void Reset();

    /**
     * @brief 执行一轮底盘侧状态翻译并生成板间桥接载荷。
     * @param now_ms 当前底盘本地毫秒时间戳。
     * @param ref 协议无关的裁判领域模型快照。
     * @param chassis 底盘控制层导出的轮离线与授权快照。
     * @return 填充完毕的 20 B ChassisDecisionBridge（含时间戳）。
     */
    ChassisDecisionBridge Update(uint32_t now_ms, const RefereeCanonical &ref,
                                 const ChassisHealthSnapshot &chassis);

    /** @brief 获取最近一次更新后的生命状态。 @return 当前 LifeState。 */
    LifeState life_state() const { return life_state_; }
    /** @brief 获取最近一次更新后的机动性能。 @return 当前 MobilityPerf。 */
    MobilityPerf mobility_perf() const { return mob_state_; }
    /** @brief 获取最近一次更新后的局势状态。 @return 当前 SituationState。 */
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

    DecisionConfig cfg_{};                                /**< 判断参数副本。 */
    LifeState life_state_{LifeState::UNKNOWN};            /**< 上周期生命状态（用于滞回保持）。 */
    MobilityPerf mob_state_{MobilityPerf::UNKNOWN};       /**< 上周期机动性能状态。 */
    SituationState sit_state_{SituationState::UNKNOWN};   /**< 上周期局势状态。 */
    bool ejected_latched_{false};                         /**< 本局红牌罚下锁存标志。 */
    bool weak_latched_{false};                            /**< 复活后虚弱锁存标志。 */
    uint32_t weak_enter_ms_{0U};                          /**< 进入虚弱锁存时的本地毫秒时间戳。 */
    uint32_t shooter_on_since_ms_{0U};                    /**< 虚弱期内发射电源持续开启的起始时间戳。 */
    uint16_t prev_hp_{0U};                                /**< 上一有效周期的生命值（用于检测跳变）。 */
    bool prev_hp_valid_{false};                           /**< prev_hp_ 是否有效。 */
    uint32_t last_hp_drop_ms_{0U};                        /**< 最近一次非补给区掉血的本地毫秒时间戳。 */
    uint32_t last_hp_rise_ms_{0U};                        /**< 最近一次检测到涨血的本地毫秒时间戳。 */
    bool buffer_low_latched_{false};                      /**< 底盘低缓冲能量滞回锁存标志。 */
};

/** @brief 云台侧纯语义聚合器：融合底盘桥接摘要与本地发射/云台健康生成 10 B A5 13 帧。 */
class GimbalDecisionAggregator
{
  public:
    /**
     * @brief 构造云台侧状态聚合器。
     * @param cfg 判断参数配置，默认采用 kDefaultDecisionConfig。
     */
    explicit constexpr GimbalDecisionAggregator(const DecisionConfig &cfg = kDefaultDecisionConfig)
        : cfg_(cfg)
    {
    }

    /** @brief 复位火力滞回与输出缓存状态（用于 USB 重连或测试重置）。 */
    void Reset();

    /**
     * @brief 融合底盘摘要与云台本地健康，生成可直接通过 USB 发送的 A5 13 帧。
     * @param now_ms 当前云台本地毫秒时间戳。
     * @param chassis_link_ok 底盘到云台的板间链路当前是否在线新鲜。
     * @param bridge 最近收到的底盘 20 B 桥接载荷。
     * @param shooter 本地发射机构健康快照。
     * @param gimbal 本地云台机构与视觉锁定快照。
     * @return 已填好帧头与 MODBUS CRC16 的 10 B HostSemanticFrame。
     */
    HostSemanticFrame Fuse(uint32_t now_ms, bool chassis_link_ok,
                           const ChassisDecisionBridge &bridge,
                           const LocalShooterHealth &shooter, const GimbalHealth &gimbal);

    /** @brief 获取最近一次融合后的火力性能。 @return 当前 FirepowerPerf。 */
    FirepowerPerf firepower_perf() const { return fire_state_; }

  private:
    FirepowerPerf UpdateFirepower(bool chassis_link_ok, const ChassisDecisionBridge &bridge,
                                  const LocalShooterHealth &shooter, const GimbalHealth &gimbal,
                                  uint8_t &action_hints);

    DecisionConfig cfg_{};                       /**< 判断参数副本。 */
    FirepowerPerf fire_state_{FirepowerPerf::UNKNOWN}; /**< 上周期火力性能状态。 */
    bool heat_conserve_latched_{false};          /**< 热量余量低滞回锁存标志。 */
    bool ammo_conserve_latched_{false};          /**< 允许发弹量低滞回锁存标志。 */
};

/**
 * @brief 计算 CRC-16/MODBUS 校验码（初值 0xFFFF，反射多项式 0xA001）。
 * @param data 待校验字节数组首地址。
 * @param size 待校验字节长度。
 * @return 计算得到的 16 位校验码。
 */
uint16_t ComputeModbusCrc16(const uint8_t *data, size_t size);

/**
 * @brief 为 HostSemanticFrame 写入固定帧头 {0xA5, 0x13} 并计算填充末尾 CRC16。
 * @param frame 待封包的上位机纯语义状态帧引用。
 */
void FinalizeHostSemanticFrame(HostSemanticFrame &frame);

} // namespace Sentry::Decision
