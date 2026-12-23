/**
 * @file control_task.hpp
 * @brief 底盘主控制任务入口及决策状态机 Keil5 Watch 监看结构定义。
 */

#pragma once

#ifdef __cplusplus
#include "../../shared/decision/decision_types.hpp"
#include "../../shared/decision/referee_canonical.hpp"
#include <cstdint>

/**
 * @brief 底盘侧状态机与裁判数据 Keil5 Watch 整组监看镜像。
 *
 * 所有成员均为普通类型、结构体或数组，避免 Snapshot 模板包装导致 Watch 难展开。
 */
struct ChassisDecisionWatch
{
    uint32_t update_tick_ms{0U}; /**< 最近一次刷新本监视结构的底盘本地毫秒时间戳。 */
    Sentry::Decision::MatchPhase match_phase{Sentry::Decision::MatchPhase::NOT_STARTED}; /**< 当前比赛阶段枚举。 */
    Sentry::Decision::SituationState situation{Sentry::Decision::SituationState::UNKNOWN}; /**< 当前战场局势枚举。 */
    Sentry::Decision::LifeState life_state{Sentry::Decision::LifeState::UNKNOWN}; /**< 当前生命状态枚举。 */
    Sentry::Decision::MobilityPerf mobility_perf{Sentry::Decision::MobilityPerf::UNKNOWN}; /**< 当前机动性能枚举。 */
    Sentry::Decision::StanceState stance_state{Sentry::Decision::StanceState::UNSUPPORTED}; /**< 当前规则姿态枚举（RMUL 固定 UNSUPPORTED）。 */
    uint8_t life_flags{0U};        /**< 生存并发标志位（bit0=在线, bit1=补给区, bit2=受击, bit3=回血）。 */
    uint8_t shooter_ref_flags{0U}; /**< 发射相关裁判标志位（见 ShooterRefFlag）。 */
    uint8_t chassis_flags{0U};     /**< 底盘桥接标志位（见 ChassisBridgeFlag）。 */
    uint8_t zone_hint{0U};         /**< 场地与态势提示字节（逆风档/占区数/动作提示/人数态势）。 */
    uint8_t hurt_info{Sentry::Decision::HurtInfo::DEFAULT_NONE}; /**< 受击信息字节（序号低2位/受击类型/装甲板ID，0x0F=无）。 */
    uint8_t hurt_seq{0U};          /**< 有效受击事件序号低 8 位。 */
    Sentry::Decision::ChassisHealthSnapshot health{}; /**< 输入状态机的底盘健康与授权快照。 */
    Sentry::Decision::ChassisDecisionBridge bridge{}; /**< 发往 MC_02 的 20 B A5 32 桥接载荷镜像。 */
    Sentry::RefereeCanonical referee{}; /**< 协议无关的完整裁判领域数据结构体。 */
    uint32_t referee_rx_frames{0U};   /**< 裁判传输层校验通过的接收帧计数。 */
    uint32_t referee_crc_errors[2]{}; /**< 裁判校验错误计数数组：[0]=CRC8，[1]=CRC16。 */
    uint32_t board_tx_rx_frames[2]{}; /**< 板间通信帧计数数组：[0]=A5 32 发送，[1]=A5 31 接收。 */
    uint32_t board_err_counts[3]{};   /**< 板间错误计数数组：[0]=CRC错，[1]=帧错，[2]=UART错。 */
};

extern ChassisDecisionWatch chassis_decision_watch; /**< 全局底盘决策监看镜像（供 Keil5 Watch 直接添加）。 */

extern "C"
{
#endif
/** @brief 以 1 ms 周期更新底盘控制，里程计保持 10 ms 周期。 */
void control_task(void *argument);
#ifdef __cplusplus
}
#endif
