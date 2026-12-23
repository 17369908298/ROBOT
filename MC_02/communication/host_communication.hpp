#pragma once
#include "decision/decision_types.hpp"
#include <cstddef>
#include <cstdint>
namespace Communication
{
// 仅用于 Watch 的报文镜像；按 USB 线上的布局保存，包含帧头和 CRC。
#pragma pack(push, 1)
struct HostMotionDownlinkFrame
{
    uint8_t header[2];
    float vx_mps;
    float vy_mps;
    float wz_radps;
    uint16_t crc16;
};
struct HostPoseDownlinkFrame
{
    uint8_t header[2];
    uint8_t pose_request;
    uint16_t crc16;
};
struct HostVisionDownlinkFrame
{
    uint8_t header[2]; // 'R', 'M' (0x52, 0x4D)
    uint8_t control_mode;
    float yaw_angle_rad;
    float yaw_speed_radps;
    float yaw_accel_radps2;
    float pitch_angle_rad;
    float pitch_speed_radps;
    float pitch_accel_radps2;
    uint16_t crc16;
};
struct HostStateUplinkFrame
{
    uint8_t header[2];
    uint8_t pose_state;
    uint8_t task_state;
    uint16_t crc16;
};
/** @brief 云台 -> 上位机 11 B 纯语义状态帧（A5 13）Watch 镜像。 */
struct HostSemanticUplinkFrame
{
    uint8_t header[2];           /**< 固定帧头 {0xA5, 0x13}。 */
    uint8_t match_and_situation; /**< [7:4] MatchPhase | [3:0] SituationState。 */
    uint8_t life_byte;           /**< [7:4] LifeState  | [3:0] LifeFlag。 */
    uint8_t perf_byte;           /**< [7:4] MobilityPerf | [3:0] FirepowerPerf。 */
    uint8_t pose_and_stance;     /**< [7:4] StanceState | bit3 nav_debug | bit2 nav_allowed | [1:0] pose_state。 */
    uint8_t action_hints;        /**< 行动导向提示位（见 ActionHint）。 */
    uint8_t zone_hint;           /**< [7:6] 逆风档 | [5:4] 己方占区数 | [3:2] 动作提示 | [1:0] 人数态势。 */
    uint8_t hurt_info;           /**< [7:6] 受击序号低2位 | [5:4] 受击类型 | [3:0] 装甲板ID(0xF=无)。 */
    uint16_t crc16;              /**< CRC-16/MODBUS 校验码（覆盖偏移 0..8）。 */
};
struct HostRadarWatchPayload
{
    uint8_t version;
    uint8_t msg_type;
    uint8_t seq;
    uint8_t enemy_robot_id;
    int16_t x_cm;
    int16_t y_cm;
    uint16_t age_ms;
    uint8_t confidence;
    uint8_t flags;
    uint32_t radar_time_ms;
};
struct HostNavigationUplinkFrame
{
    uint8_t header[2];
    float vx_body_mps;
    float vy_body_mps;
    float yaw_rad;
    float x_m;
    float y_m;
    float gimbal_yaw_rad;
    float gimbal_yaw_rate_radps;
    HostRadarWatchPayload radar;
    uint16_t crc16;
};
struct HostVisionAUplinkFrame
{
    uint8_t header[2]; // 'R', 'M'
    uint8_t type;      // 0x01
    uint32_t mcu_tx_ms;
    uint8_t mode;
    uint8_t status;
    float small_q[4]; // w, x, y, z
    float yaw_angle_rad;
    float yaw_speed_radps;
    float pitch_angle_rad;
    float pitch_speed_radps;
    float bullet_speed_mps;
    uint16_t crc16;
};
struct HostVisionBUplinkFrame
{
    uint8_t header[2]; // 'R', 'M'
    uint8_t type;      // 0x02
    uint32_t mcu_tx_ms;
    uint8_t status;
    float big_q[4];    // w, x, y, z
    float big_gyro[3]; // x, y, z (rad/s)
    float big_acc[3];  // x, y, z (m/s^2)
    float big_yaw_rad;
    float big_yaw_speed_radps;
    uint16_t crc16;
};
#pragma pack(pop)
static_assert(sizeof(HostMotionDownlinkFrame) == 16 && offsetof(HostMotionDownlinkFrame, crc16) == 14);
static_assert(sizeof(HostPoseDownlinkFrame) == 5 && offsetof(HostPoseDownlinkFrame, crc16) == 3);
static_assert(sizeof(HostVisionDownlinkFrame) == 29 && offsetof(HostVisionDownlinkFrame, crc16) == 27);
static_assert(sizeof(HostStateUplinkFrame) == 6 && offsetof(HostStateUplinkFrame, crc16) == 4);
static_assert(sizeof(HostSemanticUplinkFrame) == 11 && offsetof(HostSemanticUplinkFrame, hurt_info) == 8 &&
              offsetof(HostSemanticUplinkFrame, crc16) == 9);
static_assert(sizeof(HostRadarWatchPayload) == 16);
static_assert(sizeof(HostNavigationUplinkFrame) == 48 && offsetof(HostNavigationUplinkFrame, radar) == 30 &&
              offsetof(HostNavigationUplinkFrame, crc16) == 46);
static_assert(sizeof(HostVisionAUplinkFrame) == 47 && offsetof(HostVisionAUplinkFrame, type) == 2 &&
              offsetof(HostVisionAUplinkFrame, mcu_tx_ms) == 3 &&
              offsetof(HostVisionAUplinkFrame, mode) == 7 &&
              offsetof(HostVisionAUplinkFrame, status) == 8 &&
              offsetof(HostVisionAUplinkFrame, small_q) == 9 &&
              offsetof(HostVisionAUplinkFrame, yaw_angle_rad) == 25 &&
              offsetof(HostVisionAUplinkFrame, bullet_speed_mps) == 41 &&
              offsetof(HostVisionAUplinkFrame, crc16) == 45);
static_assert(sizeof(HostVisionBUplinkFrame) == 58 && offsetof(HostVisionBUplinkFrame, type) == 2 &&
              offsetof(HostVisionBUplinkFrame, mcu_tx_ms) == 3 &&
              offsetof(HostVisionBUplinkFrame, status) == 7 &&
              offsetof(HostVisionBUplinkFrame, big_q) == 8 &&
              offsetof(HostVisionBUplinkFrame, big_gyro) == 24 &&
              offsetof(HostVisionBUplinkFrame, big_acc) == 36 &&
              offsetof(HostVisionBUplinkFrame, big_yaw_rad) == 48 &&
              offsetof(HostVisionBUplinkFrame, big_yaw_speed_radps) == 52 &&
              offsetof(HostVisionBUplinkFrame, crc16) == 56);

// 下行：上位机 -> 云台。仅在 CRC 和载荷检查通过并发布指令后更新。
struct HostDownlinkWatch
{
    HostMotionDownlinkFrame motion{};
    HostPoseDownlinkFrame pose{};
    HostVisionDownlinkFrame vision{};
    uint32_t rx_frames[3]{};       // motion / pose / vision
    uint32_t rx_timestamp_ms[3]{}; // 本地接收时间；结合帧数判断是否收到过
    uint8_t effective_vision_mode{}; // 原始 mode > 2 时，控制侧实际按 0 处理
};
// 上行：云台 -> 上位机。仅在 CDC 返回 USBD_OK 后更新最近提交的完整报文。
struct HostUplinkWatch
{
    HostStateUplinkFrame state{};
    HostNavigationUplinkFrame navigation{};
    HostVisionAUplinkFrame vision_a{};
    HostVisionBUplinkFrame vision_b{};
    HostSemanticUplinkFrame semantic{};
    uint32_t tx_frames[5]{};       // state / navigation / vision_a / vision_b / semantic
    uint32_t tx_timestamp_ms[5]{}; // 本地提交时间，不代表上位机已收到
};
// 两个镜像保留历史最近一帧，断线/超时不清零；有效期仍由控制层判断。
struct HostLinkStats
{
    uint32_t tx_frames[5]{}; // state / navigation / vision_a / vision_b / semantic
    uint32_t tx_max_interval_ms[5]{};
    uint32_t tx_busy{};
    uint32_t tx_failures{};
};
/** @brief MC_02 上位机纯语义状态（A5 13）同步监看镜像，仅用于通讯状态审查。 */
struct HostSemanticWatch
{
    uint32_t update_tick_ms{0U}; /**< 最近一次融合评估的云台本地毫秒时间戳。 */
    bool chassis_link_ok{false}; /**< 底盘到云台 A5 32 板间链路是否在线新鲜。 */
    uint32_t bridge_age_ms{0U};  /**< 当前底盘桥接快照距今的毫秒数。 */
    Sentry::Decision::MatchPhase match_phase{Sentry::Decision::MatchPhase::NOT_STARTED}; /**< 上行 A5 13 比赛阶段。 */
    Sentry::Decision::SituationState situation{Sentry::Decision::SituationState::UNKNOWN}; /**< 上行 A5 13 局势状态。 */
    Sentry::Decision::LifeState life_state{Sentry::Decision::LifeState::UNKNOWN}; /**< 上行 A5 13 生命状态。 */
    Sentry::Decision::MobilityPerf mobility_perf{Sentry::Decision::MobilityPerf::UNKNOWN}; /**< 上行 A5 13 机动性能。 */
    Sentry::Decision::FirepowerPerf firepower_perf{Sentry::Decision::FirepowerPerf::UNKNOWN}; /**< 上行 A5 13 火力性能。 */
    Sentry::Decision::StanceState stance_state{Sentry::Decision::StanceState::UNSUPPORTED}; /**< 上行 A5 13 姿态状态。 */
    uint8_t life_flags{0U};          /**< 解包后的生存并发标志位（低 4 位）。 */
    uint8_t pose_state{0U};          /**< 上行云台机构状态（0=NORMAL, 1=切换/故障, 2=TRANSFORM）。 */
    bool nav_allowed{false};         /**< 上行底盘导航许可标志。 */
    bool nav_debug{false};           /**< 上行导航调试模式标志。 */
    uint8_t action_hints{0U};        /**< 上行行动提示位字节（见 ActionHint）。 */
    uint8_t zone_hint{0U};           /**< 上行场地与态势提示字节。 */
    uint8_t hurt_info{Sentry::Decision::HurtInfo::DEFAULT_NONE}; /**< 上行受击信息字节（0x0F=无）。 */
    uint8_t hurt_armor_id{Sentry::Decision::HurtInfo::ARMOR_ID_NONE}; /**< 解包后的受击装甲板 ID（0x0F=无）。 */
    uint8_t hurt_type{Sentry::Decision::HurtInfo::TYPE_NONE}; /**< 解包后的受击类型（0=无,1=弹丸,2=撞击）。 */
    uint8_t hurt_seq{0U};            /**< 同步自底盘的受击事件序号低 8 位（断联时为 0）。 */
    HostSemanticUplinkFrame frame{}; /**< 最近一次融合生成的 11 B A5 13 线上帧镜像。 */
    uint32_t tx_counts[2]{};         /**< A5 13 发送统计数组：[0]=已提交帧数，[1]=最大提交间隔(ms)。 */
};

extern HostLinkStats host_link_stats;
/** @brief 注册 HostCommTask 句柄，供 USB RX 中断在写入环形缓冲后立即唤醒解析。 */
void HostRegisterTask(void *task_handle);
/** @brief USB 断开或对端板重启时清理请求与接收队列，可从中断调用。 */
void HostInvalidateSession();
/** @brief USB CDC 接收中断入口，仅将字节写入环形缓冲区。 */
void HostReceiveFromISR(const uint8_t *bytes, uint32_t size);
/** @brief 在线程上下文解析主机指令并发送导航和视觉数据。 */
void HostUpdate();
} // namespace Communication

// 全局普通结构体名称，避免 Watch 解析模板私有成员或匿名命名空间。
extern Communication::HostDownlinkWatch host_downlink_watch;
extern Communication::HostUplinkWatch host_uplink_watch;
extern Communication::HostSemanticWatch host_semantic_watch; /**< 全局 A5 13 上位机通讯状态同步 Watch 镜像。 */
