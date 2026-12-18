#pragma once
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
    uint8_t header[2];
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
struct HostVisionUplinkFrame
{
    uint8_t header[2];
    uint8_t control_mode;
    float quaternion[4]; // w, x, y, z
    float yaw_angle_rad;
    float yaw_speed_radps;
    float pitch_angle_rad;
    float pitch_speed_radps;
    float bullet_speed_mps;
    uint16_t bullet_count;
    uint16_t crc16;
};
#pragma pack(pop)
static_assert(sizeof(HostMotionDownlinkFrame) == 16 && offsetof(HostMotionDownlinkFrame, crc16) == 14);
static_assert(sizeof(HostPoseDownlinkFrame) == 5 && offsetof(HostPoseDownlinkFrame, crc16) == 3);
static_assert(sizeof(HostVisionDownlinkFrame) == 29 && offsetof(HostVisionDownlinkFrame, crc16) == 27);
static_assert(sizeof(HostStateUplinkFrame) == 6 && offsetof(HostStateUplinkFrame, crc16) == 4);
static_assert(sizeof(HostRadarWatchPayload) == 16);
static_assert(sizeof(HostNavigationUplinkFrame) == 48 && offsetof(HostNavigationUplinkFrame, radar) == 30 &&
              offsetof(HostNavigationUplinkFrame, crc16) == 46);
static_assert(sizeof(HostVisionUplinkFrame) == 43 && offsetof(HostVisionUplinkFrame, yaw_angle_rad) == 19 &&
              offsetof(HostVisionUplinkFrame, crc16) == 41);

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
    HostVisionUplinkFrame vision{};
    uint32_t tx_frames[3]{};       // state / navigation / vision
    uint32_t tx_timestamp_ms[3]{}; // 本地提交时间，不代表上位机已收到
};
// 两个镜像保留历史最近一帧，断线/超时不清零；有效期仍由控制层判断。
struct HostLinkStats
{
    uint32_t tx_frames[3]{}; // state / navigation / vision
    uint32_t tx_max_interval_ms[3]{};
    uint32_t tx_busy{};
    uint32_t tx_failures{};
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
