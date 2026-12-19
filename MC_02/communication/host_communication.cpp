#include "host_communication.hpp"
#include "robot_data.hpp"
#include "wire_protocol.hpp"
#include "RtosTask/robot_config.hpp"
#include "RtosTask/rtos_perf.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"
#include "user/core/Alg/Omni/control_math.hpp"
#include <cstring>
#include <cmath>
extern "C" USBD_HandleTypeDef hUsbDeviceHS;
Communication::HostDownlinkWatch host_downlink_watch{};
Communication::HostUplinkWatch host_uplink_watch{};
namespace Communication
{
HostLinkStats host_link_stats{};
namespace
{

uint8_t ring[1024]{}, frame[48]{}, tx[48]{};
volatile uint16_t head = 0, tail = 0;
volatile bool overflow = false;
volatile bool session_reset = false;
TaskHandle_t host_task_handle = nullptr;
bool usb_configured = false;

class UsbIrqGuard
{
    static constexpr uint32_t kLockBasepri = 0x50U;
    uint32_t prev_;

  public:
    UsbIrqGuard() : prev_(__get_BASEPRI())
    {
        if (prev_ == 0U || prev_ > kLockBasepri)
            __set_BASEPRI(kLockBasepri);
        __DMB();
    }
    ~UsbIrqGuard()
    {
        __DMB();
        __set_BASEPRI(prev_);
    }
};
uint8_t next_tx = 0;
size_t collected = 0;
uint32_t last_vis_tx = 0, last_nav_tx = 0;
uint32_t last_state_tx = 0;
uint8_t last_pose = UINT8_MAX, last_task = UINT8_MAX;
float ReadFloat(const uint8_t *p)
{
    float f;
    memcpy(&f, p, 4);
    return f;
}
void PutFloat(uint8_t *p, float f)
{
    memcpy(p, &f, 4);
}
bool FiniteFloats(const uint8_t *p, size_t count)
{
    for (size_t i = 0; i < count; ++i)
        if (!std::isfinite(ReadFloat(p + 4 * i)))
            return false;
    return true;
}
void Consume()
{
    // 按帧头和固定长度滑动重同步；CRC、模式值及浮点字段验证通过后才发布。
    while (collected)
    {
        size_t expected = 0;
        uint16_t poly = 0;
        if (frame[0] == 0xa5)
        {
            if (collected < 2)
                return;
            if (frame[1] == 2)
            {
                expected = 16;
                poly = 0xa001;
            }
            else if (frame[1] == 0x15)
            {
                expected = 5;
                poly = 0xa001;
            }
        }
        else if (frame[0] == 0x53)
        {
            if (collected < 2)
                return;
            if (frame[1] == 0x50)
            {
                expected = 29;
                poly = 0x8408;
            }
        }
        if (expected && collected < expected)
            return;
        if (expected && ReadU16(frame + expected - 2) == Crc16Reflected(frame, expected - 2, poly))
        {
            // A disconnect ISR must not be followed by publication from its old session.
            {
                const UsbIrqGuard guard;
                if (session_reset)
                    return;
                if (frame[0] == 0xa5)
                {
                    if (frame[1] == 0x15)
                    {
                        const auto tick = HAL_GetTick();
                        if (frame[2] <= 1U)
                        {
                            sentry_data.host_pose.publish({frame[2], 1U, 0U, tick != 0U ? tick : UINT32_MAX});
                            memcpy(&host_downlink_watch.pose, frame, sizeof(host_downlink_watch.pose));
                            ++host_downlink_watch.rx_frames[1];
                            host_downlink_watch.rx_timestamp_ms[1] = tick;
                        }
                    }
                    else if (FiniteFloats(frame + 2, 3))
                    {
                        App::Chassis::HostMotionRequest r{};
                        r.vx_mps = ReadFloat(frame + 2);
                        r.vy_mps = ReadFloat(frame + 6);
                        r.wz_radps = ReadFloat(frame + 10);
                        const auto tick = HAL_GetTick();
                        r.timestamp = tick != 0U ? tick : UINT32_MAX;
                        sentry_data.host.publish(r);
                        memcpy(&host_downlink_watch.motion, frame, sizeof(host_downlink_watch.motion));
                        ++host_downlink_watch.rx_frames[0];
                        host_downlink_watch.rx_timestamp_ms[0] = tick;
                    }
                }
                else if (FiniteFloats(frame + 3, 6))
                {
                    App::Vision::VisionControlRequest r{};
                    r.control_mode = frame[2] <= 2 ? frame[2] : 0;
                    r.vis_ready = r.control_mode >= 1;
                    r.fire = r.control_mode == 2;
                    r.yaw_angle_rad = ReadFloat(frame + 3);
                    r.yaw_speed_radps = ReadFloat(frame + 7);
                    r.yaw_accel_radps2 = ReadFloat(frame + 11);
                    r.pitch_angle_rad = ReadFloat(frame + 15);
                    r.pitch_speed_radps = ReadFloat(frame + 19);
                    r.pitch_accel_radps2 = ReadFloat(frame + 23);
                    const auto tick = HAL_GetTick();
                    r.timestamp = tick != 0U ? tick : UINT32_MAX;
                    sentry_data.vision.publish(r);
                    RtosPerf::RecordVisionPublished(RtosPerf::NowCycles());
                    memcpy(&host_downlink_watch.vision, frame, sizeof(host_downlink_watch.vision));
                    ++host_downlink_watch.rx_frames[2];
                    host_downlink_watch.rx_timestamp_ms[2] = r.timestamp;
                    host_downlink_watch.effective_vision_mode = r.control_mode;
                }
            }
            collected -= expected;
            memmove(frame, frame + expected, collected);
        }
        else
        {
            --collected;
            memmove(frame, frame + 1, collected);
        }
    }
}
bool SendState(uint32_t now)
{
    const auto task = sentry_data.match_task.read();
    const auto transform_state = sentry_data.motion_gate.read().state;
    const uint8_t task_state = task.valid != 0U && Sentry::Time::fresh(task.timestamp, 100U) &&
                                       static_cast<uint8_t>(task.state) <= 3U
                                   ? static_cast<uint8_t>(task.state) : 0U;
    uint8_t pose_state = 1U;
    if (transform_state == App::Chassis::GimbalMotionGateState::NORMAL)
        pose_state = 0U;
    else if (transform_state == App::Chassis::GimbalMotionGateState::TRANSFORM)
        pose_state = 2U;
    if (last_pose == pose_state && last_task == task_state && now - last_state_tx < 50U)
        return false;

    tx[0] = 0xa5;
    tx[1] = 0x12;
    tx[2] = pose_state;
    tx[3] = task_state;
    WriteU16(tx + 4, Crc16Reflected(tx, 4, 0xa001));
    if (CDC_Transmit_HS(tx, 6) != USBD_OK)
    {
        ++host_link_stats.tx_failures;
        return false;
    }
    last_pose = pose_state;
    last_task = task_state;
    last_state_tx = now;
    memcpy(&host_uplink_watch.state, tx, sizeof(host_uplink_watch.state));
    ++host_uplink_watch.tx_frames[0];
    host_uplink_watch.tx_timestamp_ms[0] = now;
    return true;
}
bool SendVision(uint32_t now)
{
    const auto imu = sentry_data.main_imu.read();
    if (!imu.is_online(100))
        return false;
    for (float f : imu.quaternion)
        if (!std::isfinite(f))
            return false;
    if (!std::isfinite(imu.angle_deg[1]) || !std::isfinite(imu.angle_deg[2]) ||
        !std::isfinite(imu.gyro_dps[0]) || !std::isfinite(imu.gyro_dps[2]))
        return false;
    // 上行视觉帧发送弧度制角速度，四元数沿用 IMU 原始值。
    memset(tx, 0, 43);
    tx[0] = 0x53;
    tx[1] = 0x50;
    memcpy(tx + 3, imu.quaternion, 16);
    PutFloat(tx + 19, Sentry::Utils::normalize_angle(Sentry::Utils::deg_to_rad(imu.angle_deg[2])));
    PutFloat(tx + 23, Sentry::Utils::deg_to_rad(imu.gyro_dps[2]));
    PutFloat(tx + 27, Sentry::Utils::deg_to_rad(imu.angle_deg[1]));
    PutFloat(tx + 31, Sentry::Utils::deg_to_rad(imu.gyro_dps[0]));
    PutFloat(tx + 35, 20.0f);
    WriteU16(tx + 41, Crc16Reflected(tx, 41, 0x8408));
    if (CDC_Transmit_HS(tx, 43) != USBD_OK)
    {
        ++host_link_stats.tx_failures;
        return false;
    }
    last_vis_tx = now;
    memcpy(&host_uplink_watch.vision, tx, sizeof(host_uplink_watch.vision));
    ++host_uplink_watch.tx_frames[2];
    host_uplink_watch.tx_timestamp_ms[2] = now;
    return true;
}
bool SendNavigation(uint32_t now)
{
    const auto o = sentry_data.odometry.read();
    const auto yaw = sentry_data.base_fb.read();
    if (!o.is_valid() || !o.is_online(250) || !yaw.is_online(100) ||
        !std::isfinite(yaw.output_angle_rad) || !std::isfinite(yaw.output_speed_radps))
        return false;
    // 导航帧使用机体平面速度、航向和位置；云台 yaw 按配置零位折算。
    const float values[] = {
        o.vx_body_mps,
        o.vy_body_mps,
        o.yaw_rad,
        o.x_m,
        o.y_m,
        Sentry::Utils::normalize_angle(nav_cfg::gimbal_yaw_sign *
                                       (yaw.output_angle_rad - nav_cfg::gimbal_yaw_zero_rad)),
        nav_cfg::gimbal_yaw_sign * yaw.output_speed_radps};
    for (float v : values)
        if (!std::isfinite(v))
            return false;
    memset(tx, 0, 48);
    tx[0] = 0xa5;
    tx[1] = 1;
    for (size_t i = 0; i < 7; ++i)
        PutFloat(tx + 2 + 4 * i, values[i]);
    auto r = sentry_data.radar.read();
    if (r.online(500) && r.target.version == 1 && r.target.msg_type == 1 &&
        r.target.confidence <= 100)
        memcpy(tx + 30, &r.target, 16);
    else
    {
        tx[30] = 1;
        tx[31] = 1;
    }
    WriteU16(tx + 46, Crc16Reflected(tx, 46, 0xa001));
    if (CDC_Transmit_HS(tx, 48) != USBD_OK)
    {
        ++host_link_stats.tx_failures;
        return false;
    }
    last_nav_tx = now;
    memcpy(&host_uplink_watch.navigation, tx, sizeof(host_uplink_watch.navigation));
    ++host_uplink_watch.tx_frames[1];
    host_uplink_watch.tx_timestamp_ms[1] = now;
    return true;
}
} // namespace
void HostRegisterTask(void *task_handle)
{
    host_task_handle = static_cast<TaskHandle_t>(task_handle);
}

void HostInvalidateSession()
{
    const UsbIrqGuard guard;
    session_reset = true;
    tail = head;
    sentry_data.host_pose.publish({});
    sentry_data.host.publish({});
}
void HostReceiveFromISR(const uint8_t *bytes, uint32_t size)
{
    if (session_reset)
        return;
    if (size != 0U)
        RtosPerf::RecordUsbRxCycles(RtosPerf::NowCycles());
    // 中断仅搬运字节并通知 HostCommTask；协议解析留在线程上下文执行。
    bool pushed = false;
    for (uint32_t i = 0; i < size; ++i)
    {
        const uint16_t next = uint16_t((head + 1) % sizeof(ring));
        if (next == tail)
        {
            overflow = true;
            break;
        }
        ring[head] = bytes[i];
        __DMB();
        head = next;
        pushed = true;
    }
    if ((pushed || overflow) && host_task_handle != nullptr &&
        xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    {
        BaseType_t wake = pdFALSE;
        vTaskNotifyGiveFromISR(host_task_handle, &wake);
        portYIELD_FROM_ISR(wake);
    }
}
void HostUpdate()
{
    const bool configured = hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED;
    if (session_reset || !configured)
    {
        const UsbIrqGuard guard;
        tail = head;
        collected = 0;
        session_reset = false;
        sentry_data.host_pose.publish({});
        sentry_data.host.publish({});
    }
    if (configured != usb_configured)
    {
        last_pose = last_task = UINT8_MAX;
        next_tx = 0;
        usb_configured = configured;
    }
    if (!configured)
        return;
    if (overflow)
    {
        const UsbIrqGuard guard;
        tail = head;
        overflow = false;
        collected = 0;
    }
    while (tail != head)
    {
        const uint8_t b = ring[tail];
        tail = uint16_t((tail + 1) % sizeof(ring));
        if (collected == sizeof(frame))
        {
            --collected;
            memmove(frame, frame + 1, collected);
        }
        frame[collected++] = b;
        Consume();
    }

    const uint32_t now = HAL_GetTick();

    extern bool HostTxReady();
    if (!HostTxReady())
    {
        ++host_link_stats.tx_busy;
        return;
    }
    // 轮询三个发送流，连续状态变化也不能饿死导航或视觉。忙时不改 TX 缓冲。
    for (uint8_t offset = 0; offset < 3; ++offset)
    {
        const auto stream = uint8_t((next_tx + offset) % 3);
        const uint32_t previous = stream == 0 ? last_state_tx : stream == 1 ? last_nav_tx : last_vis_tx;
        const bool sent = stream == 0 ? SendState(now)
                          : stream == 1 ? (now - last_nav_tx >= 10 && SendNavigation(now))
                                        : (now - last_vis_tx >= 2 && SendVision(now));
        if (sent)
        {
            auto &count = host_link_stats.tx_frames[stream];
            auto &maximum = host_link_stats.tx_max_interval_ms[stream];
            if (count && now - previous > maximum)
                maximum = now - previous;
            ++count;
            next_tx = uint8_t((stream + 1) % 3);
            return;
        }
        if (!HostTxReady())
            return;
    }
}
} // namespace Communication
namespace Communication
{
bool HostTxReady()
{
    auto *c = static_cast<USBD_CDC_HandleTypeDef *>(hUsbDeviceHS.pClassData);
    return hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && c && c->TxState == 0;
}
} // namespace Communication

extern "C" void Sentry_UsbRx(const uint8_t *data, uint32_t size)
{
    Communication::HostReceiveFromISR(data, size);
}
extern "C" void Sentry_UsbDisconnected()
{
    Communication::HostInvalidateSession();
}
