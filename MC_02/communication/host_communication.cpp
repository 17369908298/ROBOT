#include "host_communication.hpp"
#include "robot_data.hpp"
#include "vision_protocol.hpp"
#include "wire_protocol.hpp"
#include "../../shared/decision/decision_config.hpp"
#include "../../shared/decision/state_evaluator.hpp"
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
Communication::HostSemanticWatch host_semantic_watch{}; /**< 全局上位机 A5 13 状态同步监看镜像。 */
namespace Communication
{
HostLinkStats host_link_stats{};
namespace
{

uint8_t ring[1024]{}, frame[64]{}, tx[64]{};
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
uint32_t last_vis_a_tx = 0, last_vis_b_tx = 0, last_nav_tx = 0;
uint32_t last_state_tx = 0;
uint32_t last_semantic_tx = 0;
uint8_t last_pose = UINT8_MAX, last_task = UINT8_MAX;
constexpr size_t kSemanticPayloadSize =
    offsetof(Sentry::Decision::HostSemanticFrame, crc16) - 2U;
uint8_t last_semantic_payload[kSemanticPayloadSize]{};
bool semantic_sent_once = false;
constexpr bool kEnableLegacyA512 = true;
Sentry::Decision::GimbalDecisionAggregator decision_aggregator{};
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
        else if (frame[0] == kVisionHead0)
        {
            if (collected < 2)
                return;
            if (frame[1] == kVisionHead1)
            {
                expected = kVisionDownlinkFrameSize;
                poly = kVisionCrcPoly;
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
                else
                {
                    VisionDownlinkCommand cmd{};
                    if (DecodeVisionDownlinkFrame(frame, cmd))
                    {
                        App::Vision::VisionControlRequest r{};
                        r.control_mode = cmd.effective_mode;
                        r.vis_ready = r.control_mode >= 1U;
                        r.fire = r.control_mode == 2U;
                        r.yaw_angle_rad = cmd.yaw;
                        r.yaw_speed_radps = cmd.yaw_vel;
                        r.yaw_accel_radps2 = cmd.yaw_acc;
                        r.pitch_angle_rad = cmd.pitch;
                        r.pitch_speed_radps = cmd.pitch_vel;
                        r.pitch_accel_radps2 = cmd.pitch_acc;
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
/**
 * @brief 在 USB 上行发送前就地融合底盘语义摘要与云台/发射健康，发送 11 B 纯语义帧 A5 13。
 *
 * 载荷变化时立即发送；状态稳定时每 50 ms（20 Hz）发送一次保活。
 * @param now 当前云台本地毫秒时间戳。
 * @return 成功提交 USB CDC 发送时返回 true；未到期或发送忙/失败返回 false。
 */
bool SendSemanticState(uint32_t now)
{
    const auto bridge = sentry_data.decision_bridge.read();
    const auto shooter = sentry_data.shooter_health.read();
    const auto transform_state = sentry_data.motion_gate.read().state;
    const auto vision = sentry_data.vision.read();

    const bool chassis_link_ok =
        Sentry::TimestampFresh(now, bridge.timestamp,
                               Sentry::Decision::kDefaultDecisionConfig.chassis_link_timeout_ms);

    uint8_t pose_state = 1U;
    if (transform_state == App::Chassis::GimbalMotionGateState::NORMAL)
        pose_state = 0U;
    else if (transform_state == App::Chassis::GimbalMotionGateState::TRANSFORM)
        pose_state = 2U;

    Sentry::Decision::GimbalHealth gimbal{};
    gimbal.pose_state = pose_state;
    gimbal.pose_blocking_fire =
        (transform_state != App::Chassis::GimbalMotionGateState::NORMAL &&
         transform_state != App::Chassis::GimbalMotionGateState::TRANSFORM);
    gimbal.vision_locked = vision.is_online(100U) && vision.has_ref();

    const auto sem_frame =
        decision_aggregator.Fuse(now, chassis_link_ok, bridge, shooter, gimbal);

    // 实时刷新上位机 A5 13 通讯状态同步镜像（即使稳态未到重发周期也保持最新解包值）。
    host_semantic_watch.update_tick_ms = now;
    host_semantic_watch.chassis_link_ok = chassis_link_ok;
    host_semantic_watch.bridge_age_ms = bridge.timestamp != 0U ? (now - bridge.timestamp) : UINT32_MAX;
    host_semantic_watch.match_phase =
        static_cast<Sentry::Decision::MatchPhase>(Sentry::Decision::HighNibble(sem_frame.match_and_situation));
    host_semantic_watch.situation =
        static_cast<Sentry::Decision::SituationState>(Sentry::Decision::LowNibble(sem_frame.match_and_situation));
    host_semantic_watch.life_state =
        static_cast<Sentry::Decision::LifeState>(Sentry::Decision::HighNibble(sem_frame.life_byte));
    host_semantic_watch.life_flags = Sentry::Decision::LowNibble(sem_frame.life_byte);
    host_semantic_watch.mobility_perf =
        static_cast<Sentry::Decision::MobilityPerf>(Sentry::Decision::HighNibble(sem_frame.perf_byte));
    host_semantic_watch.firepower_perf =
        static_cast<Sentry::Decision::FirepowerPerf>(Sentry::Decision::LowNibble(sem_frame.perf_byte));
    host_semantic_watch.stance_state =
        static_cast<Sentry::Decision::StanceState>(Sentry::Decision::HighNibble(sem_frame.pose_and_stance));
    host_semantic_watch.nav_debug = (sem_frame.pose_and_stance & (1U << 3U)) != 0U;
    host_semantic_watch.nav_allowed = (sem_frame.pose_and_stance & (1U << 2U)) != 0U;
    host_semantic_watch.pose_state = static_cast<uint8_t>(sem_frame.pose_and_stance & 0x03U);
    host_semantic_watch.action_hints = sem_frame.action_hints;
    host_semantic_watch.zone_hint = sem_frame.zone_hint;
    host_semantic_watch.hurt_info = sem_frame.hurt_info;
    host_semantic_watch.hurt_armor_id = Sentry::Decision::HurtInfoArmorId(sem_frame.hurt_info);
    host_semantic_watch.hurt_type = Sentry::Decision::HurtInfoType(sem_frame.hurt_info);
    host_semantic_watch.hurt_seq = chassis_link_ok ? bridge.hurt_seq : 0U;
    memcpy(&host_semantic_watch.frame, &sem_frame, sizeof(host_semantic_watch.frame));
    host_semantic_watch.tx_counts[0] = host_link_stats.tx_frames[4];
    host_semantic_watch.tx_counts[1] = host_link_stats.tx_max_interval_ms[4];

    const uint8_t *payload = reinterpret_cast<const uint8_t *>(&sem_frame) + 2U;
    if (semantic_sent_once && memcmp(last_semantic_payload, payload, sizeof(last_semantic_payload)) == 0 &&
        now - last_semantic_tx < 50U)
    {
        return false;
    }

    memcpy(tx, &sem_frame, sizeof(sem_frame));
    if (CDC_Transmit_HS(tx, sizeof(sem_frame)) != USBD_OK)
    {
        ++host_link_stats.tx_failures;
        return false;
    }
    memcpy(last_semantic_payload, payload, sizeof(last_semantic_payload));
    semantic_sent_once = true;
    last_semantic_tx = now;
    memcpy(&host_uplink_watch.semantic, &sem_frame, sizeof(host_uplink_watch.semantic));
    ++host_uplink_watch.tx_frames[4];
    host_uplink_watch.tx_timestamp_ms[4] = now;
    host_semantic_watch.tx_counts[0] = host_uplink_watch.tx_frames[4];
    return true;
}
bool SendState(uint32_t now)
{
    if (!kEnableLegacyA512)
        return false;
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
bool SendVisionA(uint32_t now)
{
    // A 包（47B）：小云台姿态与原控制反馈；按方案 A 独立标记 status 有效位，离线时无效组清零照常发包。
    const auto imu = sentry_data.main_imu.read();
    const bool imu_online = imu.is_online(100);

    VisionAPayload payload{};
    payload.mode = vision_cfg::default_mode;

    if (imu_online && IsValidQuaternion(imu.quaternion))
    {
        memcpy(payload.small_q, imu.quaternion, sizeof(payload.small_q));
        payload.status |= kVisionAStatusSmallQ;
    }

    if (imu_online && std::isfinite(imu.angle_deg[1]) && std::isfinite(imu.angle_deg[2]) &&
        std::isfinite(imu.gyro_dps[0]) && std::isfinite(imu.gyro_dps[2]))
    {
        // 沿用现有串口字段：弧度制小云台 IMU 欧拉角与角速度。
        payload.yaw = Sentry::Utils::normalize_angle(Sentry::Utils::deg_to_rad(imu.angle_deg[2]));
        payload.yaw_vel = Sentry::Utils::deg_to_rad(imu.gyro_dps[2]);
        payload.pitch = Sentry::Utils::deg_to_rad(imu.angle_deg[1]);
        payload.pitch_vel = Sentry::Utils::deg_to_rad(imu.gyro_dps[0]);
        payload.status |= kVisionAStatusSmallPose;
    }

    if (std::isfinite(vision_cfg::default_bullet_speed_mps) &&
        vision_cfg::default_bullet_speed_mps > 0.0f)
    {
        payload.bullet_speed = vision_cfg::default_bullet_speed_mps;
        payload.status |= kVisionAStatusBulletSpeed;
    }

    const uint32_t tx_ms = HAL_GetTick();
    payload.mcu_tx_ms = tx_ms;
    EncodeVisionAFrame(payload, tx);
    if (CDC_Transmit_HS(tx, kVisionAFrameSize) != USBD_OK)
    {
        ++host_link_stats.tx_failures;
        return false;
    }
    last_vis_a_tx = now;
    memcpy(&host_uplink_watch.vision_a, tx, sizeof(host_uplink_watch.vision_a));
    ++host_uplink_watch.tx_frames[2];
    host_uplink_watch.tx_timestamp_ms[2] = tx_ms;
    return true;
}
bool SendVisionB(uint32_t now)
{
    // B 包（58B）：大 yaw HI12（角速度 rad/s、加速度 m/s²）与大 yaw 编码器（相对底盘零位包角 [-pi, pi)）。
    const auto big_imu = sentry_data.big_imu.read();
    const auto base_fb = sentry_data.base_fb.read();

    VisionBPayload payload{};
    if (big_imu.is_online(100) && IsValidQuaternion(big_imu.quaternion) &&
        IsFiniteF32Array(big_imu.gyro_dps, 3U) && IsFiniteF32Array(big_imu.acc_mss, 3U))
    {
        memcpy(payload.big_q, big_imu.quaternion, sizeof(payload.big_q));
        for (size_t i = 0; i < 3U; ++i)
        {
            payload.big_gyro[i] = Sentry::Utils::deg_to_rad(big_imu.gyro_dps[i]);
            payload.big_acc[i] = big_imu.acc_mss[i];
        }
        payload.status |= kVisionBStatusBigImu;
    }

    if (base_fb.is_online(100) && std::isfinite(base_fb.output_angle_rad) &&
        std::isfinite(base_fb.output_speed_radps))
    {
        payload.big_yaw = Sentry::Utils::normalize_angle(
            nav_cfg::gimbal_yaw_sign * (base_fb.output_angle_rad - nav_cfg::gimbal_yaw_zero_rad));
        payload.big_yaw_vel = nav_cfg::gimbal_yaw_sign * base_fb.output_speed_radps;
        payload.status |= kVisionBStatusBigEncoder;
    }

    const uint32_t tx_ms = HAL_GetTick();
    payload.mcu_tx_ms = tx_ms;
    EncodeVisionBFrame(payload, tx);
    if (CDC_Transmit_HS(tx, kVisionBFrameSize) != USBD_OK)
    {
        ++host_link_stats.tx_failures;
        return false;
    }
    last_vis_b_tx = now;
    memcpy(&host_uplink_watch.vision_b, tx, sizeof(host_uplink_watch.vision_b));
    ++host_uplink_watch.tx_frames[3];
    host_uplink_watch.tx_timestamp_ms[3] = tx_ms;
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
        semantic_sent_once = false;
        decision_aggregator.Reset();
        next_tx = 0;
        if (configured)
        {
            const uint32_t init_now = HAL_GetTick();
            last_nav_tx = init_now - 10U;
            last_vis_a_tx = init_now - vision_cfg::frame_a_period_ms;
            const uint32_t b_offset =
                vision_cfg::frame_b_phase_offset_ms < vision_cfg::frame_b_period_ms
                    ? vision_cfg::frame_b_phase_offset_ms
                    : 0U;
            last_vis_b_tx = init_now - vision_cfg::frame_b_period_ms + b_offset;
        }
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
    // 轮询五个发送流（旧状态 A5 12 / 导航 / 视觉 A / 视觉 B / 纯语义 A5 13），A 包优先级高于 B 包。
    const bool nav_due = now - last_nav_tx >= 10U;
    const bool vis_a_due = now - last_vis_a_tx >= vision_cfg::frame_a_period_ms;
    const bool vis_b_due = now - last_vis_b_tx >= vision_cfg::frame_b_period_ms;
    for (uint8_t offset = 0; offset < 5U; ++offset)
    {
        const auto stream = uint8_t((next_tx + offset) % 5U);
        if (stream == 3U && vis_a_due)
            continue;
        const uint32_t previous = stream == 0U ? last_state_tx
                                  : stream == 1U ? last_nav_tx
                                  : stream == 2U ? last_vis_a_tx
                                  : stream == 3U ? last_vis_b_tx
                                                 : last_semantic_tx;
        const bool sent = stream == 0U ? SendState(now)
                          : stream == 1U ? (nav_due && SendNavigation(now))
                          : stream == 2U ? (vis_a_due && SendVisionA(now))
                          : stream == 3U ? (vis_b_due && SendVisionB(now))
                                         : SendSemanticState(now);
        if (sent)
        {
            auto &count = host_link_stats.tx_frames[stream];
            auto &maximum = host_link_stats.tx_max_interval_ms[stream];
            if (count && now - previous > maximum)
                maximum = now - previous;
            ++count;
            if (stream == 4U)
                host_semantic_watch.tx_counts[1] = maximum;
            next_tx = uint8_t((stream + 1U) % 5U);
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
