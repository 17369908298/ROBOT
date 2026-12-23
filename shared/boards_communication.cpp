#include "communication/boards_communication.hpp"
#include "communication/robot_data.hpp"
#include "board_wire.hpp"
#include "decision/decision_types.hpp"
#include "uart_support.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include <cstring>
#ifdef SENTRY_GIMBAL
#include "communication/host_communication.hpp"
#endif

#ifdef SENTRY_CHASSIS
#include "dt7_snapshot.hpp"
#endif

namespace Communication
{
volatile BoardLinkStats board_link_stats{};

namespace
{
using namespace BoardWire;
using namespace App::Chassis;

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error The board payload layout requires a little-endian target.
#endif
static_assert(kHeading - kRemote == kRemoteSize);
static_assert(sizeof(HeadingFeedback) == kYawJoint - kHeading);
static_assert(sizeof(GimbalYawJointFeedback) == kGate - kYawJoint);
static_assert(sizeof(GimbalMotionGate) == kHost - kGate);
static_assert(sizeof(HostMotionRequest) == kToChassisSize - kHost - 2);
static_assert(sizeof(ChassisOdometry) == kRadar - kOdometry);
static_assert(sizeof(Sentry::RefereeRadarTarget) == kDecision - kRadar);
static_assert(sizeof(Sentry::Decision::ChassisDecisionBridge) == kToGimbalSize - kDecision - 2);

#ifdef SENTRY_GIMBAL
constexpr auto kOutgoing = kToChassis;
constexpr auto kIncoming = kToGimbal;
constexpr auto kTxSize = kToChassisSize;
constexpr auto kRxSize = kToGimbalSize;
struct RemoteFrame
{
    uint8_t bytes[kRemoteSize]{};
    uint32_t tick = 0;
};
Sentry::Snapshot<RemoteFrame> remote_frame;
#elif defined(SENTRY_CHASSIS)
constexpr auto kOutgoing = kToGimbal;
constexpr auto kIncoming = kToChassis;
constexpr auto kTxSize = kToGimbalSize;
constexpr auto kRxSize = kToChassisSize;
BSP::REMOTE_CONTROL::RemoteController remote_driver(300);
#else
#error Select the gimbal or chassis board.
#endif

constexpr size_t kRingSize = 512;
constexpr size_t kRxMarks = 16;
alignas(4) uint8_t dma_ring[kRingSize]{};
uint8_t rx_bytes[kRingSize]{};
uint8_t tx_bytes[kMaxWire]{};
Stream stream;
HAL::UART::IUartDevice *uart = nullptr;
TaskHandle_t link_task = nullptr;
void (*idle_callback)() = nullptr;
volatile bool restart_rx = true;
bool rx_started = false;
uint16_t dma_position = 0;
uint32_t produced = 0;
uint32_t consumed = 0;

struct RxMark
{
    uint32_t end = 0;
    uint32_t tick = 0;
};
RxMark marks[kRxMarks]{};
size_t next_mark = 0;
size_t mark_count = 0;

struct Peer
{
    bool ready = false;
    uint16_t seq = 0;
    uint32_t boot = 0;
    uint32_t sent = 0;
    uint32_t received = 0;
    uint32_t source[5]{};
};
Peer peer;

class IrqGuard
{
public:
    IrqGuard() : mask_(__get_PRIMASK()) { __disable_irq(); }
    ~IrqGuard() { __set_PRIMASK(mask_); }

private:
    uint32_t mask_;
};

void WakeFromISR()
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(link_task, &wake);
    portYIELD_FROM_ISR(wake);
}

// Read the live counter so an IDLE callback preempted by HT/TC cannot replay an older position.
void CapturePosition()
{
    const auto pos = uint16_t((kRingSize - UartSupport::DmaRemaining(*uart)) & (kRingSize - 1));
    const auto count = uint16_t(pos - dma_position) & (kRingSize - 1);
    if (!count)
        return;
    __DMB();
    dma_position = pos;
    produced += uint32_t(count);
    marks[next_mark] = {produced, HAL_GetTick()};
    next_mark = (next_mark + 1) % kRxMarks;
    if (mark_count < kRxMarks)
        ++mark_count;
}

void RestartReceive()
{
    if (rx_started && !UartSupport::AbortReceive(*uart))
    {
        ++board_link_stats.rx_start_failures;
        return;
    }
    stream.reset();
    const IrqGuard guard;
    dma_position = 0;
    produced = consumed = 0;
    next_mark = mark_count = 0;
    HAL::UART::Data buffer{dma_ring, sizeof(dma_ring)};
    restart_rx = !uart->receive_dma_idle(buffer);
    rx_started = !restart_rx;
    if (restart_rx)
        ++board_link_stats.rx_start_failures;
}

uint32_t MakeBootId()
{
    // Neither board's driver library exposes RNG. This startup-only access belongs to the application.
    __HAL_RCC_RNG_CLK_ENABLE();
    RNG->CR = RNG_CR_RNGEN;
    uint32_t id = 0;
    for (unsigned tries = 0; tries < 3 && !id; ++tries)
    {
        vTaskDelay(1);
        const uint32_t status = RNG->SR;
        if ((status & (RNG_SR_DRDY | RNG_SR_CECS | RNG_SR_SECS)) == RNG_SR_DRDY)
            id = RNG->DR;
    }
    RNG->CR = 0;
    __HAL_RCC_RNG_CLK_DISABLE();
    return id; // Zero selects the receiver's sequence/tick reset recovery path.
}

void ClearPeerSamples()
{
#ifdef SENTRY_GIMBAL
    sentry_data.odometry.publish({});
    sentry_data.radar.publish({});
    sentry_data.decision_bridge.publish({});
    sentry_data.shooter_ammo.publish({});
    sentry_data.referee.publish({});
    sentry_data.match_task.publish({});
    HostInvalidateSession();
#else
    int32_t mouse_x, mouse_y;
    remote_driver.ConsumeMouseDelta(mouse_x, mouse_y);
    sentry_data.remote.publish({});
    sentry_data.heading.publish({});
    sentry_data.yaw_joint.publish({});
    sentry_data.host.publish({});
#endif
}

bool AcceptFrame(const uint8_t *raw, uint32_t received)
{
    const auto seq = ReadU16(raw + kSeq);
    const auto boot = ReadU32(raw + kBoot);
    const auto sent = ReadU32(raw + kTick);
    const auto step = uint16_t(seq - peer.seq);
    const auto back_in_time = uint32_t(sent - peer.sent) > 0x7fffffffU;
    const auto interval = received - peer.received;
    if (!peer.ready || boot != peer.boot || (boot == 0 && back_in_time))
    {
        if (peer.ready)
        {
            ClearPeerSamples();
            ++board_link_stats.peer_restarts;
        }
        peer = {};
        peer.ready = true;
        peer.boot = boot;
    }
    else
    {
        if (back_in_time || ((step == 0 || step >= 0x8000U) && interval < 0x8000U * kPeriodMs))
        {
            ++board_link_stats.rx_old_frames;
            return false;
        }
        board_link_stats.rx_missed_slots += step ? step - 1U : 0U;
        if (interval > board_link_stats.rx_max_interval_ms)
            board_link_stats.rx_max_interval_ms = interval;
    }
    peer.seq = seq;
    peer.sent = sent;
    peer.received = received;
    ++board_link_stats.rx_frames;
    return true;
}

template <class T> void Import(Sentry::Snapshot<T> &channel, const uint8_t *bytes, size_t slot)
{
    const auto source = ReadU32(bytes + offsetof(T, timestamp));
    if (!source || source == peer.source[slot])
        return;
    const auto tick = LocalSampleTick(source, peer.sent, peer.received, WireTimeMs(kRxSize));
    if (!tick)
        return;
    T sample{};
    memcpy(&sample, bytes, sizeof(sample));
    sample.timestamp = tick;
    channel.publish(sample);
    peer.source[slot] = source;
}

void Decode(const uint8_t *raw, uint32_t received)
{
    if (!AcceptFrame(raw, received))
        return;
#ifdef SENTRY_GIMBAL
    Import(sentry_data.odometry, raw + kOdometry, 0);
    Import(sentry_data.radar, raw + kRadar, 1);
    const auto bridge_source = ReadU32(raw + kDecision + offsetof(Sentry::Decision::ChassisDecisionBridge, timestamp));
    if (bridge_source && bridge_source != peer.source[2])
    {
        const auto tick = LocalSampleTick(bridge_source, peer.sent, peer.received, WireTimeMs(kRxSize));
        if (tick)
        {
            Sentry::Decision::ChassisDecisionBridge bridge{};
            memcpy(&bridge, raw + kDecision, sizeof(bridge));
            bridge.timestamp = tick;
            sentry_data.decision_bridge.publish(bridge);

            // 透明回填现有 sentry_data.referee，保证云台 ShooterCtrl 热量限频逻辑零侵入。
            const bool status_valid =
                bridge.has_shooter_flag(Sentry::Decision::ShooterRefFlag::STATUS_VALID);
            const bool heat_valid =
                bridge.has_shooter_flag(Sentry::Decision::ShooterRefFlag::HEAT_VALID);
            Sentry::RefereeData ref{};
            ref.status.shooter_barrel_heat_limit = bridge.heat_limit;
            ref.status.shooter_barrel_cooling_value = bridge.cooling_rate;
            ref.status.power_management_shooter_output =
                bridge.has_shooter_flag(Sentry::Decision::ShooterRefFlag::SHOOTER_POWER_ON) ? 1U : 0U;
            ref.power.shooter_17mm_barrel_heat = bridge.heat_17mm;
            ref.is_online = status_valid || heat_valid;
            ref.robot_status_count = status_valid ? 1U : 0U;
            ref.power_heat_count = heat_valid ? 1U : 0U;
            ref.timestamp = tick;
            sentry_data.referee.publish(ref);

            Sentry::Decision::LocalShooterAmmo ammo{};
            ammo.ammo_17mm = bridge.ammo_17mm;
            ammo.valid = bridge.has_shooter_flag(Sentry::Decision::ShooterRefFlag::AMMO_VALID) &&
                         bridge.ammo_17mm != Sentry::Decision::kAmmoInvalid;
            ammo.timestamp = tick;
            sentry_data.shooter_ammo.publish(ammo);

            if (bridge.has_flag(Sentry::Decision::ChassisBridgeFlag::TASK_VALID))
            {
                Sentry::TaskStatus task{};
                task.state = static_cast<Sentry::TaskState>(bridge.legacy_task_state());
                task.valid = 1U;
                task.timestamp = tick;
                sentry_data.match_task.publish(task);
            }
            peer.source[2] = bridge_source;
        }
    }
#else
    // The pose-status block is informational; chassis control does not consume it.
    Import(sentry_data.heading, raw + kHeading, 1);
    Import(sentry_data.yaw_joint, raw + kYawJoint, 2);
    Import(sentry_data.host, raw + kHost, 4);
    const auto source = ReadU32(raw + kRemoteTick);
    const auto tick = LocalSampleTick(source, peer.sent, received, WireTimeMs(kRxSize));
    if (tick && source != peer.source[0] && IsValidDt7Frame(raw + kRemote, kRemoteSize))
    {
        remote_driver.parseData(raw + kRemote);
        sentry_data.remote.publish(MakeDt7Snapshot(remote_driver, tick));
        peer.source[0] = source;
    }
#endif
}

void DrainReceive()
{
    if (restart_rx)
    {
        RestartReceive();
        return;
    }

    uint32_t end;
    RxMark batch_marks[kRxMarks];
    size_t batch_count;
    {
        const IrqGuard guard;
        if (restart_rx)
            return;
        CapturePosition();
        end = produced;
        batch_count = mark_count;
        for (size_t i = 0; i < batch_count; ++i)
            batch_marks[i] = marks[(next_mark + kRxMarks - batch_count + i) % kRxMarks];
    }

    const auto count = end - consumed;
    if (!count)
        return;
    if (count <= kRingSize)
    {
        const auto offset = consumed & (kRingSize - 1);
        const auto contiguous = kRingSize - offset;
        const auto first = count < contiguous ? count : contiguous;
        memcpy(rx_bytes, dma_ring + offset, first);
        memcpy(rx_bytes + first, dma_ring, count - first);
    }
    {
        const IrqGuard guard;
        if (restart_rx)
            return;
        CapturePosition();
        if (produced - consumed > kRingSize)
        {
            ++board_link_stats.rx_overruns;
            consumed = produced;
            stream.reset();
            return;
        }
    }

    size_t mark = 0;
    uint8_t raw[kRxSize];
    for (uint32_t i = 0; i < count; ++i)
    {
        switch (stream.push(rx_bytes[i], kIncoming, raw, sizeof(raw)))
        {
        case Stream::Result::Ok:
            while (mark + 1 < batch_count && uint32_t(batch_marks[mark].end - (consumed + i + 1)) > 0x7fffffffU)
                ++mark;
            Decode(raw, batch_marks[mark].tick);
            break;
        case Stream::Result::CrcError:
            ++board_link_stats.rx_crc_errors;
            break;
        case Stream::Result::FramingError:
            ++board_link_stats.rx_framing_errors;
            break;
        case Stream::Result::Pending:
            break;
        }
    }
    consumed = end;
}

template <class T> void Export(uint8_t *bytes, const Sentry::Snapshot<T> &channel)
{
    const auto sample = channel.read();
    memcpy(bytes, &sample, sizeof(sample));
}

void Transmit(uint32_t boot_id, uint16_t seq)
{
    if (!UartSupport::TxReady(*uart))
    {
        ++board_link_stats.tx_missed_slots;
        return;
    }
    uint8_t raw[kTxSize];
    raw[0] = kMagic;
    raw[1] = kOutgoing;
    WriteU16(raw + kSeq, seq);
    WriteU32(raw + kBoot, boot_id);
#ifdef SENTRY_GIMBAL
    const auto remote = remote_frame.read();
    WriteU32(raw + kRemoteTick, remote.tick);
    memcpy(raw + kRemote, remote.bytes, sizeof(remote.bytes));
    Export(raw + kHeading, sentry_data.heading);
    Export(raw + kYawJoint, sentry_data.yaw_joint);
    Export(raw + kGate, sentry_data.motion_gate);
    auto host = sentry_data.host.read();
    host.reserved = 0U;
    memcpy(raw + kHost, &host, sizeof(host));
#else
    Export(raw + kOdometry, sentry_data.odometry);
    Export(raw + kRadar, sentry_data.radar);
    Export(raw + kDecision, sentry_data.decision_bridge);
#endif
    WriteU32(raw + kTick, HAL_GetTick());
    const auto count = Encode(raw, sizeof(raw), tx_bytes, sizeof(tx_bytes));
    if (count && uart->transmit_dma({tx_bytes, uint16_t(count)}))
        ++board_link_stats.tx_frames;
    else
        ++board_link_stats.tx_missed_slots;
}
} // namespace

#ifdef SENTRY_GIMBAL
void BoardStoreRemote(const uint8_t *bytes, uint32_t timestamp)
{
    RemoteFrame sample{};
    memcpy(sample.bytes, bytes, sizeof(sample.bytes));
    sample.tick = timestamp;
    remote_frame.publish(sample);
}
#endif

bool BoardRxEventFromISR(UART_HandleTypeDef *handle)
{
    if (!uart || handle != uart->get_handle())
        return false;
    {
        const IrqGuard guard;
        if (!restart_rx)
            CapturePosition();
    }
    if (link_task)
        WakeFromISR();
    return true;
}

bool BoardRxErrorFromISR(UART_HandleTypeDef *handle)
{
    if (!uart || handle != uart->get_handle())
        return false;
    ++board_link_stats.uart_errors;
    restart_rx = true;
    if (link_task)
        WakeFromISR();
    return true;
}

/**
 * @brief 注册 BoardRun 每次排空板间接收后执行的回调。
 * @param callback 回调函数指针；为 nullptr 时不调用。
 */
void BoardSetIdleCallback(void (*callback)())
{
    idle_callback = callback;
}

/** @brief 若板间任务句柄已就绪，则从 ISR 发起任务通知唤醒。 */
void BoardNotifyFromISR()
{
    if (link_task)
        WakeFromISR();
}

void BoardRun(HAL::UART::IUartDevice &device)
{
    uart = &device;
    link_task = xTaskGetCurrentTaskHandle();
    RestartReceive();
    const uint32_t boot_id = MakeBootId();
    constexpr TickType_t period = pdMS_TO_TICKS(kPeriodMs);
    static_assert(period != 0 && sizeof(TickType_t) == sizeof(uint32_t));
    auto next = xTaskGetTickCount();
    uint16_t seq = 0;
    for (;;)
    {
        const auto late = xTaskGetTickCount() - next;
        if (late <= 0x7fffffffU)
        {
            const auto skipped = late / period;
            board_link_stats.tx_missed_slots += skipped;
            seq = uint16_t(seq + skipped);
            next += (skipped + 1) * period;
            Transmit(boot_id, seq++);
        }
        DrainReceive();
        if (idle_callback)
            idle_callback();
        const auto wait = next - xTaskGetTickCount();
        if (wait && wait <= 0x7fffffffU)
            ulTaskNotifyTake(pdTRUE, restart_rx && wait > 1 ? 1 : wait);
    }
}
} // namespace Communication
