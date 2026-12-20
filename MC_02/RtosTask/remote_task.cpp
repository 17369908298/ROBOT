#include "remote_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"
#include "../../shared/uart_support.hpp"
#include "communication/robot_data.hpp"
#include "communication/boards_communication.hpp"
#include <cmath>
#include <cstring>
#include "../../shared/board_wire.hpp"
#include "BSP/RemoteControl/DT7.hpp"
#include "../../shared/dt7_snapshot.hpp"
#include "BSP/IMU/HI12_imu.hpp"
#include "communication/host_communication.hpp"
#include "RtosTask/rtos_perf.hpp"

BSP::REMOTE_CONTROL::RemoteController remote(300);
BSP::IMU::HI12_float imu, base_imu;

namespace
{
// MC_02 串口外设分配：
//   UART5   (100000 9E2): DT7 遥控器 (Normal RX DMA, NVIC 优先级 5)
//   UART7   (921600 8N1): 主云台 HI12 IMU (Circular RX DMA, NVIC 优先级 4, 零重解析 ISR)
//   USART10 (256000 8N1): 基座 HI12 IMU (Circular RX DMA, NVIC 优先级 6, 零重解析 ISR)
//   USART1  (230400 8N1): 云台-底盘板间通信 (Circular RX DMA + TX DMA, NVIC 优先级 5)
constexpr std::uint16_t kImuRingSize = 256U;
static_assert((kImuRingSize & (kImuRingSize - 1U)) == 0U, "IMU ring size must be power of two");

#if defined(__ARMCC_VERSION) || defined(__GNUC__)
#define MC02_DMA_BUFFER __attribute__((section(".dma_buffer"), aligned(4)))
#else
#define MC02_DMA_BUFFER alignas(4)
#endif

MC02_DMA_BUFFER uint8_t rx_dt7[256]{};
MC02_DMA_BUFFER uint8_t rx_main_imu[kImuRingSize]{};
MC02_DMA_BUFFER uint8_t rx_base_imu[kImuRingSize]{};

struct CircularImuPort
{
    UART_HandleTypeDef *handle;
    HAL::UART::UartDeviceId id;
    HAL::UART::IUartDevice *device;
    uint8_t *ring;
    BSP::IMU::HI12_float *sensor;
    Sentry::Snapshot<Sentry::IMUData> *channel;
    volatile uint16_t dma_pos;
    volatile uint32_t produced;
    uint32_t consumed;
    volatile bool restart_rx;
    bool initialized;
};

CircularImuPort imu_ports[] = {
    {&huart7, HAL::UART::UartDeviceId::HAL_Uart7, nullptr, rx_main_imu, &imu, &sentry_data.main_imu,
     0U, 0U, 0U, false, false},
    {&huart10, HAL::UART::UartDeviceId::HAL_Uart10, nullptr, rx_base_imu, &base_imu,
     &sentry_data.big_imu, 0U, 0U, 0U, false, false},
};

HAL::UART::IUartDevice *dt7_device = nullptr;
bool uarts_initialized = false;

void StartDt7Rx()
{
    if (dt7_device == nullptr)
        return;
    HAL::UART::Data data{rx_dt7, sizeof(rx_dt7)};
    Communication::UartSupport::StartWithoutHalfEvent(*dt7_device, data);
}

void RestartImuPort(CircularImuPort &port)
{
    if (port.device == nullptr)
        return;
    Communication::UartSupport::AbortReceive(*port.device);
    port.sensor->ResetReceiveBuffer();

    // 短时屏蔽 >= 4 级中断，确保重装 Circular DMA 与指针复位原子一致。
    constexpr uint32_t kImuLockBasepri = 0x40U;
    const uint32_t prev = __get_BASEPRI();
    if (prev == 0U || prev > kImuLockBasepri)
        __set_BASEPRI(kImuLockBasepri);
    __DMB();
    port.dma_pos = 0U;
    port.produced = 0U;
    port.consumed = 0U;
    port.restart_rx = false;
    HAL::UART::Data data{port.ring, kImuRingSize};
    if (!port.device->receive_dma_idle(data))
        port.restart_rx = true;
    __DMB();
    __set_BASEPRI(prev);
}

// 仅在对应 UART/DMA 同级 ISR 中调用（同优先级不嵌套）：零 memmove、零浮点、零 RTOS API。
void CaptureImuPositionFromISR(CircularImuPort &port)
{
    if (port.device == nullptr || port.restart_rx)
        return;
    const uint16_t remaining = Communication::UartSupport::DmaRemaining(*port.device);
    const uint16_t pos = static_cast<uint16_t>((kImuRingSize - remaining) & (kImuRingSize - 1U));
    const uint16_t count = static_cast<uint16_t>((pos - port.dma_pos) & (kImuRingSize - 1U));
    if (count == 0U)
        return;
    __DMB();
    port.dma_pos = pos;
    port.produced += static_cast<uint32_t>(count);
}

void PublishImuIfUpdated(BSP::IMU::HI12_float &sensor, Sentry::Snapshot<Sentry::IMUData> &channel)
{
    const uint32_t tick = sensor.GetFeedbackTick();
    if (tick == 0U || tick == channel.read().timestamp)
        return;
    Sentry::IMUData value{};
    for (int i = 0; i < 3; ++i)
    {
        value.angle_deg[i] = sensor.GetAngle(i);
        value.gyro_dps[i] = sensor.GetGyro(i);
        // HI12 加速度以 g 输出，在发布公共数据前换算为 m/s²。
        value.acc_mss[i] = sensor.GetAcc(i) * 9.80665f;
        if (!std::isfinite(value.angle_deg[i]) || !std::isfinite(value.gyro_dps[i]) ||
            !std::isfinite(value.acc_mss[i]))
            return;
    }
    for (int i = 0; i < 4; ++i)
    {
        value.quaternion[i] = sensor.GetQuaternion(i);
        if (!std::isfinite(value.quaternion[i]))
            return;
    }
    value.temperature_c = sensor.GetTemperature();
    value.sensor_timestamp_ms = sensor.GetSystemTimeMs();
    value.timestamp = tick;
    channel.publish(value);
}

void DrainImuPort(CircularImuPort &port)
{
    if (!port.initialized)
        return;
    if (port.restart_rx)
    {
        RestartImuPort(port);
        return;
    }
    // 兼顾 ISR 尚未触发的最近字节：读取硬件 DMA 实时剩余量并在线程上下文推进。
    const uint32_t prod = port.produced;
    uint32_t pending = prod - port.consumed;
    if (pending == 0U)
        return;
    if (pending > kImuRingSize)
    {
        // 缓冲溢出，丢弃旧残帧，保留最新一整环字节并重新同步帧头。
        port.sensor->ResetReceiveBuffer();
        port.consumed = prod - kImuRingSize;
        pending = kImuRingSize;
    }

    uint8_t local[kImuRingSize];
    const uint16_t start = static_cast<uint16_t>(port.consumed & (kImuRingSize - 1U));
    const uint16_t first = static_cast<uint16_t>(
        pending <= static_cast<uint32_t>(kImuRingSize - start) ? pending : (kImuRingSize - start));
    __DMB();
    std::memcpy(local, port.ring + start, first);
    if (pending > first)
        std::memcpy(local + first, port.ring, pending - first);
    port.consumed = prod;

    port.sensor->DataUpdate(local, static_cast<uint16_t>(pending));
    PublishImuIfUpdated(*port.sensor, *port.channel);
}

void RemoteReceive(const uint8_t *bytes, uint16_t size)
{
    constexpr auto frame_size = Communication::BoardWire::kRemoteSize;
    if (size % frame_size != 0)
        return;
    for (size_t i = 0; i < size; i += frame_size)
    {
        const auto frame = bytes + i;
        if (!Communication::IsValidDt7Frame(frame, frame_size))
            continue;
        remote.parseData(frame);
        const auto tick = HAL_GetTick();
        sentry_data.remote.publish(Communication::MakeDt7Snapshot(remote, tick));
        Communication::BoardStoreRemote(frame, tick);
    }
}

void BoardTask(void *argument)
{
    Communication::BoardRun(*static_cast<HAL::UART::IUartDevice *>(argument));
}
} // namespace

extern "C" void remote_init_uarts(void)
{
    if (uarts_initialized)
        return;
    auto &bus = HAL::UART::get_uart_bus_instance();
    dt7_device = &bus.get_device(HAL::UART::UartDeviceId::HAL_Uart5);
    StartDt7Rx();
    for (auto &port : imu_ports)
    {
        port.device = &bus.get_device(port.id);
        port.initialized = true;
        RestartImuPort(port);
    }
    uarts_initialized = true;
}

extern "C" void remote_drain_imus(void)
{
    for (auto &port : imu_ports)
    {
        DrainImuPort(port);
    }
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (Communication::BoardRxEventFromISR(uart))
        return;
    for (auto &port : imu_ports)
    {
        if (port.handle == uart)
        {
            CaptureImuPositionFromISR(port);
            return;
        }
    }
    if (uart == &huart5 && dt7_device != nullptr)
    {
        if (Communication::UartSupport::IsHalfEvent(*dt7_device))
            return;
        if (size > sizeof(rx_dt7))
            size = sizeof(rx_dt7);
        RemoteReceive(rx_dt7, size);
        StartDt7Rx();
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (Communication::BoardRxErrorFromISR(uart))
        return;
    for (auto &port : imu_ports)
    {
        if (port.handle == uart)
        {
            port.restart_rx = true;
            return;
        }
    }
    if (uart == &huart5 && dt7_device != nullptr)
    {
        Communication::UartSupport::AbortReceive(*dt7_device);
        StartDt7Rx();
    }
}

extern "C" void remote_task(void *)
{
    remote_init_uarts();
    auto &bus = HAL::UART::get_uart_bus_instance();
    Communication::HostRegisterTask(xTaskGetCurrentTaskHandle());

    // BoardLink 优先级严格低于 HostCommTask，消除同优先级时间片竞争。
    TaskHandle_t board_handle = nullptr;
    const UBaseType_t host_prio = uxTaskPriorityGet(nullptr);
    const UBaseType_t board_prio = host_prio > 1U ? (host_prio - 1U) : 1U;
    const auto created =
        xTaskCreate(BoardTask, "BoardLink", 512, &bus.get_uart1(), board_prio, &board_handle);
    configASSERT(created == pdPASS);
    RtosPerf::RegisterBoardLinkHandle(board_handle);

    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_host_comm, 1000U);
    // USB 下行由 OTG_HS ISR 事件唤醒立即解析；上行帧仍由 HostUpdate 内部按 1 ms 节拍调度发送。
    for (;;)
    {
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
        const std::uint32_t start_cycles = perf_timer.begin();
        Communication::HostUpdate();
        perf_timer.end(start_cycles);
    }
}
