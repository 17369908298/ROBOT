#include "remote_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"
#include "../../shared/uart_support.hpp"
#include "communication/robot_data.hpp"
#include "communication/boards_communication.hpp"
#include <cmath>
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
//   UART5   (100000 9E2): DT7 遥控器
//   UART7   (921600 8N1): 主云台 HI12 IMU
//   USART10 (256000 8N1): 基座 HI12 IMU
//   USART1  (115200 8N1): 云台-底盘板间通信 (Circular RX DMA + TX DMA)
uint8_t rx_dt7[256]{};
uint8_t rx_main_imu[256]{};
uint8_t rx_base_imu[128]{};

struct RxPort
{
    UART_HandleTypeDef *handle;
    HAL::UART::UartDeviceId id;
    uint8_t *bytes;
    uint16_t capacity;
};

RxPort ports[] = {
    {&huart5, HAL::UART::UartDeviceId::HAL_Uart5, rx_dt7, sizeof(rx_dt7)},
    {&huart7, HAL::UART::UartDeviceId::HAL_Uart7, rx_main_imu, sizeof(rx_main_imu)},
    {&huart10, HAL::UART::UartDeviceId::HAL_Uart10, rx_base_imu, sizeof(rx_base_imu)},
};

void StartRx(HAL::UART::IUartDevice &device, const RxPort &port)
{
    HAL::UART::Data data{port.bytes, port.capacity};
    Communication::UartSupport::StartWithoutHalfEvent(device, data);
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

void ImuReceive(BSP::IMU::HI12_float &sensor, Sentry::Snapshot<Sentry::IMUData> &channel,
                const uint8_t *data, uint16_t size)
{
    sensor.DataUpdate(data, size);
    const uint32_t tick = sensor.GetFeedbackTick();
    if (tick == 0 || tick == channel.read().timestamp)
        return;
    Sentry::IMUData value{};
    for (int i = 0; i < 3; ++i)
    {
        value.angle_deg[i] = sensor.GetAngle(i);
        value.gyro_dps[i] = sensor.GetGyro(i);
        // HI12 加速度以 g 输出，在发布公共数据前换算为 m/s²。
        value.acc_mss[i] = sensor.GetAcc(i) * 9.80665f;
        if (!std::isfinite(value.angle_deg[i]) || !std::isfinite(value.gyro_dps[i]))
            return;
    }
    for (int i = 0; i < 4; ++i)
    {
        value.quaternion[i] = sensor.GetQuaternion(i);
        if (!std::isfinite(value.quaternion[i]))
            return;
    }
    value.timestamp = tick;
    channel.publish(value);
}

void BoardTask(void *argument)
{
    Communication::BoardRun(*static_cast<HAL::UART::IUartDevice *>(argument));
}
} // namespace

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (Communication::BoardRxEventFromISR(uart))
        return;
    for (auto &port : ports)
    {
        if (port.handle != uart)
            continue;
        auto &device = HAL::UART::get_uart_bus_instance().get_device(port.id);
        if (Communication::UartSupport::IsHalfEvent(device))
            return;
        if (size > port.capacity)
            size = port.capacity;
        if (uart == &huart5)
            RemoteReceive(port.bytes, size);
        else if (uart == &huart10)
            ImuReceive(base_imu, sentry_data.big_imu, port.bytes, size);
        else if (uart == &huart7)
            ImuReceive(imu, sentry_data.main_imu, port.bytes, size);
        StartRx(device, port);
        return;
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (Communication::BoardRxErrorFromISR(uart))
        return;
    for (auto &port : ports)
    {
        if (port.handle != uart)
            continue;
        auto &device = HAL::UART::get_uart_bus_instance().get_device(port.id);
        Communication::UartSupport::AbortReceive(device);
        if (uart == &huart10)
            base_imu.ResetReceiveBuffer();
        else if (uart == &huart7)
            imu.ResetReceiveBuffer();
        StartRx(device, port);
        return;
    }
}

extern "C" void remote_task(void *)
{
    auto &bus = HAL::UART::get_uart_bus_instance();
    for (auto &port : ports)
    {
        StartRx(bus.get_device(port.id), port);
    }
    // The bus is initialized before the board task starts and before it enables its RX DMA.
    // BoardLink 优先级严格低于 HostCommTask，消除同优先级时间片竞争。
    TaskHandle_t board_handle = nullptr;
    const UBaseType_t host_prio = uxTaskPriorityGet(nullptr);
    const UBaseType_t board_prio = host_prio > 1U ? (host_prio - 1U) : 1U;
    const auto created =
        xTaskCreate(BoardTask, "BoardLink", 512, &bus.get_uart1(), board_prio, &board_handle);
    configASSERT(created == pdPASS);
    RtosPerf::RegisterBoardLinkHandle(board_handle);
    TickType_t tick = xTaskGetTickCount();
    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_host_comm, 2000U);
    // USB 仍由原 2 ms 任务处理，板间 UART 由 BoardLink 任务调度。
    for (;;)
    {
        const std::uint32_t start_cycles = perf_timer.begin();
        Communication::HostUpdate();
        perf_timer.end(start_cycles);
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(2));
    }
}
