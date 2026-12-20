/**
 * @file remote_task.cpp
 * @brief 底盘板串口接收中断分发与板间/裁判任务入口。
 */

#include "remote_task.hpp"
#include "usart.h"
#include "../../shared/uart_support.hpp"
#include "communication/boards_communication.hpp"
#include "communication/referee_protocol.hpp"
#include "communication/referee_transport.hpp"
#include "communication/robot_data.hpp"
#include <cstring>

namespace
{
uint8_t referee_rx[256]{};                 /**< USART1 裁判系统 DMA 接收缓冲区。 */
Sentry::RefereeCanonical canonical_state{}; /**< 任务上下文维护的规范裁判状态累积对象。 */

/**
 * @brief 启动裁判系统 USART1 空闲中断 DMA 接收（屏蔽半传输事件）。
 * @param device 裁判串口设备抽象引用。
 */
void StartRefereeRx(HAL::UART::IUartDevice &device)
{
    HAL::UART::Data buffer{referee_rx, sizeof(referee_rx)};
    Communication::UartSupport::StartWithoutHalfEvent(device, buffer);
}

/**
 * @brief 处理传输层校验通过的单帧裁判数据并发布规范快照与雷达目标。
 * @param cmd_id 16 位裁判命令 ID。
 * @param payload 载荷数据首地址。
 * @param length 载荷字节长度。
 * @param now_ms 解析时刻的本地毫秒时间戳。
 */
void OnRefereeFrame(uint16_t cmd_id, const uint8_t *payload, uint16_t length, uint32_t now_ms)
{
    Communication::RefereeProtocol::RadarForwardPacket radar_pkt{};
    bool radar_updated = false;
    if (!Communication::RefereeProtocol::DecodeFrame(cmd_id, payload, length, now_ms,
                                                     canonical_state, radar_pkt, radar_updated))
    {
        return;
    }

    sentry_data.referee_canonical.publish(canonical_state);

    if (radar_updated)
    {
        Sentry::RefereeRadarTarget radar{};
        std::memcpy(&radar.target, radar_pkt.target_bytes, sizeof(radar.target));
        radar.sender_id = radar_pkt.sender_id;
        radar.receiver_id = radar_pkt.receiver_id;
        radar.timestamp = radar_pkt.timestamp;
        radar.rx_count = sentry_data.radar.read().rx_count + 1U;
        sentry_data.radar.publish(radar);
    }
}

/** @brief 在 Remote_Task 线程上下文排空裁判接收环形缓冲。 */
void DrainReferee()
{
    Communication::RefereeTransportDrain(HAL_GetTick(), OnRefereeFrame);
}
} // namespace

/**
 * @brief HAL 串口空闲/接收完成中断回调，分流板间链路与裁判系统入环。
 * @param uart 触发事件的 HAL 串口句柄指针。
 * @param size 本次接收的字节数量。
 */
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (Communication::BoardRxEventFromISR(uart) || uart != &huart1)
        return;
    auto &device = HAL::UART::get_uart_bus_instance().get_uart1();
    if (Communication::UartSupport::IsHalfEvent(device))
        return;
    if (size > sizeof(referee_rx))
        size = sizeof(referee_rx);
    Communication::RefereeTransportPushFromISR(referee_rx, size);
    Communication::BoardNotifyFromISR();
    StartRefereeRx(device);
}

/**
 * @brief HAL 串口错误回调，中止接收、复位对应状态机并重新启动 DMA 接收。
 * @param uart 发生错误的 HAL 串口句柄指针。
 */
extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (Communication::BoardRxErrorFromISR(uart) || uart != &huart1)
        return;
    auto &device = HAL::UART::get_uart_bus_instance().get_uart1();
    Communication::UartSupport::AbortReceive(device);
    Communication::RefereeTransportResetRx();
    Communication::BoardNotifyFromISR();
    StartRefereeRx(device);
}

/**
 * @brief 底盘板通信任务入口：挂载裁判排空回调并运行板间串口主循环。
 * @param 未使用的任务参数指针。
 */
extern "C" void remote_task(void *)
{
    auto &bus = HAL::UART::get_uart_bus_instance();
    Communication::BoardSetIdleCallback(DrainReferee);
    StartRefereeRx(bus.get_uart1());
    Communication::BoardRun(bus.get_uart6());
}
