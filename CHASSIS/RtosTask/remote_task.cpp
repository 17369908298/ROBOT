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
uint8_t referee_rx[256]{};
Sentry::RefereeCanonical canonical_state{};

void StartRefereeRx(HAL::UART::IUartDevice &device)
{
    HAL::UART::Data buffer{referee_rx, sizeof(referee_rx)};
    Communication::UartSupport::StartWithoutHalfEvent(device, buffer);
}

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

void DrainReferee()
{
    Communication::RefereeTransportDrain(HAL_GetTick(), OnRefereeFrame);
}
} // namespace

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

extern "C" void remote_task(void *)
{
    auto &bus = HAL::UART::get_uart_bus_instance();
    Communication::BoardSetIdleCallback(DrainReferee);
    StartRefereeRx(bus.get_uart1());
    Communication::BoardRun(bus.get_uart6());
}
