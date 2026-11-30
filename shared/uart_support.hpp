#pragma once

#include "HAL/UART/uart_hal.hpp"

namespace Communication::UartSupport
{
// Application-side operations missing from the existing UART device interface.
inline void StartWithoutHalfEvent(HAL::UART::IUartDevice &device, HAL::UART::Data &data)
{
    auto *dma = device.get_handle()->hdmarx;
    if (device.receive_dma_idle(data) && dma)
        __HAL_DMA_DISABLE_IT(dma, DMA_IT_HT);
}

inline bool IsHalfEvent(const HAL::UART::IUartDevice &device)
{
    auto *handle = device.get_handle();
    return handle->hdmarx && HAL_UARTEx_GetRxEventType(handle) == HAL_UART_RXEVENT_HT;
}

inline bool AbortReceive(HAL::UART::IUartDevice &device)
{
    auto *handle = device.get_handle();
    if (HAL_UART_AbortReceive(handle) != HAL_OK)
        return false;
    // The SR/DR read sequence clears the receive error flags together.
    __HAL_UART_CLEAR_OREFLAG(handle);
    return true;
}

inline uint16_t DmaRemaining(const HAL::UART::IUartDevice &device)
{
    auto *dma = device.get_handle()->hdmarx;
    return dma ? static_cast<uint16_t>(__HAL_DMA_GET_COUNTER(dma)) : 0;
}

inline bool TxReady(const HAL::UART::IUartDevice &device)
{
    return device.get_handle()->gState == HAL_UART_STATE_READY;
}
} // namespace Communication::UartSupport
