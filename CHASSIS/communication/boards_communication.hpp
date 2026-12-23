#pragma once

#include "usart.h"
#include <cstdint>

namespace HAL::UART { class IUartDevice; }

namespace Communication
{
struct BoardLinkStats
{
    uint32_t tx_frames = 0;
    uint32_t tx_missed_slots = 0;
    uint32_t rx_frames = 0;
    uint32_t rx_missed_slots = 0;
    uint32_t rx_max_interval_ms = 0;
    uint32_t rx_crc_errors = 0;
    uint32_t rx_framing_errors = 0;
    uint32_t rx_overruns = 0;
    uint32_t rx_old_frames = 0;
    uint32_t rx_start_failures = 0;
    uint32_t uart_errors = 0;
    uint32_t peer_restarts = 0;
};

extern volatile BoardLinkStats board_link_stats;
void BoardRun(HAL::UART::IUartDevice &device);
/**
 * @brief 注册板间任务主循环每次收发后调用的空闲回调（用于排空裁判环形缓冲）。
 * @param callback 回调函数指针；传 nullptr 表示取消注册。
 */
void BoardSetIdleCallback(void (*callback)());

/** @brief 从中断上下文唤醒板间通信任务，加速处理刚入环的外部串口数据。 */
void BoardNotifyFromISR();
bool BoardRxEventFromISR(UART_HandleTypeDef *uart);
bool BoardRxErrorFromISR(UART_HandleTypeDef *uart);
#ifdef SENTRY_GIMBAL
void BoardStoreRemote(const uint8_t *bytes, uint32_t timestamp);
#endif
} // namespace Communication
