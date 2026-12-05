#pragma once
#include <cstdint>

struct DMA_HandleTypeDef { std::uint16_t remaining{}; };
struct UART_HandleTypeDef { DMA_HandleTypeDef *hdmarx{}; int gState{}; };

constexpr int HAL_UART_STATE_READY = 0;
constexpr int HAL_UART_RXEVENT_HT = 1;
constexpr int HAL_OK = 0;
constexpr int DMA_IT_HT = 1;
inline int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *) { return 0; }
inline int HAL_UART_AbortReceive(UART_HandleTypeDef *) { return HAL_OK; }
inline void __HAL_DMA_DISABLE_IT(DMA_HandleTypeDef *, int) {}
inline void __HAL_UART_CLEAR_OREFLAG(UART_HandleTypeDef *) {}
inline auto __HAL_DMA_GET_COUNTER(DMA_HandleTypeDef *dma) { return dma->remaining; }

constexpr std::uint32_t RNG_CR_RNGEN = 4;
constexpr std::uint32_t RNG_SR_DRDY = 1;
constexpr std::uint32_t RNG_SR_CECS = 2;
constexpr std::uint32_t RNG_SR_SECS = 4;
struct HostRng { std::uint32_t CR{}, SR{RNG_SR_DRDY}, DR{0x12345678}; };
inline HostRng host_rng;
inline auto *RNG = &host_rng;
inline void __HAL_RCC_RNG_CLK_ENABLE() {}
inline void __HAL_RCC_RNG_CLK_DISABLE() {}
inline void __DMB() {}

std::uint32_t HAL_GetTick();
std::uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(std::uint32_t mask);
inline void __enable_irq() { __set_PRIMASK(0); }

using BaseType_t = int;
using TickType_t = std::uint32_t;
using TaskHandle_t = void *;
constexpr BaseType_t pdFALSE = 0;
constexpr BaseType_t pdTRUE = 1;
constexpr TickType_t pdMS_TO_TICKS(TickType_t value) { return value; }
inline void portYIELD_FROM_ISR(BaseType_t) {}
inline void vTaskNotifyGiveFromISR(TaskHandle_t, BaseType_t *) {}
inline void vTaskDelay(TickType_t) {}
inline TickType_t xTaskGetTickCount() { return HAL_GetTick(); }
TaskHandle_t xTaskGetCurrentTaskHandle();
std::uint32_t ulTaskNotifyTake(BaseType_t, TickType_t);
