#pragma once
#include "main.h"

enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR, HAL_BUSY };
struct FDCAN_HandleTypeDef
{
    struct { uint32_t StdFiltersNbr, RxFifo0ElmtsNbr; } Init;
    unsigned number;
};
struct FDCAN_TxHeaderTypeDef
{
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch,
             FDFormat, TxEventFifoControl, MessageMarker;
};
struct FDCAN_RxHeaderTypeDef
{
    uint32_t Identifier, IdType, RxFrameType, DataLength, BitRateSwitch, FDFormat;
};
struct FDCAN_FilterTypeDef
{
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
};
extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;

constexpr uint32_t FDCAN_STANDARD_ID = 0;
constexpr uint32_t FDCAN_EXTENDED_ID = 0x40000000;
constexpr uint32_t FDCAN_DATA_FRAME = 0;
constexpr uint32_t FDCAN_REMOTE_FRAME = 0x20000000;
constexpr uint32_t FDCAN_DLC_BYTES_8 = 8;
constexpr uint32_t FDCAN_ESI_ACTIVE = 0;
constexpr uint32_t FDCAN_BRS_OFF = 0;
constexpr uint32_t FDCAN_CLASSIC_CAN = 0;
constexpr uint32_t FDCAN_NO_TX_EVENTS = 0;
constexpr uint32_t FDCAN_FILTER_MASK = 2;
constexpr uint32_t FDCAN_FILTER_TO_RXFIFO0 = 1;
constexpr uint32_t FDCAN_FILTER_TO_RXFIFO1 = 2;
constexpr uint32_t FDCAN_ACCEPT_IN_RX_FIFO0 = 0;
constexpr uint32_t FDCAN_ACCEPT_IN_RX_FIFO1 = 1;
constexpr uint32_t FDCAN_REJECT_REMOTE = 1;
constexpr uint32_t FDCAN_RX_FIFO0 = 0x40;
constexpr uint32_t FDCAN_RX_FIFO1 = 0x41;
constexpr uint32_t FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1;
constexpr uint32_t FDCAN_IT_RX_FIFO1_NEW_MESSAGE = 0x10;

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, const FDCAN_TxHeaderTypeDef *, const uint8_t *);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *, uint32_t);

// Only the platform registers/interrupt controller are simulated.
enum IRQn_Type { FDCAN1_IT0_IRQn = 19, FDCAN2_IT0_IRQn = 20, FDCAN3_IT0_IRQn = 159 };
uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(uint32_t);
void NVIC_SetPendingIRQ(IRQn_Type);
void test_set_fifo0_notification(FDCAN_HandleTypeDef *, bool);
#define __HAL_FDCAN_DISABLE_IT(handle, event) test_set_fifo0_notification((handle), false)
#define __HAL_FDCAN_ENABLE_IT(handle, event) test_set_fifo0_notification((handle), true)
