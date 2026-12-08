#pragma once

#include <cstdint>

enum IRQn_Type { FDCAN1_IT0_IRQn, FDCAN2_IT0_IRQn, FDCAN3_IT0_IRQn };
enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };

enum : uint32_t
{
    FDCAN_FRAME_CLASSIC = 0,
    FDCAN_STANDARD_ID = 0,
    FDCAN_EXTENDED_ID = 0x40000000U,
    FDCAN_FILTER_MASK = 2,
    FDCAN_FILTER_TO_RXFIFO0 = 1,
    FDCAN_ACCEPT_IN_RX_FIFO0 = 0,
    FDCAN_REJECT_REMOTE = 1,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1,
    FDCAN_BRS_OFF = 0,
    FDCAN_CLASSIC_CAN = 0,
    FDCAN_ESI_ACTIVE = 0,
    FDCAN_NO_TX_EVENTS = 0,
    FDCAN_DATA_FRAME = 0,
    FDCAN_REMOTE_FRAME = 1,
    FDCAN_RX_FIFO0 = 0
};

struct FDCAN_HandleTypeDef
{
    struct { uint32_t RxFifo0ElmtsNbr, StdFiltersNbr, FrameFormat; } Init;
    unsigned index;
};
struct FDCAN_FilterTypeDef
{
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
};
struct FDCAN_TxHeaderTypeDef
{
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator,
             BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
};
struct FDCAN_RxHeaderTypeDef
{
    uint32_t Identifier, IdType, RxFrameType, DataLength, BitRateSwitch, FDFormat;
};

extern FDCAN_HandleTypeDef hfdcan1, hfdcan2, hfdcan3;
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t, uint32_t, uint32_t, uint32_t);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *, uint32_t, uint32_t);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *, uint32_t);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, const FDCAN_TxHeaderTypeDef *, const uint8_t *);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *, uint32_t, FDCAN_RxHeaderTypeDef *, uint8_t *);
void __HAL_FDCAN_DISABLE_IT(FDCAN_HandleTypeDef *, uint32_t);
void __HAL_FDCAN_ENABLE_IT(FDCAN_HandleTypeDef *, uint32_t);
uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(uint32_t);
void NVIC_SetPendingIRQ(IRQn_Type);
