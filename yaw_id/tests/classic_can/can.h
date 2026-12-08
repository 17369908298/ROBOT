#pragma once
#include <cstdint>

enum HAL_StatusTypeDef { HAL_OK, HAL_ERROR };
enum HAL_CAN_StateTypeDef { HAL_CAN_STATE_READY, HAL_CAN_STATE_LISTENING };
struct CAN_HandleTypeDef { unsigned number; HAL_CAN_StateTypeDef state; };
struct CAN_FilterTypeDef
{
    uint32_t FilterActivation, FilterBank, FilterFIFOAssignment, FilterIdHigh, FilterIdLow,
             FilterMaskIdHigh, FilterMaskIdLow, FilterMode, FilterScale, SlaveStartFilterBank;
};
struct CAN_TxHeaderTypeDef { uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime; };
struct CAN_RxHeaderTypeDef { uint32_t StdId, ExtId, IDE, RTR, DLC; };
extern CAN_HandleTypeDef hcan1, hcan2;

constexpr uint32_t CAN_ID_STD = 0, CAN_ID_EXT = 4, CAN_RTR_DATA = 0, CAN_RTR_REMOTE = 2, DISABLE = 0;
constexpr uint32_t CAN_FILTER_FIFO0 = 0, CAN_FILTER_FIFO1 = 1, CAN_FILTER_ENABLE = 1,
                   CAN_FILTERMODE_IDMASK = 0, CAN_FILTERSCALE_32BIT = 1;
constexpr uint32_t CAN_IT_RX_FIFO0_MSG_PENDING = 2, CAN_IT_RX_FIFO1_MSG_PENDING = 16;
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, const CAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t);
HAL_CAN_StateTypeDef HAL_CAN_GetState(CAN_HandleTypeDef *);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, const CAN_TxHeaderTypeDef *, uint8_t *, uint32_t *);
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *, uint32_t, CAN_RxHeaderTypeDef *, uint8_t *);
uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(uint32_t);
