#include "fdcan.h"

#include <string.h>

enum LoopbackResult
{
    LOOPBACK_NOT_RUN,
    LOOPBACK_PASS,
    LOOPBACK_INIT_FAILED,
    LOOPBACK_START_FAILED,
    LOOPBACK_TX_FAILED,
    LOOPBACK_RX_TIMEOUT,
    LOOPBACK_RX_FAILED,
    LOOPBACK_FRAME_MISMATCH,
    LOOPBACK_STOP_FAILED
};

volatile enum LoopbackResult mc02_loopback_result = LOOPBACK_NOT_RUN;

static enum LoopbackResult check_frame(void)
{
    uint8_t expected[8] = {0x19, 0xA4, 0xC0, 0x37, 0x00, 0x5A, 0xE8, 0xFF};
    FDCAN_TxHeaderTypeDef tx = {
        .Identifier = 0x6A5U,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = FDCAN_DLC_BYTES_8,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    };
    if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx, expected) != HAL_OK)
        return LOOPBACK_TX_FAILED;

    const uint32_t start_ms = HAL_GetTick();
    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) == 0U)
    {
        if ((uint32_t)(HAL_GetTick() - start_ms) >= 100U)
            return LOOPBACK_RX_TIMEOUT;
    }

    FDCAN_RxHeaderTypeDef rx = {0};
    uint8_t actual[64] = {0};
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx, actual) != HAL_OK)
        return LOOPBACK_RX_FAILED;
    if (rx.Identifier != tx.Identifier || rx.IdType != FDCAN_STANDARD_ID ||
        rx.RxFrameType != FDCAN_DATA_FRAME || rx.DataLength != FDCAN_DLC_BYTES_8 ||
        rx.FDFormat != FDCAN_CLASSIC_CAN || memcmp(expected, actual, sizeof expected) != 0)
        return LOOPBACK_FRAME_MISMATCH;
    return LOOPBACK_PASS;
}

void mc02_run_fdcan_loopback(void)
{
    hfdcan1.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        mc02_loopback_result = LOOPBACK_INIT_FAILED;
        return;
    }
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        mc02_loopback_result = LOOPBACK_START_FAILED;
        return;
    }

    enum LoopbackResult result = check_frame();
    if (HAL_FDCAN_Stop(&hfdcan1) != HAL_OK && result == LOOPBACK_PASS)
        result = LOOPBACK_STOP_FAILED;
    mc02_loopback_result = result;
}

#if !defined(MC02_BOARD_VALIDATION)
void MX_FREERTOS_Init(void)
{
    mc02_run_fdcan_loopback();
}
#endif
