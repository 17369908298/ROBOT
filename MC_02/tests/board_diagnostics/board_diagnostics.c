#include "main.h"
#include "cmsis_os2.h"
#include "usb_device.h"

extern USBD_HandleTypeDef hUsbDeviceHS;

#if defined(MC02_BOARD_VALIDATION)
void mc02_run_fdcan_loopback(void);
#endif

typedef struct
{
    uint32_t sequence;
    uint32_t board_tick_ms;
    uint32_t kernel_tick;
    uint32_t interval_ms;
    uint32_t minimum_stack_free_bytes;
    uint8_t usb_configured;
} BoardDiagnostics;

volatile BoardDiagnostics mc02_board_diagnostics;
volatile uint8_t mc02_diagnostics_task_created;

static void sample_board(void *argument)
{
    (void)argument;
#if !defined(MC02_BOARD_VALIDATION)
    MX_USB_DEVICE_Init();
#endif

    const osThreadId_t self = osThreadGetId();
    const uint32_t sample_period_ticks = osKernelGetTickFreq() / 10U;
    uint32_t previous_ms = HAL_GetTick();

    for (;;)
    {
        const uint32_t now_ms = HAL_GetTick();
        const uint32_t now_ticks = osKernelGetTickCount();
        const uint32_t stack_free = osThreadGetStackSpace(self);
        const uint8_t configured = hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED;

        /* An even, nonzero sequence identifies a complete sample in Keil Watch. */
        ++mc02_board_diagnostics.sequence;
        __DMB();
        mc02_board_diagnostics.board_tick_ms = now_ms;
        mc02_board_diagnostics.kernel_tick = now_ticks;
        mc02_board_diagnostics.interval_ms = now_ms - previous_ms;
        mc02_board_diagnostics.minimum_stack_free_bytes = stack_free;
        mc02_board_diagnostics.usb_configured = configured;
        __DMB();
        ++mc02_board_diagnostics.sequence;

        previous_ms = now_ms;
        osDelay(sample_period_ticks);
    }
}

void MX_FREERTOS_Init(void)
{
#if defined(MC02_BOARD_VALIDATION)
    mc02_run_fdcan_loopback();
#endif

    const osThreadAttr_t attributes = {
        .name = "boardDiag",
        .stack_size = 512U,
        .priority = osPriorityBelowNormal,
    };
    mc02_diagnostics_task_created = osThreadNew(sample_board, NULL, &attributes) != NULL;
}
