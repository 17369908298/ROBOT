#ifndef MC02_FDCAN_RX_H
#define MC02_FDCAN_RX_H

#include <stdbool.h>
#include "fdcan.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    uint32_t accepted;
    uint32_t rejected;
    uint32_t read_errors;
    uint32_t deferred_drains_completed;
} Mc02FdcanRxStats;

/* Called once per existing default-task iteration. It never reads a frame. */
void mc02_fdcan_rx_poll(void);
/* Called only at the tail of the corresponding FDCAN IT0 IRQ handler. */
void mc02_fdcan_rx_recover_irq(FDCAN_HandleTypeDef *handle);
/* Snapshot for this physical port's FIFO0 IRQ path; 32-bit counters wrap. */
bool mc02_fdcan_rx_get_stats(const FDCAN_HandleTypeDef *handle, Mc02FdcanRxStats *stats);

#ifdef __cplusplus
}
#endif
#endif
