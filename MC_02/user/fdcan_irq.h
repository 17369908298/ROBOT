#pragma once

#include "fdcan.h"

#ifdef __cplusplus
extern "C" {
#endif

void mc02_fdcan_poll_retry(void);
void mc02_fdcan_software_irq(FDCAN_HandleTypeDef *handle);

#ifdef __cplusplus
}
#endif
