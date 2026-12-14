#pragma once
#include <stdint.h>
#if defined(STM32F427xx) || defined(USE_HAL_DRIVER)
#include "stm32f4xx_hal.h"
#endif
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float j_kg_m2;
    float b_nm_s_rad;
    float coulomb_nm;
    float bias_nm;
    float vaf_percent;
    float vaf_c4_percent;
    float frf_match_err_pct;
    float j_live;
    float b_live;
    float coulomb_live;
    float bias_live;
    float vaf_live;
    float nonparam_coherence_mean;
    float nonparam_j_est;
    float nonparam_b_est;
    float gyro_scale;
    float gyro_corr;
    uint8_t nonparam_peak_lag;
    uint8_t valid;
    uint8_t fail_reason;
    uint8_t sat_pct;
    uint16_t run_count;
    uint16_t fit_n;
} YawIdLiveSummary;

void YawId_CreateTasks(void);
void YawId_TimerIrq(void);
void YawId_FaultStop(void);
extern volatile float yaw_id_probe_channels[24];
extern volatile YawIdLiveSummary yaw_id_live_summary;
extern volatile unsigned yaw_id_state, yaw_id_fault, yaw_id_tx_drops, yaw_id_can_errors;
extern volatile unsigned yaw_id_init_stage, yaw_id_vofa_tx_frames, yaw_id_vofa_status_frames;
extern volatile unsigned yaw_id_usb_tx_batches, yaw_id_ring_peak;
#ifdef __cplusplus
}
#endif
