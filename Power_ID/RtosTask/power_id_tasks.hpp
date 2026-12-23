#pragma once

/**
 * @file power_id_tasks.hpp
 * @brief A 板独立底盘功率辨识工程任务与 USB 刷新 C 入口声明。
 */

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 1 kHz 控制、情景步进与数据入队任务入口。 */
void power_id_control_task(void *argument);

/** @brief 1 kHz CAN1 电机指令发送任务入口。 */
void power_id_can_task(void *argument);

/** @brief 供 StartDefaultTask 周期调用的非阻塞 USB CDC 批量发送刷新入口。 */
void power_id_flush_usb(void);

#ifdef __cplusplus
}
#endif
