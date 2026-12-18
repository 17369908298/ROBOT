#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C"
{
#endif
/** @brief 在调度器启动前完成 FDCAN 总线初始化与接收回调注册。 */
void can_send_init(void);
/** @brief 注册 CAN 发送任务句柄，供控制任务发布最新快照后立即唤醒。 */
void can_send_register_task(void *task_handle);
/** @brief 由控制任务调用，通知 CAN 发送任务立即消费最新电机命令快照。 */
void can_send_notify(void);
/** @brief DM 状态维护及 CAN 电机命令发送任务入口。 */
void can_send_task(void *argument);
#ifdef __cplusplus
}
#endif
