#pragma once
#ifdef __cplusplus
extern "C"
{
#endif
/** @brief 在调度器启动前完成 UART 总线初始化并开启 DT7 与双 IMU 的 RX DMA。 */
void remote_init_uarts(void);
/** @brief 在控制任务每拍起始消费主/基座 IMU 的 Circular DMA 新增字节并发布快照。 */
void remote_drain_imus(void);
/** @brief 上位机 USB 事件驱动通信及板间任务拉起入口。 */
void remote_task(void *argument);
#ifdef __cplusplus
}
#endif
