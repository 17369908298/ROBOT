#pragma once
#ifdef __cplusplus
extern "C"
{
#endif
/** @brief 以 1 ms 周期更新云台和发射控制，并按档位周期发布 VOFA 快照。 */
void control_task(void *argument);
/** @brief 低优先级 VOFA/RTT 遥测发送任务，消费最新 VofaFrame 快照。 */
void vofa_task(void *argument);
#ifdef __cplusplus
}
#endif
