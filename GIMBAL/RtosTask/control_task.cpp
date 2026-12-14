#include "control_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "gimbal_control.hpp"
#include "shooter_control.hpp"
#include "usart.h"
#include <cstring>

GimbalCtrl gimbal;
ShooterCtrl shooter;
Sentry::Snapshot<App::Onmi::GimbalMotionStatus> App::Onmi::gimbalMotionStatus;
Sentry::Snapshot<App::Onmi::VisionTrackingStatus> App::Onmi::visionTrackingStatus;

// VOFA：UART8/115200/JustFloat；0、4 档 200 Hz，2 档 100 Hz，其余 50 Hz。
// profile：0 拨盘、1 摩擦轮、2 云台、3 完整数据、4 位置跟踪门控、5 双轴实验格式 V1（50 Hz）。
volatile uint32_t vofa_profile = 2;
volatile bool vofa_enable = true;

namespace
{
void send_vofa_frame(const float *data, uint8_t count)
{
    static uint8_t tx[GimbalCtrl::kDualYawFields * 4 + 4]{};
    if (!data || count == 0 || count > GimbalCtrl::kDualYawFields || huart8.gState != HAL_UART_STATE_READY)
        return;
    memcpy(tx, data, count * 4);
    const uint8_t tail[] = {0, 0, 0x80, 0x7f};
    memcpy(tx + count * 4, tail, 4);
    HAL_UART_Transmit_DMA(&huart8, tx, uint16_t(count * 4 + 4));
}
} // namespace

void vofa_sendN(const float *data, uint8_t count)
{
    if (count <= 29U)
        send_vofa_frame(data, count);
}

namespace
{
void update_vofa(uint32_t now, uint32_t &vofa_tick)
{
    const uint32_t profile = vofa_profile;
    uint32_t period_ms = 20U;
    if (profile == 0U || profile == 4U)
        period_ms = 5U;
    else if (profile == 2U)
        period_ms = 10U;
    if (!vofa_enable || now - vofa_tick < period_ms)
        return;

    float values[GimbalCtrl::kDualYawFields]{};
    unsigned n;
    if (profile == 5U)
        n = gimbal.GetDualYawVofaData(values);
    else if (profile == 4U)
        n = gimbal.GetTrackingVofaData(values);
    else
        n = profile < 2U ? shooter.GetVofaData(values, profile == 1U)
                         : gimbal.GetVofaData(values, profile == 3U);
    if (profile == 5U)
        send_vofa_frame(values, uint8_t(n));
    else
        vofa_sendN(values, uint8_t(n));
    // 到期即计入本轮，即使帧未提交或 DMA 返回失败。
    vofa_tick = now;
}
} // namespace

extern "C" void control_task(void *)
{
    // 控制器初始化与主循环同属本任务；CAN 发送任务只消费已发布的命令。
    gimbal.Init();
    shooter.Init();
    TickType_t tick = xTaskGetTickCount();
    uint32_t vofa_tick = 0;
    for (;;)
    {
        const uint32_t now = HAL_GetTick();
        gimbal.Update();
        shooter.Update();
        update_vofa(now, vofa_tick);
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
    }
}
