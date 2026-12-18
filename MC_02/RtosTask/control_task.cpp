#include "control_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "gimbal_control.hpp"
#include "shooter_control.hpp"
#include "can_send_task.hpp"
#include "RtosTask/rtos_perf.hpp"
#include "HAL/LOGGER/SEGGER/RTT/SEGGER_RTT.h"
#include <cstring>

GimbalCtrl gimbal;
ShooterCtrl shooter;
Sentry::Snapshot<App::Onmi::GimbalMotionStatus> App::Onmi::gimbalMotionStatus;
Sentry::Snapshot<App::Onmi::VisionTrackingStatus> App::Onmi::visionTrackingStatus;

// VOFA：SEGGER RTT 上行通道 1 ("VOFA", 非阻塞 NO_BLOCK_SKIP) / JustFloat；
// 0、4 档 200 Hz，2 档 100 Hz，其余 50 Hz。
// profile：0 拨盘、1 摩擦轮、2 云台、3 完整数据、4 位置跟踪门控。
volatile uint32_t vofa_profile = 2;
volatile bool vofa_enable = true;

namespace
{
constexpr unsigned kVofaRttChannel = 1U;
char vofa_rtt_buffer[1024]{};

void init_vofa_rtt()
{
    SEGGER_RTT_ConfigUpBuffer(kVofaRttChannel, "VOFA", vofa_rtt_buffer, sizeof(vofa_rtt_buffer),
                              SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}
} // namespace

void vofa_sendN(const float *data, uint8_t count)
{
    static uint8_t tx[29 * 4 + 4]{};
    if (!data || count == 0 || count > 29)
        return;
    memcpy(tx, data, count * 4U);
    const uint8_t tail[] = {0, 0, 0x80, 0x7f};
    memcpy(tx + count * 4U, tail, 4U);
    SEGGER_RTT_Write(kVofaRttChannel, tx, count * 4U + 4U);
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

    float values[29]{};
    unsigned n;
    if (profile == 4U)
        n = gimbal.GetTrackingVofaData(values);
    else
        n = profile < 2U ? shooter.GetVofaData(values, profile == 1U)
                         : gimbal.GetVofaData(values, profile == 3U);
    vofa_sendN(values, uint8_t(n));
    // 到期即计入本轮，即使 RTT 缓冲满而被非阻塞丢弃。
    vofa_tick = now;
}
} // namespace

extern "C" void control_task(void *)
{
    // 控制器初始化与主循环同属本任务；FDCAN 发送任务只消费已发布的命令。
    init_vofa_rtt();
    gimbal.Init();
    shooter.Init();
    TickType_t tick = xTaskGetTickCount();
    uint32_t vofa_tick = 0;
    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_control, 1000U);
    for (;;)
    {
        const std::uint32_t start_cycles = perf_timer.begin();
        const uint32_t now = HAL_GetTick();
        gimbal.Update();
        shooter.Update();
        RtosPerf::RecordControlPublishCycles(RtosPerf::NowCycles());
        can_send_notify();
        update_vofa(now, vofa_tick);
        perf_timer.end(start_cycles);

        // 任务偶发超期时跳过追赶，确保阻塞让出 CPU，避免饿死 CAN_Send_Task。
        const TickType_t now_tick = xTaskGetTickCount();
        if (static_cast<TickType_t>(now_tick - tick) >= pdMS_TO_TICKS(1))
        {
            ++rtos_perf_control.missed_deadline_count;
            tick = now_tick;
        }
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
    }
}
