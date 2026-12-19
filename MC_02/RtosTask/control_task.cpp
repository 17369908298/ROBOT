#include "control_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "gimbal_control.hpp"
#include "shooter_control.hpp"
#include "can_send_task.hpp"
#include "remote_task.hpp"
#include "RtosTask/rtos_perf.hpp"
#include "HAL/LOGGER/SEGGER/RTT/SEGGER_RTT.h"
#include <cstring>
#include <type_traits>

#if defined(__ARMCC_VERSION) || defined(__GNUC__)
#define MC02_DTCM_FAST __attribute__((section(".dtcm_fast"), aligned(4)))
#else
#define MC02_DTCM_FAST alignas(4)
#endif

MC02_DTCM_FAST GimbalCtrl gimbal;
MC02_DTCM_FAST ShooterCtrl shooter;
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
constexpr std::size_t kVofaMaxChannels = 29U;
char vofa_rtt_buffer[1024]{};

struct VofaFrame
{
    std::uint32_t timestamp{};
    std::uint32_t profile{};
    std::uint32_t sequence{};
    float data[kVofaMaxChannels]{};
    std::uint8_t count{};
};
static_assert(std::is_trivially_copyable_v<VofaFrame>, "VofaFrame must remain trivially copyable");

Sentry::Snapshot<VofaFrame> vofa_snapshot;
std::uint32_t vofa_sequence = 0U;

void init_vofa_rtt()
{
    SEGGER_RTT_ConfigUpBuffer(kVofaRttChannel, "VOFA", vofa_rtt_buffer, sizeof(vofa_rtt_buffer),
                              SEGGER_RTT_MODE_NO_BLOCK_SKIP);
}

void vofa_sendN(const float *data, uint8_t count)
{
    static uint8_t tx[kVofaMaxChannels * 4U + 4U]{};
    if (!data || count == 0 || count > kVofaMaxChannels)
        return;
    memcpy(tx, data, count * 4U);
    const uint8_t tail[] = {0, 0, 0x80, 0x7f};
    memcpy(tx + count * 4U, tail, 4U);
    SEGGER_RTT_Write(kVofaRttChannel, tx, count * 4U + 4U);
}

void publish_vofa_snapshot(uint32_t now, uint32_t &vofa_tick)
{
    const uint32_t profile = vofa_profile;
    uint32_t period_ms = 20U;
    if (profile == 0U || profile == 4U)
        period_ms = 5U;
    else if (profile == 2U)
        period_ms = 10U;
    if (!vofa_enable || now - vofa_tick < period_ms)
        return;

    VofaFrame frame{};
    frame.timestamp = now;
    frame.profile = profile;
    frame.sequence = ++vofa_sequence;
    unsigned n = 0U;
    if (profile == 4U)
        n = gimbal.GetTrackingVofaData(frame.data);
    else
        n = profile < 2U ? shooter.GetVofaData(frame.data, profile == 1U)
                         : gimbal.GetVofaData(frame.data, profile == 3U);
    frame.count = static_cast<std::uint8_t>(n <= kVofaMaxChannels ? n : kVofaMaxChannels);
    vofa_snapshot.publish(frame);
    vofa_tick = now;
}
} // namespace

extern "C" void control_task(void *)
{
    // 控制器初始化与主循环同属本任务；FDCAN 发送与 VOFA 输出分别解耦至独立任务。
    gimbal.Init();
    shooter.Init();
    TickType_t tick = xTaskGetTickCount();
    uint32_t vofa_tick = 0;
    uint32_t last_can_loop_count = rtos_perf_can_send.loop_count;
    uint32_t last_can_alive_ms = HAL_GetTick();
    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_control, 1000U);
    for (;;)
    {
        const std::uint32_t start_cycles = perf_timer.begin();
        // 先消费主/基座 IMU Circular DMA 最新字节，再进入同周期控制计算。
        remote_drain_imus();
        const uint32_t now = HAL_GetTick();
        gimbal.Update();
        shooter.Update();
        RtosPerf::RecordControlPublishCycles(RtosPerf::NowCycles());
        can_send_notify();
        publish_vofa_snapshot(now, vofa_tick);

        // 双任务联合心跳喂狗：仅当 ControlTask 正常推进且 CAN_Send_Task 30 ms 内存活才喂狗。
        const uint32_t can_loops = rtos_perf_can_send.loop_count;
        if (can_loops != last_can_loop_count)
        {
            last_can_loop_count = can_loops;
            last_can_alive_ms = now;
        }
        if ((now - last_can_alive_ms) <= 30U)
            mc02_iwdg_refresh();
        else
            ++rtos_perf_system.iwdg_skip_can_stall_count;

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

extern "C" void vofa_task(void *)
{
    init_vofa_rtt();
    std::uint32_t last_seq = 0U;
    TickType_t tick = xTaskGetTickCount();
    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_vofa, 5000U);
    for (;;)
    {
        const std::uint32_t start_cycles = perf_timer.begin();
        if (vofa_enable)
        {
            const VofaFrame frame = vofa_snapshot.read();
            if (frame.sequence != last_seq && frame.count != 0U)
            {
                vofa_sendN(frame.data, frame.count);
                last_seq = frame.sequence;
            }
        }
        perf_timer.end(start_cycles);
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(5));
    }
}
