#include "RtosTask/rtos_perf.hpp"
#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

RtosPerf::TaskPerformance rtos_perf_control{};
RtosPerf::TaskPerformance rtos_perf_can_send{};
RtosPerf::TaskPerformance rtos_perf_host_comm{};
RtosPerf::TaskPerformance rtos_perf_board_link{};
RtosPerf::TaskPerformance rtos_perf_vofa{};
RtosPerf::CanBusPerfStats rtos_perf_can{};
RtosPerf::SystemPerfStats rtos_perf_system{};

namespace RtosPerf
{
namespace
{
std::uint32_t cycles_per_us = 550U;
volatile std::uint32_t last_ctrl_publish_cycles = 0U;
volatile bool ctrl_publish_pending = false;
volatile std::uint32_t last_yaw_cmd_cycles = 0U;
volatile bool yaw_cmd_pending = false;
volatile std::uint32_t last_usb_rx_cycles = 0U;
volatile bool usb_rx_pending = false;

TaskHandle_t handle_control = nullptr;
TaskHandle_t handle_can_send = nullptr;
TaskHandle_t handle_host_comm = nullptr;
TaskHandle_t handle_board_link = nullptr;
TaskHandle_t handle_vofa = nullptr;
} // namespace

void InitDwt()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const std::uint32_t mhz = SystemCoreClock / 1000000U;
    cycles_per_us = mhz != 0U ? mhz : 1U;
    rtos_perf_system.cpu_mhz = cycles_per_us;
    rtos_perf_system.dwt_enabled = (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U;
}

std::uint32_t NowCycles()
{
    return DWT->CYCCNT;
}

std::uint32_t CyclesToUs(std::uint32_t cycles)
{
    return cycles / cycles_per_us;
}

std::uint32_t TaskScopeTimer::begin()
{
    const std::uint32_t start = NowCycles();
    if (started)
    {
        const std::uint32_t period_us = CyclesToUs(start - last_start_cycles);
        perf.period_us = period_us;
        if (period_us > perf.period_us_max)
            perf.period_us_max = period_us;
        if (nominal_period_us != 0U)
        {
            const std::uint32_t jitter_us = period_us >= nominal_period_us
                                                ? (period_us - nominal_period_us)
                                                : (nominal_period_us - period_us);
            if (jitter_us > perf.release_jitter_us_max)
                perf.release_jitter_us_max = jitter_us;
        }
    }
    last_start_cycles = start;
    started = true;
    return start;
}

void TaskScopeTimer::end(std::uint32_t start_cycles)
{
    const std::uint32_t exec_us = CyclesToUs(NowCycles() - start_cycles);
    perf.exec_us = exec_us;
    if (exec_us > perf.exec_us_max)
        perf.exec_us_max = exec_us;
    if (nominal_period_us != 0U && exec_us >= nominal_period_us)
        ++perf.overrun_count;
    ++perf.loop_count;
}

void RecordMotorTx(MotorSlot slot, bool ok)
{
    const auto idx = static_cast<std::uint8_t>(slot);
    if (idx >= static_cast<std::uint8_t>(MotorSlot::Count))
        return;
    if (ok)
        ++rtos_perf_can.motor[idx].tx_ok_count;
    else
        ++rtos_perf_can.motor[idx].tx_fail_count;
}

void RecordMotorTimeoutZero(MotorSlot slot)
{
    const auto idx = static_cast<std::uint8_t>(slot);
    if (idx >= static_cast<std::uint8_t>(MotorSlot::Count))
        return;
    ++rtos_perf_can.motor[idx].tx_timeout_zero_count;
}

void RecordMotorRx(MotorSlot slot, std::uint32_t now_cycles)
{
    const auto idx = static_cast<std::uint8_t>(slot);
    if (idx >= static_cast<std::uint8_t>(MotorSlot::Count))
        return;
    auto &m = rtos_perf_can.motor[idx];
    if (m.rx_seen)
    {
        const std::uint32_t interval_us = CyclesToUs(now_cycles - m.last_rx_cycles);
        m.rx_interval_us = interval_us;
        if (interval_us > m.rx_interval_us_max)
            m.rx_interval_us_max = interval_us;
    }
    m.last_rx_cycles = now_cycles;
    m.rx_seen = true;
    ++m.rx_count;
}

void RecordControlPublishCycles(std::uint32_t cycles)
{
    last_ctrl_publish_cycles = cycles;
    __DMB();
    ctrl_publish_pending = true;
}

void RecordCanWakeupLatency(std::uint32_t now_cycles)
{
    if (!ctrl_publish_pending)
        return;
    ctrl_publish_pending = false;
    const std::uint32_t us = CyclesToUs(now_cycles - last_ctrl_publish_cycles);
    rtos_perf_can.ctrl_to_can_latency_us = us;
    if (us > rtos_perf_can.ctrl_to_can_latency_us_max)
        rtos_perf_can.ctrl_to_can_latency_us_max = us;
}

void RecordYawCmdSent(std::uint32_t now_cycles)
{
    last_yaw_cmd_cycles = now_cycles;
    __DMB();
    yaw_cmd_pending = true;
}

void RecordYawFeedbackReceived(std::uint32_t now_cycles)
{
    if (!yaw_cmd_pending)
        return;
    yaw_cmd_pending = false;
    const std::uint32_t us = CyclesToUs(now_cycles - last_yaw_cmd_cycles);
    rtos_perf_can.yaw_cmd_to_fb_us = us;
    if (us > rtos_perf_can.yaw_cmd_to_fb_us_max)
        rtos_perf_can.yaw_cmd_to_fb_us_max = us;
}

void RecordUsbRxCycles(std::uint32_t now_cycles)
{
    last_usb_rx_cycles = now_cycles;
    __DMB();
    usb_rx_pending = true;
}

void RecordVisionPublished(std::uint32_t now_cycles)
{
    if (!usb_rx_pending)
        return;
    usb_rx_pending = false;
    const std::uint32_t us = CyclesToUs(now_cycles - last_usb_rx_cycles);
    rtos_perf_can.usb_rx_to_vision_us = us;
    if (us > rtos_perf_can.usb_rx_to_vision_us_max)
        rtos_perf_can.usb_rx_to_vision_us_max = us;
}

void RegisterTaskHandles(void *control_handle, void *can_send_handle, void *host_comm_handle,
                         void *board_link_handle, void *vofa_handle)
{
    handle_control = static_cast<TaskHandle_t>(control_handle);
    handle_can_send = static_cast<TaskHandle_t>(can_send_handle);
    handle_host_comm = static_cast<TaskHandle_t>(host_comm_handle);
    handle_board_link = static_cast<TaskHandle_t>(board_link_handle);
    handle_vofa = static_cast<TaskHandle_t>(vofa_handle);
}

void RegisterBoardLinkHandle(void *board_link_handle)
{
    handle_board_link = static_cast<TaskHandle_t>(board_link_handle);
}

void UpdateSystemStats()
{
    rtos_perf_system.free_heap_bytes = static_cast<std::uint32_t>(xPortGetFreeHeapSize());
    rtos_perf_system.min_ever_free_heap_bytes =
        static_cast<std::uint32_t>(xPortGetMinimumEverFreeHeapSize());
    if (handle_control != nullptr)
        rtos_perf_control.stack_high_watermark_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(handle_control));
    if (handle_can_send != nullptr)
        rtos_perf_can_send.stack_high_watermark_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(handle_can_send));
    if (handle_host_comm != nullptr)
        rtos_perf_host_comm.stack_high_watermark_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(handle_host_comm));
    if (handle_board_link != nullptr)
        rtos_perf_board_link.stack_high_watermark_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(handle_board_link));
    if (handle_vofa != nullptr)
        rtos_perf_vofa.stack_high_watermark_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(handle_vofa));
}

} // namespace RtosPerf

extern "C" void rtos_perf_init(void)
{
    RtosPerf::InitDwt();
}

extern "C" void rtos_perf_register_tasks(void *control_handle, void *can_send_handle,
                                         void *host_comm_handle, void *board_link_handle,
                                         void *vofa_handle)
{
    RtosPerf::RegisterTaskHandles(control_handle, can_send_handle, host_comm_handle,
                                  board_link_handle, vofa_handle);
}

extern "C" void perf_monitor_task(void *)
{
    TickType_t tick = xTaskGetTickCount();
    for (;;)
    {
        RtosPerf::UpdateSystemStats();
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(200));
    }
}

extern "C" void mc02_iwdg_init(void)
{
    // 调试断点暂停 CPU 时自动冻结 IWDG1，避免 J-Link/SWD 调试误触发复位。
    __HAL_DBGMCU_FREEZE_IWDG1();

    const std::uint32_t rsr = RCC->RSR;
    rtos_perf_system.last_reset_flags = rsr;
    rtos_perf_system.iwdg_reset_detected = (rsr & RCC_RSR_IWDG1RSTF) != 0U;
    RCC->RSR |= RCC_RSR_RMVF;

    // IWDG1 (32 kHz LSI / 16 = 2 kHz, RLR = 300 => ~150 ms 标称超时)。
    IWDG1->KR = 0x0000CCCCU;
    IWDG1->KR = 0x00005555U;
    IWDG1->PR = 2U;
    IWDG1->RLR = 300U;
    const std::uint32_t start = HAL_GetTick();
    while ((IWDG1->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U)
    {
        if (HAL_GetTick() - start >= 50U)
            break;
    }
    IWDG1->KR = 0x0000AAAAU;
    rtos_perf_system.iwdg_enabled = true;
}

extern "C" void mc02_iwdg_refresh(void)
{
    if (!rtos_perf_system.iwdg_enabled)
        return;
    IWDG1->KR = 0x0000AAAAU;
    ++rtos_perf_system.iwdg_refresh_count;
}
