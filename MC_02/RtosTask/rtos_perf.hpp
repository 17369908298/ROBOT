#pragma once

#ifdef __cplusplus
#include <cstdint>
#else
#include <stdint.h>
#endif

#ifdef __cplusplus
extern "C"
{
#endif

void rtos_perf_init(void);
void rtos_perf_register_tasks(void *control_handle, void *can_send_handle, void *host_comm_handle,
                              void *board_link_handle, void *vofa_handle);
void perf_monitor_task(void *argument);
void mc02_iwdg_init(void);
void mc02_iwdg_refresh(void);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus
namespace RtosPerf
{

enum class MotorSlot : std::uint8_t
{
    Base = 0U,
    Pitch = 1U,
    Roll = 2U,
    Yaw = 3U,
    Friction = 4U,
    Dial = 5U,
    Count = 6U,
};

struct TaskPerformance
{
    std::uint32_t period_us{};
    std::uint32_t period_us_max{};
    std::uint32_t exec_us{};
    std::uint32_t exec_us_max{};
    std::uint32_t release_jitter_us_max{};
    std::uint32_t overrun_count{};
    std::uint32_t missed_deadline_count{};
    std::uint32_t loop_count{};
    std::uint32_t stack_high_watermark_words{};
};

struct MotorCanStats
{
    std::uint32_t tx_ok_count{};
    std::uint32_t tx_fail_count{};
    std::uint32_t tx_timeout_zero_count{};
    std::uint32_t rx_count{};
    std::uint32_t rx_interval_us{};
    std::uint32_t rx_interval_us_max{};
    std::uint32_t last_rx_cycles{};
    bool rx_seen{};
};

struct CanBusPerfStats
{
    MotorCanStats motor[static_cast<std::uint8_t>(MotorSlot::Count)]{};
    std::uint32_t fdcan1_tx_fifo_full_count{};
    std::uint32_t fdcan2_tx_fifo_full_count{};
    std::uint32_t fdcan1_rx_fifo_overflow_count{};
    std::uint32_t fdcan2_rx_fifo_overflow_count{};
    std::uint32_t ctrl_to_can_latency_us{};
    std::uint32_t ctrl_to_can_latency_us_max{};
    std::uint32_t yaw_cmd_to_fb_us{};
    std::uint32_t yaw_cmd_to_fb_us_max{};
    std::uint32_t usb_rx_to_vision_us{};
    std::uint32_t usb_rx_to_vision_us_max{};
};

struct SystemPerfStats
{
    std::uint32_t free_heap_bytes{};
    std::uint32_t min_ever_free_heap_bytes{};
    std::uint32_t cpu_mhz{};
    std::uint32_t last_reset_flags{};
    std::uint32_t iwdg_refresh_count{};
    std::uint32_t iwdg_skip_can_stall_count{};
    bool dwt_enabled{};
    bool iwdg_enabled{};
    bool iwdg_reset_detected{};
};

struct TaskScopeTimer
{
    TaskPerformance &perf;
    std::uint32_t nominal_period_us;
    std::uint32_t last_start_cycles{};
    bool started{};

    explicit TaskScopeTimer(TaskPerformance &target, std::uint32_t expected_period_us)
        : perf(target), nominal_period_us(expected_period_us)
    {
    }

    std::uint32_t begin();
    void end(std::uint32_t start_cycles);
};

void InitDwt();
std::uint32_t NowCycles();
std::uint32_t CyclesToUs(std::uint32_t cycles);

void RecordMotorTx(MotorSlot slot, bool ok);
void RecordMotorTimeoutZero(MotorSlot slot);
void RecordMotorRx(MotorSlot slot, std::uint32_t now_cycles);
void RecordControlPublishCycles(std::uint32_t cycles);
void RecordCanWakeupLatency(std::uint32_t now_cycles);
void RecordYawCmdSent(std::uint32_t now_cycles);
void RecordYawFeedbackReceived(std::uint32_t now_cycles);
void RecordUsbRxCycles(std::uint32_t now_cycles);
void RecordVisionPublished(std::uint32_t now_cycles);

void RegisterTaskHandles(void *control_handle, void *can_send_handle, void *host_comm_handle,
                         void *board_link_handle, void *vofa_handle);
void RegisterBoardLinkHandle(void *board_link_handle);
void UpdateSystemStats();

} // namespace RtosPerf

// 普通全局符号，便于 Keil Watch 直接观测。
extern RtosPerf::TaskPerformance rtos_perf_control;
extern RtosPerf::TaskPerformance rtos_perf_can_send;
extern RtosPerf::TaskPerformance rtos_perf_host_comm;
extern RtosPerf::TaskPerformance rtos_perf_board_link;
extern RtosPerf::TaskPerformance rtos_perf_vofa;
extern RtosPerf::CanBusPerfStats rtos_perf_can;
extern RtosPerf::SystemPerfStats rtos_perf_system;
#endif
