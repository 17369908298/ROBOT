/**
 * @file power_id_tasks.cpp
 * @brief A 板（STM32F427xx）独立底盘功率采集与辨识工程核心任务实现。
 *
 * 外设映射：
 * - USART1（PB7/PB6, 100000 9B EVEN）：DT7 DBUS 遥控器（18 B 帧，DMA IDLE）
 * - UART8（PE0/PE1, 115200 8N1）：外接功率计（12 B 小端裸三 float，DMA IDLE）
 * - CAN1（PD0/PD1, 1 Mbps）：4 x GM3508/C620（发 0x200，收 0x203/0x204/0x202/0x201）
 * - USB OTG FS CDC：1 kHz 批量非阻塞上传 92 B 二进制采集帧
 */

#include "power_id_tasks.hpp"
#include "power_id_config.hpp"
#include "power_id_data.hpp"

#include "FreeRTOS.h"
#include "task.h"
#include "can.h"
#include "usart.h"
#include "usbd_cdc_if.h"
#include "usbd_def.h"

#include "HAL/CAN/can_hal.hpp"
#include "HAL/UART/uart_hal.hpp"
#include "BSP/Motor/Dji/DjiMotor.hpp"
#include "BSP/RemoteControl/DT7.hpp"
#include "Alg/Omni/control_math.hpp"
#include "Alg/Omni/kinematics_solvers.hpp"
#include "Alg/Omni/time_pid.hpp"

#include "../../shared/power_id/power_id_frame.hpp"
#include "../../shared/power_id/power_id_meter.hpp"
#include "../../shared/power_id/power_id_recorder.hpp"
#include "../../shared/power_id/power_id_scenario.hpp"

#include <cmath>
#include <cstdint>

extern USBD_HandleTypeDef hUsbDeviceFS;

namespace PowerIdApp
{
WatchState power_id_watch{};
} // namespace PowerIdApp

namespace
{
using namespace PowerIdApp;
using namespace Sentry::PowerId;

constexpr uint8_t kWheels = PowerIdCfg::kWheelCount;
constexpr uint8_t kDbusFrameSize = 18U;
constexpr float kAmpPerRaw = PowerIdCfg::kCurrentMaxA / PowerIdCfg::kCommandMaxRaw;

// ---- 硬件驱动与线程安全快照 ----
BSP::Motor::Dji::GM3508<kWheels> chassis_motor(0x200, {3, 4, 2, 1}, 0x200,
                                               HAL::CAN::CanDeviceId::HAL_Can1,
                                               PowerIdCfg::kGearRatio);
BSP::REMOTE_CONTROL::RemoteController dt7(PowerIdCfg::kRemoteTimeoutMs);

uint8_t uart1_rx_buf[64]{};
uint8_t uart8_rx_buf[64]{};

Snapshot<MotorFeedback> wheel_fb_snap[kWheels]{};
Snapshot<MotorCommand> wheel_cmd_snap[kWheels]{};
Snapshot<RemoteSnapshot> remote_snap{};
Snapshot<MeterSample> meter_snap{};

volatile uint32_t remote_rx_count = 0U;

// ---- 功率辨识组件 ----
RawFloat3PowerMeterParser meter_parser{};
ScenarioPlayer<kWheels> scenario_player{};
PowerIdRecorder<kWheels, 64U, 1024U> recorder{};

// ---- 控制状态（仅 control_task 访问）----
ALG::Omni::OmniSolver kinematics(ALG::Omni::OmniSolver::Config{
    PowerIdCfg::kChassisRadiusM,
    PowerIdCfg::kWheelRadiusM,
    {PowerIdCfg::kWheelAzimuthRad[0], PowerIdCfg::kWheelAzimuthRad[1],
     PowerIdCfg::kWheelAzimuthRad[2], PowerIdCfg::kWheelAzimuthRad[3]},
    {PowerIdCfg::kWheelDirectionRad[0], PowerIdCfg::kWheelDirectionRad[1],
     PowerIdCfg::kWheelDirectionRad[2], PowerIdCfg::kWheelDirectionRad[3]},
    {1.0f, 1.0f, 1.0f, 1.0f},
});
ALG::Omni::TimePid wheel_pid[kWheels]{};

uint8_t prev_cmd_mode = 0U;
uint8_t prev_cmd_scenario = 0U;
uint8_t prev_cmd_recording = 0U;
uint16_t prev_cmd_divider = 1U;
ScenarioOutput<kWheels> last_scenario{};

// ---- 工具函数 ----
inline void start_uart_idle_no_ht(HAL::UART::IUartDevice &device, uint8_t *buf, uint16_t size)
{
    HAL::UART::Data data{buf, size};
    auto *dma = device.get_handle()->hdmarx;
    if (device.receive_dma_idle(data) && dma != nullptr)
        __HAL_DMA_DISABLE_IT(dma, DMA_IT_HT);
}

inline bool is_uart_half_event(const HAL::UART::IUartDevice &device)
{
    auto *handle = device.get_handle();
    return handle->hdmarx != nullptr && HAL_UARTEx_GetRxEventType(handle) == HAL_UART_RXEVENT_HT;
}

inline void abort_uart_rx(HAL::UART::IUartDevice &device)
{
    auto *handle = device.get_handle();
    (void)HAL_UART_AbortReceive(handle);
    __HAL_UART_CLEAR_OREFLAG(handle);
}

size_t usb_write_nonblock(const uint8_t *data, size_t len, void *)
{
    if (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED || hUsbDeviceFS.pClassData == nullptr)
        return 0U;
    return CDC_Transmit_FS(const_cast<uint8_t *>(data), static_cast<uint16_t>(len)) == USBD_OK
               ? len
               : 0U;
}

inline float apply_deadband(float v)
{
    return std::fabs(v) < PowerIdCfg::kRemoteDeadband ? 0.0f : v;
}

inline bool remote_is_fresh(const RemoteSnapshot &r, uint32_t now_ms)
{
    return r.valid && r.timestamp_ms != 0U &&
           (now_ms - r.timestamp_ms) < PowerIdCfg::kRemoteTimeoutMs;
}

inline bool remote_allows_enable(const RemoteSnapshot &r, uint32_t now_ms)
{
    return remote_is_fresh(r, now_ms) &&
           !(r.s1 == PowerIdCfg::kDisableS1 && r.s2 == PowerIdCfg::kDisableS2) &&
           r.s1 >= 1U && r.s1 <= 3U && r.s2 >= 1U && r.s2 <= 3U;
}

inline bool wheel_is_online(const MotorFeedback &fb, uint32_t now_ms)
{
    return fb.online && fb.timestamp_ms != 0U &&
           (now_ms - fb.timestamp_ms) < PowerIdCfg::kMotorTimeoutMs &&
           std::isfinite(fb.output_speed_radps) && std::isfinite(fb.rotor_speed_radps) &&
           std::isfinite(fb.motor_current_a);
}

inline int16_t clamp_raw_command(float raw)
{
    if (!std::isfinite(raw))
        return 0;
    return static_cast<int16_t>(
        Sentry::Utils::clamp(raw, PowerIdCfg::kSpeedPidOutputMin, PowerIdCfg::kSpeedPidOutputMax));
}

inline uint8_t max_temp_of(const MotorFeedback (&fb)[kWheels])
{
    uint8_t t = 0U;
    for (uint8_t i = 0U; i < kWheels; ++i)
    {
        if (fb[i].temperature_c > t)
            t = fb[i].temperature_c;
    }
    return t;
}

void reset_all_pids()
{
    for (uint8_t i = 0U; i < kWheels; ++i)
        wheel_pid[i].reset();
}

void publish_stop_commands()
{
    for (uint8_t i = 0U; i < kWheels; ++i)
    {
        wheel_pid[i].reset();
        wheel_cmd_snap[i].publish(MotorCommand{0, false});
    }
}

void can1_rx_callback(const HAL::CAN::Frame &frame)
{
    if (frame.dlc != 8U || frame.is_remote_frame || frame.is_extended_id)
        return;
    chassis_motor.Parse(frame);
    for (uint8_t i = 0U; i < kWheels; ++i)
    {
        if (frame.id == PowerIdCfg::kCanFeedbackIds[i])
        {
            const uint8_t id = static_cast<uint8_t>(i + 1U);
            MotorFeedback fb{};
            fb.timestamp_ms = chassis_motor.getFeedbackTick(id);
            fb.online = chassis_motor.hasFeedback(id);
            fb.output_speed_rpm = chassis_motor.getVelocityRpm(id);
            fb.output_speed_radps = chassis_motor.getVelocityRads(id);
            fb.rotor_speed_radps = fb.output_speed_radps * PowerIdCfg::kGearRatio;
            fb.motor_current_a = chassis_motor.getCurrent(id);
            fb.temperature_c = static_cast<uint8_t>(chassis_motor.getTemperature(id));
            wheel_fb_snap[i].publish(fb);
        }
    }
}

void sync_watch_commands()
{
    if (power_id_watch.cmd_clear_abort != 0U)
    {
        power_id_watch.cmd_clear_abort = 0U;
        if (power_id_watch.cmd_mode == static_cast<uint8_t>(CaptureMode::ManualGuided))
        {
            const auto sc = static_cast<ChassisScenario>(
                power_id_watch.cmd_scenario_id % static_cast<uint8_t>(ChassisScenario::Count));
            scenario_player.enter_manual_guided(sc, power_id_watch.cmd_recording != 0U);
        }
        else
        {
            scenario_player.stop();
        }
        prev_cmd_mode = power_id_watch.cmd_mode;
        prev_cmd_scenario = power_id_watch.cmd_scenario_id;
        prev_cmd_recording = power_id_watch.cmd_recording;
    }

    if (power_id_watch.cmd_divider != prev_cmd_divider)
    {
        prev_cmd_divider = power_id_watch.cmd_divider == 0U ? 1U : power_id_watch.cmd_divider;
        power_id_watch.cmd_divider = prev_cmd_divider;
        recorder.set_divider(prev_cmd_divider);
    }

    const uint8_t req_mode = power_id_watch.cmd_mode;
    if (req_mode != prev_cmd_mode)
    {
        prev_cmd_mode = req_mode;
        if (req_mode == static_cast<uint8_t>(CaptureMode::ManualGuided))
        {
            const auto sc = static_cast<ChassisScenario>(
                power_id_watch.cmd_scenario_id % static_cast<uint8_t>(ChassisScenario::Count));
            scenario_player.enter_manual_guided(sc, power_id_watch.cmd_recording != 0U);
        }
        else if (req_mode == static_cast<uint8_t>(CaptureMode::AutoCurrentSweep))
        {
            const size_t n = sizeof(kDefaultBenchSweep) / sizeof(kDefaultBenchSweep[0]);
            scenario_player.start_bench_sweep(kDefaultBenchSweep, n, 1U,
                                              static_cast<uint8_t>(ChassisScenario::S1_FreeSpinSweep));
        }
        else if (req_mode == static_cast<uint8_t>(CaptureMode::AutoSpeedSweep))
        {
            const size_t n = sizeof(kDefaultBenchSpeedSweep) / sizeof(kDefaultBenchSpeedSweep[0]);
            scenario_player.start_bench_speed_sweep(
                kDefaultBenchSpeedSweep, n, 1U,
                static_cast<uint8_t>(ChassisScenario::S1_FreeSpinSweep));
        }
        else
        {
            scenario_player.stop();
        }
        prev_cmd_scenario = power_id_watch.cmd_scenario_id;
        prev_cmd_recording = power_id_watch.cmd_recording;
    }

    if (req_mode == static_cast<uint8_t>(CaptureMode::ManualGuided))
    {
        if (power_id_watch.cmd_scenario_id != prev_cmd_scenario)
        {
            prev_cmd_scenario =
                power_id_watch.cmd_scenario_id % static_cast<uint8_t>(ChassisScenario::Count);
            power_id_watch.cmd_scenario_id = prev_cmd_scenario;
            scenario_player.select_scenario(static_cast<ChassisScenario>(prev_cmd_scenario));
        }
        if (power_id_watch.cmd_recording != prev_cmd_recording)
        {
            prev_cmd_recording = power_id_watch.cmd_recording != 0U ? 1U : 0U;
            power_id_watch.cmd_recording = prev_cmd_recording;
            scenario_player.set_recording(prev_cmd_recording != 0U);
        }
        if (power_id_watch.cmd_advance_phase != 0U)
        {
            power_id_watch.cmd_advance_phase = 0U;
            scenario_player.advance_phase();
        }
    }
}

void compute_manual_wheel_targets(const RemoteSnapshot &r, float (&wheel_radps)[kWheels])
{
    const float ly = apply_deadband(r.left_y);
    const float lx = apply_deadband(r.left_x);
    const float scroll = apply_deadband(r.scroll);
    const float rx = apply_deadband(r.right_x);
    // 与 CHASSIS NO_FOLLOW 保持一致；滚轮归零时也支持右摇杆 X 控自转。
    const float wz_norm = std::fabs(scroll) > 0.0f ? scroll : -rx;

    float vx = Sentry::Utils::clamp(ly, -1.0f, 1.0f) * PowerIdCfg::kMaxPlanarSpeedMps;
    float vy = -Sentry::Utils::clamp(lx, -1.0f, 1.0f) * PowerIdCfg::kMaxPlanarSpeedMps;
    float wz = Sentry::Utils::clamp(wz_norm, -1.0f, 1.0f) * PowerIdCfg::kMaxAngularSpeedRadps;
    Sentry::Utils::normalize_planar_speed(vx, vy, PowerIdCfg::kMaxPlanarSpeedMps);

    ALG::Omni::WheelOutput out[kWheels]{};
    kinematics.inverse_kinematics(vx, vy, wz, out);

    float max_abs = 0.0f;
    for (uint8_t i = 0U; i < kWheels; ++i)
    {
        wheel_radps[i] = out[i].speed_rpm * Sentry::Utils::Constants::RPM_TO_RAD_PER_SEC;
        max_abs = std::fmax(max_abs, std::fabs(wheel_radps[i]));
    }
    const float max_wheel_radps =
        PowerIdCfg::kMaxWheelSpeedRpm * Sentry::Utils::Constants::RPM_TO_RAD_PER_SEC;
    if (max_wheel_radps > 0.0f && max_abs > max_wheel_radps)
    {
        const float scale = max_wheel_radps / max_abs;
        for (float &spd : wheel_radps)
            spd *= scale;
    }
}

void update_watch_and_record(uint32_t now_ms, const RemoteSnapshot &remote, bool remote_ok,
                             const MotorFeedback (&fb)[kWheels], const float (&applied_a)[kWheels],
                             uint8_t offline_count, bool chassis_enabled)
{
    const uint32_t now_us = now_ms * 1000U;
    const MeterSample meter = meter_snap.read();
    const bool meter_fresh = meter.is_fresh(now_us, PowerIdCfg::kMeterTimeoutUs);
    const uint8_t temp_max = max_temp_of(fb);

    const bool should_push = last_scenario.recording || power_id_watch.cmd_mode != 0U;
    if (should_push)
    {
        Frame<kWheels> f{};
        f.tick_us = now_us;
        f.meter_tick_us = meter.timestamp_us;
        f.mode = static_cast<uint8_t>(last_scenario.mode);
        f.scenario_id = last_scenario.scenario_id;
        f.phase_id = last_scenario.phase_id;
        f.repeat_idx = last_scenario.repeat_idx;
        if (last_scenario.recording)
            f.flags |= FrameFlags::kRecording;
        if (last_scenario.safety_abort)
            f.flags |= FrameFlags::kSafetyAbort;
        if (chassis_enabled)
            f.flags |= FrameFlags::kChassisEnabled;
        if (offline_count > 0U)
            f.flags |= FrameFlags::kMotorOffline;
        f.power_source = static_cast<uint8_t>(PowerSource::ExternalUartMeter);
        f.power_valid = meter_fresh ? 1U : 0U;
        f.temp_max_c = temp_max;
        f.v_bus_v = meter.v_bus_v;
        f.i_bus_a = meter.i_bus_a;
        f.p_meas_w = meter.p_meas_w;
        for (uint8_t i = 0U; i < kWheels; ++i)
        {
            f.i_cmd_a[i] = applied_a[i];
            f.i_fb_a[i] = fb[i].motor_current_a;
            f.w_rotor_radps[i] = fb[i].rotor_speed_radps;
        }
        recorder.record(f);
    }

    (void)remote;
    power_id_watch.active_mode = static_cast<uint8_t>(last_scenario.mode);
    power_id_watch.scenario_id = last_scenario.scenario_id;
    power_id_watch.phase_id = last_scenario.phase_id;
    power_id_watch.repeat_idx = last_scenario.repeat_idx;
    power_id_watch.recording = last_scenario.recording ? 1U : 0U;
    power_id_watch.safety_abort = last_scenario.safety_abort ? 1U : 0U;
    power_id_watch.finished = last_scenario.finished ? 1U : 0U;
    power_id_watch.remote_online = remote_ok ? 1U : 0U;
    power_id_watch.meter_valid = meter_fresh ? 1U : 0U;
    power_id_watch.temp_max_c = temp_max;
    power_id_watch.offline_wheels = offline_count;

    power_id_watch.remote_rx_count = remote_rx_count;
    power_id_watch.meter_seq = meter.seq;
    power_id_watch.meter_errors = meter_parser.error_count();
    power_id_watch.meter_tick_ms = meter.timestamp_us / 1000U;
    power_id_watch.v_bus_v = meter.v_bus_v;
    power_id_watch.i_bus_a = meter.i_bus_a;
    power_id_watch.p_meas_w = meter.p_meas_w;

    const auto st = recorder.stats();
    power_id_watch.rec_pushed = st.pushed;
    power_id_watch.rec_sent = st.sent_frames;
    power_id_watch.rec_dropped = st.dropped;
    power_id_watch.rec_tx_busy = st.tx_busy;
    power_id_watch.rec_pending = st.pending_frames;
    for (uint8_t i = 0U; i < kWheels; ++i)
    {
        power_id_watch.i_applied_a[i] = applied_a[i];
        power_id_watch.i_fb_a[i] = fb[i].motor_current_a;
        power_id_watch.w_rotor_radps[i] = fb[i].rotor_speed_radps;
    }
}

void init_uarts()
{
    auto &uart_bus = HAL::UART::get_uart_bus_instance();
    start_uart_idle_no_ht(uart_bus.get_uart1(), uart1_rx_buf, sizeof(uart1_rx_buf));
    start_uart_idle_no_ht(uart_bus.get_uart8(), uart8_rx_buf, sizeof(uart8_rx_buf));
}
} // namespace

// ---- HAL 中断回调 ----
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    auto &uart_bus = HAL::UART::get_uart_bus_instance();
    if (uart == &huart1)
    {
        auto &dev = uart_bus.get_uart1();
        if (is_uart_half_event(dev))
            return;
        if (size == kDbusFrameSize)
        {
            dt7.parseData(uart1_rx_buf);
            RemoteSnapshot r{};
            r.timestamp_ms = HAL_GetTick();
            r.left_x = dt7.get_left_x();
            r.left_y = dt7.get_left_y();
            r.right_x = dt7.get_right_x();
            r.scroll = dt7.get_scroll_();
            r.s1 = dt7.get_s1();
            r.s2 = dt7.get_s2();
            r.valid = true;
            remote_snap.publish(r);
            remote_rx_count = remote_rx_count + 1U;
        }
        start_uart_idle_no_ht(dev, uart1_rx_buf, sizeof(uart1_rx_buf));
    }
    else if (uart == &huart8)
    {
        auto &dev = uart_bus.get_uart8();
        if (is_uart_half_event(dev))
            return;
        if (size > sizeof(uart8_rx_buf))
            size = sizeof(uart8_rx_buf);
        const uint32_t now_us = HAL_GetTick() * 1000U;
        if (meter_parser.parse_packet(uart8_rx_buf, size, now_us))
        {
            meter_snap.publish(meter_parser.latest());
        }
        start_uart_idle_no_ht(dev, uart8_rx_buf, sizeof(uart8_rx_buf));
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    auto &uart_bus = HAL::UART::get_uart_bus_instance();
    if (uart == &huart1)
    {
        auto &dev = uart_bus.get_uart1();
        abort_uart_rx(dev);
        start_uart_idle_no_ht(dev, uart1_rx_buf, sizeof(uart1_rx_buf));
    }
    else if (uart == &huart8)
    {
        auto &dev = uart_bus.get_uart8();
        abort_uart_rx(dev);
        meter_parser.parse_packet(nullptr, 0U, HAL_GetTick() * 1000U);
        start_uart_idle_no_ht(dev, uart8_rx_buf, sizeof(uart8_rx_buf));
    }
}

extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan != &hcan1)
        return;
    HAL::CAN::Frame frame{};
    auto &dev = HAL::CAN::get_can_bus_instance().get_can1();
    while (dev.receive(frame))
    {
    }
}

extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan != &hcan2)
        return;
    HAL::CAN::Frame frame{};
    auto &dev = HAL::CAN::get_can_bus_instance().get_can2();
    while (dev.receive(frame))
    {
    }
}

// ---- FreeRTOS 任务入口 ----
extern "C" void power_id_control_task(void *)
{
    const ALG::Omni::TimePid::Config pid_cfg{
        PowerIdCfg::kSpeedPidKp,
        PowerIdCfg::kSpeedPidKi,
        PowerIdCfg::kSpeedPidKd,
        PowerIdCfg::kSpeedPidOutputMax,
        PowerIdCfg::kSpeedPidOutputMin,
        PowerIdCfg::kSpeedPidIntegralMax,
    };
    for (uint8_t i = 0U; i < kWheels; ++i)
        wheel_pid[i].set_config(pid_cfg);

    meter_parser.reset();
    meter_snap.publish(MeterSample{});
    scenario_player.set_safety({PowerIdCfg::kBenchMaxCurrentA, PowerIdCfg::kBenchMaxRotorSpeedRadps,
                                PowerIdCfg::kBenchMaxOutputSpeedRadps, PowerIdCfg::kBenchMaxTempC});
    scenario_player.stop();
    recorder.reset();
    recorder.set_divider(1U);
    power_id_watch = {};
    init_uarts();

    TickType_t tick = xTaskGetTickCount();
    for (;;)
    {
        const uint32_t now_ms = HAL_GetTick();
        const RemoteSnapshot remote = remote_snap.read();
        const bool remote_ok = remote_is_fresh(remote, now_ms);
        const bool remote_enable = remote_allows_enable(remote, now_ms);

        MotorFeedback fb[kWheels]{};
        float w_rotor[kWheels]{};
        uint8_t offline_count = 0U;
        for (uint8_t i = 0U; i < kWheels; ++i)
        {
            fb[i] = wheel_fb_snap[i].read();
            w_rotor[i] = fb[i].rotor_speed_radps;
            if (!wheel_is_online(fb[i], now_ms))
                ++offline_count;
        }

        sync_watch_commands();

        // ManualGuided 允许在 STOP 档录 S0_StaticIdle 零输出静止帧；自动模式在 STOP 档立即中止。
        const bool allow_scenario =
            (power_id_watch.cmd_mode == static_cast<uint8_t>(CaptureMode::ManualGuided))
                ? true
                : remote_enable;
        last_scenario = scenario_player.update(1U, w_rotor, max_temp_of(fb), allow_scenario);

        float applied_a[kWheels]{};
        bool chassis_enabled = false;

        if (!remote_enable || last_scenario.safety_abort ||
            last_scenario.mode == CaptureMode::Idle)
        {
            publish_stop_commands();
        }
        else if (last_scenario.mode == CaptureMode::ManualGuided)
        {
            float target_radps[kWheels]{};
            compute_manual_wheel_targets(remote, target_radps);
            for (uint8_t i = 0U; i < kWheels; ++i)
            {
                if (!wheel_is_online(fb[i], now_ms))
                {
                    wheel_pid[i].reset();
                    wheel_cmd_snap[i].publish(MotorCommand{0, false});
                    continue;
                }
                const float sign = PowerIdCfg::kWheelSign[i];
                const float fb_radps = fb[i].output_speed_radps * sign;
                const float pid_raw = wheel_pid[i].update(target_radps[i], fb_radps, PowerIdCfg::kDtSec);
                const int16_t cmd_raw = clamp_raw_command(pid_raw * sign);
                applied_a[i] = static_cast<float>(cmd_raw) * kAmpPerRaw;
                wheel_cmd_snap[i].publish(MotorCommand{cmd_raw, true});
                chassis_enabled = true;
            }
        }
        else if (last_scenario.mode == CaptureMode::AutoCurrentSweep)
        {
            reset_all_pids();
            if (!last_scenario.active || last_scenario.finished)
            {
                publish_stop_commands();
            }
            else
            {
                for (uint8_t i = 0U; i < kWheels; ++i)
                {
                    if (!wheel_is_online(fb[i], now_ms))
                    {
                        wheel_cmd_snap[i].publish(MotorCommand{0, false});
                        continue;
                    }
                    const int16_t cmd_raw =
                        clamp_raw_command(last_scenario.target_current_a[i] / kAmpPerRaw);
                    applied_a[i] = static_cast<float>(cmd_raw) * kAmpPerRaw;
                    wheel_cmd_snap[i].publish(MotorCommand{cmd_raw, true});
                    chassis_enabled = true;
                }
            }
        }
        else if (last_scenario.mode == CaptureMode::AutoSpeedSweep)
        {
            if (!last_scenario.active || last_scenario.finished)
            {
                publish_stop_commands();
            }
            else
            {
                for (uint8_t i = 0U; i < kWheels; ++i)
                {
                    if (!wheel_is_online(fb[i], now_ms))
                    {
                        wheel_pid[i].reset();
                        wheel_cmd_snap[i].publish(MotorCommand{0, false});
                        continue;
                    }
                    const float sign = PowerIdCfg::kWheelSign[i];
                    const float fb_radps = fb[i].output_speed_radps * sign;
                    const float pid_raw = wheel_pid[i].update(last_scenario.target_speed_radps[i],
                                                              fb_radps, PowerIdCfg::kDtSec);
                    const int16_t cmd_raw = clamp_raw_command(pid_raw * sign);
                    applied_a[i] = static_cast<float>(cmd_raw) * kAmpPerRaw;
                    wheel_cmd_snap[i].publish(MotorCommand{cmd_raw, true});
                    chassis_enabled = true;
                }
            }
        }

        update_watch_and_record(now_ms, remote, remote_ok, fb, applied_a, offline_count,
                                chassis_enabled);
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
    }
}

extern "C" void power_id_can_task(void *)
{
    HAL::CAN::get_can_bus_instance().get_can1().register_rx_callback(can1_rx_callback);
    TickType_t tick = xTaskGetTickCount();
    for (;;)
    {
        for (uint8_t i = 0U; i < kWheels; ++i)
        {
            const MotorCommand cmd = wheel_cmd_snap[i].read();
            chassis_motor.setCAN(cmd.enable ? cmd.current_raw : 0, PowerIdCfg::kCanMotorIds[i]);
        }
        chassis_motor.sendCAN();
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
    }
}

extern "C" void power_id_flush_usb(void)
{
    recorder.flush(usb_write_nonblock, nullptr);
}
