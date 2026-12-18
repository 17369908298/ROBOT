#include "can_send_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "HAL/FDCAN/fdcan_hal.hpp"
#include "BSP/Motor/Dji/DjiMotor.hpp"
#include "communication/robot_data.hpp"
#include <cmath>
#include <cstdint>
#include "BSP/Motor/DM/DmMotor.hpp"
#include "BSP/Motor/LK/Lk_motor.hpp"
#include "feeder_fsm/motor_recovery_fsm.hpp"
#include "RtosTask/rtos_perf.hpp"

namespace
{
// 控制计算每 1 ms 发布命令并通过任务通知立即唤醒发送任务；
// FDCAN1 (3x DM) 按 500 Hz 错峰发送，FDCAN2 Small Yaw 按 1000 Hz（可开关退回 500 Hz），
// 摩擦轮与拨盘按 500 Hz 交替发送；每拍每条总线提交不超过 2 帧，全电机统一 50 ms 超时归零保护。
// MC_02 物理总线分配：
//   FDCAN1: base (J6006_2EC), pitch (J4310_2EC), roll (J4310_2EC)
//   FDCAN2: yaw (GM6020), friction (3x GM2006), dial (LK4005)
//   FDCAN3: 预留暂未挂载电机
constexpr std::uint32_t kMotorCommandTimeoutMs = 50U;
constexpr bool kYawSend1kHz = true;
using Bus = HAL::FDCAN::FdcanDeviceId;
volatile bool fdcan_callbacks_ready = false;
TaskHandle_t can_send_task_handle = nullptr;

std::int16_t SafeMotorCurrent(const Sentry::MotorCommand &cmd, RtosPerf::MotorSlot slot)
{
    if (!Sentry::Time::fresh(cmd.timestamp, kMotorCommandTimeoutMs))
    {
        RtosPerf::RecordMotorTimeoutZero(slot);
        return 0;
    }
    return cmd.enable ? cmd.current : 0;
}

template <class Motor> Sentry::MotorFeedback ReadMotor(Motor &motor, uint8_t id, float ratio)
{
    Sentry::MotorFeedback fb{};
    fb.timestamp = motor.getFeedbackTick(id);
    fb.online = motor.hasFeedback(id);
    fb.rotor_angle_deg = motor.getAngleDeg(id);
    fb.rotor_angle_rad = motor.getAngleRad(id);
    fb.output_angle_deg = fb.rotor_angle_deg;
    fb.output_angle_rad = fb.rotor_angle_rad;
    fb.output_speed_rpm = motor.getVelocityRpm(id);
    fb.output_speed_radps = motor.getVelocityRads(id);
    fb.rotor_speed_radps = fb.output_speed_radps * ratio;
    fb.speed_rpm_raw = int16_t(fb.output_speed_rpm * ratio);
    fb.total_angle_deg = motor.getAddAngleDeg(id);
    fb.total_angle_rad = fb.total_angle_deg * 0.017453292519611f;
    fb.motor_current_A = motor.getCurrent(id);
    fb.out_torque_Nm = motor.getTorque(id);
    fb.temperature = uint8_t(motor.getTemperature(id));
    fb.online = fb.online && std::isfinite(fb.output_angle_rad) &&
                std::isfinite(fb.output_speed_radps) && std::isfinite(fb.motor_current_A);
    return fb;
}
} // namespace

BSP::Motor::DM::J6006_2EC<1> base_motor(0, {3}, {2}, Bus::HAL_Fdcan1);
BSP::Motor::DM::J4310_2EC<1> pitch_motor(0, {5}, {4}, Bus::HAL_Fdcan1);
BSP::Motor::DM::J4310_2EC<1> roll_motor(0, {7}, {6}, Bus::HAL_Fdcan1);
BSP::Motor::Dji::GM6020<1> yaw_motor(0x204, {2}, 0x1fe, Bus::HAL_Fdcan2);
BSP::Motor::Dji::GM2006<3> friction_motor(0x200, {2, 1, 3}, 0x200, Bus::HAL_Fdcan2, 1.0);
BSP::Motor::LK::LK4005<1> dial_motor(0x140, {1}, {1}, Bus::HAL_Fdcan2);

namespace
{
Class_Motor_Recovery_FSM<decltype(base_motor)> base_fsm(base_motor);
Class_Motor_Recovery_FSM<decltype(pitch_motor)> pitch_fsm(pitch_motor);
Class_Motor_Recovery_FSM<decltype(roll_motor)> roll_fsm(roll_motor);

void Fdcan1Receive(const HAL::FDCAN::Frame &frame)
{
    if (frame.dlc != 8 || frame.is_remote_frame || frame.is_extended_id)
        return;
    const std::uint32_t now_cycles = RtosPerf::NowCycles();
    base_motor.Parse(frame);
    pitch_motor.Parse(frame);
    roll_motor.Parse(frame);
    if (frame.id == 3)
    {
        sentry_data.base_fb.publish(ReadMotor(base_motor, 1, 1));
        RtosPerf::RecordMotorRx(RtosPerf::MotorSlot::Base, now_cycles);
    }
    if (frame.id == 5)
    {
        sentry_data.pitch_fb.publish(ReadMotor(pitch_motor, 1, 1));
        RtosPerf::RecordMotorRx(RtosPerf::MotorSlot::Pitch, now_cycles);
    }
    if (frame.id == 7)
    {
        sentry_data.roll_fb.publish(ReadMotor(roll_motor, 1, 1));
        RtosPerf::RecordMotorRx(RtosPerf::MotorSlot::Roll, now_cycles);
    }
}

void Fdcan2Receive(const HAL::FDCAN::Frame &frame)
{
    if (frame.dlc != 8 || frame.is_remote_frame || frame.is_extended_id)
        return;
    const std::uint32_t now_cycles = RtosPerf::NowCycles();
    yaw_motor.Parse(frame);
    friction_motor.Parse(frame);
    dial_motor.Parse(frame);
    if (frame.id == 0x206)
    {
        auto fb = ReadMotor(yaw_motor, 1, 1);
        fb.out_torque_Nm = fb.motor_current_A * 0.741f;
        sentry_data.yaw_fb.publish(fb);
        RtosPerf::RecordMotorRx(RtosPerf::MotorSlot::Yaw, now_cycles);
        RtosPerf::RecordYawFeedbackReceived(now_cycles);
    }
    if (frame.id == 0x202)
    {
        sentry_data.fric_left_fb.publish(ReadMotor(friction_motor, 1, 1));
        RtosPerf::RecordMotorRx(RtosPerf::MotorSlot::Friction, now_cycles);
    }
    if (frame.id == 0x201)
        sentry_data.fric_right_fb.publish(ReadMotor(friction_motor, 2, 1));
    if (frame.id == 0x203)
        sentry_data.fric_third_fb.publish(ReadMotor(friction_motor, 3, 1));
    if (frame.id == 0x141)
    {
        auto fb = ReadMotor(dial_motor, 1, 10);
        fb.total_angle_deg = dial_motor.getMultiAngle(1);
        fb.total_angle_rad = fb.total_angle_deg * 0.017453292519611f;
        sentry_data.dial_fb.publish(fb);
        RtosPerf::RecordMotorRx(RtosPerf::MotorSlot::Dial, now_cycles);
    }
}

void MotorInit()
{
    if (fdcan_callbacks_ready)
        return;
    dial_motor.setAllowAccumulate(1, true);
    auto &bus = HAL::FDCAN::get_fdcan_bus_instance();
    bus.get_fdcan1().register_rx_callback(Fdcan1Receive);
    bus.get_fdcan2().register_rx_callback(Fdcan2Receive);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0U);
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0U);
    __DMB();
    fdcan_callbacks_ready = true;
}

void Fdcan1Send(std::uint8_t phase)
{
    // DM 状态机每次 Update 最多发送一帧；两拍错峰实现 500 Hz，单拍最多提交 2 帧。
    if (phase == 0U)
    {
        const bool free0 = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U;
        if (!free0)
            ++rtos_perf_can.fdcan1_tx_fifo_full_count;
        sentry_data.base_status.publish(base_fsm.Update(sentry_data.base_mit.read(), 2, 3));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Base, free0);

        const bool free1 = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U;
        if (!free1)
            ++rtos_perf_can.fdcan1_tx_fifo_full_count;
        sentry_data.pitch_status.publish(pitch_fsm.Update(sentry_data.pitch_mit.read(), 4, 5));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Pitch, free1);
    }
    else
    {
        const bool free2 = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U;
        if (!free2)
            ++rtos_perf_can.fdcan1_tx_fifo_full_count;
        sentry_data.roll_status.publish(roll_fsm.Update(sentry_data.roll_mit.read(), 6, 7));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Roll, free2);
    }
}

void Fdcan2Send(std::uint8_t phase)
{
    if (kYawSend1kHz || phase == 0U)
    {
        const bool yaw_free = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0U;
        if (!yaw_free)
            ++rtos_perf_can.fdcan2_tx_fifo_full_count;
        const auto yaw = sentry_data.yaw_cmd.read();
        yaw_motor.setCAN(SafeMotorCurrent(yaw, RtosPerf::MotorSlot::Yaw), 2);
        yaw_motor.sendCAN();
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Yaw, yaw_free);
        if (yaw_free)
            RtosPerf::RecordYawCmdSent(RtosPerf::NowCycles());
    }

    if (phase == 0U)
    {
        const bool fric_free = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0U;
        if (!fric_free)
            ++rtos_perf_can.fdcan2_tx_fifo_full_count;
        const auto left = sentry_data.fric_left_cmd.read(),
                   right = sentry_data.fric_right_cmd.read(),
                   third = sentry_data.fric_third_cmd.read();
        friction_motor.setCAN(SafeMotorCurrent(left, RtosPerf::MotorSlot::Friction), 2);
        friction_motor.setCAN(SafeMotorCurrent(right, RtosPerf::MotorSlot::Friction), 1);
        friction_motor.setCAN(SafeMotorCurrent(third, RtosPerf::MotorSlot::Friction), 3);
        friction_motor.sendCAN();
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Friction, fric_free);
    }
    else
    {
        const bool dial_free = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0U;
        if (!dial_free)
            ++rtos_perf_can.fdcan2_tx_fifo_full_count;
        const auto dial = sentry_data.dial_cmd.read();
        dial_motor.ctrl_Torque(1, 1, SafeMotorCurrent(dial, RtosPerf::MotorSlot::Dial));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Dial, dial_free);
    }
}
} // namespace

extern "C" void can_send_init(void)
{
    MotorInit();
}

extern "C" void can_send_register_task(void *task_handle)
{
    can_send_task_handle = static_cast<TaskHandle_t>(task_handle);
}

extern "C" void can_send_notify(void)
{
    if (can_send_task_handle != nullptr)
        xTaskNotifyGive(can_send_task_handle);
}

extern "C" void can_send_task(void *)
{
    if (can_send_task_handle == nullptr)
        can_send_task_handle = xTaskGetCurrentTaskHandle();
    MotorInit();
    constexpr TickType_t watchdog_timeout_ticks = pdMS_TO_TICKS(2);
    static_assert(watchdog_timeout_ticks > 0U, "CAN watchdog timeout must span at least one tick");
    std::uint8_t send_phase = 0U;
    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_can_send, 1000U);
    // 事件驱动跟随 ControlTask（1 kHz），若控制任务停发则 2 ms 超时兜底并触发 50 ms 超时归零。
    for (;;)
    {
        const uint32_t notified = ulTaskNotifyTake(pdTRUE, watchdog_timeout_ticks);
        const std::uint32_t start_cycles = perf_timer.begin();
        if (notified != 0U)
        {
            if (notified > 1U)
                rtos_perf_can_send.missed_deadline_count += (notified - 1U);
            RtosPerf::RecordCanWakeupLatency(start_cycles);
        }
        Fdcan1Send(send_phase);
        Fdcan2Send(send_phase);
        send_phase ^= 1U;
        perf_timer.end(start_cycles);
    }
}

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) != 0U)
    {
        if (hfdcan == &hfdcan1)
            ++rtos_perf_can.fdcan1_rx_fifo_overflow_count;
        else if (hfdcan == &hfdcan2)
            ++rtos_perf_can.fdcan2_rx_fifo_overflow_count;
    }
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
        return;
    if (!fdcan_callbacks_ready)
    {
        FDCAN_RxHeaderTypeDef header{};
        uint8_t discard[8]{};
        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
        {
            if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, discard) != HAL_OK)
                break;
        }
        return;
    }

    HAL::FDCAN::Frame frame{};
    auto &bus = HAL::FDCAN::get_fdcan_bus_instance();
    if (hfdcan == &hfdcan1)
    {
        auto &device = bus.get_fdcan1();
        while (device.receive(frame))
        {
        }
    }
    else if (hfdcan == &hfdcan2)
    {
        auto &device = bus.get_fdcan2();
        while (device.receive(frame))
        {
        }
    }
    else if (hfdcan == &hfdcan3)
    {
        auto &device = bus.get_fdcan3();
        while (device.receive(frame))
        {
        }
    }
}
