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
// 控制计算每 1 ms 更新；各总线按三时隙轮询发送，保持与 F427 云台一致的 3 ms 标称帧周期。
// MC_02 物理总线分配：
//   FDCAN1: base (J6006_2EC), pitch (J4310_2EC), roll (J4310_2EC)
//   FDCAN2: yaw (GM6020), friction (3x GM2006), dial (LK4005)
//   FDCAN3: 预留暂未挂载电机
constexpr std::uint8_t kCanSendSlotCount = 3U;
using Bus = HAL::FDCAN::FdcanDeviceId;
volatile bool fdcan_callbacks_ready = false;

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
    dial_motor.setAllowAccumulate(1, true);
    auto &bus = HAL::FDCAN::get_fdcan_bus_instance();
    bus.get_fdcan1().register_rx_callback(Fdcan1Receive);
    bus.get_fdcan2().register_rx_callback(Fdcan2Receive);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0U);
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0U);
    __DMB();
    fdcan_callbacks_ready = true;
}

void Fdcan1Send(std::uint8_t slot)
{
    // DM 状态机每次 Update 最多发送一帧，清错和使能命令也占用本电机的时隙。
    const bool fifo_free = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U;
    if (!fifo_free)
        ++rtos_perf_can.fdcan1_tx_fifo_full_count;
    switch (slot)
    {
    case 0U:
        sentry_data.base_status.publish(base_fsm.Update(sentry_data.base_mit.read(), 2, 3));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Base, fifo_free);
        break;
    case 1U:
        sentry_data.pitch_status.publish(pitch_fsm.Update(sentry_data.pitch_mit.read(), 4, 5));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Pitch, fifo_free);
        break;
    case 2U:
        sentry_data.roll_status.publish(roll_fsm.Update(sentry_data.roll_mit.read(), 6, 7));
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Roll, fifo_free);
        break;
    }
}

void Fdcan2Send(std::uint8_t slot)
{
    const bool fifo_free = HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0U;
    if (!fifo_free)
        ++rtos_perf_can.fdcan2_tx_fifo_full_count;
    switch (slot)
    {
    case 0U:
    {
        const auto yaw = sentry_data.yaw_cmd.read();
        yaw_motor.setCAN(yaw.enable ? yaw.current : 0, 2);
        yaw_motor.sendCAN();
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Yaw, fifo_free);
        if (fifo_free)
            RtosPerf::RecordYawCmdSent(RtosPerf::NowCycles());
        break;
    }
    case 1U:
    {
        const auto left = sentry_data.fric_left_cmd.read(),
                   right = sentry_data.fric_right_cmd.read(),
                   third = sentry_data.fric_third_cmd.read();
        friction_motor.setCAN(left.enable ? left.current : 0, 2);
        friction_motor.setCAN(right.enable ? right.current : 0, 1);
        friction_motor.setCAN(third.enable ? third.current : 0, 3);
        friction_motor.sendCAN();
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Friction, fifo_free);
        break;
    }
    case 2U:
    {
        const auto dial = sentry_data.dial_cmd.read();
        dial_motor.ctrl_Torque(1, 1, dial.enable ? dial.current : 0);
        RtosPerf::RecordMotorTx(RtosPerf::MotorSlot::Dial, fifo_free);
        break;
    }
    }
}
} // namespace

extern "C" void can_send_task(void *)
{
    MotorInit();
    constexpr TickType_t send_period_ticks = pdMS_TO_TICKS(1);
    static_assert(send_period_ticks > 0U, "FDCAN send slot must span at least one RTOS tick");
    TickType_t tick = xTaskGetTickCount();
    std::uint8_t send_slot = 0U;
    RtosPerf::TaskScopeTimer perf_timer(rtos_perf_can_send, 1000U);
    // 每 1 ms 推进一个时隙；三组帧错相轮询，每组标称周期保持 3 ms。
    for (;;)
    {
        const std::uint32_t start_cycles = perf_timer.begin();
        RtosPerf::RecordCanWakeupLatency(start_cycles);
        Fdcan1Send(send_slot);
        Fdcan2Send(send_slot);
        if (++send_slot >= kCanSendSlotCount)
            send_slot = 0U;

        // 任务超期时跳过追赶补发，避免多组帧在同一 tick 内集中提交。
        const TickType_t current_tick = xTaskGetTickCount();
        if (static_cast<TickType_t>(current_tick - tick) >= send_period_ticks)
        {
            ++rtos_perf_can_send.missed_deadline_count;
            tick = current_tick;
        }
        perf_timer.end(start_cycles);
        vTaskDelayUntil(&tick, send_period_ticks);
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
