// Standalone ARM link probe. This translation unit is never included in tank_gimbal.
#include "fdcan_rx.h"
#include "stm32h7xx_it.h"
#include "user/core/BSP/Motor/DM/DmMotor.hpp"
#include "user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "user/core/BSP/Motor/LK/Lk_motor.hpp"

FDCAN_HandleTypeDef hfdcan1{}, hfdcan2{}, hfdcan3{};
extern "C" uint32_t HAL_GetTick() { return 42; }

extern "C" void mc02_link_probe()
{
    using Bus = HAL::CAN::CanDeviceId;
    using Port = HAL::FDCAN::FdcanDeviceId;
    const uint8_t input[]{1};
    const uint32_t output[]{1};
    const uint8_t lk_input[]{1, 2};
    const uint32_t lk_output[]{1, 2};
    BSP::Motor::DM::J4310<1> dm(0, input, output, Bus::HAL_Can2);
    BSP::Motor::Dji::GM3508<1> dji(0x200, input, 0x200);
    BSP::Motor::LK::LK4005<2> lk(0x140, lk_input, lk_output);

    HAL::CAN::bind_fdcan(Bus::HAL_Can1, Port::HAL_Fdcan1);
    HAL::CAN::bind_fdcan(Bus::HAL_Can2, Port::HAL_Fdcan2);
    auto &bus = HAL::CAN::get_can_bus_instance();
    bus.get_can1().init();
    bus.get_can1().start();
    dm.ctrl_Velocity(1, 1.0F);
    dji.sendCAN();
    lk.ctrl_Torque(1, 1, -100);
    HAL::CAN::Frame frame{};
    dm.Parse(frame);
    dji.Parse(frame);
    lk.Parse(frame);
    mc02_fdcan_rx_poll();
    FDCAN_HandleTypeDef *handles[]{&hfdcan1, &hfdcan2, &hfdcan3};
    for (auto *handle : handles)
    {
        HAL_FDCAN_IRQHandler(handle);
        mc02_fdcan_rx_recover_irq(handle);
    }
    Mc02FdcanRxStats stats{};
    mc02_fdcan_rx_get_stats(&hfdcan1, &stats);
}
