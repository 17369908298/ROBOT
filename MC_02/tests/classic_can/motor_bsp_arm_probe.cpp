#include "fdcan.h"
#include "user/core/HAL/FDCAN/interface/fdcan_bus.hpp"
#include "user/core/BSP/Motor/DM/DmMotor.hpp"
#include "user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "user/core/BSP/Motor/LK/Lk_motor.hpp"

template class BSP::Motor::DM::DMMotorBase<1>;
template class BSP::Motor::DM::J4310<1>;
template class BSP::Motor::DM::S2325<1>;
template class BSP::Motor::DM::J4340<1>;
template class BSP::Motor::DM::J4310_2EC<1>;
template class BSP::Motor::DM::J6006_2EC<1>;
template class BSP::Motor::Dji::DjiMotorBase<1>;
template class BSP::Motor::Dji::GM2006<1>;
template class BSP::Motor::Dji::GM3508<1>;
template class BSP::Motor::Dji::GM6020<1>;
template class BSP::Motor::LK::LkMotorBase<2>;
template class BSP::Motor::LK::LK4005<2>;

extern "C" void mc02_motor_bsp_compile_probe()
{
    namespace Fdcan = HAL::FDCAN;
    auto *chosen = Fdcan::get_port(Fdcan::PortId::Fdcan1);
    const uint8_t slot[]{1};
    const uint32_t send[]{1};
    const BSP::Motor::LK::Route routes[]{{chosen, 0x141, 0x141}};
    BSP::Motor::DM::J4310<1> dm(0, slot, send, chosen);
    BSP::Motor::Dji::GM3508<1> dji(0x200, slot, 0x200, chosen);
    BSP::Motor::LK::LK4005<1> lk(routes);
    if (chosen)
    {
        HAL::ClassicCan::Frame frame{};
        dm.Parse(*chosen, frame, 0);
        dji.Parse(*chosen, frame, 0);
        lk.Parse(*chosen, frame, 0);
    }
}
