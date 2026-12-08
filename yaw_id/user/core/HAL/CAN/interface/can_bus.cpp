#include "can_bus.hpp"
#include "../impl/can_bus_impl.hpp"

namespace HAL::CAN
{

// 全局函数实现
ICanBus &get_can_bus_instance()
{
    auto &bus = CanBus::instance();
    bus.init();
    return bus;
}

void initialize_classic_bus()
{
    CanBus::instance().init();
}

ClassicCan::ICanPort *find_classic_port(CanDeviceId id)
{
    if (id >= CanDeviceId::MAX_DEVICES)
        return nullptr;
    auto &bus = CanBus::instance();
    return bus.has_device(id) ? &bus.get_device(id) : nullptr;
}

} // namespace HAL::CAN