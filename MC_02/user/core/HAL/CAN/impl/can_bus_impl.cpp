#include "can_bus_impl.hpp"

namespace HAL::CAN
{

CanBus &CanBus::instance()
{
    static CanBus bus;
    return bus;
}

bool CanBus::bind(CanDeviceId logical, FDCAN::FdcanDeviceId physical)
{
    auto &bus = FDCAN::get_fdcan_bus_instance();
    if (logical >= CanDeviceId::MAX_DEVICES || !bus.has_device(physical))
    {
        return false;
    }

    auto &port = devices_[static_cast<unsigned>(logical)];
    auto &device = bus.get_device(physical);
    if (port.physical_device() != nullptr)
    {
        return port.physical_device() == &device;
    }
    for (const auto &other : devices_)
    {
        if (other.physical_device() == &device)
        {
            return false;
        }
    }
    return port.bind(device);
}

ICanDevice &CanBus::get_device(CanDeviceId id)
{
    return id < CanDeviceId::MAX_DEVICES ? devices_[static_cast<unsigned>(id)] : unavailable_;
}

bool CanBus::has_device(CanDeviceId id) const
{
    return id < CanDeviceId::MAX_DEVICES && devices_[static_cast<unsigned>(id)].physical_device() != nullptr;
}

} // namespace HAL::CAN
