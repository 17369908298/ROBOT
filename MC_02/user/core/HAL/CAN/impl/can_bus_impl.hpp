#pragma once
#include "../interface/can_bus.hpp"
#include "can_device_impl.hpp"

namespace HAL::CAN
{

class CanBus : public ICanBus
{
  public:
    static CanBus &instance();
    bool bind(CanDeviceId logical, FDCAN::FdcanDeviceId physical);
    ICanDevice &get_device(CanDeviceId id) override;
    bool has_device(CanDeviceId id) const override;

  private:
    CanDevice devices_[static_cast<unsigned>(CanDeviceId::MAX_DEVICES)];
    CanDevice unavailable_;
};

} // namespace HAL::CAN
