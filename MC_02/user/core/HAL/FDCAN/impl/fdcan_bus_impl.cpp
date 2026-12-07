#include "fdcan_bus_impl.hpp"

namespace HAL::FDCAN
{

// FdcanBus实现
FdcanBus &FdcanBus::instance()
{
    static FdcanBus instance;
    return instance;
}

FdcanBus::FdcanBus()
    // 初始化FDCAN1
    : fdcan1_(&hfdcan1, 0, FDCAN_RX_FIFO0),
      // 初始化FDCAN2
      fdcan2_(&hfdcan2, 0, FDCAN_RX_FIFO0),
      // 初始化FDCAN3
      fdcan3_(&hfdcan3, 0, FDCAN_RX_FIFO0)
{
    // 注册现有的设备
    register_device(FdcanDeviceId::HAL_Fdcan1, &fdcan1_);
    register_device(FdcanDeviceId::HAL_Fdcan2, &fdcan2_);
    register_device(FdcanDeviceId::HAL_Fdcan3, &fdcan3_);
}

FdcanDevice *FdcanBus::find_device(FDCAN_HandleTypeDef *handle)
{
    for (auto *device : devices_)
    {
        if (device != nullptr && device->get_handle() == handle)
        {
            return device;
        }
    }
    return nullptr;
}

void FdcanBus::register_device(FdcanDeviceId id, FdcanDevice *device)
{
    if (id < FdcanDeviceId::MAX_DEVICES && device != nullptr)
    {
        devices_[(size_t)id] = device;
    }
}

IFdcanDevice &FdcanBus::get_device(FdcanDeviceId id)
{
    if (id < FdcanDeviceId::MAX_DEVICES && devices_[(size_t)id] != nullptr)
    {
        return *devices_[(size_t)id];
    }

    return unavailable_;
}

bool FdcanBus::has_device(FdcanDeviceId id) const
{
    return id < FdcanDeviceId::MAX_DEVICES && devices_[(size_t)id] != nullptr;
}

} // namespace HAL::FDCAN
