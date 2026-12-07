#include "core/HAL/FDCAN/impl/fdcan_bus_impl.hpp"

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t interrupts)
{
    if ((interrupts & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0 || handle == nullptr)
    {
        return;
    }

    auto *device = HAL::FDCAN::FdcanBus::instance().find_device(handle);
    if (device == nullptr)
    {
        return;
    }

    // HAL 在调用此处前清除 RF0N。清除时在队列里的帧最多为 FIFO 容量。
    // 超过预算还留在 FIFO 的新帧会再次置 RF0N。接收失败时不在 ISR 内重试。
    const uint32_t capacity = handle->Init.RxFifo0ElmtsNbr;
    const uint32_t budget = capacity < 64U ? capacity : 64U;
    HAL::FDCAN::Frame frame;
    for (uint32_t i = 0; i < budget; ++i)
    {
        if (device->receive_one(frame) == HAL::FDCAN::FdcanDevice::RxResult::EmptyOrError)
        {
            break;
        }
    }
}
