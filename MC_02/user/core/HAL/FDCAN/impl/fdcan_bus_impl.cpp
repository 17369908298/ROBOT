#include "fdcan_device_impl.hpp"
#include "fdcan_irq.h"

namespace HAL {
namespace FDCAN {
namespace {

FdcanDevice ports[] = {
    {hfdcan1, FDCAN1_IT0_IRQn},
    {hfdcan2, FDCAN2_IT0_IRQn},
    {hfdcan3, FDCAN3_IT0_IRQn},
};

FdcanDevice *find_port(PortId id)
{
    const auto index = static_cast<uint8_t>(id);
    return index < sizeof(ports) / sizeof(ports[0]) ? &ports[index] : nullptr;
}

FdcanDevice *find_port(const FDCAN_HandleTypeDef *handle)
{
    for (auto &port : ports)
        if (port.owns(handle))
            return &port;
    return nullptr;
}

} // namespace

ClassicCan::ICanPort *get_port(PortId id)
{
    return find_port(id);
}

bool start_port(PortId id)
{
    auto *port = find_port(id);
    return port != nullptr && port->start();
}

} // namespace FDCAN
} // namespace HAL

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t interrupts)
{
    if ((interrupts & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
        return;
    if (auto *port = HAL::FDCAN::find_port(handle))
        port->on_new_message();
}

extern "C" void mc02_fdcan_poll_retry(void)
{
    // All six FDCAN IRQs have the same preemption priority on MC_02.
    const auto mask = __get_PRIMASK();
    __disable_irq();
    for (auto &port : HAL::FDCAN::ports)
        port.poll_retry();
    __set_PRIMASK(mask);
}

extern "C" void mc02_fdcan_software_irq(FDCAN_HandleTypeDef *handle)
{
    if (auto *port = HAL::FDCAN::find_port(handle))
        port->on_software_irq();
}
