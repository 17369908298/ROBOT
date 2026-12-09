// Standalone link probe. This file is absent from the production target.
#include "fdcan_irq.h"
#include "core/HAL/FDCAN/interface/fdcan_bus.hpp"

extern "C" {
FDCAN_HandleTypeDef hfdcan1{}, hfdcan2{}, hfdcan3{};
uint32_t HAL_GetTick(void) { return 0U; }
void classic_can_link_probe()
{
    using namespace HAL::FDCAN;
    PortId ids[] = {PortId::Fdcan1, PortId::Fdcan2, PortId::Fdcan3};
    for (auto id : ids)
    {
        auto *port = get_port(id);
        if (port && start_port(id))
            port->send_classic({});
    }
    PortDiagnostics report{};
    get_port_diagnostics(PortId::Fdcan1, report);
    mc02_fdcan_poll_retry();
    HAL_FDCAN_IRQHandler(&hfdcan1);
    mc02_fdcan_software_irq(&hfdcan1);
}
}
