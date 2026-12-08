#include "fdcan_rx.h"
#include "core/HAL/FDCAN/impl/fdcan_bus_impl.hpp"

namespace
{
enum class Phase : uint8_t { Listening, Waiting, Pending };

struct RxPort
{
    FDCAN_HandleTypeDef *handle;
    IRQn_Type irq;
    volatile Phase phase;
    volatile uint8_t polls_left;
    uint8_t next_error_delay; // ISR only
    volatile Mc02FdcanRxStats stats;
};

RxPort ports[] = {
    {&hfdcan1, FDCAN1_IT0_IRQn, Phase::Listening, 0, 1, {}},
    {&hfdcan2, FDCAN2_IT0_IRQn, Phase::Listening, 0, 1, {}},
    {&hfdcan3, FDCAN3_IT0_IRQn, Phase::Listening, 0, 1, {}},
};
constexpr uint8_t max_error_delay = 32;

RxPort *find_port(const FDCAN_HandleTypeDef *handle)
{
    for (auto &port : ports)
    {
        if (port.handle == handle)
        {
            return &port;
        }
    }
    return nullptr;
}

void defer(RxPort &port, uint8_t polls)
{
    // Preserve other notifications. RF0N may remain latched while masked.
    __HAL_FDCAN_DISABLE_IT(port.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    port.polls_left = polls;
    port.phase = Phase::Waiting;
}

void drain(RxPort &port)
{
    auto *device = HAL::FDCAN::FdcanBus::instance().find_device(port.handle);
    if (device == nullptr)
    {
        return;
    }

    const bool deferred = port.phase == Phase::Pending;
    const uint32_t capacity = port.handle->Init.RxFifo0ElmtsNbr;
    const uint32_t budget = capacity < 64U ? capacity : 64U;
    using Result = HAL::FDCAN::FdcanDevice::RxResult;
    HAL::FDCAN::Frame frame;
    uint32_t count = 0;
    for (; count < budget; ++count)
    {
        const auto result = device->receive_one(frame);
        if (result == Result::ReadError)
        {
            ++port.stats.read_errors;
            defer(port, port.next_error_delay);
            if (port.next_error_delay < max_error_delay)
            {
                port.next_error_delay *= 2;
            }
            return;
        }
        if (result == Result::Empty)
        {
            break;
        }

        port.next_error_delay = 1;
        if (result == Result::Accepted)
        {
            ++port.stats.accepted;
        }
        else
        {
            ++port.stats.rejected;
        }
    }

    if (budget != 0U && count == budget && HAL_FDCAN_GetRxFifoFillLevel(port.handle, FDCAN_RX_FIFO0) != 0U)
    {
        // Budget spent with work left. Schedule even if RF0N never reasserts.
        defer(port, 1);
        return;
    }

    port.next_error_delay = 1;
    if (deferred)
    {
        ++port.stats.deferred_drains_completed;
        port.phase = Phase::Listening;
        // A frame arriving since the FIFO check has a latched RF0N.
        __HAL_FDCAN_ENABLE_IT(port.handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
}
} // namespace

extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *handle, uint32_t interrupts)
{
    if ((interrupts & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U)
    {
        auto *port = find_port(handle);
        if (port != nullptr && port->phase == Phase::Listening)
        {
            drain(*port);
        }
    }
}

extern "C" void mc02_fdcan_rx_recover_irq(FDCAN_HandleTypeDef *handle)
{
    auto *port = find_port(handle);
    if (port != nullptr && port->phase == Phase::Pending)
    {
        drain(*port);
    }
}

extern "C" void mc02_fdcan_rx_poll(void)
{
    // The FDCAN IRQs share a preemption priority. Protect the task's state
    // transition and NVIC request from all of those interrupts.
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (auto &port : ports)
    {
        if (port.phase == Phase::Waiting && --port.polls_left == 0U)
        {
            port.phase = Phase::Pending;
            NVIC_SetPendingIRQ(port.irq);
        }
    }
    __set_PRIMASK(primask);
}

extern "C" bool mc02_fdcan_rx_get_stats(const FDCAN_HandleTypeDef *handle, Mc02FdcanRxStats *stats)
{
    auto *port = find_port(handle);
    if (port == nullptr || stats == nullptr)
    {
        return false;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *stats = {port->stats.accepted, port->stats.rejected, port->stats.read_errors,
              port->stats.deferred_drains_completed};
    __set_PRIMASK(primask);
    return true;
}
