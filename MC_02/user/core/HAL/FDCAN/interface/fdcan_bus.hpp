#pragma once

#include "../../../../../../shared/classic_can.hpp"

namespace HAL {
namespace FDCAN {

enum class PortId : uint8_t
{
    Fdcan1,
    Fdcan2,
    Fdcan3
};

enum class StartState : uint8_t
{
    NotStarted,
    Starting,
    Ready,
    RetryableFailure,
    RollbackFailed
};

enum class StartError : uint8_t
{
    None,
    InvalidConfiguration,
    Filter,
    GlobalFilter,
    Start,
    Notification
};

struct PortDiagnostics
{
    StartState state;
    StartError last_start_error;
    uint32_t rx_read_errors;
    uint32_t fifo0_lost_events;
    uint32_t bus_off_transitions;
};

// Physical port selection belongs to the board. Lookup has no HAL side effects.
ClassicCan::ICanPort *get_port(PortId id);
// Start from foreground after CubeMX initialization and listener registration.
bool start_port(PortId id);
// Read one consistent snapshot. An invalid ID leaves output untouched.
bool get_port_diagnostics(PortId id, PortDiagnostics &output);

} // namespace FDCAN
} // namespace HAL
