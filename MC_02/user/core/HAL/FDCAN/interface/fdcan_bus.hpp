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

// Physical port selection belongs to the board. Lookup has no HAL side effects.
ClassicCan::ICanPort *get_port(PortId id);
// Register listeners before starting the selected port.
bool start_port(PortId id);

} // namespace FDCAN
} // namespace HAL
