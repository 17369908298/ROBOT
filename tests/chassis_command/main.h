#pragma once
#include <cstdint>

// Host replacements for the HAL tick and CMSIS calls used by robot_data.hpp.
std::uint32_t HAL_GetTick();
std::uint32_t __get_PRIMASK();
void __disable_irq();
void __set_PRIMASK(std::uint32_t mask);
