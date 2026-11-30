#pragma once

#include "../CHASSIS/user/core/BSP/RemoteControl/DT7.hpp"
#include "communication/robot_data.hpp"
#include "board_wire.hpp"

namespace Communication
{
// The library parser clamps out-of-range channels. Reject invalid raw frames before calling it.
inline bool IsValidDt7Frame(const uint8_t *p, size_t size)
{
    if (!p || size != BoardWire::kRemoteSize)
        return false;
    const unsigned channels[] = {unsigned((p[0] | p[1] << 8) & 0x7ff),
                                 unsigned((p[1] >> 3 | p[2] << 5) & 0x7ff),
                                 unsigned((p[2] >> 6 | p[3] << 2 | p[4] << 10) & 0x7ff),
                                 unsigned((p[4] >> 1 | p[5] << 7) & 0x7ff)};
    for (const auto channel : channels)
        if (channel < 364 || channel > 1684)
            return false;
    return ((p[5] >> 6) & 3) != 0 && ((p[5] >> 4) & 3) != 0;
}

inline Sentry::RemoteData MakeDt7Snapshot(const BSP::REMOTE_CONTROL::RemoteController &driver, uint32_t tick)
{
    Sentry::RemoteData r{};
    r.ch0 = driver.get_ch0();
    r.ch1 = driver.get_ch1();
    r.ch2 = driver.get_ch2();
    r.ch3 = driver.get_ch3();
    r.scroll = driver.get_scroll();
    r.s1 = driver.get_s1();
    r.s2 = driver.get_s2();
    r.mouse_x = driver.get_mouseX();
    r.mouse_y = driver.get_mouseY();
    r.mouse_z = driver.get_mouseZ();
    r.mouse_left = driver.get_mouseLeft();
    r.mouse_right = driver.get_mouseRight();
    r.keyboard = driver.get_keyboard();
    r.left_x = driver.get_left_x();
    r.left_y = driver.get_left_y();
    r.right_x = driver.get_right_x();
    r.right_y = driver.get_right_y();
    r.scroll_norm = driver.get_scroll_();
    r.left_coord_x = driver.get_left_stick_x();
    r.left_coord_y = driver.get_left_stick_y();
    r.right_coord_x = driver.get_right_stick_x();
    r.right_coord_y = driver.get_right_stick_y();
    r.scroll_coord = driver.get_scroll_660();
    r.timestamp = tick;
    return r;
}
} // namespace Communication
