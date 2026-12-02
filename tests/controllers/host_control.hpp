#pragma once

#include "communication/robot_data.hpp"
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>

namespace HostControl
{
std::uint32_t now{};
std::uint32_t mask{};
std::string calls;
bool recording{};

void expect(bool condition, const char *description)
{
    if (!condition)
    {
        std::cerr << "FAIL t=" << now << ' ' << description << '\n';
        std::exit(EXIT_FAILURE);
    }
}

void start(std::uint32_t time)
{
    now = time;
    calls.clear();
    recording = true;
}

void finish()
{
    recording = false;
    expect(mask == 0, "interrupt mask not restored");
}

std::uint32_t bits(float value)
{
    std::uint32_t result{};
    static_assert(sizeof(result) == sizeof(value));
    std::memcpy(&result, &value, sizeof(result));
    return result;
}

void remote(std::uint32_t timestamp, std::uint8_t s1, std::uint8_t s2)
{
    Sentry::RemoteData data{};
    data.timestamp = timestamp;
    data.s1 = s1;
    data.s2 = s2;
    sentry_data.remote.publish(data);
}
}

std::uint32_t HAL_GetTick()
{
    if (HostControl::recording)
        HostControl::calls += 'T';
    return HostControl::now;
}

std::uint32_t __get_PRIMASK() { return HostControl::mask; }
void __disable_irq() { HostControl::mask = 1; }
void __set_PRIMASK(std::uint32_t mask)
{
    HostControl::mask = mask;
    if (HostControl::recording)
        HostControl::calls += 'S';
}
