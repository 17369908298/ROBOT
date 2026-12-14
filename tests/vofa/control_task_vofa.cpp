#include "vofa_stubs.hpp"
#include <algorithm>
#include <cstdlib>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <vector>

extern "C" void control_task(void *);
extern volatile uint32_t vofa_profile;
extern volatile bool vofa_enable;
void vofa_sendN(const float *data, uint8_t count);
UART_HandleTypeDef huart8{HAL_UART_STATE_READY};

namespace
{
enum class Event { None, GimbalInit, ShooterInit, RtosTick, HalTick, GimbalUpdate, ShooterUpdate,
                   Dial, Friction, Gimbal, Full, Tracking, DualYaw, Dma, Delay };

struct Step
{
    uint32_t now;
    uint32_t profile;
    Event provider = Event::None;
    bool submit = false;
    bool enabled = true;
    UARTState uart = HAL_UART_STATE_READY;
    HALStatus dma = HAL_OK;
    unsigned count = 2;
};

struct StopTask {};

std::vector<Step> steps;
std::vector<Event> events;
std::vector<uint8_t> submitted_bytes;
const uint8_t *submitted_buffer = nullptr;
const char *scenario = "defaults";
std::size_t step_index = 0;
HALStatus dma_result = HAL_OK;
HALStatus last_dma_result = HAL_OK;

void Require(bool condition, const char *reason)
{
    if (condition)
        return;
    std::cerr << scenario << " step " << step_index << ": " << reason << '\n';
    std::exit(EXIT_FAILURE);
}

const Step &Current() { return steps.at(step_index); }

unsigned Sample(Event provider, float *values, float marker)
{
    events.push_back(provider);
    Require(values[0] == 0 && values[1] == 0 && values[28] == 0, "diagnostic sample buffer was not zeroed");
    values[0] = marker;
    return Current().count;
}

std::vector<uint8_t> ExpectedFrame(std::size_t count, uint8_t marker_byte, uint8_t exponent = 0x40)
{
    std::vector<uint8_t> expected(count * 4, 0);
    expected.at(2) = marker_byte;
    expected.at(3) = exponent;
    expected.insert(expected.end(), {0, 0, 0x80, 0x7f});
    return expected;
}

std::vector<uint8_t> ExpectedTaskFrame(Event provider, std::size_t count)
{
    switch (provider)
    {
    case Event::Dial: return ExpectedFrame(count, 0x80, 0x3f); // 1.0f
    case Event::Friction: return ExpectedFrame(count, 0x00);   // 2.0f
    case Event::Gimbal: return ExpectedFrame(count, 0x40);     // 3.0f
    case Event::Full: return ExpectedFrame(count, 0x80);       // 4.0f
    case Event::Tracking: return ExpectedFrame(count, 0xa0);   // 5.0f
    case Event::DualYaw: return ExpectedFrame(count, 0xc0);    // 6.0f
    default: Require(false, "unexpected DMA provider"); return {};
    }
}

void CheckDmaBuffer(const std::vector<uint8_t> &expected)
{
    Require(submitted_buffer != nullptr, "missing DMA buffer");
    Require(submitted_bytes == expected, "submitted frame bytes or size changed");
    Require(std::equal(expected.begin(), expected.end(), submitted_buffer),
            "DMA buffer no longer holds submitted frame");
}

void RunTask(const char *name, std::initializer_list<Step> script)
{
    scenario = name;
    step_index = 0;
    steps = script;
    events.clear();
    submitted_bytes.clear();
    submitted_buffer = nullptr;
    try
    {
        control_task(nullptr);
        Require(false, "control task returned unexpectedly");
    }
    catch (const StopTask &)
    {
        Require(step_index == steps.size(), "task stopped before all controlled iterations");
    }
    std::cout << "PASS " << name << " (" << step_index << " iterations)\n";
}

void CheckDirectSend()
{
    scenario = "direct send boundaries and retained static DMA buffer";
    step_index = 0;
    events.clear();
    huart8.gState = HAL_UART_STATE_READY;
    dma_result = HAL_OK;
    {
        float values[29]{1.0f};
        vofa_sendN(values, 29);
        values[0] = 0.0f;
        Require(submitted_buffer != reinterpret_cast<const uint8_t *>(values), "DMA points to caller storage");
    }
    const auto *const initial_buffer = submitted_buffer;
    const auto max_frame = ExpectedFrame(29, 0x80, 0x3f);
    CheckDmaBuffer(max_frame);

    const float different = 3.0f;
    vofa_sendN(nullptr, 1);
    vofa_sendN(&different, 0);
    vofa_sendN(&different, 30);
    huart8.gState = HAL_UART_STATE_BUSY_TX;
    vofa_sendN(&different, 1);
    Require(events == std::vector<Event>{Event::Dma}, "invalid or busy send reached DMA");
    CheckDmaBuffer(max_frame);

    huart8.gState = HAL_UART_STATE_READY;
    vofa_sendN(&different, 1);
    Require(events == std::vector<Event>{Event::Dma, Event::Dma}, "ready DMA submission missing");
    Require(submitted_buffer == initial_buffer, "valid calls did not reuse DMA storage");
    CheckDmaBuffer(ExpectedFrame(1, 0x40));
    std::cout << "PASS " << scenario << '\n';
}
}

void GimbalCtrl::Init() { events.push_back(Event::GimbalInit); }
void ShooterCtrl::Init() { events.push_back(Event::ShooterInit); }
TickType_t xTaskGetTickCount() { events.push_back(Event::RtosTick); return 150; }
uint32_t HAL_GetTick() { events.push_back(Event::HalTick); return Current().now; }

void GimbalCtrl::Update()
{
    events.push_back(Event::GimbalUpdate);
    vofa_profile = 99;
    vofa_enable = false;
}

void ShooterCtrl::Update()
{
    events.push_back(Event::ShooterUpdate);
    vofa_profile = Current().profile;
    vofa_enable = Current().enabled;
    huart8.gState = Current().uart;
    dma_result = Current().dma;
}

unsigned ShooterCtrl::GetVofaData(float *values, bool friction)
{
    return friction ? Sample(Event::Friction, values, 2.0f) : Sample(Event::Dial, values, 1.0f);
}

unsigned GimbalCtrl::GetVofaData(float *values, bool full)
{
    return full ? Sample(Event::Full, values, 4.0f) : Sample(Event::Gimbal, values, 3.0f);
}

unsigned GimbalCtrl::GetDualYawVofaData(float *values) { return Sample(Event::DualYaw, values, 6.0f); }

unsigned GimbalCtrl::GetTrackingVofaData(float *values) { return Sample(Event::Tracking, values, 5.0f); }

HALStatus HAL_UART_Transmit_DMA(UART_HandleTypeDef *port, uint8_t *data, uint16_t size)
{
    Require(port == &huart8, "diagnostic used wrong UART");
    events.push_back(Event::Dma);
    submitted_buffer = data;
    submitted_bytes.assign(data, data + size);
    last_dma_result = dma_result;
    return dma_result;
}

void vTaskDelayUntil(TickType_t *last, TickType_t period)
{
    std::vector<Event> expected;
    if (step_index == 0)
        expected = {Event::GimbalInit, Event::ShooterInit, Event::RtosTick};
    expected.insert(expected.end(), {Event::HalTick, Event::GimbalUpdate, Event::ShooterUpdate});
    const auto &step = Current();
    if (step.provider != Event::None)
        expected.push_back(step.provider);
    if (step.submit)
        expected.push_back(Event::Dma);
    expected.push_back(Event::Delay);
    events.push_back(Event::Delay);
    Require(events == expected, "unexpected order, sample provider or DMA submission");
    Require(last != nullptr && *last == 150U + step_index && period == 1U, "RTOS delay arguments changed");
    ++*last;
    if (step.submit)
    {
        Require(last_dma_result == step.dma, "incorrect scripted HAL status");
        CheckDmaBuffer(ExpectedTaskFrame(step.provider, static_cast<uint8_t>(step.count)));
    }
    else if (submitted_buffer)
    {
        Require(std::equal(submitted_bytes.begin(), submitted_bytes.end(), submitted_buffer),
                "skipped send overwrote the last DMA frame");
    }
    events.clear();
    if (++step_index == steps.size())
        throw StopTask{};
}

int main()
{
    Require(vofa_profile == 2 && vofa_enable, "volatile defaults changed");
    std::cout << "PASS volatile defaults\n";
    RunTask("profile 0: dial, 5 ms", {{4, 0}, {5, 0, Event::Dial, true}, {9, 0}, {10, 0, Event::Dial, true}});
    RunTask("profile 1: friction, 20 ms", {{19, 1}, {20, 1, Event::Friction, true}});
    RunTask("profile 2: gimbal, 10 ms", {{9, 2}, {10, 2, Event::Gimbal, true}});
    RunTask("profile 3: full, 20 ms", {{19, 3}, {20, 3, Event::Full, true}});
    RunTask("profile 4: tracking, 5 ms", {{4, 4}, {5, 4, Event::Tracking, true}});
    RunTask("profile 5: dual yaw, 20 ms", {{19, 5}, {20, 5, Event::DualYaw, true, true,
             HAL_UART_STATE_READY, HAL_OK, GimbalCtrl::kDualYawFields}});
    RunTask("other profile: gimbal, 20 ms", {{19, 99}, {20, 99, Event::Gimbal, true}});
    RunTask("disable and re-enable preserve last eligible tick",
            {{100, 2, Event::Gimbal, true}, {110, 2, Event::None, false, false}, {111, 2, Event::Gimbal, true}});
    constexpr uint32_t max_tick = std::numeric_limits<uint32_t>::max();
    RunTask("tick wrap preserves elapsed-time threshold",
            {{max_tick - 2, 0, Event::Dial, true}, {1, 0}, {2, 0, Event::Dial, true}});
    RunTask("busy UART and failed DMA still consume the slot",
            {{5, 0, Event::Dial, true}, {10, 0, Event::Dial, false, true, HAL_UART_STATE_BUSY_TX},
             {14, 0}, {15, 4, Event::Tracking, true, true, HAL_UART_STATE_READY, HAL_ERROR},
             {19, 4}, {20, 4, Event::Tracking, true, true, HAL_UART_STATE_READY, HAL_BUSY},
             {24, 4}, {25, 4, Event::Tracking, true}});
    RunTask("empty and over-capacity counts still consume the slot",
            {{5, 0, Event::Dial, false, true, HAL_UART_STATE_READY, HAL_OK, 0}, {9, 0},
             {10, 0, Event::Dial, false, true, HAL_UART_STATE_READY, HAL_OK, 30}, {14, 0},
             {15, 0, Event::Dial, true, true, HAL_UART_STATE_READY, HAL_OK, 29}});
    CheckDirectSend();
}
