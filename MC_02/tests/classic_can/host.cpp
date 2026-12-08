#include "fdcan.h"
#include "fdcan_irq.h"
#include "core/HAL/FDCAN/interface/fdcan_bus.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

namespace Can = HAL::ClassicCan;
namespace Fd = HAL::FDCAN;

FDCAN_HandleTypeDef hfdcan1{{16, 1, FDCAN_FRAME_CLASSIC}, 0};
FDCAN_HandleTypeDef hfdcan2{{16, 1, FDCAN_FRAME_CLASSIC}, 1};
FDCAN_HandleTypeDef hfdcan3{{16, 1, FDCAN_FRAME_CLASSIC}, 2};

struct FakePort
{
    std::deque<FDCAN_RxHeaderTypeDef> rx;
    bool enabled = false, pending = false, append = false;
    bool append_at_empty = false, rf0n = false, lost = false, bus_off_changed = false;
    unsigned starts = 0, stops = 0, reads = 0, failures = 0;
};

static std::array<FakePort, 3> ports;
static std::array<bool, 6> nvic_enabled{true, true, true, true, true, true};
static bool irq = false, fail_notification = false, fail_stop = false, tx_fail = false;
static FDCAN_HandleTypeDef *first_irq_on_unmask = nullptr;
static Fd::StartError fail_configuration = Fd::StartError::None;
static uint32_t mask = 0, free_slots = 1;
static FDCAN_TxHeaderTypeDef last_header{};
static uint8_t last_data[8]{};

static Fd::PortDiagnostics diagnostics(Fd::PortId id)
{
    Fd::PortDiagnostics report{};
    assert(Fd::get_port_diagnostics(id, report));
    return report;
}

static void check_starting(const FDCAN_HandleTypeDef *handle)
{
    const auto id = static_cast<Fd::PortId>(handle->index);
    assert(mask == 0 && !nvic_enabled[handle->index] && !nvic_enabled[handle->index + 3]);
    assert(diagnostics(id).state == Fd::StartState::Starting && !Fd::get_port(id)->is_ready());
    assert(Fd::get_port(id)->send_classic({}) == Can::TxResult::NotStarted);
}

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *handle, const FDCAN_FilterTypeDef *filter)
{
    check_starting(handle);
    assert(filter->FilterIndex == 0 && filter->FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
    return fail_configuration == Fd::StartError::Filter ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *handle, uint32_t standard, uint32_t extended,
                                             uint32_t remote_std, uint32_t remote_ext)
{
    check_starting(handle);
    assert(standard == FDCAN_ACCEPT_IN_RX_FIFO0 && extended == standard);
    assert(remote_std == FDCAN_REJECT_REMOTE && remote_ext == remote_std);
    return fail_configuration == Fd::StartError::GlobalFilter ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle)
{
    check_starting(handle);
    if (fail_configuration == Fd::StartError::Start)
        return HAL_ERROR;
    ++ports[handle->index].starts;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *handle)
{
    check_starting(handle);
    ++ports[handle->index].stops;
    return fail_stop ? HAL_ERROR : HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t event, uint32_t)
{
    check_starting(handle);
    assert(event == (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF));
    assert(!Fd::start_port(static_cast<Fd::PortId>(handle->index)));
    if (fail_notification)
        return HAL_ERROR;
    ports[handle->index].enabled = true;
    return HAL_OK;
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *) { return free_slots; }

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *, const FDCAN_TxHeaderTypeDef *head,
                                             const uint8_t *data)
{
    last_header = *head;
    std::memcpy(last_data, data, head->DataLength);
    return tx_fail ? HAL_ERROR : HAL_OK;
}

uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *handle, uint32_t fifo)
{
    assert(irq && fifo == FDCAN_RX_FIFO0);
    auto &port = ports[handle->index];
    const auto fill = static_cast<uint32_t>(port.rx.size());
    // Sample zero, then let hardware enqueue and latch RF0N before the caller sees zero.
    if (fill == 0U && port.append_at_empty)
    {
        port.append_at_empty = false;
        port.rx.push_back({0x70, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8, 0, 0});
        port.rf0n = true;
    }
    return fill;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *handle, uint32_t fifo,
                                       FDCAN_RxHeaderTypeDef *head, uint8_t *data)
{
    assert(irq && fifo == FDCAN_RX_FIFO0);
    auto &port = ports[handle->index];
    ++port.reads;
    if (port.failures != 0)
    {
        --port.failures;
        return HAL_ERROR;
    }
    assert(!port.rx.empty());
    *head = port.rx.front();
    port.rx.pop_front();
    std::memset(data, 0x5A, head->DataLength == 15U ? 64U : head->DataLength);
    if (port.append)
    {
        port.rx.push_back({0x50, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8, 0, 0});
        port.append = false;
    }
    return HAL_OK;
}

void __HAL_FDCAN_DISABLE_IT(FDCAN_HandleTypeDef *handle, uint32_t event)
{
    assert(irq && event == FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    ports[handle->index].enabled = false;
}

void __HAL_FDCAN_ENABLE_IT(FDCAN_HandleTypeDef *handle, uint32_t event)
{
    assert(irq && event == FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    ports[handle->index].enabled = true;
}

uint32_t __get_PRIMASK() { return mask; }
void __disable_irq() { mask = 1; }
static void service(FDCAN_HandleTypeDef &handle, bool hardware);
void __set_PRIMASK(uint32_t state)
{
    mask = state;
    if (state == 0 && first_irq_on_unmask != nullptr)
    {
        auto &handle = *first_irq_on_unmask;
        const auto &port = ports[handle.index];
        if (nvic_enabled[handle.index] && port.enabled && port.rf0n)
        {
            first_irq_on_unmask = nullptr;
            assert(Fd::get_port(static_cast<Fd::PortId>(handle.index))->is_ready());
            service(handle, true);
        }
    }
}

uint32_t NVIC_GetEnableIRQ(IRQn_Type vector) { return nvic_enabled[vector]; }
void NVIC_DisableIRQ(IRQn_Type vector) { assert(mask == 1); nvic_enabled[vector] = false; }
void NVIC_EnableIRQ(IRQn_Type vector) { assert(mask == 1); nvic_enabled[vector] = true; }

void NVIC_SetPendingIRQ(IRQn_Type vector)
{
    auto &port = ports[vector];
    assert(!irq && mask == 1 && !port.pending);
    port.pending = true;
}

static void service(FDCAN_HandleTypeDef &handle, bool hardware)
{
    auto &port = ports[handle.index];
    if (!nvic_enabled[handle.index] ||
        (!port.pending && !(hardware && (port.enabled || port.lost || port.bus_off_changed))))
        return;
    port.pending = false;
    irq = true;
    if (hardware)
    {
        uint32_t events = port.enabled ? FDCAN_IT_RX_FIFO0_NEW_MESSAGE : 0U;
        if (port.enabled)
            port.rf0n = false; // The real HAL clears RF0N before invoking the callback.
        if (port.lost)
            events |= FDCAN_IT_RX_FIFO0_MESSAGE_LOST;
        port.lost = false;
        if (events != 0U)
            HAL_FDCAN_RxFifo0Callback(&handle, events);
        if (port.bus_off_changed)
        {
            port.bus_off_changed = false;
            HAL_FDCAN_ErrorStatusCallback(&handle, FDCAN_IT_BUS_OFF);
        }
    }
    mc02_fdcan_software_irq(&handle);
    irq = false;
}

static void capture(void *context, const Can::Frame &frame)
{
    assert(irq && !frame.is_extended_id && !frame.is_remote_frame);
    assert((frame.dlc == 8 && frame.data[0] == 0x5A) || (frame.dlc == 0 && frame.id == 0x7FFU));
    static_cast<std::vector<uint32_t> *>(context)->push_back(frame.id);
}

struct CallbackCalls
{
    unsigned primary = 0;
    unsigned alternate = 0;
};

static void count_primary(void *context, const Can::Frame &)
{
    assert(irq);
    ++static_cast<CallbackCalls *>(context)->primary;
}

static void count_alternate(void *context, const Can::Frame &)
{
    assert(irq);
    ++static_cast<CallbackCalls *>(context)->alternate;
}

int main()
{
    const auto a_id = Fd::PortId::Fdcan1;
    const auto b_id = Fd::PortId::Fdcan2;
    auto &a = *Fd::get_port(a_id);
    auto &b = *Fd::get_port(b_id);
    assert(!Fd::get_port(static_cast<Fd::PortId>(42)) && !a.is_ready() && ports[0].starts == 0);
    assert(a.send_classic({}) == Can::TxResult::NotStarted);
    std::vector<uint32_t> first, second;
    assert(a.register_classic_rx_callback(capture, &first) && a.register_classic_rx_callback(capture, &first));
    assert(b.register_classic_rx_callback(capture, &second));
    CallbackCalls shared_context, other_context, overflow, late;
    assert(b.register_classic_rx_callback(count_primary, &shared_context));
    assert(b.register_classic_rx_callback(count_primary, &other_context));
    assert(b.register_classic_rx_callback(count_alternate, &shared_context));
    assert(b.register_classic_rx_callback(count_primary, &shared_context)); // same pair, even at capacity
    assert(!b.register_classic_rx_callback(count_primary, &overflow));
    auto unchanged = diagnostics(a_id);
    assert(unchanged.state == Fd::StartState::NotStarted &&
           !Fd::get_port_diagnostics(static_cast<Fd::PortId>(42), unchanged) &&
           unchanged.state == Fd::StartState::NotStarted);
    hfdcan1.Init.StdFiltersNbr = 0;
    assert(!Fd::start_port(a_id) && diagnostics(a_id).last_start_error == Fd::StartError::InvalidConfiguration);
    hfdcan1.Init.StdFiltersNbr = 1;
    for (auto stage : {Fd::StartError::Filter, Fd::StartError::GlobalFilter, Fd::StartError::Start})
    {
        fail_configuration = stage;
        assert(!Fd::start_port(a_id) && diagnostics(a_id).last_start_error == stage);
        assert(diagnostics(a_id).state == Fd::StartState::RetryableFailure && ports[0].stops == 0);
    }
    fail_configuration = Fd::StartError::None;

    // Arm an RF0N before successful startup. The first interrupt runs at NVIC restore.
    ports[0].rx.push_back({0x30, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8, 0, 0});
    ports[0].rf0n = true;
    first_irq_on_unmask = &hfdcan1;
    fail_notification = true;
    assert(!Fd::start_port(a_id) && ports[0].stops == 1 && !a.is_ready());
    assert(diagnostics(a_id).state == Fd::StartState::RetryableFailure && first.empty() && ports[0].rf0n);
    assert(diagnostics(a_id).last_start_error == Fd::StartError::Notification);
    assert(nvic_enabled[0] && nvic_enabled[3]);

    const auto fault_id = Fd::PortId::Fdcan3;
    fail_stop = true;
    assert(!Fd::start_port(fault_id) && ports[2].stops == 1);
    fail_stop = false;
    fail_notification = false;
    assert(diagnostics(fault_id).state == Fd::StartState::RollbackFailed &&
           diagnostics(fault_id).last_start_error == Fd::StartError::Notification);
    assert(!nvic_enabled[2] && !nvic_enabled[5] && ports[2].starts == 1);
    assert(!Fd::start_port(fault_id) && ports[2].starts == 1 &&
           Fd::get_port(fault_id)->send_classic({}) == Can::TxResult::NotStarted);

    assert(Fd::start_port(a_id) && Fd::start_port(a_id) && ports[0].starts == 2);
    assert(first_irq_on_unmask == nullptr && first == std::vector<uint32_t>{0x30} && !ports[0].rf0n);
    first.clear();
    nvic_enabled[4] = false;
    assert(Fd::start_port(b_id) && diagnostics(b_id).state == Fd::StartState::Ready);
    assert(nvic_enabled[1] && !nvic_enabled[4] && !nvic_enabled[2] && !nvic_enabled[5]);
    assert(!a.register_classic_rx_callback(count_primary, &late)); // A still has free slots.
    assert(!b.register_classic_rx_callback(count_primary, &shared_context));

    Can::Frame frame;
    frame.id = 0x7FFU;
    assert(a.send_classic(frame) == Can::TxResult::Queued);
    assert(last_header.IdType == FDCAN_STANDARD_ID && last_header.Identifier == 0x7FFU &&
           last_header.TxFrameType == FDCAN_DATA_FRAME && last_header.DataLength == 0U);
    frame.id = 0x800U;
    assert(a.send_classic(frame) == Can::TxResult::InvalidFrame);
    frame.is_extended_id = true;
    frame.dlc = 9;
    assert(a.send_classic(frame) == Can::TxResult::InvalidFrame);
    frame.dlc = 8;
    frame.data[0] = 0xBC;
    free_slots = 0;
    assert(a.send_classic(frame) == Can::TxResult::QueueFull);
    free_slots = 1;
    tx_fail = true;
    assert(a.send_classic(frame) == Can::TxResult::HardwareError);
    tx_fail = false;
    assert(a.send_classic(frame) == Can::TxResult::Queued);
    assert(last_header.IdType == FDCAN_EXTENDED_ID && last_header.Identifier == frame.id &&
           last_header.DataLength == 8 && last_data[0] == 0xBC);
    frame.id = 0x1FFFFFFFU;
    assert(a.send_classic(frame) == Can::TxResult::Queued && last_header.Identifier == 0x1FFFFFFFU);
    frame.id = 0x20000000U;
    assert(a.send_classic(frame) == Can::TxResult::InvalidFrame && last_header.Identifier == 0x1FFFFFFFU);

    auto &rx_a = ports[0].rx;
    const FDCAN_RxHeaderTypeDef valid{0x10, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8, 0, 0};
    rx_a.push_back({0x21, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 15, 0, 0});
    rx_a.push_back(valid);
    ports[1].rx.push_back(valid);
    ports[0].failures = 9;
    service(hfdcan1, true);
    service(hfdcan2, true);
    assert(first.empty() && second == std::vector<uint32_t>{0x10});
    assert(shared_context.primary == 1 && shared_context.alternate == 1 &&
           other_context.primary == 1 && overflow.primary == 0 && late.primary == 0);
    ports[0].lost = true;
    ports[0].bus_off_changed = true;
    service(hfdcan1, true);
    service(hfdcan1, true);
    assert(diagnostics(a_id).rx_read_errors == 1 && diagnostics(a_id).fifo0_lost_events == 1 &&
           diagnostics(a_id).bus_off_transitions == 1 && !ports[0].enabled);
    for (unsigned delay : {1U, 2U, 4U, 8U, 16U, 32U, 32U, 32U, 32U})
    {
        assert(!ports[0].enabled && !ports[0].pending);
        for (unsigned i = 1; i < delay; ++i)
        {
            mc02_fdcan_poll_retry();
            assert(!ports[0].pending);
        }
        mc02_fdcan_poll_retry();
        mc02_fdcan_poll_retry();
        assert(ports[0].pending && !ports[1].pending && !ports[2].pending);
        service(hfdcan1, false);
    }
    assert(first == std::vector<uint32_t>{0x10} && ports[0].enabled && rx_a.empty());

    for (unsigned i = 0; i < 16; ++i)
        rx_a.push_back({0x40U + i, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8, 0, 0});
    ports[0].append = true;
    service(hfdcan1, true);
    assert(first.size() == 17 && rx_a.size() == 1 && !ports[0].enabled && !ports[0].pending);
    mc02_fdcan_poll_retry();
    assert(ports[0].pending && !ports[1].pending && !ports[2].pending);
    service(hfdcan1, false);
    service(hfdcan1, true);
    assert(first.size() == 18 && first.back() == 0x50);
    for (unsigned i = 0; i < 16; ++i)
        assert(first[i + 1] == 0x40U + i);
    auto &port = ports[0];
    rx_a.push_back(valid);
    port.append_at_empty = true;
    service(hfdcan1, true);
    assert(first.size() == 19 && rx_a.size() == 1 && port.enabled && port.rf0n);
    mc02_fdcan_poll_retry();
    assert(!port.pending);
    service(hfdcan1, port.rf0n);
    assert(first.size() == 20 && first.back() == 0x70 && rx_a.empty() && !port.rf0n);

    rx_a.push_back(valid);
    port.failures = 1;
    service(hfdcan1, true);
    assert(!port.enabled);
    port.append_at_empty = true;
    mc02_fdcan_poll_retry();
    service(hfdcan1, false);
    assert(first.size() == 21 && rx_a.size() == 1 && port.enabled && port.rf0n);
    mc02_fdcan_poll_retry();
    assert(!port.pending);
    service(hfdcan1, port.rf0n);
    assert(first.size() == 22 && first.back() == 0x70 && rx_a.empty() && !port.rf0n);
    assert(second == std::vector<uint32_t>{0x10});
    const auto first_report = diagnostics(a_id);
    const auto second_report = diagnostics(b_id);
    assert(first_report.state == Fd::StartState::Ready && first_report.rx_read_errors == 10 &&
           first_report.fifo0_lost_events == 1 && first_report.bus_off_transitions == 1);
    assert(second_report.rx_read_errors == 0 && second_report.fifo0_lost_events == 0 &&
           second_report.bus_off_transitions == 0);
    auto &rx_b = ports[1].rx;
    rx_b.push_back({0x20000000U, FDCAN_EXTENDED_ID, FDCAN_DATA_FRAME, 0, 0, 0});
    rx_b.push_back({0x7FFU, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 0, 0, 0});
    service(hfdcan2, true);
    assert((second == std::vector<uint32_t>{0x10, 0x7FFU}));
    assert(shared_context.primary == 2 && shared_context.alternate == 2 &&
           other_context.primary == 2 && overflow.primary == 0 && late.primary == 0);

    std::puts("PASS: startup isolation, pending RF0N, rollback fault, diagnostics");
    std::puts("PASS: Classic CAN, safe DLC, recovery, 16-frame budget, empty-read RF0N races and port isolation");
    std::puts("PASS: frame boundaries, callback capacity, deduplication and startup freeze");
}
