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
    bool append_at_empty = false, rf0n = false;
    unsigned starts = 0, stops = 0, reads = 0, failures = 0;
};

static std::array<FakePort, 3> ports;
static bool irq = false, fail_notification = false, tx_fail = false;
static uint32_t mask = 0, free_slots = 1;
static FDCAN_TxHeaderTypeDef last_header{};
static uint8_t last_data[8]{};

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *filter)
{
    assert(filter->FilterIndex == 0 && filter->FilterConfig == FDCAN_FILTER_TO_RXFIFO0);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t standard, uint32_t extended,
                                             uint32_t remote_std, uint32_t remote_ext)
{
    assert(standard == FDCAN_ACCEPT_IN_RX_FIFO0 && extended == standard);
    assert(remote_std == FDCAN_REJECT_REMOTE && remote_ext == remote_std);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *handle)
{
    ++ports[handle->index].starts;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *handle)
{
    ++ports[handle->index].stops;
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *handle, uint32_t event, uint32_t)
{
    assert(event == FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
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
void __set_PRIMASK(uint32_t state) { mask = state; }

void NVIC_SetPendingIRQ(IRQn_Type vector)
{
    auto &port = ports[vector];
    assert(!irq && mask == 1 && !port.pending);
    port.pending = true;
}

static void service(FDCAN_HandleTypeDef &handle, bool hardware)
{
    auto &port = ports[handle.index];
    if (!port.pending && !(hardware && port.enabled))
        return;
    port.pending = false;
    irq = true;
    if (hardware && port.enabled)
    {
        port.rf0n = false; // The real HAL clears RF0N before invoking the callback.
        HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
    mc02_fdcan_software_irq(&handle);
    irq = false;
}

static void capture(void *context, const Can::Frame &frame)
{
    assert(irq && frame.dlc == 8 && frame.data[0] == 0x5A);
    static_cast<std::vector<uint32_t> *>(context)->push_back(frame.id);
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
    fail_notification = true;
    assert(!Fd::start_port(a_id) && ports[0].stops == 1 && !a.is_ready());
    fail_notification = false;
    assert(Fd::start_port(a_id) && Fd::start_port(a_id) && ports[0].starts == 2);
    assert(Fd::start_port(b_id) && ports[2].starts == 0);

    Can::Frame frame;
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

    auto &rx_a = ports[0].rx;
    const FDCAN_RxHeaderTypeDef valid{0x10, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 8, 0, 0};
    rx_a.push_back({0x21, FDCAN_STANDARD_ID, FDCAN_DATA_FRAME, 15, 0, 0});
    rx_a.push_back(valid);
    ports[1].rx.push_back(valid);
    ports[0].failures = 9;
    service(hfdcan1, true);
    service(hfdcan2, true);
    assert(first.empty() && second == std::vector<uint32_t>{0x10});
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
    std::puts("PASS: Classic CAN, safe DLC, recovery, 16-frame budget, empty-read RF0N races and port isolation");
}
