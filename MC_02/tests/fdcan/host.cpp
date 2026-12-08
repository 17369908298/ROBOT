#include "can.h"
#include <intrin.h>
#define __builtin_bswap16 _byteswap_ushort
#include "user/core/BSP/Motor/DM/DmMotor.hpp"
#include "user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "user/core/BSP/Motor/LK/Lk_motor.hpp"
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>

using Bus = HAL::CAN::CanDeviceId;
using Frame = HAL::CAN::Frame;
#ifndef BASELINE
#include "user/fdcan_rx.h"
using Port = HAL::FDCAN::FdcanDeviceId;
#endif

struct Packet
{
    unsigned port;
    uint32_t id;
    unsigned dlc;
    std::array<uint8_t, 64> data{};
    bool extended = false;
    bool remote = false;
    bool fd = false;
};

static std::deque<Packet> rx[4];
static std::vector<Packet> tx;
static unsigned starts[4]{}, notifications[4]{}, stops[4]{}, reads = 0;
static bool queue_busy, fail_notification, append_after_read;
static unsigned read_failures[4]{}, irq_posts[4]{};
static bool notification_enabled[4]{}, irq_pending[4]{}, in_irq = false;
static bool expect_irq_callbacks = false;
static uint32_t primask = 0;

uint32_t __get_PRIMASK() { return primask; }
void __disable_irq() { primask = 1; }
void __set_PRIMASK(uint32_t value) { primask = value; }
void test_set_fifo0_notification(FDCAN_HandleTypeDef *handle, bool enabled)
{
    assert(in_irq);
    notification_enabled[handle->number] = enabled;
}
void NVIC_SetPendingIRQ(IRQn_Type irq)
{
    assert(!in_irq && primask == 1);
    const auto port = (irq == FDCAN1_IT0_IRQn) ? 1U : (irq == FDCAN2_IT0_IRQn ? 2U : 3U);
    assert(!irq_pending[port]);
    irq_pending[port] = true;
    ++irq_posts[port];
}
static uint32_t tick = 42;
static unsigned sample_callbacks, extra_callbacks, last_length;
static bool last_remote, last_extended;
static uint32_t last_id;
static Frame last_frame;
static std::vector<uint32_t> callback_ids;

FDCAN_HandleTypeDef hfdcan1{{1, 16}, 1}, hfdcan2{{1, 16}, 2}, hfdcan3{{1, 16}, 3};
CAN_HandleTypeDef hcan1{1}, hcan2{2};

extern "C" uint32_t HAL_GetTick() { return tick; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *) { return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t) { return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, const CAN_FilterTypeDef *) { return HAL_OK; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *) { return 1; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *head, uint8_t *data, uint32_t *)
{
    const bool extended = head->IDE == CAN_ID_EXT;
    Packet packet{h->number, extended ? head->ExtId : head->StdId, head->DLC};
    std::memcpy(packet.data.data(), data, packet.dlc);
    tx.push_back(packet);
    return HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t) { return unsigned(rx[h->number].size()); }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t, CAN_RxHeaderTypeDef *header, uint8_t *data)
{
    const Packet packet = rx[h->number].front();
    rx[h->number].pop_front();
    *header = {packet.id, 0, CAN_ID_STD, CAN_RTR_DATA, packet.dlc};
    std::memcpy(data, packet.data.data(), packet.dlc);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *, const FDCAN_FilterTypeDef *filter)
{
    assert(filter->FilterConfig == FDCAN_FILTER_TO_RXFIFO0 && filter->FilterIndex == 0 &&
           filter->FilterID1 == 0 && filter->FilterID2 == 0);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *, uint32_t non_match, uint32_t ext,
                                               uint32_t rtr, uint32_t rtr_ext)
{
    assert(non_match == FDCAN_ACCEPT_IN_RX_FIFO0 && ext == non_match &&
           rtr == FDCAN_REJECT_REMOTE && rtr_ext == rtr);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { ++starts[h->number]; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h) { ++stops[h->number]; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h, uint32_t event, uint32_t)
{
    assert(event == FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    ++notifications[h->number];
    if (fail_notification)
    {
        return HAL_ERROR;
    }
    notification_enabled[h->number] = true;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h, const FDCAN_TxHeaderTypeDef *head,
                                                const uint8_t *data)
{
    assert(head->MessageMarker == 0 && head->FDFormat == FDCAN_CLASSIC_CAN && head->BitRateSwitch == FDCAN_BRS_OFF);
    if (queue_busy)
    {
        return HAL_BUSY;
    }
    Packet packet{h->number, head->Identifier, head->DataLength};
    packet.extended = head->IdType == FDCAN_EXTENDED_ID;
    packet.remote = head->TxFrameType == FDCAN_REMOTE_FRAME;
    std::memcpy(packet.data.data(), data, packet.dlc);
    tx.push_back(packet);
    return HAL_OK;
}
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo)
{
    assert(fifo == FDCAN_RX_FIFO0);
    return unsigned(rx[h->number].size());
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t, FDCAN_RxHeaderTypeDef *header,
                                           uint8_t *data)
{
    ++reads;
    if (read_failures[h->number] != 0U)
    {
        --read_failures[h->number];
        return HAL_ERROR;
    }
    auto &fifo = rx[h->number];
    const Packet packet = fifo.front();
    fifo.pop_front();
    *header = {packet.id, packet.extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID,
               packet.remote ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME, packet.dlc,
               FDCAN_BRS_OFF, packet.fd ? 0x00200000U : FDCAN_CLASSIC_CAN};
    // Mirror this H7 HAL revision's raw-DLC payload write, including DLC 15 -> 64 bytes.
    constexpr unsigned bytes[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    std::memcpy(data, packet.data.data(), bytes[packet.dlc]);
    if (append_after_read)
    {
        fifo.push_back(Packet{h->number, 0x701, 0});
        append_after_read = false;
    }
    return HAL_OK;
}

static const uint8_t node[] = {1};
static const uint32_t node_out[] = {1};
static const uint8_t lk_nodes[] = {1, 2};
static const uint32_t lk_out[] = {1, 2};
static BSP::Motor::DM::J4310<1> dm(0, node, node_out, Bus::HAL_Can2);
static BSP::Motor::Dji::GM3508<1> dji(0x200, node, 0x200);
static BSP::Motor::LK::LK4005<2> lk(0x140, lk_nodes, lk_out);

static void on_frame(const Frame &frame)
{
    assert(!expect_irq_callbacks || in_irq);
    ++sample_callbacks;
    last_frame = frame;
    last_length = frame.dlc;
    last_id = frame.id;
    callback_ids.push_back(frame.id);
    last_remote = frame.is_remote_frame;
    last_extended = frame.is_extended_id;
    dm.Parse(frame);
    dji.Parse(frame);
    lk.Parse(frame);
}
static void on_extra(const Frame &) { ++extra_callbacks; }

#ifndef BASELINE
static void service_irq(FDCAN_HandleTypeDef &handle, bool new_message)
{
    assert(!in_irq && primask == 0U);
    const auto port = handle.number;
    const bool hardware = new_message && notification_enabled[port];
    if (!irq_pending[port] && !hardware)
    {
        return;
    }
    irq_pending[port] = false;
    in_irq = true;
    // HAL first clears RF0N and invokes its registered weak/strong callback.
    if (hardware)
    {
        HAL_FDCAN_RxFifo0Callback(&handle, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    }
    mc02_fdcan_rx_recover_irq(&handle);
    in_irq = false;
}
#endif

static void deliver(unsigned port, const Packet &packet)
{
    rx[port].push_back(packet);
#ifdef BASELINE
    Frame observed{};
    auto &bus = HAL::CAN::get_can_bus_instance();
    assert(bus.get_device(port == 1 ? Bus::HAL_Can1 : Bus::HAL_Can2).receive(observed));
#else
    service_irq(port == 1 ? hfdcan1 : hfdcan2, true);
#endif
}

static void compare_bsp()
{
    dm.ctrl_Velocity(1, 1.0F);
    dji.setCAN(-123, 1);
    dji.sendCAN();
    lk.ctrl_Torque(1, 1, -100);
    lk.ctrl_Torque(2, 2, 200);
    assert(tx.size() == 4);
    assert(tx[0].port == 2 && tx[0].id == 0x201 && tx[0].dlc == 8);
    assert(tx[1].port == 1 && tx[1].id == 0x200 && tx[1].dlc == 8);
    assert(tx[2].port == 2 && tx[2].id == 0x141 && tx[3].port == 1 && tx[3].id == 0x142);
    for (const auto &packet : tx)
    {
        std::printf("TX CAN%u %03X %u", packet.port, unsigned(packet.id), packet.dlc);
        for (unsigned i = 0; i < packet.dlc; ++i)
        {
            std::printf(" %02X", unsigned(packet.data[i]));
        }
        std::printf("\n");
    }

    deliver(2, {2, 0x001, 8, {0x11, 0x80, 0x00, 0x80, 0x08, 0x00, 24, 25}});
    deliver(1, {1, 0x201, 8, {0x04, 0x17, 0, 17, 0, 23, 45, 0}});
    deliver(2, {2, 0x141, 8, {0x9C, 31, 3, 0, 12, 0, 0x34, 0x12}});
    assert(sample_callbacks == 3);
    assert(dm.hasFeedback(1) && dji.hasFeedback(1) && lk.hasFeedback(1));
    assert(dm.getFeedbackTick(1) == 42 && dji.getFeedbackTick(1) == 42 && lk.getFeedbackTick(1) == 42);
    std::printf("RX ticks %u %u %u, angles %a %a %a\n", dm.getFeedbackTick(1), dji.getFeedbackTick(1),
                lk.getFeedbackTick(1), double(dm.getAngleDeg(1)), double(dji.getAngleDeg(1)),
                double(lk.getAngleDeg(1)));
}

#ifndef BASELINE
static void compatibility_edges()
{
    auto &bus = HAL::CAN::get_can_bus_instance();
    auto &dev = bus.get_can1();
    Frame frame{};
    frame.id = 0x800U;
    assert(!dev.send(frame));
    frame.is_extended_id = true;
    frame.id = 0x20000000U;
    assert(!dev.send(frame));
    frame.id = 0x1FFFFFFFU;
    frame.dlc = 9;
    assert(!dev.send(frame));
    frame.dlc = 8;
    frame.mailbox = 0x12345678;
    frame.is_remote_frame = true;
    queue_busy = true;
    assert(!dev.send(frame) && tx.size() == 4);
    queue_busy = false;
    assert(dev.send(frame) && tx.size() == 5 && tx.back().extended && tx.back().remote);
    assert(tx.back().id == 0x1FFFFFFFU && tx.back().dlc == 8);
    frame.id = 0x7FFU;
    frame.is_extended_id = false;
    frame.is_remote_frame = false;
    frame.dlc = 0;
    assert(dev.send(frame) && tx.size() == 6 && tx.back().dlc == 0);

    const unsigned before = sample_callbacks;
    rx[1].push_back({1, 0x700, 15, {}, false, false, true});
    rx[1].push_back({1, 0x700, 15}); // malformed Classic DLC asks the HAL for 64 bytes too
    rx[1].push_back({1, 0x800, 8});
    rx[1].push_back({1, 0x20000000U, 0, {}, true});
    rx[1].push_back({1, 0x1FFFFFFFU, 3, {0xA2, 0x06, 0x71, 0xEE}, true});
    HAL_FDCAN_RxFifo0Callback(nullptr, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    FDCAN_HandleTypeDef unknown{{1, 16}, 0};
    HAL_FDCAN_RxFifo0Callback(&unknown, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, 0);
    assert(sample_callbacks == before && rx[1].size() == 5);
    service_irq(hfdcan1, true);
    assert(rx[1].empty() && sample_callbacks == before + 1 && last_id == 0x1FFFFFFFU);
    assert(last_length == 3 && last_extended && !last_remote &&
           last_frame.data[0] == 0xA2 && last_frame.data[2] == 0x71 && last_frame.data[3] == 0);
    deliver(1, {1, 0x700, 5, {0xFF}, false, true});
    assert(last_remote && !last_extended && last_length == 5 && last_frame.data[0] == 0);

    const auto burst_begin = callback_ids.size();
    for (uint32_t i = 0; i < 16; ++i)
    {
        rx[1].push_back({1, 0x710U + i, 0});
    }
    append_after_read = true;
    const unsigned before_burst = reads;
    service_irq(hfdcan1, true);
    assert(reads == before_burst + 16 && rx[1].size() == 1 && last_id == 0x71FU);

    assert(!notification_enabled[1] && !irq_pending[1]);
    mc02_fdcan_rx_poll();
    mc02_fdcan_rx_poll(); // one pending IRQ, no duplicate posts while it waits
    assert(reads == before_burst + 16 && irq_pending[1] && irq_posts[1] == 1U);
    service_irq(hfdcan1, false); // no new frame is needed to finish the burst
    assert(reads == before_burst + 17 && rx[1].empty() && last_id == 0x701U);
    assert(callback_ids.size() == burst_begin + 17);
    for (uint32_t i = 0; i < 16; ++i)
    {
        assert(callback_ids[burst_begin + i] == 0x710U + i);
    }

    Mc02FdcanRxStats initial{}, result{}, other{}, dormant{};
    assert(mc02_fdcan_rx_get_stats(&hfdcan1, &initial));
    assert(initial.rejected == 4 && initial.deferred_drains_completed == 1);

    read_failures[1] = 1;
    rx[1].push_back({1, 0x702, 0});
    const unsigned before_error = sample_callbacks;
    service_irq(hfdcan1, true);
    assert(sample_callbacks == before_error && rx[1].size() == 1 && !notification_enabled[1]);
    deliver(2, {2, 0x705, 0});
    assert(sample_callbacks == before_error + 1 && last_id == 0x705U && notification_enabled[2]);
    mc02_fdcan_rx_poll();
    assert(irq_pending[1] && !irq_pending[2] && !irq_pending[3]);
    service_irq(hfdcan1, false);
    assert(sample_callbacks == before_error + 2 && last_id == 0x702U && rx[1].empty());
    assert(notification_enabled[1]);
    service_irq(hfdcan1, true); // latched hardware notification must not repeat dispatch
    assert(sample_callbacks == before_error + 2);
    assert(mc02_fdcan_rx_get_stats(&hfdcan1, &result));
    assert(result.read_errors == initial.read_errors + 1 &&
           result.deferred_drains_completed == initial.deferred_drains_completed + 1);
    assert(mc02_fdcan_rx_get_stats(&hfdcan2, &other) && other.read_errors == 0);

    const unsigned before_persistent = sample_callbacks;
    read_failures[1] = 8;
    rx[1].push_back({1, 0x703, 0});
    service_irq(hfdcan1, true);
    const unsigned prior_posts = irq_posts[1];
    const unsigned prior_reads = reads;
    for (unsigned delay : {1U, 2U, 4U, 8U, 16U, 32U, 32U, 32U})
    {
        assert(!notification_enabled[1] && !irq_pending[1]);
        service_irq(hfdcan1, true); // cannot bypass backoff while notification is masked
        for (unsigned i = 1; i < delay; ++i)
        {
            mc02_fdcan_rx_poll();
            assert(!irq_pending[1]);
        }
        mc02_fdcan_rx_poll();
        assert(irq_pending[1]);
        service_irq(hfdcan1, false);
    }
    assert(irq_posts[1] == prior_posts + 8 && reads == prior_reads + 8);
    assert(sample_callbacks == before_persistent + 1 && last_id == 0x703U && rx[1].empty());
    assert(mc02_fdcan_rx_get_stats(&hfdcan1, &result) && result.read_errors == initial.read_errors + 9);
    assert(!mc02_fdcan_rx_get_stats(&unknown, &dormant) && !mc02_fdcan_rx_get_stats(&hfdcan1, nullptr));
    assert(mc02_fdcan_rx_get_stats(&hfdcan3, &dormant) && dormant.accepted == 0 && dormant.read_errors == 0);
    assert(irq_posts[2] == 0 && irq_posts[3] == 0 && notification_enabled[1] && notification_enabled[2]);

    rx[1].push_back({1, 0x706, 1, {0x35}});
    const unsigned before_poll = sample_callbacks;
    expect_irq_callbacks = false;
    assert(dev.receive(frame) && frame.id == 0x706 && frame.data[0] == 0x35);
    assert(sample_callbacks == before_poll + 1 && !dev.receive(frame));
    assert(extra_callbacks == 0);
    rx[3].push_back({3, 7, 0});
    HAL_FDCAN_RxFifo0Callback(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
    assert(rx[3].size() == 1 && starts[3] == 0 && notifications[3] == 0);
    std::fprintf(stderr, "PASS transport: dormant/invalid routes, notification rollback, queue result, frame bounds, exact-once dispatch, ISR budget, no-new-frame recovery, capped retries and device isolation\n");
}
#endif

int main()
{
    auto &bus = HAL::CAN::get_can_bus_instance();
#ifndef BASELINE
    auto &raw = HAL::FDCAN::get_fdcan_bus_instance();
    const auto invalid_bus = static_cast<Bus>(0xFF);
    const auto invalid_port = static_cast<Port>(0xFF);
    Frame probe{};
    assert(!bus.has_device(Bus::HAL_Can1) && !bus.get_can1().start() && !bus.get_can1().send(probe));
    assert(!raw.has_device(invalid_port) && !raw.get_device(invalid_port).start());
    assert(!bus.get_device(invalid_bus).receive(probe) && !bus.get_device(invalid_bus).start());
    assert(!HAL::CAN::bind_fdcan(invalid_bus, Port::HAL_Fdcan1) && !HAL::CAN::bind_fdcan(Bus::HAL_Can1, invalid_port));
    assert(!starts[1] && !starts[2] && !starts[3] && !notifications[1] && !notifications[2]);
    assert(HAL::CAN::bind_fdcan(Bus::HAL_Can1, Port::HAL_Fdcan1));
    assert(HAL::CAN::bind_fdcan(Bus::HAL_Can1, Port::HAL_Fdcan1));
    assert(!HAL::CAN::bind_fdcan(Bus::HAL_Can2, Port::HAL_Fdcan1));
    assert(!HAL::CAN::bind_fdcan(Bus::HAL_Can1, Port::HAL_Fdcan2));
    assert(HAL::CAN::bind_fdcan(Bus::HAL_Can2, Port::HAL_Fdcan2));
    assert(!starts[1] && !starts[2] && !starts[3]);

    bus.get_can1().register_rx_callback(on_frame);
    bus.get_can1().register_rx_callback(on_frame); // compatibility layer suppresses duplicates
    bus.get_can2().register_rx_callback(on_frame);
    bus.get_can1().init();
    bus.get_can2().init();
    fail_notification = true;
    assert(!bus.get_can1().start() && stops[1] == 1 && !bus.get_can1().send(probe));
    fail_notification = false;
    assert(bus.get_can1().start() && bus.get_can1().start() && bus.get_can2().start());
    assert(starts[1] == 2 && starts[2] == 1 && starts[3] == 0);
    bus.get_can1().register_rx_callback(on_extra); // ignored at runtime
#else
    bus.get_can1().register_rx_callback(on_frame);
    bus.get_can2().register_rx_callback(on_frame);
#endif
#ifndef BASELINE
    expect_irq_callbacks = true;
#endif
    compare_bsp();
#ifndef BASELINE
    compatibility_edges();
#endif
}
