#include "can_bus.hpp"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

namespace Bus = HAL::CAN;
namespace Classic = HAL::ClassicCan;
using Id = Bus::CanDeviceId;

CAN_HandleTypeDef hcan1{1, HAL_CAN_STATE_READY}, hcan2{2, HAL_CAN_STATE_READY};
static std::vector<unsigned> events;
static unsigned mask = 0, queued = 0, reads = 0;
static bool rx_ready = true;

HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, const CAN_FilterTypeDef *filter)
{
    assert(filter->FilterFIFOAssignment == h->number - 1 && filter->FilterBank == (h->number - 1) * 14U);
    events.push_back(h->number * 10);
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h)
{
    events.push_back(h->number * 10 + 1);
    h->state = HAL_CAN_STATE_LISTENING;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t flag)
{
    assert(flag == (h->number == 1 ? CAN_IT_RX_FIFO0_MSG_PENDING : CAN_IT_RX_FIFO1_MSG_PENDING));
    events.push_back(h->number * 10 + 2);
    return HAL_OK;
}
HAL_CAN_StateTypeDef HAL_CAN_GetState(CAN_HandleTypeDef *h) { return h->state; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *) { return 1; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, const CAN_TxHeaderTypeDef *header,
                                       uint8_t *data, uint32_t *mailbox)
{
    assert(h == &hcan1 && header->StdId == 0x42 && header->DLC == 1 && data[0] == 0x5A);
    assert(*mailbox == 0);
    *mailbox = 1;
    ++queued;
    return HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(CAN_HandleTypeDef *h, uint32_t fifo)
{
    assert(h == &hcan1 && fifo == CAN_FILTER_FIFO0);
    return rx_ready ? 1 : 0;
}
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *h, uint32_t fifo, CAN_RxHeaderTypeDef *header,
                                       uint8_t *data)
{
    assert(h == &hcan1 && fifo == CAN_FILTER_FIFO0 && rx_ready);
    *header = {0x42, 0, CAN_ID_STD, CAN_RTR_DATA, 1};
    data[0] = 0x5A;
    rx_ready = false;
    ++reads;
    return HAL_OK;
}
uint32_t __get_PRIMASK() { return mask; }
void __disable_irq() { mask = 1; }
void __set_PRIMASK(uint32_t value) { mask = value; }

static void on_classic(void *context, const Classic::Frame &frame)
{
    assert(frame.id == 0x42 && frame.dlc == 1 && frame.data[0] == 0x5A);
    static_cast<std::vector<unsigned> *>(context)->push_back(40);
}

static void on_legacy(const Bus::Frame &frame)
{
    assert(frame.id == 0x42 && frame.dlc == 1 && frame.data[0] == 0x5A);
    events.push_back(50);
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    const bool legacy_first = std::strcmp(argv[1], "legacy") == 0;
    Classic::ICanPort *first = nullptr;

    if (!legacy_first)
    {
        assert(Bus::find_classic_port(static_cast<Id>(255)) == nullptr && events.empty());
        assert(Bus::find_classic_port(Id::HAL_Can3) == nullptr && events.empty());
        first = Bus::find_classic_port(Id::HAL_Can1);
        auto *second = Bus::find_classic_port(Id::HAL_Can2);
        assert(first != nullptr && second != nullptr && first != second && events.empty());
        assert(!first->is_ready() && !second->is_ready());
        assert(first->send_classic({}) == Classic::TxResult::NotStarted && queued == 0);
        assert(first->register_classic_rx_callback(on_classic, &events) && mask == 0);
#ifndef CAN_REVIEW_BEFORE
        Bus::initialize_classic_bus();
        Bus::initialize_classic_bus();
        assert((events == std::vector<unsigned>{10, 11, 12, 20, 21, 22}));
#endif
    }

    auto &bus = Bus::get_can_bus_instance();
    assert((events == std::vector<unsigned>{10, 11, 12, 20, 21, 22}));
    assert(&Bus::get_can_bus_instance() == &bus);
    if (legacy_first)
    {
        first = Bus::find_classic_port(Id::HAL_Can1);
        assert(first->register_classic_rx_callback(on_classic, &events) && mask == 0);
#ifndef CAN_REVIEW_BEFORE
        Bus::initialize_classic_bus();
#endif
    }
    assert(first == &bus.get_can1() && first->is_ready() && bus.get_can2().is_ready());
    assert(Bus::find_classic_port(Id::HAL_Can3) == nullptr);

    bus.get_can1().register_rx_callback(on_legacy);
    Bus::Frame legacy{};
    legacy.id = 0x42;
    legacy.dlc = 1;
    legacy.data[0] = 0x5A;
    Classic::Frame frame{};
    frame.id = 0x42;
    frame.dlc = 1;
    frame.data[0] = 0x5A;
    assert(bus.get_can1().send(legacy) && first->send_classic(frame) == Classic::TxResult::Queued && queued == 2);
    assert(bus.get_can1().receive(legacy) && !bus.get_can1().receive(legacy) && reads == 1);
    assert((events == std::vector<unsigned>{10, 11, 12, 20, 21, 22, 40, 50}));
    std::puts(legacy_first ? "PASS: legacy initialization, send and receive" : "PASS: passive lookup, explicit initialization and shared callbacks");
}
