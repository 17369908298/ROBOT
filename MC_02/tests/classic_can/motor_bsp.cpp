#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>
#ifdef MOTOR_BSP_BEFORE
#include <intrin.h>
#define __builtin_bswap16 _byteswap_ushort
#endif
#include "user/core/BSP/Motor/DM/DmMotor.hpp"
#include "user/core/BSP/Motor/Dji/DjiMotor.hpp"
#include "user/core/BSP/Motor/LK/Lk_motor.hpp"

#ifdef MOTOR_BSP_BEFORE
namespace Can = HAL::CAN;
#else
namespace Can = HAL::ClassicCan;
#endif
struct Sent { unsigned port; Can::Frame frame; };
static std::vector<Sent> sent;

#ifdef MOTOR_BSP_BEFORE
extern "C" uint32_t HAL_GetTick() { return 42; }
class Capture final : public Can::ICanDevice
{
public:
    explicit Capture(unsigned port) : port_(port) {}
    void init() override {}
    void start() override {}
    bool send(const Can::Frame &frame) override
    {
        Can::Frame copy{};
        copy.id = frame.id;
        copy.dlc = frame.dlc;
        copy.is_extended_id = frame.is_extended_id;
        copy.is_remote_frame = frame.is_remote_frame;
        std::memcpy(copy.data, frame.data, sizeof(copy.data));
        sent.push_back({port_, copy});
        return true;
    }
    bool receive(Can::Frame &) override { return false; }
    CAN_HandleTypeDef *get_handle() const override { return nullptr; }
    void register_rx_callback(Can::RxCallback) override {}
    void trigger_rx_callbacks(const Can::Frame &) override {}
private:
    unsigned port_;
};
class CaptureBus final : public Can::ICanBus
{
public:
    Can::ICanDevice &get_device(Can::CanDeviceId id) override
    {
        assert(id == Can::CanDeviceId::HAL_Can1 || id == Can::CanDeviceId::HAL_Can2);
        return id == Can::CanDeviceId::HAL_Can1 ? one_ : two_;
    }
    bool has_device(Can::CanDeviceId id) const override { return id < Can::CanDeviceId::HAL_Can3; }
private:
    Capture one_{1}, two_{2};
};
Can::ICanBus &HAL::CAN::get_can_bus_instance()
{
    static CaptureBus bus;
    return bus;
}
#else
class Capture final : public Can::ICanPort
{
public:
    explicit Capture(unsigned port) : port_(port) {}
    Can::TxResult send_classic(const Can::Frame &frame) override
    {
        assert(Can::valid(frame));
        sent.push_back({port_, frame});
        return result;
    }
    bool is_ready() const override { return result != Can::TxResult::NotStarted; }
    bool register_classic_rx_callback(Can::RxCallback, void *) override { return false; }
    Can::TxResult result = Can::TxResult::Queued;
private:
    unsigned port_;
};
#endif

static Can::Frame feedback(uint32_t id, const uint8_t (&bytes)[8])
{
    Can::Frame frame{};
    frame.id = id;
    frame.dlc = 8;
    std::memcpy(frame.data, bytes, sizeof(bytes));
    return frame;
}

int main()
{
    using BSP::Motor::DM::J4310;
    using BSP::Motor::Dji::GM3508;
    using BSP::Motor::LK::LK4005;
    const uint8_t one[]{1};
    const uint32_t out[]{1};
#ifdef MOTOR_BSP_BEFORE
    J4310<1> dm(0, one, out, Can::CanDeviceId::HAL_Can2);
    GM3508<1> dji(0x200, one, 0x200, Can::CanDeviceId::HAL_Can1);
    const uint8_t lk_in[]{1, 2};
    const uint32_t lk_out[]{1, 2};
    LK4005<2> lk(0x140, lk_in, lk_out);
    dm.ctrl_AngleVelocity(1, -0.75F, 1.25F);
    dm.ctrl_Velocity(1, 1.0F);
    dji.setCAN(-123, 1);
    dji.sendCAN();
    lk.ctrl_Torque(1, 1, -100);
    lk.ctrl_Position(2, -2, 15);
#else
    Capture a(1), b(2);
    J4310<1> dm(0, one, out, &b);
    GM3508<1> dji(0x200, one, 0x200, &a);
    const BSP::Motor::LK::Route routes[]{{&b, 0x141, 0x141}, {&a, 0x142, 0x142}};
    LK4005<2> lk(routes);
    assert(dm.ctrl_AngleVelocity(1, -0.75F, 1.25F) == Can::TxResult::Queued);
    assert(dm.ctrl_Velocity(1, 1.0F) == Can::TxResult::Queued);
    dji.setCAN(-123, 1);
    assert(dji.sendCAN() == Can::TxResult::Queued);
    assert(lk.ctrl_Torque(1, -100) == Can::TxResult::Queued);
    assert(lk.ctrl_Position(2, -2, 15) == Can::TxResult::Queued);
#endif
    assert(sent.size() == 5);
    for (const auto &entry : sent)
    {
        const auto &frame = entry.frame;
        assert(frame.dlc == 8 && !frame.is_extended_id && !frame.is_remote_frame);
        std::printf("TX %u %03X", entry.port, unsigned(frame.id));
        for (uint8_t byte : frame.data)
            std::printf(" %02X", unsigned(byte));
        std::puts("");
    }

    const auto dm_frame = feedback(0x001, {0x11, 0x80, 0, 0x80, 8, 0, 24, 25});
    const auto dji_frame = feedback(0x201, {0x04, 0x17, 0xFF, 0xEF, 0xFF, 0xE9, 45, 0});
    const auto lk_frame = feedback(0x141, {0x9C, 31, 3, 0, 0xF4, 0xFF, 0x34, 0x12});
#ifdef MOTOR_BSP_BEFORE
    dm.Parse(dm_frame);
    dji.Parse(dji_frame);
    lk.Parse(lk_frame);
#else
    dm.Parse(a, dm_frame, 999);
    dji.Parse(b, dji_frame, 999);
    lk.Parse(a, lk_frame, 999);
    assert(!dm.hasFeedback(1) && !dji.hasFeedback(1) && !lk.hasFeedback(1));
    dm.Parse(b, dm_frame, 42);
    dji.Parse(a, dji_frame, 42);
    lk.Parse(b, lk_frame, 42);
#endif
    assert(dm.hasFeedback(1) && dji.hasFeedback(1) && lk.hasFeedback(1) && !lk.hasFeedback(2));
    assert(!dm.getIsenable() && !dji.getIsenable() && !lk.getIsenable());
    std::printf("RX %u %a %a %a | %u %a %a %a | %u %a %a %a\n", dm.getFeedbackTick(1),
                double(dm.getAngleDeg(1)), double(dm.getVelocityRpm(1)), double(dm.getTemperature(1)),
                dji.getFeedbackTick(1), double(dji.getAngleDeg(1)), double(dji.getVelocityRpm(1)), double(dji.getCurrent(1)),
                lk.getFeedbackTick(1), double(lk.getAngleDeg(1)), double(lk.getVelocityRpm(1)), double(lk.getCurrent(1)));
#ifndef MOTOR_BSP_BEFORE
    assert(lk.getOfflineStatus(42) == 2 && !dm.isConnectedAt(0, 42) && !dm.isConnectedAt(2, 42));
    assert(dm.getAngleDeg(0) == 0.0F && !dm.hasFeedback(0));
    assert(dm.isConnectedAt(1, 141) && !dm.isConnectedAt(1, 142));
    dm.Parse(b, dm_frame, UINT32_MAX - 50U);
    assert(dm.isConnectedAt(1, 48) && !dm.isConnectedAt(1, 49));
    auto invalid = dji_frame;
    invalid.id += 0x10000U;
    dji.Parse(a, invalid, 77);
    assert(dji.getFeedbackTick(1) == 42);

    const BSP::Motor::LK::Route split[]{{&a, 0x141, 0x311}, {&b, 0x141, 0x311}};
    LK4005<2> separate(split);
    separate.Parse(a, lk_frame, 0);
    assert(separate.hasFeedback(1) && separate.isConnectedAt(1, 0) && !separate.hasFeedback(2));
    separate.Parse(b, lk_frame, 12);
    auto reply = lk_frame;
    reply.data[0] = 0x88;
    separate.Parse(b, reply, 18);
    assert(separate.getFeedbackTick(2) == 12 && separate.getOfflineStatus(12) == 0);
    assert(separate.ctrl_Torque(2, 1) == Can::TxResult::Queued && sent.back().port == 2 &&
           sent.back().frame.id == 0x311);

    const BSP::Motor::LK::Route bad[]{{nullptr, 0x141, 0x141}, {&a, 0x141, 0x800}};
    LK4005<2> invalid_routes(bad);
    invalid_routes.Parse(a, lk_frame, 42);
    assert(!invalid_routes.hasFeedback(1) && !invalid_routes.hasFeedback(2));
    J4310<1> disconnected(0, one, out, nullptr);
    GM3508<1> invalid_dji(0x200, one, 0x800, &a);
    const uint32_t too_large[]{0xFFFFFFFFU};
    J4310<1> invalid_dm(0, one, too_large, &b);
    const auto before = sent.size();
    assert(invalid_routes.ctrl_Torque(1, 1) == Can::TxResult::NotStarted &&
           invalid_routes.ctrl_Torque(2, 1) == Can::TxResult::InvalidFrame);
    assert(invalid_dm.ctrl_AngleVelocity(1, 0.0F, 0.0F) == Can::TxResult::InvalidFrame);
    assert(disconnected.ctrl_Velocity(1, 1.0F) == Can::TxResult::NotStarted);
    assert(invalid_dji.sendCAN() == Can::TxResult::InvalidFrame);
    assert(dm.ctrl_Velocity(0, 1.0F) == Can::TxResult::InvalidFrame &&
           lk.ctrl_Position(3, 0, 0) == Can::TxResult::InvalidFrame && sent.size() == before);

    b.result = Can::TxResult::QueueFull;
    a.result = Can::TxResult::HardwareError;
    assert(dm.ctrl_Velocity(1, 1.0F) == b.result && dji.sendCAN() == a.result &&
           lk.ctrl_Torque(1, 1) == b.result);
    b.result = Can::TxResult::NotStarted;
    assert(lk.sendCAN(1) == b.result);
    std::fputs("PASS: injected routes, transmit results, invalid source/ID/slot and feedback time\n", stderr);
#endif
}
