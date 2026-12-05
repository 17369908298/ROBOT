#include "host_control.hpp"
#include "communication/boards_communication.hpp"
#include "HAL/UART/uart_hal.hpp"
#ifdef SENTRY_CHASSIS
#include "RtosTask/robot_config.hpp"
#else
#include "communication/host_communication.hpp"
#endif
#include <algorithm>
#include <fstream>
#include <iomanip>
#include <map>
#include <vector>

namespace
{
using namespace HostControl;
using namespace Communication;
using Bytes = std::vector<std::uint8_t>;
std::map<std::string, Bytes> frames;

#ifdef SENTRY_CHASSIS
constexpr char outgoing[] = "chassis-tx";
constexpr char incoming[] = "to-chassis-";
constexpr std::uint32_t wire_ms = 4;
constexpr auto expiry_ms = chassis_cfg::chassis.timeouts.host_request_ms;
#else
constexpr char outgoing[] = "gimbal-tx";
constexpr char incoming[] = "to-gimbal-";
constexpr std::uint32_t wire_ms = 6;
constexpr std::uint32_t expiry_ms = 100;
unsigned invalidated_sessions{};
#endif

class FixtureUart final : public HAL::UART::IUartDevice
{
public:
    void init() override {}
    void start() override {}
    bool transmit(const HAL::UART::Data &) override { return false; }
    bool receive(HAL::UART::Data &) override { return false; }
    bool transmit_byte(std::uint8_t) override { return false; }
    bool receive_byte(std::uint8_t &) override { return false; }
    bool receive_dma(HAL::UART::Data &) override { return false; }
    void register_rx_callback(HAL::UART::RemoteDataCallback) override {}
    void trigger_rx_callbacks(const HAL::UART::Data &) override {}
    void clear_ore_error(HAL::UART::Data &) override {}
    UART_HandleTypeDef *get_handle() const override { return &handle; }
    bool receive_dma_idle(HAL::UART::Data &data) override
    {
        ring = data;
        position = 0;
        dma.remaining = ring.size;
        return true;
    }
    bool transmit_dma(const HAL::UART::Data &data) override
    {
        expect(data.size > 0 && data.buffer[data.size - 1] == 0, "frame delimiter absent");
        if (!sent_first)
        {
            const auto &wire = frames.at(outgoing);
            expect(data.size == wire.size() && std::equal(wire.begin(), wire.end(), data.buffer),
                   "first production TX differs from fixed full wire vector");
            std::cout << outgoing << " matches fixed wire bytes (" << data.size << ")\n";
            sent_first = true;
        }
        return true;
    }

    void inject(const Bytes &frame, std::size_t first, std::size_t end)
    {
        expect(ring.size == 512 && ring.buffer, "production RX ring was not installed");
        for (std::size_t i = first; i < end; ++i)
        {
            ring.buffer[position] = frame[i];
            position = (position + 1) % ring.size;
        }
        dma.remaining = static_cast<std::uint16_t>(ring.size - position);
        expect(BoardRxEventFromISR(&handle), "production ISR rejected fixture UART");
    }

private:
    mutable DMA_HandleTypeDef dma{};
    mutable UART_HandleTypeDef handle{&dma, HAL_UART_STATE_READY};
    HAL::UART::Data ring{};
    std::size_t position{};
    bool sent_first{};
};

FixtureUart uart;
unsigned phase{};
struct Finished {};

const Bytes &frame(const char *role) { return frames.at(std::string(incoming) + role); }

std::uint32_t observed(bool first)
{
#ifdef SENTRY_CHASSIS
    const auto host = sentry_data.host.read();
    expect(host.vx_mps == (first ? 1.25f : 0.5f), "wrong imported host velocity");
    const auto heading = sentry_data.heading.read();
    const auto joint = sentry_data.yaw_joint.read();
    expect(heading.yaw_rad == 0.5f && heading.timestamp == host.timestamp &&
           joint.yaw_angle_rad == 0.75f && joint.timestamp == host.timestamp, "wrong imported heading or joint");
    expect(sentry_data.remote.read().s1 == 2 && sentry_data.remote.read().s2 == 1,
           "production DT7 import failed");
    return host.timestamp;
#else
    const auto task = sentry_data.match_task.read();
    expect(task.valid && task.state == (first ? Sentry::TaskState::ROUTINE : Sentry::TaskState::HOME),
           "wrong imported task");
    const auto odom = sentry_data.odometry.read();
    const auto radar = sentry_data.radar.read();
    const auto referee = sentry_data.referee.read();
    expect(odom.x_m == 1.5f && odom.timestamp == task.timestamp && radar.timestamp == task.timestamp &&
           referee.status.chassis_power_limit == 60 && referee.timestamp == task.timestamp,
           "wrong imported odometry, radar or referee sample");
    return task.timestamp;
#endif
}

void check_cleared()
{
#ifdef SENTRY_CHASSIS
    expect(sentry_data.host.read().timestamp == 0 && sentry_data.remote.read().timestamp == 0 &&
           sentry_data.heading.read().timestamp == 0 && sentry_data.yaw_joint.read().timestamp == 0,
           "new peer did not clear chassis imports");
#else
    expect(sentry_data.match_task.read().timestamp == 0 && sentry_data.odometry.read().timestamp == 0 &&
           sentry_data.radar.read().timestamp == 0 && sentry_data.referee.read().timestamp == 0 &&
           invalidated_sessions == 1, "new peer did not clear gimbal imports and signal host invalidation");
#endif
}

void inject_next(const Bytes &wire, std::uint32_t received)
{
    now = received;
    uart.inject(wire, 0, wire.size());
}

bool sample_fresh(std::uint32_t timestamp)
{
#ifdef SENTRY_CHASSIS
    expect(sentry_data.host.read().timestamp == timestamp, "wrong host sample at freshness check");
    return sentry_data.host.read().is_online(expiry_ms);
#else
    return Sentry::Time::fresh(timestamp, expiry_ms);
#endif
}
}

#ifdef SENTRY_GIMBAL
void Communication::HostInvalidateSession() { ++invalidated_sessions; }
#endif

TaskHandle_t xTaskGetCurrentTaskHandle() { return &uart; }

std::uint32_t ulTaskNotifyTake(BaseType_t, TickType_t)
{
    const auto first_tick = 1016U - 10U - wire_ms;
    const auto updated_tick = 1056U - 4U - wire_ms;
    const auto &first = frame("first");
    switch (phase++)
    {
    case 0:
        now = 1008;
        uart.inject(first, 0, first.size() / 2);
        break;
    case 1:
        expect(board_link_stats.rx_frames == 0, "unterminated partial frame imported");
        now = 1016;
        uart.inject(first, first.size() / 2, first.size());
        break;
    case 2:
        expect(board_link_stats.rx_frames == 1 && observed(true) == first_tick, "first sample arrival age");
        inject_next(frame("duplicate-source"), 1024);
        break;
    case 3:
        expect(board_link_stats.rx_frames == 2 && observed(true) == first_tick, "duplicate source refreshed data");
        inject_next(frame("duplicate-sequence"), 1032);
        break;
    case 4:
        expect(board_link_stats.rx_old_frames == 1 && observed(true) == first_tick, "duplicate sequence accepted");
        inject_next(frame("bad-crc"), 1040);
        break;
    case 5:
        expect(board_link_stats.rx_crc_errors == 1 && observed(true) == first_tick, "bad CRC imported");
        inject_next(frames.at(outgoing), 1048);
        break;
    case 6:
        expect(board_link_stats.rx_framing_errors == 1 && observed(true) == first_tick, "wrong direction imported");
        inject_next(frame("fresh"), 1056);
        break;
    case 7:
        expect(board_link_stats.rx_frames == 3 && observed(false) == updated_tick, "new source age");
        now = updated_tick + expiry_ms - 1;
        break;
    case 8:
        expect(sample_fresh(observed(false)), "sample expired before consumer threshold");
        ++now;
        break;
    case 9:
        expect(!sample_fresh(observed(false)), "sample remained usable at consumer threshold");
        inject_next(frame("restart"), now + 8);
        break;
    case 10:
        expect(board_link_stats.peer_restarts == 1 && board_link_stats.rx_frames == 4, "peer restart accounting");
        check_cleared();
        throw Finished{};
    default:
        expect(false, "unexpected BoardRun iterations");
    }
    std::cout << "checkpoint=" << phase << " rx=" << board_link_stats.rx_frames
              << " old=" << board_link_stats.rx_old_frames << " crc=" << board_link_stats.rx_crc_errors
              << " framing=" << board_link_stats.rx_framing_errors << " clock=" << now << '\n';
    return 1;
}

int main(int argc, char **argv)
{
    expect(argc == 2, "fixed vector filename required");
    std::ifstream input(argv[1]);
    expect(input.good(), "fixed vector file not found");
    for (std::string key, hex; input >> key >> hex;)
    {
        expect(hex.size() % 2 == 0, "invalid fixed byte count");
        for (std::size_t i = 0; i < hex.size(); i += 2)
            frames[key].push_back(static_cast<std::uint8_t>(std::stoul(hex.substr(i, 2), nullptr, 16)));
    }
#ifdef SENTRY_CHASSIS
    sentry_data.match_task.publish({Sentry::TaskState::ROUTINE, 1, 0, 990});
    App::Chassis::ChassisOdometry odometry{};
    odometry.x_m = 1.5f;
    odometry.timestamp = 990;
    sentry_data.odometry.publish(odometry);
    Sentry::RefereeRadarTarget radar{};
    radar.timestamp = 990;
    sentry_data.radar.publish(radar);
    Sentry::RefereeData referee;
    referee.status.chassis_power_limit = 60;
    referee.timestamp = 990;
    sentry_data.referee.publish(referee);
#else
    const std::uint8_t dt7[18]{0x00, 0x04, 0x20, 0x00, 0x01, 0x98};
    BoardStoreRemote(dt7, 990);
    sentry_data.heading.publish({0.5f, 990});
    sentry_data.yaw_joint.publish({0.75f, 990});
    sentry_data.host.publish({1.25f, -0.5f, 0.25f, 990, 123});
#endif
    now = 1000;
    try
    {
        BoardRun(uart);
    }
    catch (const Finished &)
    {
        expect(phase == 11 && mask == 0, "production task did not finish at scripted boundary");
    }
    expect(phase == 11, "production task returned unexpectedly");
    std::cout << "PASS " << outgoing << " production transmit, DMA import, freshness and peer restart\n";
}
