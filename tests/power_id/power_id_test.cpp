#include "../../shared/power_id/power_id_frame.hpp"
#include "../../shared/power_id/power_id_meter.hpp"
#include "../../shared/power_id/power_id_recorder.hpp"
#include "../../shared/power_id/power_id_ring.hpp"
#include "../../shared/power_id/power_id_scenario.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <vector>

using namespace Sentry::PowerId;

static void test_frame_encode_and_golden_file()
{
    static_assert(Frame<4>::kEncodedSize == 92U, "4-motor frame must be 92 bytes");
    static_assert(Frame<1>::kEncodedSize == 56U, "1-motor frame must be 56 bytes");

    Frame<4> f{};
    f.seq = 42U;
    f.tick_us = 123456U;
    f.meter_tick_us = 123000U;
    f.mode = static_cast<uint8_t>(CaptureMode::ManualGuided);
    f.scenario_id = static_cast<uint8_t>(ChassisScenario::S3_Linear0Deg);
    f.phase_id = 2U;
    f.repeat_idx = 1U;
    f.flags = FrameFlags::kRecording | FrameFlags::kChassisEnabled;
    f.power_source = static_cast<uint8_t>(PowerSource::ExternalUartMeter);
    f.power_valid = 1U;
    f.temp_max_c = 41U;
    f.dropped_total = 3U;
    f.buf_energy_j = 55U;
    f.ref_limit_w = 100U;
    f.v_bus_v = 24.5f;
    f.i_bus_a = 3.25f;
    f.p_meas_w = 79.625f;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        f.i_cmd_a[i] = 1.5f * static_cast<float>(i + 1U);
        f.i_fb_a[i] = 1.4f * static_cast<float>(i + 1U);
        f.w_rotor_radps[i] = -100.0f + 50.0f * static_cast<float>(i);
    }

    uint8_t buf[Frame<4>::kEncodedSize]{};
    assert(encode_frame(f, buf, sizeof(buf) - 1U) == 0U);
    const size_t n = encode_frame(f, buf, sizeof(buf));
    assert(n == Frame<4>::kEncodedSize);
    assert(buf[0] == kSyncByte0 && buf[1] == kSyncByte1);
    assert(buf[2] == kProtocolVersion && buf[3] == 4U);

    const uint16_t crc_calc = crc16_ccitt(buf, n - 2U);
    const uint16_t crc_wire = detail::read_u16_le(buf + n - 2U);
    assert(crc_calc == crc_wire);

    // Dump golden frame so Python decoder test verifies exact cross-language compatibility.
    std::ofstream ofs("golden_frame_4m.bin", std::ios::binary);
    assert(ofs.is_open());
    ofs.write(reinterpret_cast<const char *>(buf), static_cast<std::streamsize>(n));
    ofs.close();
}

static void test_spsc_ring()
{
    SpscRing<uint32_t, 4U> ring{};
    assert(ring.empty());
    assert(ring.push(10U));
    assert(ring.push(20U));
    assert(ring.push(30U));
    assert(ring.push(40U));
    assert(!ring.push(50U));
    assert(ring.dropped() == 1U);

    uint32_t v = 0U;
    assert(ring.peek(v) && v == 10U);
    assert(ring.pop(v) && v == 10U);
    assert(ring.push(50U));
    assert(ring.pop(v) && v == 20U);
    assert(ring.pop(v) && v == 30U);
    assert(ring.pop(v) && v == 40U);
    assert(ring.pop(v) && v == 50U);
    assert(ring.empty());
}

static void test_meter_parsers()
{
    AsciiPowerMeterParser ascii{};
    const char *s1 = "24.0,2.5,60.25\r\n";
    assert(ascii.feed(reinterpret_cast<const uint8_t *>(s1), std::strlen(s1), 1000U) == 1U);
    assert(ascii.latest().valid);
    assert(std::fabs(ascii.latest().v_bus_v - 24.0f) < 1e-4f);
    assert(std::fabs(ascii.latest().i_bus_a - 2.5f) < 1e-4f);
    assert(std::fabs(ascii.latest().p_meas_w - 60.25f) < 1e-4f);

    const char *s2 = "bad,line\n25.0,-2.0\n";
    assert(ascii.feed(reinterpret_cast<const uint8_t *>(s2), std::strlen(s2), 2000U) == 1U);
    assert(ascii.error_count() == 1U);
    assert(std::fabs(ascii.latest().p_meas_w - (-50.0f)) < 1e-4f);

    BinaryPowerMeterParser bin{};
    uint8_t pkt[BinaryPowerMeterParser::kFrameSize]{};
    pkt[0] = BinaryPowerMeterParser::kHead0;
    pkt[1] = BinaryPowerMeterParser::kHead1;
    detail::write_u32_le(pkt + 2U, 77U);
    detail::write_f32_le(pkt + 6U, 23.8f);
    detail::write_f32_le(pkt + 10U, 4.0f);
    detail::write_f32_le(pkt + 14U, 95.2f);
    detail::write_u16_le(pkt + 18U, crc16_ccitt(pkt, 18U));

    // Leading junk byte + valid packet
    uint8_t noise = 0xAAU;
    assert(!bin.feed_byte(noise, 500U));
    assert(bin.feed(pkt, sizeof(pkt), 3000U) == 1U);
    assert(bin.latest().valid && std::fabs(bin.latest().p_meas_w - 95.2f) < 1e-4f);

    // Corrupted CRC rejected
    pkt[10] ^= 0xFFU;
    assert(bin.feed(pkt, sizeof(pkt), 4000U) == 0U);
    assert(bin.error_count() == 1U);

    // Raw 12-byte 3-float meter protocol (no header, no CRC, IDLE framed)
    RawFloat3PowerMeterParser raw3{};
    uint8_t raw12[RawFloat3PowerMeterParser::kPacketSize]{};
    detail::write_f32_le(raw12 + 0U, 24.75f);
    detail::write_f32_le(raw12 + 4U, 3.5f);
    detail::write_f32_le(raw12 + 8U, 86.625f);
    assert(raw3.parse_packet(raw12, sizeof(raw12), 5000U));
    assert(raw3.latest().valid);
    assert(std::fabs(raw3.latest().v_bus_v - 24.75f) < 1e-4f);
    assert(std::fabs(raw3.latest().i_bus_a - 3.5f) < 1e-4f);
    assert(std::fabs(raw3.latest().p_meas_w - 86.625f) < 1e-4f);
    assert(raw3.latest().seq == 1U);

    // Wrong length, NaN, and out-of-bounds rejected without clobbering previous valid sample
    assert(!raw3.parse_packet(raw12, 11U, 6000U));
    assert(!raw3.parse_packet(raw12, 13U, 6000U));
    uint8_t bad_nan[RawFloat3PowerMeterParser::kPacketSize]{};
    std::memcpy(bad_nan, raw12, sizeof(raw12));
    detail::write_u32_le(bad_nan + 8U, 0x7FC00000U); // quiet NaN
    assert(!raw3.parse_packet(bad_nan, sizeof(bad_nan), 7000U));
    uint8_t bad_range[RawFloat3PowerMeterParser::kPacketSize]{};
    std::memcpy(bad_range, raw12, sizeof(raw12));
    detail::write_f32_le(bad_range + 8U, 9999.0f);
    assert(!raw3.parse_packet(bad_range, sizeof(bad_range), 8000U));
    assert(raw3.error_count() == 4U);
    assert(raw3.latest().seq == 1U);
    assert(std::fabs(raw3.latest().p_meas_w - 86.625f) < 1e-4f);
}

struct MockSink
{
    bool busy{false};
    std::vector<uint8_t> bytes{};
    static size_t write(const uint8_t *data, size_t len, void *ctx)
    {
        auto *self = static_cast<MockSink *>(ctx);
        if (self->busy)
            return 0U;
        self->bytes.insert(self->bytes.end(), data, data + len);
        return len;
    }
};

static void test_recorder_busy_preserves_frames()
{
    PowerIdRecorder<4U, 8U, 256U> rec{};
    rec.set_divider(2U);
    Frame<4> f{};
    f.power_valid = 1U;
    assert(!rec.record(f)); // skipped by divider
    assert(rec.record(f));  // seq 0
    assert(!rec.record(f));
    assert(rec.record(f));  // seq 1

    MockSink sink{};
    sink.busy = true;
    assert(rec.flush(MockSink::write, &sink) == 0U);
    assert(rec.stats().tx_busy == 1U);
    assert(rec.stats().pending_frames == 2U);

    sink.busy = false;
    assert(rec.flush(MockSink::write, &sink) == 2U);
    assert(sink.bytes.size() == 2U * Frame<4>::kEncodedSize);
    assert(rec.stats().sent_frames == 2U);
    assert(rec.stats().pending_frames == 0U);
}

static void test_scenario_player_both_modes()
{
    ScenarioPlayer<4U> player{};
    player.set_safety({5.0f, 500.0f, 45.0f, 65U});

    // ManualGuided never injects automatic commands.
    player.enter_manual_guided(ChassisScenario::S3_Linear0Deg, false);
    float w[4]{100.0f, 100.0f, 100.0f, 100.0f};
    auto out = player.update(1U, w, 40U, true);
    assert(out.mode == CaptureMode::ManualGuided);
    assert(!out.active && !out.recording && !out.safety_abort);
    for (float i : out.target_current_a)
        assert(i == 0.0f);

    player.set_recording(true);
    out = player.update(1U, w, 40U, true);
    assert(out.recording && out.repeat_idx == 1U);
    player.advance_phase();
    out = player.update(1U, w, 40U, true);
    assert(out.phase_id == 1U);

    // Thermal abort stops recording.
    out = player.update(1U, w, 66U, true);
    assert(out.safety_abort && !out.recording);

    // AutoCurrentSweep clamps current, runs deterministically, and aborts on overspeed.
    static constexpr BenchStage stages[] = {
        {0U, WaveKind::Hold, 10U, 8.0f, 8.0f, 0.0f, 0.0f, 2},
        {1U, WaveKind::Rest, 10U, 0.0f, 0.0f, 0.0f, 0.0f, -1},
    };
    assert(player.start_bench_sweep(stages, 2U, 1U, 1U));
    out = player.update(5U, w, 35U, true);
    assert(out.active && out.recording);
    assert(out.target_current_a[0] == 0.0f && out.target_current_a[1] == 0.0f);
    assert(std::fabs(out.target_current_a[2] - 5.0f) < 1e-4f); // clamped by max_current_a=5
    assert(out.target_current_a[3] == 0.0f);

    out = player.update(6U, w, 35U, true); // evaluates stage 0 at t=5ms, then advances into stage 1 (t=1ms)
    assert(out.active && out.phase_id == 0U);
    out = player.update(5U, w, 35U, true); // evaluates stage 1 (Rest) at t=1ms
    assert(!out.active && out.phase_id == 1U);
    out = player.update(10U, w, 35U, true); // evaluates stage 1 (Rest) at t=6ms, then finishes
    assert(!out.active);
    out = player.update(1U, w, 35U, true); // reports finished state
    assert(out.finished && !out.recording);

    // Remote disable aborts immediately.
    assert(player.start_bench_sweep(stages, 2U, 1U, 1U));
    out = player.update(1U, w, 35U, false);
    assert(out.safety_abort && !out.active);

    // Overspeed aborts immediately.
    assert(player.start_bench_sweep(stages, 2U, 1U, 1U));
    w[1] = 550.0f;
    out = player.update(1U, w, 35U, true);
    assert(out.safety_abort && !out.active);

    // max_current_a <= 0 disables extra software current clamp.
    player.set_safety({0.0f, 500.0f, 45.0f, 65U});
    w[1] = 100.0f;
    assert(player.start_bench_sweep(stages, 2U, 1U, 1U));
    out = player.update(1U, w, 35U, true);
    assert(out.active && std::fabs(out.target_current_a[2] - 8.0f) < 1e-4f);
}

static void test_auto_speed_sweep_profile()
{
    ScenarioPlayer<4U> player{};
    player.set_safety({1.0f, 750.0f, 45.0f, 70U});

    const size_t count = sizeof(kDefaultBenchSpeedSweep) / sizeof(kDefaultBenchSpeedSweep[0]);
    assert(count == 21U);
    assert(player.start_bench_speed_sweep(kDefaultBenchSpeedSweep, count, 1U, 1U));

    float w_ok[4]{0.0f, 0.0f, 0.0f, 0.0f};
    bool seen_rest = false;
    bool seen_diff = false;
    bool seen_diag_a = false;
    bool seen_diag_b = false;
    bool finished = false;
    uint32_t total_ms = 0U;

    // Replay full 54.0 s profile in 10 ms ticks (5400 steps) + finish tick.
    for (uint32_t step = 0U; step < 5500U; ++step)
    {
        const auto out = player.update(10U, w_ok, 35U, true);
        assert(out.mode == CaptureMode::AutoSpeedSweep);
        assert(!out.safety_abort);
        for (float spd : out.target_speed_radps)
            assert(std::fabs(spd) <= 45.0f + 1e-5f);

        if (out.phase_id == 0U && !out.active)
            seen_rest = true;
        if (out.phase_id == 17U && out.active)
        {
            assert(out.target_speed_radps[0] > 0.0f && out.target_speed_radps[1] < 0.0f);
            assert(out.target_speed_radps[2] < 0.0f && out.target_speed_radps[3] > 0.0f);
            seen_diff = true;
        }
        if (out.phase_id == 18U && out.active)
        {
            assert(out.target_speed_radps[0] > 0.0f && out.target_speed_radps[3] < 0.0f);
            assert(out.target_speed_radps[1] == 0.0f && out.target_speed_radps[2] == 0.0f);
            seen_diag_a = true;
        }
        if (out.phase_id == 19U && out.active)
        {
            assert(out.target_speed_radps[1] > 0.0f && out.target_speed_radps[2] < 0.0f);
            assert(out.target_speed_radps[0] == 0.0f && out.target_speed_radps[3] == 0.0f);
            seen_diag_b = true;
        }
        if (out.finished)
        {
            finished = true;
            break;
        }
        total_ms += 10U;
    }

    assert(seen_rest && seen_diff && seen_diag_a && seen_diag_b && finished);
    assert(total_ms == 54000U);

    // Remote disable aborts speed sweep immediately.
    assert(player.start_bench_speed_sweep(kDefaultBenchSpeedSweep, count, 1U, 1U));
    auto aborted = player.update(1U, w_ok, 35U, false);
    assert(aborted.safety_abort && !aborted.active);
    for (float spd : aborted.target_speed_radps)
        assert(spd == 0.0f);
}

int main()
{
    test_frame_encode_and_golden_file();
    test_spsc_ring();
    test_meter_parsers();
    test_recorder_busy_preserves_frames();
    test_scenario_player_both_modes();
    test_auto_speed_sweep_profile();
    std::printf("All C++ PowerId unit tests PASSED.\n");
    return 0;
}
