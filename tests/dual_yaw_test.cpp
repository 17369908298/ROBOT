#include "../shared/dual_yaw.hpp"

#include <array>
#include <cassert>
#include <limits>

using namespace Sentry::DualYaw;

int main()
{
    struct Frame
    {
        std::uint32_t id{};
        std::uint8_t dlc{};
        std::array<std::uint8_t, 8> data{};
    };
    Frame small{};
    encode_small_frame(small, -16384);
    const std::array<std::uint8_t, 8> expected_small{0, 0, 0xC0, 0, 0, 0, 0, 0};
    assert(small.id == 0x1FE && small.dlc == 8 && small.data == expected_small);

    Frame base{};
    encode_mit_frame(base, 2U, 0xABCD, 0x983, 0x764, 0x591, 0xEDD);
    const std::array<std::uint8_t, 8> expected_base{0xAB, 0xCD, 0x98, 0x37, 0x64, 0x59, 0x1E, 0xDD};
    assert(base.id == 2 && base.dlc == 8 && base.data == expected_base);
    assert(base_nominal_nm(0) == -12.0f && base_nominal_nm(4095) == 12.0f);

    constexpr auto wrap = std::numeric_limits<std::uint32_t>::max();
    auto previous = record_submission({}, wrap - 1U, 7U, -2000, true, true);
    auto current = record_submission(previous, 1U, 7U, -2000, true, true);
    assert(current.impulse_raw_ms == wrap - 5999U && recent(current, 3U, 7U));
    assert(!recent(current, 7U, 7U) && !recent(current, 3U, 8U));
    auto failed = record_submission(current, 4U, 7U, -2000, false, true);
    assert(failed.discontinuities == current.discontinuities + 1U);
    assert(!recent(failed, 4U, 7U) && failed.impulse_raw_ms == current.impulse_raw_ms);
    auto recovered = record_submission(failed, 7U, 7U, -2000, true, true);
    assert(recovered.discontinuities == failed.discontinuities + 1U);
    assert(recovered.impulse_raw_ms == failed.impulse_raw_ms);
    auto disabled = record_submission(recovered, 10U, 7U, 0, true, false);
    assert(!recent(disabled, 10U, 7U));

    struct Bus
    {
        Frame sent{};
        bool accepted = true;
        unsigned attempts = 0;
        bool send(const Frame &frame)
        {
            sent = frame;
            ++attempts;
            return accepted;
        }
    } bus;
    std::uint32_t now = 100U;
    auto clock = [&now] { return now; };
    auto submitted = submit_small<Frame>(bus, clock, {}, true, -16384, 10U, now);
    assert(submitted.accepted && submitted.enabled && bus.sent.data == expected_small);
    assert(submitted.source_ms == 100U);
    now = 103U;
    bus.accepted = false;
    auto lost = submit_small<Frame>(bus, clock, submitted, true, -16384, 10U, 102U);
    assert(!lost.accepted && !recent(lost, now, 10U) && bus.attempts == 2U);
    now = 150U;
    bus.accepted = true;
    const auto old = submit_small<Frame>(bus, clock, lost, true, -16384, 10U, 102U);
    const std::array<std::uint8_t, 8> neutral{};
    assert(old.accepted && !old.enabled && old.raw == 0 && bus.sent.data == neutral);
    now = 1U;
    const auto wrapped = submit_small<Frame>(bus, clock, {}, true, -16384, 11U, wrap - 1U);
    assert(wrapped.enabled && recent(wrapped, now, 11U) && !recent(wrapped, now, 10U));

    struct Limits
    {
        float P_MIN = -3.14159265f, P_MAX = 3.14159265f;
        float V_MIN = -30.0f, V_MAX = 30.0f;
        float KP_MIN = 0.0f, KP_MAX = 500.0f;
        float KD_MIN = 0.0f, KD_MAX = 5.0f;
        float T_MIN = -12.0f, T_MAX = 12.0f;
    } limits;
    const auto encoder = [](float value, float min, float max, int bits)
    {
        return int((std::clamp(value, min, max) - min) * float((1 << bits) - 1) / (max - min));
    };
    auto dm = submit_base<Frame>(bus, 2U, limits, encoder, 0.0f, 0.0f, 0.0f, 0.0f, -12.5f);
    const std::array<std::uint8_t, 8> min_dm{0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 0, 0};
    assert(dm.accepted && dm.pure_torque && dm.raw == 0 && bus.sent.data == min_dm);
    dm = submit_base<Frame>(bus, 2U, limits, encoder, 4.0f, 40.0f, 500.0f, 5.0f, 20.0f);
    const std::array<std::uint8_t, 8> max_dm{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    assert(dm.accepted && !dm.pure_torque && dm.raw == 4095 && bus.sent.data == max_dm);
    bus.accepted = false;
    dm = submit_base<Frame>(bus, 2U, limits, encoder, 0.2f, 1.1f, 30.0f, 5.0f,
                            std::numeric_limits<float>::quiet_NaN());
    const std::array<std::uint8_t, 8> neutral_dm{0x7F, 0xFF, 0x7F, 0xF0, 0, 0, 7, 0xFF};
    assert(!dm.accepted && dm.pure_torque && dm.raw == 2047 && bus.sent.data == neutral_dm);
    assert(outward_at_stop(2.0f, 0.5f, 0.5f) && outward_at_stop(-2.0f, -0.6f, 0.5f));
    assert(!outward_at_stop(-2.0f, 0.5f, 0.5f) && !outward_at_stop(2.0f, 0.49f, 0.5f));

    ReactionFeedforward reaction;
    ReactionConfig config{};
    assert(!reaction.update(config, current, previous, 1U, 7U, 0.001f, -2.0f, 2.0f, 0.001f).valid);
    config = {true, true, 1U, 0.5f, 2.0f, 1.0f, 1.0f, 1, 2.0f, 1000.0f, 0U};
    const auto estimate = reaction.update(config, current, previous, 1U, 7U, 0.001f, -0.2f, 2.0f, 0.001f);
    assert(estimate.valid && estimate.small_estimate_nm == -1.0f && estimate.base_feedforward_nm == -0.2f);
    auto inactive = config;
    inactive.enabled = false;
    const auto off = reaction.update(inactive, current, previous, 1U, 7U, 0.001f, -2.0f, 2.0f, 0.001f);
    assert(off.valid && off.small_estimate_nm == estimate.small_estimate_nm && off.base_feedforward_nm == 0.0f);
    assert(!reaction.update(config, failed, current, 4U, 7U, 0.001f, -2.0f, 2.0f, 0.001f).valid);

    for (std::uint32_t delay = 0; delay <= 3; ++delay)
    {
        config.compared_delay_ms = delay;
        previous = record_submission({}, 96U, 5U, 2000, true, true);
        current = record_submission(previous, 99U, 5U, 2000, true, true);
        for (std::uint32_t tick = 99U; tick < 112U; ++tick)
        {
            if (tick > 99U && tick % 3U == 0)
            {
                previous = current;
                current = record_submission(previous, tick, 5U, 2000, true, true);
            }
            const auto output = reaction.update(config, current, previous, tick, 5U, 0.001f, -2.0f, 2.0f, 0.001f);
            assert(output.valid && output.small_estimate_nm == 1.0f && output.base_feedforward_nm == 0.5f);
        }
    }
    config.compared_delay_ms = 4U;
    assert(!reaction.update(config, current, previous, 111U, 5U, 0.001f, -2.0f, 2.0f, 0.001f).valid);

    constexpr float q = 0.3f;
    const auto near = check_relative(q, 2.0f, 3.0f, 1.0f, 50U, 52U, 49U, 53U, 30U, 12U, 5.0f);
    assert(near.state.valid && near.state.speed_radps == 2.0f);
    assert(check_relative(q, -4.0f, 3.0f, 1.0f, 50U, 52U, 49U, 53U, 30U, 12U, 5.0f).fault ==
           RelativeFault::speed_disagreement);
    assert(check_relative(q, 2.0f, 3.0f, 1.0f, 50U, 52U, 35U, 53U, 30U, 12U, 5.0f).fault ==
           RelativeFault::skew);
    assert(check_relative(q, 2.0f, 3.0f, 1.0f, 50U, 52U, 15U, 53U, 30U, 12U, 5.0f).fault ==
           RelativeFault::stale);
    assert(check_relative(std::numeric_limits<float>::quiet_NaN(), 2.0f, 3.0f, 1.0f,
                          50U, 52U, 49U, 53U, 30U, 12U, 5.0f).fault == RelativeFault::nonfinite);
    assert(recenter_weight(0.5f, 0.5f, 1.5f) == 0.0f);
    assert(recenter_weight(-1.0f, 0.5f, 1.5f) == 0.5f);
    assert(recenter_weight(-1.5f, 0.5f, 1.5f) == 1.0f);
}
