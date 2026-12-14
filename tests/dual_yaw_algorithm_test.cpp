#include "user/core/Alg/Omni/dual_yaw_algorithm.hpp"

#include <cassert>
#include <limits>

using ALG::Omni::DualYawAlgorithm;

int main()
{
    assert(DualYawAlgorithm::outward_at_stop(2.0f, 0.5f, 0.5f) &&
           DualYawAlgorithm::outward_at_stop(-2.0f, -0.6f, 0.5f));
    assert(!DualYawAlgorithm::outward_at_stop(-2.0f, 0.5f, 0.5f) &&
           !DualYawAlgorithm::outward_at_stop(2.0f, 0.49f, 0.5f));

    DualYawAlgorithm algorithm;
    const DualYawAlgorithm::SmallTorqueCommand previous{-2000, 3U, true};
    const DualYawAlgorithm::SmallTorqueCommand current{-2000, 0U, true};
    const DualYawAlgorithm::SmallTorqueCommand failed{-2000, 0U, false};
    DualYawAlgorithm::ReactionConfig config{};
    assert(!algorithm.update_reaction(config, current, previous, 0.001f, -2.0f, 2.0f, 0.001f).valid);
    config = {true, true, 1U, 0.5f, 2.0f, 1.0f, 1.0f, 1, 2.0f, 1000.0f, 0U};
    const auto estimate = algorithm.update_reaction(config, current, previous, 0.001f, -0.2f, 2.0f, 0.001f);
    assert(estimate.valid && estimate.small_estimate_nm == -1.0f && estimate.base_feedforward_nm == -0.2f);
    auto inactive = config;
    inactive.enabled = false;
    const auto off = algorithm.update_reaction(inactive, current, previous, 0.001f, -2.0f, 2.0f, 0.001f);
    assert(off.valid && off.small_estimate_nm == estimate.small_estimate_nm && off.base_feedforward_nm == 0.0f);
    assert(!algorithm.update_reaction(config, failed, current, 0.001f, -2.0f, 2.0f, 0.001f).valid);

    for (std::uint32_t delay = 0; delay <= 3; ++delay)
    {
        config.compared_delay_ms = delay;
        std::uint32_t previous_ms = 96U;
        std::uint32_t current_ms = 99U;
        for (std::uint32_t tick = 99U; tick < 112U; ++tick)
        {
            if (tick > 99U && tick % 3U == 0)
            {
                previous_ms = current_ms;
                current_ms = tick;
            }
            const auto output = algorithm.update_reaction(
                config, {2000, tick - current_ms, true}, {2000, tick - previous_ms, true},
                0.001f, -2.0f, 2.0f, 0.001f);
            assert(output.valid && output.small_estimate_nm == 1.0f && output.base_feedforward_nm == 0.5f);
        }
    }
    config.compared_delay_ms = 4U;
    assert(!algorithm.update_reaction(config, {2000, 0U, true}, {2000, 3U, true},
                                      0.001f, -2.0f, 2.0f, 0.001f).valid);
    assert(DualYawAlgorithm::limit_reaction_to_headroom(0.5f, -2.0f, 0.25f) == 0.25f);
    assert(DualYawAlgorithm::limit_reaction_to_headroom(-0.5f, 0.3f, 1.0f) == 0.0f);

    constexpr float q = 0.3f;
    const auto near = DualYawAlgorithm::check_relative(q, 2.0f, 3.0f, 1.0f, 50U, 52U, 49U, 53U, 30U, 12U, 5.0f);
    assert(near.state.valid && near.state.speed_radps == 2.0f);
    assert(DualYawAlgorithm::check_relative(q, -4.0f, 3.0f, 1.0f, 50U, 52U, 49U, 53U, 30U, 12U, 5.0f).fault ==
           DualYawAlgorithm::RelativeFault::speed_disagreement);
    assert(DualYawAlgorithm::check_relative(q, 2.0f, 3.0f, 1.0f, 50U, 52U, 35U, 53U, 30U, 12U, 5.0f).fault ==
           DualYawAlgorithm::RelativeFault::skew);
    assert(DualYawAlgorithm::check_relative(q, 2.0f, 3.0f, 1.0f, 50U, 52U, 15U, 53U, 30U, 12U, 5.0f).fault ==
           DualYawAlgorithm::RelativeFault::stale);
    assert(DualYawAlgorithm::check_relative(std::numeric_limits<float>::quiet_NaN(), 2.0f, 3.0f, 1.0f,
                          50U, 52U, 49U, 53U, 30U, 12U, 5.0f).fault == DualYawAlgorithm::RelativeFault::nonfinite);
    assert(DualYawAlgorithm::recenter_weight(0.5f, 0.5f, 1.5f) == 0.0f);
    assert(DualYawAlgorithm::recenter_weight(-1.0f, 0.5f, 1.5f) == 0.5f);
    assert(DualYawAlgorithm::recenter_weight(-1.5f, 0.5f, 1.5f) == 1.0f);
}
