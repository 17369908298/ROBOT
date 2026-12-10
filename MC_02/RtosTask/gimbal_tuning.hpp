#pragma once

#include "RtosTask/gimbal_config.hpp"

namespace cfg = AppConfig::OnmiGimbal;

struct GimbalTransformTuning
{
    decltype(cfg::gimbal.transform.base) base = cfg::gimbal.transform.base;
    decltype(cfg::gimbal.transform.yaw) yaw = cfg::gimbal.transform.yaw;
    decltype(cfg::gimbal.transform.pitch) pitch = cfg::gimbal.transform.pitch;
    decltype(cfg::gimbal.roll.impedance) roll = cfg::gimbal.roll.impedance;

    struct Reference
    {
        float base_rad{cfg::gimbal.transform.reference.base_rad};
        float yaw_rad{cfg::gimbal.transform.reference.yaw_rad};
        float pitch_rad{cfg::gimbal.transform.reference.pitch_rad};
        float roll_rad{cfg::gimbal.roll.reference.transform_rad};
    } reference{};
};

extern volatile GimbalTransformTuning gimbal_tf_tuning;

namespace OnmiGimbalDetail
{
float valid_tuning_value(float value, float fallback, float min_value, float max_value);
} // namespace OnmiGimbalDetail
