#pragma once

#include "../../shared/sentry_fsm.hpp"
#include <cstdint>

namespace App::Onmi
{
using TransformState = Sentry::PoseState;
using TransformFSM = Sentry::PoseFSM;

/** @brief 记录变形控制权及其来源。 */
class GimbalModeRequest final
{
  public:
    constexpr bool update(bool remote_tf, bool automatic_selected, bool host_valid,
                          std::uint8_t host_mode, bool hold_transform = false)
    {
        if (remote_tf || !automatic_selected)
            return remote_tf;
        return host_valid && host_mode <= 1U ? host_mode == 1U : hold_transform;
    }
};

} // namespace App::Onmi
