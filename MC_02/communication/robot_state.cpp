#include "robot_data.hpp"
#if defined(__ARMCC_VERSION) || defined(__GNUC__)
__attribute__((section(".dtcm_fast"), aligned(4)))
#endif
Sentry::RobotState sentry_data;
