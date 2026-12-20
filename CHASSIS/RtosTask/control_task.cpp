#include "control_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "iwdg.h"
#include "chassis_command.hpp"
#include "chassis_control.hpp"
#include "chassis_odometry.hpp"
#include "communication/robot_data.hpp"
#include "../../shared/decision/state_evaluator.hpp"

ChassisCmd chassis_cmd;
ChassisCtrl chassis_ctrl;
ChassisOdom chassis_odom;
Sentry::Decision::ChassisDecisionEvaluator decision_evaluator; /**< 底盘侧语义状态翻译器实例。 */

extern "C" void control_task(void *)
{
    // 控制计算固定 1 ms；里程计仍按 10 ms 更新。
    chassis_cmd.Init();
    const bool ready = chassis_ctrl.Init();
    chassis_odom.Init();
    TickType_t tick = xTaskGetTickCount();
    uint32_t odom_tick = 0;
    for (;;)
    {
        const auto now = HAL_GetTick();
        chassis_cmd.Update(ready);
        if (ready)
            chassis_ctrl.Update();
        else
            chassis_ctrl.Stop();
        {
            Sentry::Decision::ChassisHealthSnapshot chassis_health{};
            chassis_health.offline_wheel_count = ready ? chassis_ctrl.offline_wheel_count() : 4U;
            chassis_health.auto_authorized = chassis_cmd.auto_authorized();
            chassis_health.nav_allowed = chassis_cmd.navigation_allowed();
            chassis_health.nav_debug_mode = chassis_cfg::chassis.match.navigation_debug_mode;
            chassis_health.legacy_task_state = static_cast<uint8_t>(chassis_cmd.task_state());
            chassis_health.legacy_task_valid = true;
            const auto bridge = decision_evaluator.Update(
                now, sentry_data.referee_canonical.read(), chassis_health);
            sentry_data.decision_bridge.publish(bridge);
        }
        if (now - odom_tick >= 10)
        {
            chassis_odom.Update();
            odom_tick = now;
        }
        // 完成一轮控制后喂狗，控制任务卡住时由 IWDG 复位。
        HAL_IWDG_Refresh(&hiwdg);
        vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
    }
}
