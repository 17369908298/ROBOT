#include "control_task.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include "iwdg.h"
#include "chassis_command.hpp"
#include "chassis_control.hpp"
#include "chassis_odometry.hpp"
#include "communication/boards_communication.hpp"
#include "communication/referee_transport.hpp"
#include "communication/robot_data.hpp"
#include "../../shared/decision/state_evaluator.hpp"

ChassisCmd chassis_cmd;
ChassisCtrl chassis_ctrl;
ChassisOdom chassis_odom;
Sentry::Decision::ChassisDecisionEvaluator decision_evaluator; /**< 底盘侧语义状态翻译器实例。 */
ChassisDecisionWatch chassis_decision_watch{}; /**< 全局底盘决策与裁判数据 Watch 镜像。 */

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
            const auto referee_canonical = sentry_data.referee_canonical.read();
            const auto bridge =
                decision_evaluator.Update(now, referee_canonical, chassis_health);
            sentry_data.decision_bridge.publish(bridge);

            // 同步更新全局普通结构体 Watch 镜像，便于 Keil5 Debug 整组展开审查。
            chassis_decision_watch.update_tick_ms = now;
            chassis_decision_watch.match_phase = bridge.match_phase();
            chassis_decision_watch.situation = bridge.situation_state();
            chassis_decision_watch.life_state = bridge.life_state();
            chassis_decision_watch.mobility_perf = bridge.mobility_perf();
            chassis_decision_watch.stance_state = bridge.stance_state();
            chassis_decision_watch.life_flags = bridge.life_flags();
            chassis_decision_watch.shooter_ref_flags = bridge.shooter_ref_flags;
            chassis_decision_watch.chassis_flags = bridge.chassis_flags;
            chassis_decision_watch.zone_hint = bridge.zone_hint;
            chassis_decision_watch.hurt_info = bridge.hurt_info;
            chassis_decision_watch.hurt_seq = bridge.hurt_seq;
            chassis_decision_watch.health = chassis_health;
            chassis_decision_watch.bridge = bridge;
            chassis_decision_watch.referee = referee_canonical;
            chassis_decision_watch.referee_rx_frames =
                Communication::referee_transport_stats.rx_frames;
            chassis_decision_watch.referee_crc_errors[0] =
                Communication::referee_transport_stats.rx_crc8_errors;
            chassis_decision_watch.referee_crc_errors[1] =
                Communication::referee_transport_stats.rx_crc16_errors;
            chassis_decision_watch.board_tx_rx_frames[0] =
                Communication::board_link_stats.tx_frames;
            chassis_decision_watch.board_tx_rx_frames[1] =
                Communication::board_link_stats.rx_frames;
            chassis_decision_watch.board_err_counts[0] =
                Communication::board_link_stats.rx_crc_errors;
            chassis_decision_watch.board_err_counts[1] =
                Communication::board_link_stats.rx_framing_errors;
            chassis_decision_watch.board_err_counts[2] =
                Communication::board_link_stats.uart_errors;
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
