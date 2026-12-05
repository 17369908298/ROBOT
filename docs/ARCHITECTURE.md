# SENTRY 双板维护索引

第二阶段审查基线为 `fbe222fd2022b95911e5f765cd27da241509f348`。新增[职责地图](CONTROL_RESPONSIBILITY_MAP.md)、[数据采样合同](CONTROL_DATA_DEPENDENCIES.md)、[模型维护指南](CONTROL_MODEL_GUIDE.md)与[第二阶段实施批次](PHASE2_MAINTAINABILITY_REVIEW.md)。B1 已按 `e1dbbad5a6f83482b299ca9363c0238ee19707b7` 基线完成底盘运动执行分文件与必要回归；B7 已在独立工作树完成板内状态声明迁移及软件复验。B2 已完成 19 个云台参考方法的文件归属整理及本地验证。B3 已完成 14 个闭环、反馈换算、配置及复位方法的文件归属整理与本地验证。本轮 B7、B2、B3 完成应用文件职责组织。B4、B5 未实施，B6 暂缓。结果见统一报告的 [B1](REFACTOR_TEST_REPORT.md#b1)、[B7](REFACTOR_TEST_REPORT.md#b7)、[B2](REFACTOR_TEST_REPORT.md#b2) 和 [B3](REFACTOR_TEST_REPORT.md#b3)。

本索引以 `56b05af5f619fec9e92d00defb414a8cf76b13db` 为初始基线，反映 P1–P4 软件整理后的源码与 Keil 工程。构建、生产入口回归及现场待验事项集中在 [统一测试报告](REFACTOR_TEST_REPORT.md)。

## 工程、入口与边界

| 工程或层 | 当前入口和活动文件 |
| --- | --- |
| 底盘 | `CHASSIS/MDK-ARM/Board_C_F407.uvprojx:10–20` 的 `Board_C_F407` 对应 STM32F407IGHx。工程在第 342–344 行定义 `SENTRY_CHASSIS` 和应用、封装库及生成代码 include 路径，第 716–746 行列入任务入口、底盘指令、控制及里程计实现，第 728–731 行新增 `chassis_control_motion.cpp`，第 756–766 行列入裁判解析、板级状态定义和共用板间实现。 |
| 云台 | `GIMBAL/MDK-ARM/Hero_gimbal.uvprojx:10–20` 的 `Hero_gimbal` 对应 STM32F427IIHx。第 342–344 行定义 `SENTRY_GIMBAL` 和 include 路径，第 686–716 行列入任务、云台及发射机构实现，第 803–816 行列入共用板间实现、上位机和板级状态定义。第 772–796 行的配置头随应用引用生效，无独立编译单元。 |
| 共用应用层 | `shared/boards_communication.cpp:24–54` 依板宏选收发方向并做协议布局断言。帧常量位于 `shared/board_wire.hpp:9–30`，UART 适配与 DT7 快照助手分别在 `shared/uart_support.hpp`、`shared/dt7_snapshot.hpp`。两板各自定义 `sentry_data`（`CHASSIS/communication/robot_state.cpp:2`、`GIMBAL/communication/robot_state.cpp:2`）。 |
| 独立封装库与生成层 | 两板各自从自身 `user/core` 引入 Alg、BSP、HAL 等。应用任务调用本板库，库与生成代码的边界可从两板工程的 include 路径及文件清单追查。两板源文件分别经过各工程的 `Core`、`Drivers`、`Middlewares`、`USB_DEVICE` 配置。 |
| 其余工程 | `MC_02/MDK-ARM/tank_gimbal.uvprojx:7–12` 声明 `tank_gimbal`／STM32H723VGTx，`yaw_id/MDK-ARM/Hero_gimbal.uvprojx:10–18` 声明 `YawId`／STM32F427IIHx。其在部署中的用途待确认，P0 仅识别工程。索引中的 `OmniGimbal_C_board` 和 `sentry_Chassis` 是 160000 Gitlink，本地无对应目录。根 README 未找到。 |

## 任务和中断

`CHASSIS/Core/Inc/FreeRTOSConfig.h:68` 与 `GIMBAL/Core/Inc/FreeRTOSConfig.h:68` 的 `configTICK_RATE_HZ` 均为 1000。优先级依据 `CHASSIS/Core/Src/freertos.c:54–58,99–104` 与 `GIMBAL/Core/Src/freertos.c:54–58,99–104` 的任务属性与创建调用。下表均为代码指定的名义周期或调度条件。执行耗时、释放抖动、栈余量、通信负载下的截止期和看门狗实测均待台架验证。

| 任务 | 优先级和名义节拍 | 调用顺序及代码依据 |
| --- | --- | --- |
| 两板 `ControlTask` | `osPriorityAboveNormal+2`，1 ms | 底盘先初始化指令、控制和里程计，循环依次发布指令、执行控制或停止、按 HAL tick 的 10 ms 条件更新里程计、喂 IWDG、延时（`CHASSIS/RtosTask/control_task.cpp:14–37`）。云台先初始化两控制器，每轮读取 HAL tick，依次执行 `gimbal.Update()`、`shooter.Update()`、`update_vofa()` 和延时（`GIMBAL/RtosTask/control_task.cpp:56–69`）。 |
| 两板 `CAN_Send_Task` | `osPriorityAboveNormal+1`，1 ms | 底盘循环消费轮命令，按 `enable` 选择命令电流或零再发送（`CHASSIS/RtosTask/can_send_task.cpp:51–65`）。云台发送按三槽轮转，槽周期 1 ms，名义轮转 3 ms，落后时重定位 tick（`GIMBAL/RtosTask/can_send_task.cpp:147–166`）。 |
| 底盘 `Remote_Task` | `osPriorityAboveNormal`，板间 TX 名义 8 ms，RX 事件可提前唤醒 | `remote_task` 启动 UART1 裁判接收后在同一任务进入 UART6 的 `BoardRun`（`CHASSIS/RtosTask/remote_task.cpp:41–45`，`shared/board_wire.hpp:13`，`shared/boards_communication.cpp:409–432`）。 |
| 云台 `Remote_Task` 与 `BoardLink` | 前者 `osPriorityAboveNormal`、2 ms，后者创建时继承前者优先级、板间 TX 名义 8 ms | `remote_task` 启动 UART RX，建立 UART3 的 `BoardLink`，之后循环调用上位机 `HostUpdate`。独立 `BoardTask` 进入 `BoardRun`（`GIMBAL/RtosTask/remote_task.cpp:91–94,147–168`，`shared/boards_communication.cpp:409–432`）。 |
| 两板 `defaultTask` | `osPriorityNormal`，循环 `osDelay(1)` | `StartDefaultTask` 承担 USB 初始化后进入延时循环（`CHASSIS/Core/Src/freertos.c:121–130`、`GIMBAL/Core/Src/freertos.c:121–130`）。 |

- CAN 由生成的 IRQ 进入 HAL，再进入两板 `can_send_task.cpp` 的 FIFO 回调（底盘第 69、79 行，云台第 170、180 行）。底盘 `Can1Receive` 直接在接收回调发布轮反馈（第 36–48 行）。云台按回调处理接收并发布反馈（第 56–91 行）。发送任务消费控制输出。
- 两板应用 `HAL_UARTEx_RxEventCallback` 先把板间 UART 事件交给 `BoardRxEventFromISR`，由 `BoardRun` 在任务上下文消费和解码，再处理本板输入。底盘裁判解析在 UART 回调中进行，云台 DT7 和 IMU 也由回调导入（底盘 `remote_task.cpp:18–38`，云台 `remote_task.cpp:47–87,96–145`，`shared/boards_communication.cpp:384–432`）。
- 云台 USB CDC 调用 `Sentry_UsbRx`（`GIMBAL/USB_DEVICE/App/usbd_cdc_if.c:267`）。`HostReceiveFromISR` 缓冲，`HostUpdate` 消费（`GIMBAL/communication/host_communication.cpp:272–305,374–381`）。
- 云台诊断由同一控制任务调用 `update_vofa`，按档位采用 5、10 或 20 ms 的名义门槛。到期采样后更新任务局部的 `vofa_tick`，包括帧未提交和 DMA 返回失败的情况。`vofa_sendN` 保留 UART8 的就绪检查、JustFloat 帧和静态 DMA 缓冲（`GIMBAL/RtosTask/control_task.cpp:14–27,32–52,62–69`）。

## 数据和所有权

| 数据 | 生产者、消费者和约束 |
| --- | --- |
| `remote`、`main_imu`、`big_imu` | 云台 DT7 UART 回调生成遥控快照并留存板间转发样本。云台两个 IMU 回调分别发布反馈，拒绝重复时间及非有限角度、角速度、四元数。底盘从板间帧导入遥控并在 `ChassisCmd` 和 `ChassisCtrl` 检查新鲜度或允许条件（`GIMBAL/RtosTask/remote_task.cpp:47–87,110–115`，`shared/boards_communication.cpp:249–256`，`CHASSIS/RtosTask/chassis_command.cpp:222–249`，`CHASSIS/RtosTask/chassis_control.cpp:100–127,150–155`）。 |
| `host`、`host_pose`、`vision` | 云台任务 `Consume` 分别导入速度、姿态和视觉，姿态单独记录新鲜度。云台控制采集这些通道。速度沿板间链路供底盘仲裁，姿态由云台本地消费。会话失效清除主机速度及姿态（`GIMBAL/communication/host_communication.cpp:45–133,262–305`，`GIMBAL/RtosTask/gimbal_control.cpp:53–80,579–596`，`shared/boards_communication.cpp:247–258,350–358`，`CHASSIS/RtosTask/chassis_command.cpp:59–66,75–95,222–228`）。 |
| `referee`、`referee_match`、`match_task` | 底盘裁判回调解析并分别发布一般裁判数据、比赛阶段、HP 和补给来源时间。底盘指令计算并发布任务，板间链路导入云台，云台上位机上报检查任务有效性和源时间（`CHASSIS/communication/referee_communication.cpp:45–98`，`CHASSIS/RtosTask/chassis_command.cpp:167–207`，`shared/boards_communication.cpp:218–245`，`GIMBAL/communication/host_communication.cpp:148–153`）。 |
| `heading`、`yaw_joint`、`odometry` | 云台控制发布底座航向和关节反馈，底盘导入后分别供里程计和指令／控制使用。底盘指令跟随分支单独读取 yaw 关节快照。底盘 `ChassisOdom::publish` 发布里程计，云台从板间导入（`GIMBAL/RtosTask/gimbal_control.cpp:1271–1309`，`shared/boards_communication.cpp:237–258`，`CHASSIS/RtosTask/chassis_odometry.cpp:39–85,234–240`，`CHASSIS/RtosTask/chassis_command.cpp:138–153`）。 |
| `motion_command`、电机反馈与命令 | 底盘 `ChassisCmd::Update` 按当前时间、遥控、主机的顺序采样，更新任务状态并选择指令来源，最后发布。同任务中的 `ChassisCtrl::Update` 重新采集并做独立输出保护。云台 `GimbalCtrl`、`ShooterCtrl` 同任务按顺序更新，CAN 任务消费命令，反馈和设备状态分开发布（`CHASSIS/RtosTask/chassis_command.cpp:59–119,222–228`，`CHASSIS/RtosTask/chassis_control.cpp:54–110`，`GIMBAL/RtosTask/control_task.cpp:65–68`，`GIMBAL/RtosTask/can_send_task.cpp:56–112,116–145`）。 |

`Snapshot<T>::read/publish` 保存 PRIMASK、在中断屏蔽区复制并恢复原状态，保护单通道读写。不同快照存在各自的时间戳和采样点。板间 `Import` 按各通道源时间去重并恢复本地时间，`ClearPeerSamples` 按板角色作废已导入数据。后续抽取读写边界时要保持此顺序和独立失效语义。（`CHASSIS/communication/robot_data.hpp:519–539`、`GIMBAL/communication/robot_data.hpp:509–529`、`shared/boards_communication.cpp:163–179,218–229`。）

## 状态、输出控制权和保护

| 层 | 状态与控制权 | 独立限制 |
| --- | --- | --- |
| 底盘比赛与指令 | `MatchTaskFSM` 维护比赛阶段、生命检查和任务，`ChassisCmd::Update` 选择停止、手动或导航来源。调试路径用底盘就绪决定导航许可，正式路径另看裁判阶段、HP 新鲜度及裁判输出许可。导航样本还需满足任务转换后的独立源时间条件。 | `ChassisCmd` 生成并发布指令。实际电机输出由下一层审核。（`shared/sentry_fsm.hpp:70–103,106–177`，`CHASSIS/RtosTask/chassis_command.cpp:59–119,167–207`。） |
| 底盘执行 | `ChassisCtrl::Update` 按遥控选择 STOP、FOLLOW、NO_FOLLOW 或 AUTO。只有指令来源匹配当前模式时才进入轮速执行。功率预算更新先于 `read_wheel_feedback`，轮离线变化只复位对应环。 | 独立检查遥控许可、指令寿命及有限值，处理裁判功率、离线反馈和轮电流。CAN 发送任务再按快照使能位选择发送值。（`CHASSIS/RtosTask/chassis_control.cpp:54–127,133–143,150–241`，`CHASSIS/RtosTask/chassis_control_motion.cpp:195–277`，`CHASSIS/RtosTask/can_send_task.cpp:51–65`。） |
| 云台模式 | `select_mode` 先判断遥控、反馈和 IMU，再选 STOP、ARMING、MANUAL、VISION、SENTRY 或 TRANSFORM。`update_mode_transition` 处理退出 VISION 的清理、正常模式之间的过渡及进入其他模式的复位。 | 变形拥有控制权时走编码器门，常规外部参考走包含双 IMU 的安全门。两者的许可单独运行。指令发布后，CAN 任务仍执行电机状态恢复流程。（`GIMBAL/RtosTask/gimbal_control.cpp:122–280,283–332,484–531`，`GIMBAL/RtosTask/can_send_task.cpp:100–145`。） |
| 姿态与本地状态 | `PoseFSM` 处理正常、变形、恢复各阶段以及 FAULT。模式选择结合请求及 FSM 的 `owns_control()`；姿态门快照记录确认情况。视觉跟踪快照在控制输出之后发布，由同任务后续模块读取。 | 姿态故障和失效反馈保留本地输出抑制；板间姿态块供信息传递，底盘接收端不消费该块做控制。（`shared/sentry_fsm.hpp:185–296`，`GIMBAL/RtosTask/gimbal_control.cpp:847–1063,1145–1269`，`GIMBAL/RtosTask/control_task.cpp:64–69`，`shared/boards_communication.cpp:233–258`。） |

保留两板独立的 `RobotState` 与数据头文件。底盘包含 `referee_match` 和四轮数组，云台包含 `host_pose`、`motion_gate` 和本板设备状态。线上公共控制集中在同一个 `BoardRun`，尺寸、偏移及字段有效性由两编译方向的断言约束。移动声明会同时改变板级引用和协议编译面，本批保留现有布局与中断边界。（`CHASSIS/communication/robot_data.hpp:519–581`、`GIMBAL/communication/robot_data.hpp:509–571`、`shared/boards_communication.cpp:24–54,181–258,337–371`。）

## 参数入口与维护风险

| 分类 | 参数、单位和消费位置 |
| --- | --- |
| 底盘主配置 | `CHASSIS/RtosTask/robot_config.hpp:2` 引入 `chassis_config.hpp`。后者第 31–62 行是限幅和几何（m、m/s、rad、rad/s），第 64–84 行是超时和比赛模式，第 94–203 行是电机、前馈、功率及手动跟随，第 232–273 行是里程计反馈超时、步长和限制。几何、符号或超时变化会影响指令、输出和估计的联动。 |
| 导航配置 | `CHASSIS/RtosTask/chassis_config.hpp:80` 的 `ChassisConfig::Match::navigation_debug_mode` 当前为 `true`，由 `ChassisCmd::update_match_task` 读取（`CHASSIS/RtosTask/chassis_command.cpp:167–207`）。它属于编译期实例 `chassis`（`chassis_config.hpp:207`）。两板导航偏置和符号分别在底盘配置第 179–182、217–224 行及 `GIMBAL/RtosTask/robot_config.hpp:5–11`，消费点见 `GIMBAL/communication/host_communication.cpp:229–231` 和 `CHASSIS/RtosTask/chassis_control_motion.cpp:60–70`。 |
| 云台与发射机构 | `GIMBAL/RtosTask/robot_config.hpp:2–3` 引入两个配置头。`gimbal_config.hpp:39,183,407,450,539–545` 分别定位各轴、姿态转换和模式入口，字段包含 rad、力矩、时限及安装基准。`shooter_config.hpp:7–8,31–157` 集中记录机构参数和保护的配置位置，采用 deg、rpm、ms 或驱动原始计数。参数来源及实测裕度仍需维护者确认。 |
| 传输与诊断 | `shared/board_wire.hpp:9–30` 声明速度、节拍及帧布局常量。板间 UART 的初始化见 `CHASSIS/Core/Src/usart.c:106–107`、`GIMBAL/Core/Src/usart.c:138–139`。云台运行中的诊断开关和档位在 `GIMBAL/RtosTask/control_task.cpp:14–17`，与静态控制参数具有不同的写入与生效时机。 |

### 配置来源和生效

| 类别 | 配置位置和单位 | 来源、生效方式及风险 |
| --- | --- | --- |
| 底盘硬件、几何、控制 | `CHASSIS/RtosTask/chassis_config.hpp:31–62,94–153` 的轮半径、安装角、轮速 PID、电流和前馈，对应 m、rad、rpm、rad/s、A、N·m 或原始计数。 | 由项目常量提供，构造与 `ChassisCtrl::Init` 读取，重新构建后生效。模型系数的原始标定记录待维护者确认。轮序与安装方向涉及求解、轮反馈和输出。 |
| 底盘功率、时限和导航 | `CHASSIS/RtosTask/chassis_config.hpp:64–84,155–205,217–273` 的 W、J、ms、姿态基准和里程计限制。 | 功率模型参数来自现有源码，实际部署的标定记录待确认。运行时裁判数据提供预算、输出许可和模式参考。阈值改变会改变降额、时限和执行资格。 |
| 云台控制和诊断 | `GIMBAL/RtosTask/gimbal_config.hpp:39–221,407–545` 的关节零点、角度及速度范围、MIT 与轨迹配置。 | `GimbalCtrl::Init` 配置控制器；`gimbal_tf_tuning` 从 Watch 更新 RAM，既有流程区分按周期读和进入姿态时锁存。默认值与运行期修改需分别记录。Watch 类型见[板内配置声明](../GIMBAL/RtosTask/gimbal_tuning.hpp#L7)。初始化、逐周期应用和姿态目标捕获见 `GIMBAL/RtosTask/gimbal_control.cpp:655–671,708–723,1065–1082`。 |
| 云台模式、视觉及机构配置入口 | `GIMBAL/RtosTask/robot_config.hpp:2–11`、`GIMBAL/RtosTask/gimbal_config.hpp:12–35,223–405`、`GIMBAL/RtosTask/shooter_config.hpp:7–157`。 | 拨杆枚举及视觉时限使用项目配置。rad、rad/s、deg、rpm、ms 与原始计数按字段后缀区分。实际机械标定及实验来源待确认。本批保留现有默认值、单位和用途。 |
| 链路与诊断 | `shared/board_wire.hpp:9–30` 的帧长、方向、波特率、周期；`GIMBAL/RtosTask/control_task.cpp:14–27,32–52` 的 VOFA 开关和档位。 | 线上长度与偏移是双板编译合同。VOFA 开关和档位可在运行期变化，周期按 HAL tick 检查。 |

两份云台状态的声明位于 [GIMBAL/communication/control_status.hpp:9–43](../GIMBAL/communication/control_status.hpp#L9-L43)，由 [control_task.cpp:11–12](../GIMBAL/RtosTask/control_task.cpp#L11-L12) 定义快照。发射入口通过状态头获取快照，通过 robot_config.hpp 获取配置。发布及读取索引见[数据采样合同](CONTROL_DATA_DEPENDENCIES.md)。

B2 在同一任务目录集中云台参考生成、角度换算、模式插值及视觉底座规划。任务入口通过同一 GimbalCtrl 对象调用这些方法。见 [gimbal_reference.cpp](../GIMBAL/RtosTask/gimbal_reference.cpp)。

B3 将常规闭环、roll 执行和配置、反馈换算及复位集中到云台闭环单元。任务入口、输出提交与变形控制在主实现。见 [gimbal_loops.cpp](../GIMBAL/RtosTask/gimbal_loops.cpp)。

目录保留现状。B1 在同一 `RtosTask` 目录新增运动执行单元，原 `ChassisCtrl` 对象、成员和声明不变；输入、模式、保护与复位保留原入口，机体请求至电流计算集中到新文件。两个 Keil 工程在第 344 行已有应用与通信 include 目录，第 711–766 行的底盘项目和第 681–816 行的云台项目明确列出应用及通信源文件。双板仍分别编译各自控制器并共编 `shared/boards_communication.cpp`；本地读取文件清单分别解析 76、72 条显式文件路径。现有位置已能从任务入口定位，移动会同时改路径、工程清单和板级 include 配置。

### 维护时的核对点

1. 指令层与执行层分别验证其时间、许可和独立保护，先从各自的 `Update` 定位。跟随的 yaw 反馈需保留各自采样点。
2. 云台 `Update` 依次执行输入、锁定及模式、模式切换、姿态与输出。已把模式过渡集中在一个函数，输出门和专用控制保持在现有位置。后续变更需逐条比较生产入口轨迹与守护条件。
3. 板间回归同时编译两个角色。确认编译期布局和实际固定帧后，再考虑涉及数据声明的变化。硬件中断、传输与运行时间需单独测量。
