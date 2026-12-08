# Classic CAN 跨 MCU 试点

本批工作树从远程 main 的 `56856e592c3f3a8f09007400fee2a916dbfe94d2` 创建。`850edc5` 的分支内容未纳入本批。人工主工作区在启动前完成了外部备份及恢复验证。Git 范围为试点和本说明。

`yaw_id` 的目录随后在 `52f76c7` 恢复到上述 `main` 基线。下面涉及其试点行为、源码和复跑命令的记录对应历史快照 `5a22a7a`。

| 工程 | Keil 目标 | MCU | 当前接收配置和归属 |
| --- | --- | --- | --- |
| `yaw_id` | `YawId` | STM32F427IIHx | CAN1/FIFO0，CAN2/FIFO1。入口仍在应用的 HAL 回调，原处理路径可独立使用。 |
| `MC_02` | `tank_gimbal` | STM32H723VGTx | 三路 FIFO0 各 16 元素，FIFO1 无元素。端口须由板级显式启动，实际逻辑映射待接线确认。 |
| `GIMBAL` | `Hero_gimbal` | STM32F427IIHx | CAN1/FIFO0，CAN2/FIFO1。保持现有实现，后续需单独迁移审查。 |
| `CHASSIS` | `Board_C_F407` | STM32F407IGHx | CAN1/FIFO0，CAN2/FIFO1。保持现有实现，后续需单独迁移审查。 |

## 接口与行为边界

- [Classic CAN 契约](../shared/classic_can.hpp) 只依赖标准 C++ 头。校验 0–8 字节 DLC、11 位标准 ID 和 29 位扩展 ID。`Queued` 表示控制器接收了请求。错误分别是未启动、非法帧、队列满和其他硬件错误。Bus-off 仍由各后端的诊断处理。
- 每个端口有独立回调集合，注册传入回调和 context。回调以该端口为来源，帧的引用仅在回调期间有效。通过 context 匹配一组设备时仍需按端口及协议 ID 分发。
- `yaw_id` 通过 `find_classic_port()` 无副作用地查找已配置的 bxCAN 端口。新代码可显式初始化，原应用继续沿用既有总线初始化入口。它复用原发送邮箱和唯一 FIFO 读取路径。旧布尔发送、旧回调，以及校准应用的时序和参数保持原样。 [bxCAN 接口](https://github.com/17369908298/ROBOT/blob/5a22a7a07174d60336e65e824f7c4df4ddb1ebd0/yaw_id/user/core/HAL/CAN/interface/can_bus.hpp)
- `MC_02` 在未绑定的物理端口上以相同契约提供 FDCAN。`get_port()` 本身无启动副作用。注册完成后由板级代码检查 `start_port()`。ISR 退避和有界排空设计见 [MC_02 FDCAN 维护说明](../MC_02/user/core/HAL/FDCAN/README.md)。当前两份新 Keil 编译输入为 `fdcan_bus_impl.cpp` 和 `fdcan_device_impl.cpp`，原工程的 FDCAN 封装未被任何目标引用。 [MC_02 工程配置](../MC_02/MDK-ARM/tank_gimbal.uvprojx)
- DM、DJI、LK 协议、MotorBase、应用状态机和实机映射属于后续批次。本批未让现役应用开始使用新接口。

## 结果与复跑

测试使用从同一 main SHA 独立归档的改前、改后源码。日志根为
`%TEMP%\sentry-classic-can-3a888c70`。

| 验证 | 实际结果与证据 |
| --- | --- |
| `yaw_id` 现有主机测试 | 改前改后均退出 0。Python 八项与 C++ fixture 通过。测试覆盖现有校准算法和边界，未接入新 CAN 入口。 |
| `MC_02` 新主机测试 | MSVC 19.44 及 ASan，编译和运行均退出 0。通过显式启动及回滚、非法 DLC、满队列、同 ID 不串端口、连续错误退避、无新帧恢复、16 帧预算及顺序检查。见 `host-mc02/compile.log` 和 `run.log`。 |
| `MC_02` ARM 验证 | Arm Compiler 6.21 编译候选 FDCAN 后端、真实 H7 HAL 与真实 IRQ C 文件均退出 0。独立探针链接退出 0，map 中应用 FIFO0 回调为唯一有效实现，真实 IRQ 对象包含三个恢复入口调用。见 `arm-mc02/`。 |
| `YawId` ARM 链接 | Arm Compiler 6.21 独立探针与 Keil 编译的实际 bxCAN 对象及 F4 HAL 链接退出 0。map 包含端口查找、公共发送入口及 `HAL_CAN_AddTxMessage`。见 `arm-yaw/`。 |
| `YawId` Keil | 原样基线与候选退出 2，缺 F427 启动汇编。用同 MCU 的启动文件在两份额外副本诊断时，候选 bxCAN 源已编译，最终都缺 `yaw_id/app/yaw_id.sct`。见 `base-yaw.log`、`candidate-yaw.log` 与 `*-yaw-diagnostic*.log`。 |
| `tank_gimbal` Keil | 原样基线与候选退出 2，本机无 ARM Compiler 5。临时 AC6 对照使用同一历史启动文件，均退出 2，164 条错误日志记录一致，主要来自原 FreeRTOS RVDS 端口。候选两份新编译单元均生成对象。见 `*-mc02*.log`。 |

在各自快照的仓库根运行下列命令。MSVC 环境可通过 `-VcVars` 指定。

~~~powershell
python yaw_id/tools/run_host_tests.py
pwsh -NoProfile -File MC_02/tests/classic_can/check.ps1 -Output "$out/host-mc02"
~~~

Keil 使用 `-r <project> -t <target> -j0 -o <log>` 在各快照的工程目录运行。ARM
检查按 `arm-mc02/*.args` 复跑，探针源码位于
[arm_probe.cpp](../MC_02/tests/classic_can/arm_probe.cpp)。两板完整 AXF、固件资源和实机
结果待验证。回退尚未提交的改动时先保存差异，按 Git 文件清单逐路径恢复到本批
父基线。备份和工作树留存遵守 [仓库 Git 工作流](GIT_WORKFLOW.md)。

## 复审与竞态修正

本次以原试点的 25 项未提交差异为改前基线。两个完整临时快照由父提交归档叠加原试点文件得到，改后快照再叠加本节列出的改动。日志和原始差异备份均在 `%TEMP%\classic-can-review-11c84437`。

- **MC_02** 的 [drain_fifo0](../MC_02/user/core/HAL/FDCAN/impl/fdcan_device_impl.cpp#L99) 只有用完读帧预算后才再次查看 FIFO 并决定单 tick 退避。正常路径读到空即退出，继续留用启用中的 RF0N。恢复路径读到空时清除退避并恢复通知，让此间锁存的 RF0N 触发硬件入口。现有 HAL IRQ 先读取 `IR & IE`，再清除当次 RF0N 后调用用户回调。候选在恢复通知时没有清除后来锁存的 RF0N。恰好用完预算后仍有待处理帧会退避，读失败仍沿用原指数退避。工作计数包含已消费但未通过校验的帧。
- **yaw_id** 的 [find_classic_port](https://github.com/17369908298/ROBOT/blob/5a22a7a07174d60336e65e824f7c4df4ddb1ebd0/yaw_id/user/core/HAL/CAN/interface/can_bus.cpp#L20) 只查找端口。CAN3 和无效编号返回空指针，查询 CAN1/CAN2 也不配置或启动硬件。采用新接口的板级代码可在 `MX_CAN1_Init()` 和 `MX_CAN2_Init()` 后显式调用 [initialize_classic_bus](https://github.com/17369908298/ROBOT/blob/5a22a7a07174d60336e65e824f7c4df4ddb1ebd0/yaw_id/user/core/HAL/CAN/interface/can_bus.cpp#L15)。原 `get_can_bus_instance()` 仍自动初始化，两条入口共用 [CanBus::init](https://github.com/17369908298/ROBOT/blob/5a22a7a07174d60336e65e824f7c4df4ddb1ebd0/yaw_id/user/core/HAL/CAN/impl/can_bus_impl.cpp#L27) 的一次性标志。原应用的初始化顺序、邮箱、接收 FIFO 和回调路径保持。
- 两板回调注册时机沿用各自实现。MC_02 在显式启动前注册，启动后拒绝追加。yaw_id 在前台可于启动前或启动后注册 Classic CAN 回调，写入由原 PRIMASK 临界区保护。现役 yaw_id 应用继续在旧总线入口返回后注册旧回调。

| 检查 | 改前 | 改后 |
| --- | --- | --- |
| MC_02 主机，MSVC 19.44.35217.0 x64 和 ASan | 编译退出 0。旧场景通过后，新用例在正常路径的首次空读后注入一帧，断言通知应保持开启，运行退出 `-1073740791`。 | 编译及运行退出 0。正常和恢复空读分别在 HAL 返回零之前注入新帧，二者均通过后续 RF0N 分发。真实 16 帧预算、无新帧错误恢复、两路隔离和原用例通过。 |
| yaw_id 主机，同版 MSVC 和 ASan | 编译退出 0。旧入口、发送接收进程退出 0。独立的 CAN3 首次查询断言发现 HAL 过滤及启动调用，运行退出 `-1073740791`。 | 编译、旧入口和新入口运行均退出 0。验证查询 CAN3、非法 ID 及两个有效端口均无启动，显式和旧入口交替或重复调用只启动一次，FIFO0 读取一次并按既有顺序分发两个回调。 |
| 两板独立 ARM 探针，Arm Compiler 6.21 | 真实目标后端及 HAL 编译、探针链接和对象重定位导出均退出 0。 | 同样均退出 0，ARM 检查无警告。H7 的链接图从实际 HAL IRQ 到唯一用户 FIFO0 回调，IRQ 对象仍有三路软件恢复调用；F4 的 `find_classic_port` 查找路径不再引用初始化，旧入口和显式入口都引用同一 `CanBus::init`。 |
| MDK 5.39 原样全量重建 `YawId` | 退出 2，固定缺 `startup_stm32f427xx.s`，2 错误、0 警告。 | 相同错误，候选 `can_bus.cpp`、`can_bus_impl.cpp` 与原应用已进入编译。 |
| MDK 5.39 原样全量重建 `tank_gimbal` | 退出 2，默认 ARM Compiler 5 不可用。 | 相同错误。本轮沿用上节的历史 AC6 诊断，不替换启动汇编或项目工具链。 |

主机最终编译没有警告，运行没有 ASan 诊断。主机 HAL 桩分别模拟 H7 RF0N 锁存和 F4 路由调用。探针仅做编译链接和调用边界核对。实际 RF0N 硬件时序、接线、完整固件和实机范围仍待验证。

主机检查在各自快照根运行。改前复现采用同一套新版夹具，`-BeforeExplicitApi` 只用于改前没有显式启动符号的 yaw_id 源，保留查询副作用的同一断言。

~~~powershell
pwsh -NoProfile -File MC_02/tests/classic_can/check.ps1 -Output "$out/host-mc"
pwsh -NoProfile -File yaw_id/tests/classic_can/check.ps1 -Output "$out/host-yaw"
~~~

各主机目录包含 `run.cmd`、编译和运行日志及退出码。原样重建在各自快照的 MDK-ARM 目录运行 `UV4.exe -r tank_gimbal.uvprojx -t tank_gimbal -j0 -o <log>` 或 `UV4.exe -r Hero_gimbal.uvprojx -t YawId -j0 -o <log>`。两个工程的输出均留在快照目录。日志为 `{before,after}-{MC_02,yaw_id}-keil.log` 和对应退出码。ARM 探针的 `arm-{mc02,yaw}-{before,after}/` 中有实际 `armclang`、`armlink`、`fromelf` 参数、退出码、链接图及重定位。

本次复审修改 MC_02 的 FDCAN 设备实现及现有主机夹具，修改 yaw_id 的 CAN 总线接口与单例实现四个文件，新增 [yaw_id 主机夹具](https://github.com/17369908298/ROBOT/tree/5a22a7a07174d60336e65e824f7c4df4ddb1ebd0/yaw_id/tests/classic_can)，并更新本说明。现役 GIMBAL、CHASSIS、共享契约、应用、设备控制、Keil 项目及个人配置均与复审前一致。回退复审时以证据目录的 `previous.patch` 和 `original-files/` 为准，保留原试点差异。

## MC_02 启动事务与诊断

本轮基线为已发布的 `5a22a7a07174d60336e65e824f7c4df4ddb1ebd0`。仅调整 MC_02 的 FDCAN 驱动、板内入口及夹具。生产代码仍未绑定或启动任何端口。

- [start_port()](../MC_02/user/core/HAL/FDCAN/interface/fdcan_bus.hpp#L46) 在板级外设初始化和回调注册之后由前台调用。驱动区分未启动、启动中、已就绪、可重试失败及回滚失败。配置校验、标准过滤器、全局过滤器、HAL Start 或通知失败均有阶段码。当前 HAL 的 Start 拒绝路径不改变外设启动状态，通知失败才调用 HAL Stop。Stop 成功可重试，失败时两条本口 IRQ 保持屏蔽，普通启动与发送无法继续。
- 启动期间暂时屏蔽本口 IT0/IT1，并保留已挂起的 RF0N。两条向量都会进入同一 HAL dispatcher，故只屏蔽一条不足以隔离 HAL 的清标志动作。端口发布就绪后才恢复原 NVIC 启用状态。PRIMASK 只围绕状态、向量切换和快照复制，HAL 配置、启动、通知和回滚在调用者原中断状态下执行。其他端口保持可用。
- [get_port_diagnostics()](../MC_02/user/core/HAL/FDCAN/interface/fdcan_bus.hpp#L48) 返回一致的按口快照，含状态、最近一次启动失败的阶段、HAL FIFO0 读取失败次数、FIFO0 丢失事件及 Bus-Off 转换事件数。RF0L 和 BO 分别在真实 HAL 清标志后交给 FIFO0 回调和 ErrorStatus 回调，各计一次。多个硬件事件可能合并到同一个已锁存标志，计数不是逐帧缺失数。Bus-Off 只记录变化，未加入自动重启或更改发送返回语义。
- FIFO0 16 帧预算、空读竞态修复及 1–32 次轮询的读取错误退避继续使用原流程。新增丢失通知独立于被退避暂时屏蔽的 RF0N。编译断言锁定 H7 HAL 的 0–8 未移位 DLC。

### 本轮最小验证

改前和改后分别使用同一提交归档的完整独立副本，候选只覆盖本轮文件。日志根目录为 `%TEMP%\classic-can-h7-start-20261209`。

| 检查 | 改前 / 改后 | 证据 |
| --- | --- | --- |
| MC_02 主机，MSVC 19.44.35217.0 x64、ASan | 两次编译和两次运行都退出 0。候选保留既有 FIFO 回归，并增加启动中两向量屏蔽、就绪后首帧处理、各 HAL 失败阶段、通知回滚成功后重试、Stop 失败后封锁本口、诊断及端口隔离断言。 | `host-before/`、`host-after/` 下的 `compile.log`、`run.log`、`run.stderr.log` 和退出码 |
| MC_02 ARM，Arm Compiler 6.21 | 两侧 FDCAN 驱动、真实 H7 HAL、真实 IRQ 源及探针编译均退出 0。探针链接及 IRQ 对象重定位导出也均退出 0。候选 map 中真实 HAL IRQ 分别链接到用户 FIFO0 与 ErrorStatus 回调。 | `arm-mc02-before/`、`arm-mc02-after/` 下的 `*.args`、`*.exit`、`probe.map` 和 `relocations.log` |

主机命令在两份快照的仓库根执行。

~~~powershell
pwsh -NoProfile -File MC_02/tests/classic_can/check.ps1 -Output "$out"
~~~

ARM 按对应日志目录的参数分别运行 `armclang`、`armlink` 与 `fromelf`。完整 Keil 目标此前已确认缺默认 ARM Compiler 5，本轮以独立 ARM 探针结束验证。整机固件、真实 RF0N/RF0L/BO 时序、Bus-Off 恢复、接线与上板测试尚未验证。生产工程配置和 Keil 个人设置保持原样。

## MC_02 电机 BSP 接口解耦

改前快照以 `5a22a7a07174d60336e65e824f7c4df4ddb1ebd0` 为底，完整叠加上节尚未提交的 FDCAN 加固差异。候选从同一完整快照覆盖 BSP 批次文件。原 FDCAN 改动和夹具字节保持一致。

| 文件 | 调用约定 |
| --- | --- |
| [MotorBase.hpp](../MC_02/user/core/BSP/Motor/MotorBase.hpp#L37) | `Parse(source, frame, received_ms)` 由调用方提供真实来源端口与接收时刻，BSP 不自行注册或启动端口。查询使用 `isConnectedAt(slot, now_ms)` 和 `getOfflineStatus(now_ms)`。旧 `isConnected(slot, id_ring)` 的第二参数是编号，保留旧名字会让编号隐式转换为时间，因此移除旧名字。采用同一 32 位毫秒时基的无符号差值，100 ms 整即超时，tick 0 可作为有效首帧时间。未收到反馈或槽号无效时返回未连接，原数值读取接口在无效槽号上返回零。若 ISR 与任务需要一致地传递反馈样本，调用层仍负责其已有的同步。 |
| [DmMotor.hpp](../MC_02/user/core/BSP/Motor/DM/DmMotor.hpp#L166) | 每个原型号显式注入一个 `ICanPort*`。反馈只接收所注入端口的标准数据帧。保留 RX 基地址加偏移、TX 各模式的原地址计算、MIT 打包与单位换算。位置速度按 IEEE-754 小端字节输出。校验槽号、标准 ID 和请求模式，发送入口直接返回端口的 `TxResult`。 |
| [DjiMotor.hpp](../MC_02/user/core/BSP/Motor/Dji/DjiMotor.hpp#L72) | 原型号显式注入一个端口，保持组帧的 1–4 通道，发送时返回 `TxResult`。反馈按来源和完整 ID 匹配，拒绝超宽 ID，避免先收窄到 16 位后误匹配。反馈以显式大端有符号字段解码，组帧字节与原协议一致。 |
| [Lk_motor.hpp](../MC_02/user/core/BSP/Motor/LK/Lk_motor.hpp#L11) | 每槽注入 `Route{port, receive_id, transmit_id}`，两者为实际 11 位 ID。原 `id` 决定发送槽位和 ID，`motor_index` 只做范围检查，现统一为一个 1-based `slot`。`ctrl_Torque(slot, torque)`、`On/Off/ClearErr(slot)` 和原有位置、发送入口返回 `TxResult`。收帧按来源与 ID 一并匹配，同 ID 可在不同端口独立使用。空路由发送返回 `NotStarted`，非法 ID 或槽号返回 `InvalidFrame`。 |

`getIsenable()/setIsenable()` 仍是调用者维护的布尔值。既有请求和状态回复的处理边界保留，队列接收成功或收到任意帧均不会自动改变该值。旧 MC_02 用户目录中的 `control.cpp` 和 `PowerLimitTask.cpp` 未列入 `tank_gimbal` 工程，本批保留旧示例。实际应用接入、回调绑定、生命周期和物理路由仍待单独处理。

### 最小验证

日志根目录为 `%TEMP%\classic-can-motor-bsp-20261209`。两个主机进程编译和运行均退出 0，最终无编译或 ASan 诊断。改前使用真实旧 BSP 和 StateWatch，仅在主机临时输出目录提供 CAN 类型、时钟桩和捕获旧发送调用的总线。改后使用同一份固定输入夹具和 `Mock ICanPort`。该对照覆盖 BSP 帧边界和反馈数值，硬件收发由独立 FDCAN 批次验证。

五条标准发送帧的源端口、ID、DLC 及全部数据字节一致。三类反馈的时间戳、角度、速度及温度或电流固定样本也一致。两份 `run.log` 的 SHA-256 均为 `f54baf59920dc84b627f9422b7b99ccb950a89a431dfb9b5da214a4bc60d9c7a`。候选还检查了从未反馈、tick 0、超时边界、时钟回绕、非法槽位、错误来源、同 ID 跨口隔离、非法 ID、空路由、LK 使能回复不刷新运动反馈，以及队列满、未启动与硬件错误的结果传递。

~~~powershell
pwsh -NoProfile -File MC_02/tests/classic_can/check_motor_bsp.ps1 -Source "$before/MC_02" -Output "$out/host-before" -Baseline
pwsh -NoProfile -File MC_02/tests/classic_can/check_motor_bsp.ps1 -Source "$after/MC_02" -Output "$out/host-after"
~~~

上述 MSVC 19.44.35217.0 x64 和 ASan 命令使用同一夹具。H723 探针使用 Arm Compiler 6.21、Cortex-M7、`-std=c++17` 和真实 STM32H723/HAL 头编译，退出 0，无诊断。探针实例化 DM、DJI、LK 所有现有型号并检查板内 `get_port()` 类型能作为 BSP 入口。完整命令和头依赖位于 `arm/compile.args`、`arm/probe.d`。ARM 本轮只验证编译，完整 Keil 的既有环境阻塞仍见前节。未接硬件、烧录或运行板上控制。

## MC_02 板内 Classic CAN 公共头

### Phase 0　基线与依赖

从 `388ba67684f4e3c8f7a0141935cabbe7ed055158` 的干净任务工作树开始。搜索 MC_02 的源代码、脚本和 Keil 工程，直接载入根目录公共头的生产引用只有 [fdcan_bus.hpp](../MC_02/user/core/HAL/FDCAN/interface/fdcan_bus.hpp#L3) 和 [MotorBase.hpp](../MC_02/user/core/BSP/Motor/MotorBase.hpp#L6)。FDCAN README 原另有一条指向根目录公共头的 Markdown 链接，构建不读取它。

### Phase 1　板内副本

将根目录 `shared/classic_can.hpp` 按字节复制到 [MC_02/user/core/HAL/Common/classic_can.hpp](../MC_02/user/core/HAL/Common/classic_can.hpp)。在工作树里两份原始文件的 SHA-256 均为 `3e5036f51ec96b43829999c3f610d5bc46b5f1e1f43d424cd7e5320b60a41520`，将 CRLF 规范为 LF 后也与基线 Git 对象内容相同。两处消费头仅替换 include 路径，[FDCAN 维护说明](../MC_02/user/core/HAL/FDCAN/README.md) 同步指向板内公共头。根目录公共头和其余工程保持原样。

### Phase 2　隔离验证

从同一个 Git 提交归档创建两份完整源码快照，改后只覆盖两处 include 和新头。第三份快照仅包含改后的 `MC_02/`，没有根目录 `shared/`。日志与退回本批改动所需的源文件指纹都在 `%TEMP%\classic-can-mc02-local-header-20261209`。

| 检查 | 结果与证据 |
| --- | --- |
| 三份快照的 FDCAN 主机夹具，MSVC 19.44.35217.0 x64 与 ASan | 编译、运行均退出 0，无编译或 ASan 诊断。三份 `run.log` 逐字节一致，SHA-256 为 `3a90e32c822e9262df7e212e3d0e85bb3820a5b8bb2e84f23c5dbf9408512a21`。见 `host-before/`、`host-after/`、`host-isolated/` 的日志和退出码。 |
| 三份快照的 H723 独立探针，Arm Compiler 6.21 | FDCAN 后端、真实 HAL 和 IRQ 源、FDCAN 探针及电机 BSP 探针均编译通过，FDCAN 探针链接和 IRQ 对象重定位均退出 0，无诊断。见 `arm-before/`、`arm-after/`、`arm-isolated/`。电机 BSP 探针仅编译。 |
| ARM 头依赖 | `arm-before/*.d` 包含根目录 `shared/classic_can.hpp`。两份候选的 FDCAN 和电机 BSP 依赖均只解析到板内公共头，独立快照也通过相同检查。 |

分别在完整快照和仅含 MC_02 快照的根目录运行现有主机入口。

~~~powershell
pwsh -NoProfile -File MC_02/tests/classic_can/check.ps1 -Output "$out"
~~~

ARM 实跑命令由日志目录中的 `arm-check.py` 记录。该脚本从各快照的 `tank_gimbal.uvprojx` 读取头搜索路径，使用 `armclang --target=arm-arm-none-eabi -mcpu=cortex-m7`、`armlink` 和 `fromelf --text -r`。各目录的 `*.args`、`*.d`、`*.exit` 和 `probe.map` 保存完整参数、依赖和结果。

### Phase 3　工程与中断引用

Keil 目标继续引用两个 FDCAN 后端源文件和现有 IRQ 源，沿用原有搜索路径。独立探针的链接图仍显示 HAL IRQ 调用 FIFO0 和 ErrorStatus 用户回调，现有 IRQ 对象保留三个 IT0 恢复入口的引用。Keil 在候选快照下运行 `UV4.exe -r tank_gimbal.uvprojx -t tank_gimbal -j0 -o <log>`，MDK 5.39.0.0 退出 2，报默认 ARM Compiler 5 不可用。见 `keil-tank_gimbal.log` 和对应退出码。完整固件和实机未验证。本批未增加生产启动、端口绑定或回调配置，也未实施后续 Phase 4–7。

## MC_02 FDCAN HAL 配置复核

配置核对采用参考仓库 `atat0819/2026_tank` 的固定提交 `e8809cfacf69ae995271f34f59d9e7a103ba488e`。参考工程的 `fdcan.c` 与当前提交的 `MC_02/Core/Src/fdcan.c` 一致，Git blob 均为 `6417a6c809b2e66d129c80c8e9163e92464342db`。 [参考配置](https://github.com/atat0819/2026_tank/blob/e8809cfacf69ae995271f34f59d9e7a103ba488e/tank_gimbal/Core/Src/fdcan.c)

现有驱动保留原 HAL 接口和过滤策略。主机夹具覆盖队列满、启动与回滚失败、有界排空、读取失败退避、丢帧事件、Bus-Off 转换和端口隔离。配置文件一致性仅用于源码核对，实际接线与运行行为待实板验收。

## MC_02 通用 CAN 离线边界

以 `f20cbbd7428298345c5583ba29f53f0748ef4cd7` 的干净任务工作树为基线。本批只修改 [FDCAN 主机夹具](../MC_02/tests/classic_can/host.cpp) 和本报告。已有队列、FIFO、诊断和端口隔离用例继续原样执行。

- 标准数据帧以空载荷和最大标准 ID `0x7FF` 验证收发。旧扩展帧发送样本继续通过。新增扩展 ID 最大值 `0x1FFFFFFF` 可发送，越界值 `0x20000000` 在发送和接收时均被拒绝。接收用例验证非法帧之后的标准帧仍正常交付。
- 四个回调槽可由不同的函数和 context 配对占用。相同函数配不同 context、相同 context 配不同函数均独立注册，完全相同的一对在满槽时仍按重复注册成功处理，且不增加实际回调次数。第五个不同配对被拒绝。实际处理一帧时，每个已注册配对各运行一次，溢出和启动后被拒绝的回调均未运行。启动后仍有空槽的端口也拒绝追加。

改前和改后快照来自同一份 `baseline.tar`。候选快照只覆盖 `host.cpp`。两份分别执行现有 MSVC 19.44.35217.0 x64 与 ASan 入口，编译和运行均退出 `0`，无编译或 ASan 诊断。候选保留基线两条通过记录，再追加新用例结果。日志位于 `%TEMP%\mc02-fdcan-review-59f0fcac` 的 `host-before/` 和 `host-after-offline-boundaries/`，各有 `compile.log`、`run.log`、`run.stderr.log` 和退出码。

在每份快照根目录复跑。Windows 归档可通过 Python 的 `tarfile.extractall(..., filter="data")` 解包。

~~~powershell
pwsh -NoProfile -File MC_02/tests/classic_can/check.ps1 -Output "$out"
~~~

只读核对了现有 `tank_gimbal` 的两份 FDCAN 编译单元与 IRQ 引用。上一批 Arm Compiler 6.21 探针编译、链接和重定位均退出 `0`。本批比对 57 个已验证的 ARM 源、头和 Keil 输入，内容一致，依赖清单见 `reused-arm-verified-inputs.txt`，沿用原始证据 `%TEMP%\classic-can-mc02-local-header-20261209\arm-after`。本轮在隔离基线快照重跑 `UV4.exe -r tank_gimbal.uvprojx -t tank_gimbal -j0 -o <log>`，退出 `2`，原因仍为缺少 ARM Compiler 5。日志见 `keil-tank_gimbal.log`。硬件收发、实车物理路由和设备反馈均未验收。
