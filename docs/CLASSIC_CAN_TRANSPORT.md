# Classic CAN 跨 MCU 试点

本批工作树从远程 main 的 `56856e592c3f3a8f09007400fee2a916dbfe94d2` 创建。`850edc5` 的分支内容未纳入本批。人工主工作区在启动前完成了外部备份及恢复验证。Git 范围为试点和本说明。

| 工程 | Keil 目标 | MCU | 当前接收配置和归属 |
| --- | --- | --- | --- |
| `yaw_id` | `YawId` | STM32F427IIHx | CAN1/FIFO0，CAN2/FIFO1。入口仍在应用的 HAL 回调，原处理路径可独立使用。 |
| `MC_02` | `tank_gimbal` | STM32H723VGTx | 三路 FIFO0 各 16 元素，FIFO1 无元素。端口须由板级显式启动，实际逻辑映射待接线确认。 |
| `GIMBAL` | `Hero_gimbal` | STM32F427IIHx | CAN1/FIFO0，CAN2/FIFO1。保持现有实现，后续需单独迁移审查。 |
| `CHASSIS` | `Board_C_F407` | STM32F407IGHx | CAN1/FIFO0，CAN2/FIFO1。保持现有实现，后续需单独迁移审查。 |

## 接口与行为边界

- [Classic CAN 契约](../shared/classic_can.hpp) 只依赖标准 C++ 头。校验 0–8 字节 DLC、11 位标准 ID 和 29 位扩展 ID。`Queued` 表示控制器接收了请求。错误分别是未启动、非法帧、队列满和其他硬件错误。Bus-off 仍由各后端的诊断处理。
- 每个端口有独立回调集合，注册传入回调和 context。回调以该端口为来源，帧的引用仅在回调期间有效。通过 context 匹配一组设备时仍需按端口及协议 ID 分发。
- `yaw_id` 通过 `find_classic_port()` 无副作用地查找已配置的 bxCAN 端口。新代码可显式初始化，原应用继续沿用既有总线初始化入口。它复用原发送邮箱和唯一 FIFO 读取路径。旧布尔发送、旧回调，以及校准应用的时序和参数保持原样。 [bxCAN 接口](../yaw_id/user/core/HAL/CAN/interface/can_bus.hpp)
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
- **yaw_id** 的 [find_classic_port](../yaw_id/user/core/HAL/CAN/interface/can_bus.cpp#L20) 只查找端口。CAN3 和无效编号返回空指针，查询 CAN1/CAN2 也不配置或启动硬件。采用新接口的板级代码可在 `MX_CAN1_Init()` 和 `MX_CAN2_Init()` 后显式调用 [initialize_classic_bus](../yaw_id/user/core/HAL/CAN/interface/can_bus.cpp#L15)。原 `get_can_bus_instance()` 仍自动初始化，两条入口共用 [CanBus::init](../yaw_id/user/core/HAL/CAN/impl/can_bus_impl.cpp#L27) 的一次性标志。原应用的初始化顺序、邮箱、接收 FIFO 和回调路径保持。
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

本次复审修改 MC_02 的 FDCAN 设备实现及现有主机夹具，修改 yaw_id 的 CAN 总线接口与单例实现四个文件，新增 [yaw_id 主机夹具](../yaw_id/tests/classic_can)，并更新本说明。现役 GIMBAL、CHASSIS、共享契约、应用、设备控制、Keil 项目及个人配置均与复审前一致。回退复审时以证据目录的 `previous.patch` 和 `original-files/` 为准，保留原试点差异。
