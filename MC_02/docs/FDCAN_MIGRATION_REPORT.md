# MC_02 Classic CAN 迁移与验收

首轮迁移已提交并推送至 [7d3de32](https://github.com/17369908298/ROBOT/commit/7d3de32979aa146cd7b38f6b17da4a16fb857709)。本轮在同一任务工作树修复头文件搜索和 FIFO0 异常恢复。原 bxCAN 行为的对照基线为 [56856e5](https://github.com/17369908298/ROBOT/commit/56856e592c3f3a8f09007400fee2a916dbfe94d2)。完整 Keil 构建受既有工具链和 FreeRTOS 端口问题阻塞，实板项目待测。

## 架构与接收行为

- 逻辑 CAN 保留 CAN1/2/3 API。应用按口显式绑定，注册回调，再调用初始化并检查启动结果。默认三路未绑定。CubeMX 的三路外设初始化照常执行。主机映射仅用于对照。 [逻辑 CAN 接口](../user/core/HAL/CAN/interface/can_bus.hpp) · [绑定实现](../user/core/HAL/CAN/impl/can_bus_impl.cpp)
- Classic CAN 继续使用既有 FDCAN TX FIFO，发送返回值表示是否入队。FIFO0 仍为每路 16 个元素、每元素 8 字节。接收按本版 HAL 的原始 DLC 契约预留 64 字节，再验证格式、ID、帧类型和长度。默认过滤接受标准和扩展数据帧，拒绝远程帧。主机夹具直接注入远程头只验证转换。DM、DJI、LK 的帧格式、参数、路由、解析和 StateWatch 调用保持原样。 [FDCAN 实现](../user/core/HAL/FDCAN/impl/fdcan_device_impl.cpp) · [CubeMX 配置](../Core/Src/fdcan.c)
- 内部读取结果区分 `Empty`、`Rejected`、`Accepted` 和 `ReadError`。成功读取后才分发合法帧，拒绝帧也占一次读取预算。每次 IRQ 最多处理 FIFO0 配置容量，代码上限 64 次，当前为 16 次。HAL 出错立即结束本轮。显式 `receive()` 继续返回布尔值。 [接收结果](../user/core/HAL/FDCAN/impl/fdcan_device_impl.hpp)

### 中断、退避和诊断

1. HAL 在调用 FIFO0 回调前先清 RF0N。读取失败或预算用完仍有积压时，软件按物理口暂时屏蔽 RF0N，保留其他通知。后续恢复不依赖新帧到达。 [H7 HAL IRQ](../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c)
2. 默认任务在原 `osDelay(1)` 前扫描三个口，到期时挂起该口 IT0。一口最多保留一个恢复请求。现有 tick 为 1000 Hz，退避量按任务轮次数计算，实际延迟取决于调度。连续失败按 1、2、4、8、16、32 轮退避，然后维持 32 轮，成功读取即复位。仅预算耗尽时等待一轮。 [默认任务](../Core/Src/freertos.c) · [FreeRTOS 配置](../Core/Inc/FreeRTOSConfig.h) · [Arm CMSIS NVIC](https://arm-software.github.io/CMSIS_6/main/Core/group__NVIC__gr.html)
3. 三路 IT0 先调用 HAL，再处理软件恢复请求。FIFO 读取、BSP 回调和更新时间仍在 ISR。排空后重开 RF0N，恢复期间到来的新帧可用锁存的 RF0N 发出后续通知，空通知不分发。现有三路 IT0/IT1 抢占优先级均为 5，任务用短 PRIMASK 临界区保护状态与 pending。ISR 恢复路径无动态分配、阻塞、RTOS 调用或日志。 [IRQ 入口](../Core/Src/stm32h7xx_it.c) · [恢复实现](../user/fdcan_rx.cpp)
4. 每口提供 32 位接受、拒绝、HAL 读取失败和完成延迟排空计数，按模回绕，仅覆盖 FIFO0 IRQ 路径。未启用 RF0L 中断或新计数。实板单独观察 FIFO Lost Message 和抓包。软件可继续处理仍留在 FIFO 的帧，持续故障期间 FIFO 超容量时硬件仍可能丢帧。 [诊断接口](../user/fdcan_rx.h)

### 工程搜索路径

旧主机配置实测编译退出 0。`/showIncludes` 显示 `MC_02\MDK-ARM\../user/core/BSP/Common/StateWatch/state_watch.hpp`，确认目标头由工程目录间接解析。新脚本指定 `/I<board>\user`，两份日志显示各自快照的 `MC_02\user\../user/core/BSP/Common/StateWatch/state_watch.hpp`。BSP 头文件写法保留。Keil `Cads`、`Aads` 均添加 `..;../user;../user/core`。既有 `Application/User/FDCAN` 组的 9 个 C++ 文件实际生成 9 个目标文件。 [主机脚本](../tests/fdcan/check.ps1) · [Keil 工程](../MDK-ARM/tank_gimbal.uvprojx)

## 验证结果

证据位于 `%TEMP%\sentry-mc02-recovery-b5f3aeed`。改前从 `56856e5` 归档，改后从 `7d3de32` 单独归档并覆盖本批源码和夹具。主机两边共用候选测试夹具、输入和断言，生产头文件与实现分别来自各自源码快照。ARM 探针从候选快照读取 Keil 文件组、头文件路径和生产源。Keil 每次使用独立源码和构建输出，`RunUserProg2` 的命令为空。

| 验收 | 状态 | 证据 |
| --- | --- | --- |
| A1 Git 安全 | 通过 | 两个工作树起始干净。原任务 HEAD 与索引内容保留，人工工作区仍在 `56856e5`。 |
| A2 IncludePath | 通过 | MSVC 19.44.35217.0 x64 的旧路径对照和修订后的两份编译均退出 0。Arm Compiler 6.21 `-H` 显示候选快照路径。见 `host-legacy-include/compile.log`、`host-acceptance/{before,after}/compile.log`、`arm-final/*.log`。 |
| A3 BSP 收发对照 | 通过 | 两次编译、两次运行均退出 0，编译无警告，ASan 无报错。四条发送帧和一条 DM、DJI、LK 反馈轨迹逐字节一致，SHA-256 `f770f2d8029356fcbf4d212d29eba27a34a42d8ea26ac6ed1253b061bfe9eb40`。见 `host-acceptance/{before,after}/run.log`、`run.stderr.log`、`compile.exit`、`run.exit`。 |
| A4 FIFO0 及既有回归 | 主机通过 | 覆盖逻辑映射、无效 ID/句柄、重复绑定和注册、启动回滚、TX FIFO 忙、标准/扩展、远程/数据、DLC、无效帧、16 帧预算和顺序。 |
| A5 读取失败恢复 | 主机通过 | 无新帧时重试，原帧精确分发一次。持续失败退避到 32 轮，解除后恢复且没有重复挂起。 |
| A6 ISR 边界 | 主机和对象检查通过 | 验证回调在模拟 ISR 内、任务仅挂起 IRQ、每次入口处理有界。真实 IRQ 对象中的三个 IT0 入口调用顺序均为 HAL 在前、恢复在后。板上耗时待测。见 `arm-final/irq-relocations.log`。 |
| A7 多路隔离 | 主机通过 | FDCAN1 重试期间 FDCAN2 正常接收，FDCAN3 保持未绑定、未启动、计数为零。无效句柄无回退。 |
| A8 ARM 链接 | 通过 | Arm Compiler 6.21 编译和链接均退出 0，链接日志为空。真实 HAL、兼容层及 StateWatch 进入探针。映射表唯一有效 FIFO0 回调来自 `fdcan_rx.o`。`fromelf` 确认应用强符号与 HAL 弱符号。见 `arm-final/verified-symbols.txt`、`probe.map`、`*-symbols.log` 和 `*.exit`。 |
| A9 完整 Keil | 受阻 | MDK 5.39.0.0 原设置均退出 2，缺 ARM Compiler 5。临时 AC6 对照也均退出 2，Keil 两侧均有 161 个错误，含 `error:` 的 164 条日志记录及次数相同，主要为 FreeRTOS RVDS 的 `__forceinline` 等问题，`freertos.c` 也受阻。候选 9 个兼容层对象、真实 IRQ 与真实 HAL 对象已生成。没有完整固件 AXF 或可比较的固件资源与静态栈结果。见 `keil-{base,candidate}-original.log`、`keil-base-ac6.log`、`keil-candidate-ac6-final.log` 和同名 `.exit`。 |
| A10 文档 | 已更新 | 本报告记录实现、复跑、实板清单和回退。 |
| A11 实板验收 | 待实测 | 初始化、收发链路、异常恢复、实际电机反馈、IRQ 占用待测。 |

固定轨迹如下，三个 StateWatch 时间戳均为 42。

~~~text
TX CAN2 201 8 00 00 80 3F 00 00 00 00
TX CAN1 200 8 FF 85 00 00 00 00 00 00
TX CAN2 141 8 A1 00 00 00 9C FF 00 00
TX CAN1 142 8 A1 00 00 00 C8 00 00 00
RX ticks 42 42 42, angles 0x1.67e39e0000000p-9 0x1.7016000000000p+5 0x1.9992000000000p+4
~~~

### 复跑命令

`$before` 和 `$after` 是上述独立快照的仓库根目录，`$out` 为日志根目录。完整参数由主机 `run.cmd` 与 ARM `*.args.json` 留存。

~~~powershell
pwsh -NoProfile -File "$after\MC_02\tests\fdcan\check.ps1" -Baseline "$before\MC_02" -Candidate "$after\MC_02" -Output "$out\host-acceptance"
pwsh -NoProfile -File "$after\MC_02\tests\fdcan\check_arm.ps1" -Candidate "$after\MC_02" -ArmBin 'D:\ARM\ARMCLANG\bin' -Output "$out\arm-final"
# 在各独立快照的 MC_02\MDK-ARM 目录执行
Start-Process 'D:\UV4\UV4.exe' -ArgumentList '-r tank_gimbal.uvprojx -t tank_gimbal -j0 -o build.log' -WindowStyle Hidden -PassThru -Wait
~~~

- ARM 探针使用 `--target=arm-arm-none-eabi -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -fshort-wchar -fshort-enums -DUSE_HAL_DRIVER -DSTM32H723xx`，C++ 用 `-std=c++17`。探针提供入口、三个句柄和固定 tick，链接真实 FDCAN HAL 和候选实现。实际 `stm32h7xx_it.c` 单独编译并验证每个 IT0 入口的句柄和调用顺序。由于 `armlink` 在消除未用节前检查所有未定义符号，探针按对象分开检查，避免加入整板 IRQ 的 DMA、串口和 USB 依赖。 [ARM 脚本](../tests/fdcan/check_arm.ps1) · [Arm 对 L6218E 的说明](https://support.arm.com/documentation/109446/latest/Linker-Errors-and-Warnings/List-of-the-armlink-error-and-warning-messages)
- Keil 的 AC6 对照仅在两份临时副本设置 `pArmCC`、`pCCUsed` 和 `uAC6`，并复制同一历史项目的 `D:\RMCODE\2026_tank\tank_gimbal\MDK-ARM\startup_stm32h723xx.s`，SHA-256 为 `73781bf845378803e9b8c61afb4af7b6b617f3967eac353ee4744d9181df1e10`。该历史项目的 `fdcan.c` 和 HAL FDCAN 源文件与本项目哈希相同，Cube 固件版本皆为 1.12.1。本 Git 基线缺少启动汇编，原工程的启动字节和栈/堆配置仍待确认。工作树中的编译器、启动、FreeRTOS 端口、链接和优化设置保持原样。

## 独立实板验收清单

| 外设 | MCU RX | MCU TX |
| --- | --- | --- |
| FDCAN1 | PD0 | PD1 |
| FDCAN2 | PB5 | PB6 |
| FDCAN3 | PD12 | PD13 |

这些引脚来自 CubeMX。外部收发器型号、使能引脚、CANH/CANL 接口、终端和设备的实际逻辑映射均待原理图或实物确认。名义位率为 1 Mbit/s，实际波形待测。 [CubeMX 工程](../tank_gimbal.ioc)

- [ ] 初始化。先在隔离总线上使用分析仪，确认三路 CubeMX 初始化、收发器使能与端接。按实物证据逐一绑定并注册回调，检查过滤、启动结果和未绑定口状态。
- [ ] 发送。抓取不同标准 ID 的 8 字节数据帧和连续发送流，核对 ID、DLC、数据及顺序。记录 TX FIFO 满、HAL 发送失败时的返回值。
- [ ] 接收。抓取标准帧、连续帧、DLC 0/8 边界和无效帧，复核 FIFO0 IRQ、回调次数、顺序和两路独立接收。
- [ ] 异常。在隔离诊断配置下检查 FIFO 满/Lost Message、单次及持续 HAL 读取失败、解除后无新帧恢复。记录 IRQ 占用、各口统计和总线抓包。
- [ ] 电机 BSP。在经授权的独立电机测试台采集一组指令与反馈，记录在线状态、反馈戳、连续运行和通信异常前后的状态。附 CAN 抓包及示波器或逻辑分析仪记录。

## 本轮文件与回退

| 状态 | 文件 | 职责与接口 |
| --- | --- | --- |
| 修改 | `Core/Src/freertos.c` | 默认任务调用调度入口，任务接口和周期照旧。 |
| 修改 | `Core/Src/stm32h7xx_it.c` | 三路 IT0 的 USER CODE 尾部调用恢复，保留 IRQ 签名。 |
| 修改 | `MDK-ARM/tank_gimbal.uvprojx` | 显式设置 Cads/Aads 头文件路径。 |
| 修改 | `user/core/HAL/FDCAN/impl/fdcan_device_impl.hpp` | 内部 `RxResult` 区分四种结果，保留公开驱动 API。 |
| 修改 | `user/core/HAL/FDCAN/impl/fdcan_device_impl.cpp` | 区分空 FIFO 和 HAL 读取错误，保留布尔接收接口。 |
| 修改 | `user/fdcan_rx.cpp` | 每个物理口有界恢复、退避和统计，保留强 FIFO0 回调签名。 |
| 新增 | `user/fdcan_rx.h` | 板内 C/C++ 调度入口及物理端口诊断接口。 |
| 修改 | `tests/fdcan/check.ps1` | 显式主机 include、详细日志和隔离根目录检查。 |
| 修改 | `tests/fdcan/fdcan.h` | 主机夹具添加 CMSIS/NVIC 和 RF0N 测试桩。 |
| 修改 | `tests/fdcan/host.cpp` | 模拟 IRQ、读取失败、16 帧预算、状态隔离和恢复。 |
| 修改 | `tests/fdcan/arm_link_probe.cpp` | 触达三路恢复和诊断入口。 |
| 新增 | `tests/fdcan/check_arm.ps1` | 参数化 ARM 编译、链接、强弱符号和 IRQ 重定位检查。 |
| 修改 | `docs/FDCAN_MIGRATION_REPORT.md` | 记录实际验收和回退。 |

- Branch 为 `codex/feat-mc02-fdcan-compat`，本轮修复前的 HEAD 为 `7d3de32979aa146cd7b38f6b17da4a16fb857709`。
- Working tree 位于 `D:\RMCODE\SENTRY-worktrees\feat-mc02-fdcan-compat`。验收时有 11 个已跟踪文件修改和 2 个新增文件，索引为空。文件见上表，无删除。
- 回退已提交的二次修复时，先核对并备份相关工作区差异，再用 `git revert` 撤销本轮提交。首轮迁移保留在父提交 `7d3de32`。
