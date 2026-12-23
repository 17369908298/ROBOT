# GIMBAL 向 MC_02 迁移方案与计划

编制于 2026-12-10。基线为本地 `main` 的 `ac29a67b031628e48f65a20723fa46c5cb1a165d`。

## 1. 换板需求与本文件范围

用户要求以本地 `main` 的 GIMBAL 工程作为应用基线，单独更换为 MC_02 板卡。应用源码、任务组织和调度要求、控制参数、通信协议以及现有保护逻辑均沿用 GIMBAL 的版本。MC_02 的 H723 工程用来确认新板卡的构建和板级支持。两者均以 `ac29a67b031628e48f65a20723fa46c5cb1a165d` 为本地版本依据。

下文的 M0–M4 记录 MC_02 的板级预验证，包括 Keil 构建、独立 FDCAN 内部回环和只读诊断。这些验证目标与现役 GIMBAL 应用分开，构建通过只表明测试目标可生成固件。整套 GIMBAL 应用尚未在 MC_02 上完成迁移。本文的实施范围限于通用板级支持及独立非执行器验证，未实施瞄准、发射和执行链在新板上的接入。

## 2. 本地基线核对

| 项目 | 当前事实 | 对迁移的影响 |
| --- | --- | --- |
| MC_02 目标 | `tank_gimbal` 使用 STM32H723VGTx，工程已选择 Arm Compiler 6.21，但还引用 FreeRTOS 的 RVDS 移植层和已删除的库文件。 | 首批先修复项目清单和工具链，保持 CubeMX 外设配置和任务入口原样。 |
| MC_02 启动与任务 | 本机有 `startup_stm32h723xx.s`，仓库的 `*.s` 规则忽略了它。当前 FreeRTOS 入口只创建默认任务。 | 需要为启动汇编明确可追溯的来源和版本。干净源码重建不能依赖原工作区的忽略文件。 |
| MC_02 通信库 | 本地提交包含更换后的 UART 封装及本地 FDCAN 实现。 | 以该份库和 H723 生成代码核对实际可用的接口及回调。先沿用现有实现，发现可复现故障再单独修。 |
| GIMBAL 目标 | `Hero_gimbal` 使用 STM32F427IIHx。现有任务、通信与板级库分别列入 Keil 工程。`host_communication.cpp` 同时依赖 USB CDC、机器人状态和控制配置。 | 从工程引用确认共享协议、纯数据转换与板级依赖的边界。只读遥测可单独复用纯编解码。业务任务和配置保持在源工程。 |
| 已有构建证据 | 上次隔离副本的改前 `user/core`、工程文件、启动汇编和任务入口与当前本地工作区逐字节一致。Keil 5.39 / Arm Compiler 6.21 下，改前为 242 个错误、51 个警告。修复副本为 0 错误、2 警告，生成 AXF、HEX、MAP。 | 修复副本提供 M1 参考。该成功结果还需从本地版本的独立源码副本复现。两条警告来自 ADRC 忽略 `[[nodiscard]]` 返回值。 |

源码入口见 [MC_02 Keil 工程](../MC_02/MDK-ARM/tank_gimbal.uvprojx) · [MC_02 默认任务](../MC_02/Core/Src/freertos.c) · [MC_02 UART 接口](../MC_02/user/core/HAL/UART/interface/uart_bus.hpp) · [GIMBAL Keil 工程](../GIMBAL/MDK-ARM/Hero_gimbal.uvprojx) · [GIMBAL 上位机接口实现](../GIMBAL/communication/host_communication.cpp)

本机证据位于 `D:/RMCODE/SENTRY-worktrees/mc02-keil5-adapt-3145ab2e/`，包括 `keil-before.log`、`keil-after.log`、`removed-keil-references.txt` 和 `excluded-from-target.txt`。这些文件用于回看旧结果，后续重建只使用本批固定的源码与工具链输入。

## 3. 板级预验证边界

| 层级 | 处理方式 |
| --- | --- |
| 板级与工具链 | 保留 MC_02 的 H723 时钟、引脚、DMA、IRQ 和 CubeMX 生成代码。将启动文件、Keil 目标、编译器及 FreeRTOS 移植层作为独立构建改动审查。 |
| 通用通信 | 保留本地 MC_02 的 UART、USB CDC 和 FDCAN 后端。先用独立节点验证各通道，应用层只调用确认过的接口。 |
| 协议与状态 | 仅复用只读遥测所需的纯数据布局和转换，使用固定输入逐字节对照。保留现有 `Snapshot` 的单次读写语义。分别核对生产者、时间戳及失效判定，不假定跨通道同步。 |
| 工程范围 | GIMBAL、CHASSIS 及两个板级库保留原样。新增源码先加入独立的非执行器验证 Target，确认最小依赖后再更新 MC_02 工程清单。 |

[原工程架构索引](ARCHITECTURE.md) · [数据依赖与采样合同](CONTROL_DATA_DEPENDENCIES.md)

## 4. 板级预验证批次与验收

| 批次 | 工作和涉及范围 | 通过条件 |
| --- | --- | --- |
| **M0 固定基线** | 记录本地 `main` SHA、编译器与 Device Pack、实际编译清单、ignored 启动文件及旧构建证据。将 `.uvprojx` 中已删除、仅显示、参与编译的条目分别登记。 | 独立源码副本可重建改前输入。能逐项解释本机文件来源和已有失败。 |
| **M1 复现 Keil 构建** | 在 `MC_02/MDK-ARM/` 和 FreeRTOS 移植层内落实已验证的 AC6、C++17 与移植层配置。固定可用的启动汇编及许可来源，清理陈旧引用，明确哪些历史源留在工程树但不编译。 | Keil 5.39 / AC6.21 从干净副本重建 `tank_gimbal`，产出 AXF、HEX、MAP，逐条登记警告。对比 Keil 编译清单和链接映射，启动与任务入口来源明确。 |
| **M2 通用通信** | 核对本地 UART、USB CDC 和 FDCAN 接口及回调归属。先跑离线测试，再用独立节点验证基础收发、通道隔离、错误统计。对需要复用的只读遥测用合成数据做编解码对照。 | 记录对端实际接收、逐字节数据一致性、断线或无应答与恢复后的观察。FDCAN 提交发送请求与对端实收分别判定。台架没到位则标为待验收。 |
| **M3 只读采集与诊断** | 在独立任务中加入选定的只读传感器采集与状态发布。记录每条数据的单位、采样点、时基、有效标志及回调上下文。按目标板核对 DMA 缓冲区归属。如后续启用 D-Cache，将一致性作为单独验证项。 | 回放与独立台架记录覆盖时间戳回绕、超时、断线后失效和恢复后的重新发布。单通道一致性与跨通道时间关系分别记录。 |
| **M4 集成和资源复核** | 合并已验证的非执行器模块，保存 Keil 目标与 MAP。对比 M1 和集成版本在空载、通信负载下的 RAM/Flash、任务栈余量、周期和抖动。 | 干净重建和相关回归通过，资源结果满足实施前依据 M1 测量确定的验收限值。所有批次能独立回退。 |

**首批执行 M0 → M1。** M1 通过后再开始 M2。硬件、版本或数据来源不清楚时停在对应批次，继续保留已有构建和离线结果。

## 5. 变更管理和结果记录

- 按本地 `main` 固定 SHA 从独立工作树实施，保护人工工作区中的 Keil 调试设置和未提交文件。逐批审查 `.uvprojx`、输入文件和生成路径。
- 改前、改后使用各自完整的隔离源码，记录 Git SHA、命令、工具链、退出码、日志及覆盖范围。分别报告 Keil 完整重建、主机回归、独立台架测试。编译通过不代替运行证据。
- 每批按路径记录改变，复核 `GIMBAL/`、`CHASSIS/` 及其板级库没有改动。回退只撤销当前批次。原 GIMBAL 工程保留作为对照。

## 6. 首批实施记录

实施起点为本地 `main` 的 `ac29a67b031628e48f65a20723fa46c5cb1a165d`。以 GIMBAL 的 Keil 工程组织为参考，MC_02 的 H723 CubeMX 启动、默认任务、FDCAN 与 UART 源码沿用本地版本。

### M0 和 M1

- 采用 Keil MDK 5.39、Arm Compiler 6.21 与现有 STM32H7 Device Pack 配置。`tank_gimbal` 将 C++ 标准设为 C++17，并使用 STM32CubeH7 V1.12.1 随附的 FreeRTOS V10.3.1 兼容移植层。
- 将已经用于本机工程的 `startup_stm32h723xx.s` 纳入源码。与 STM32CubeH7 V1.12.1 原版逐项对比后，保留本地的 `Stack_Size = 0x10000` 和 `Heap_Size = 0x20000`。`.gitignore` 仅增加该启动文件的例外。
- 清理 15 条已不存在的工程文件引用。19 个旧源文件保留在工程树，不参与当前目标编译。`GIMBAL/`、`CHASSIS/`、`MC_02/Core/` 和 `MC_02/user/core/` 保持基线内容。

### M2 单帧内部回环

在隔离 MC_02 源码副本中运行 `python MC_02/tests/fdcan_loopback/prepare_keil.py`，生成 `MC_02/MDK-ARM/fdcan_loopback.uvprojx`。该目标只使用 MC_02 板级、RTOS 和 HAL 输入。生成器用回环入口替换默认任务源文件，生产 `tank_gimbal` 目标继续链接原来的 `freertos.o`。

回环入口使用 FDCAN1 的内部回环模式。它提交一帧普通 Classic CAN 数据，在 100 ms 内轮询 FIFO0，并逐项比对帧类型、ID、DLC 和全部 8 字节，随后停止该端口。独立台架运行时观察 `mc02_loopback_result`，`LOOPBACK_PASS`（`1`）为通过，其余结果区分初始化、发送、超时、报文比对和停止失败。试验只使用未连接外部总线或执行器的独立板。

| Keil 目标 | 构建结果 | 证据 |
| --- | --- | --- |
| `tank_gimbal` | 退出 1，0 错误、2 警告，AXF / HEX / MAP 均生成。 | 两条警告是 ADRC 忽略 `[[nodiscard]]` 返回值。MAP 显示 `MX_FREERTOS_Init` 来自 `freertos.o`。 |
| `fdcan_loopback` | 退出 0，0 错误、0 警告，AXF / HEX / MAP 均生成。 | MAP 显示 `MX_FREERTOS_Init` 和 `mc02_loopback_result` 来自 `fdcan_loopback.o`。 |

实际命令为 `UV4.exe -r <project>.uvprojx -t <target> -j0 -o <log>`。两份日志和构建产物保存在 `D:/RMCODE/SENTRY-worktrees/mc02-migration-build-5875ac8a/`。本轮只进行了必要的两次重建及链接核对。实板回环仍待运行，M3 和 M4 尚未开始。

## 7. M3 独立板级诊断

FDCAN 实板回环仍待验收。本批独立完成只读状态采集的工程接入和构建，未把尚待验证的通道作为新任务输入。

`board_diagnostics` 目标沿用 MC_02 的时钟、USB CDC 初始化、FreeRTOS 和启动文件。在替代入口中创建一个低于普通优先级的诊断任务，按 1 kHz kernel tick 约每 100 ms 采样一次。该目标通过 Keil Watch 查看状态。USB 字段来自设备栈的配置状态。台架使用独立非执行器板。

| Watch 项 | 含义 |
| --- | --- |
| `mc02_diagnostics_task_created` | `1` 表示诊断任务创建成功。 |
| `mc02_board_diagnostics.sequence` | 偶数且非零表示一次完整发布。奇数时任务正在写入。跨多次读取应核对序号相同。 |
| `mc02_board_diagnostics.board_tick_ms` / `kernel_tick` | 分别为 HAL 的毫秒时基与 FreeRTOS 的 tick 计数，取值前后相邻，各自独立。 |
| `mc02_board_diagnostics.interval_ms` | 两次 HAL 取样的无符号差值。第一笔用于初始化。从第二笔开始观察采样间隔并记录抖动。 |
| `mc02_board_diagnostics.minimum_stack_free_bytes` | CMSIS-RTOS2 返回的诊断任务历史最少剩余栈，单位是字节。 |
| `mc02_board_diagnostics.usb_configured` | USB 设备栈报告 `USBD_STATE_CONFIGURED` 时为 `1`。实板核对插拔后的变化。 |

在隔离 MC_02 副本运行 `python MC_02/tests/fdcan_loopback/prepare_keil.py board_diagnostics`，然后用 Keil 重建生成的 `board_diagnostics.uvprojx`。原脚本无参数仍生成 `fdcan_loopback` 项目。

本轮只重建了 `board_diagnostics`。Keil 5.39、Arm Compiler 6.21 退出 `0`，0 错误、0 警告，生成 AXF、HEX 和 MAP。静态链接报告列出 Code 49,204 B、RO 920 B、RW 256 B、ZI 242,872 B。这里的 ZI 包含既有堆、栈等静态预留。构建不提供任务运行时栈余量、周期抖动或 USB 插拔结果，这些留待实板确认。日志和产物位于 `D:/RMCODE/SENTRY-worktrees/mc02-board-diagnostics-634ec83d/`。

## 8. M4 合并验证与台架状态

新增 `board_validation`，只编入 MC_02 的板级、HAL、RTOS 和两项验证源码。目标在启动时执行一次 FDCAN 内部回环，然后创建只读诊断任务。回环失败结果仍保存在 `mc02_loopback_result`，诊断任务仍可发布采样状态。正常 `tank_gimbal` 未加入这两个验证入口。

从本轮独立源码副本运行 `python MC_02/tests/fdcan_loopback/prepare_keil.py board_validation`，用 Keil 5.39 / Arm Compiler 6.21 重建一次。退出 `0`，0 错误、0 警告，生成 AXF、HEX、MAP。已核对 MAP 中的合并入口及三个 Watch 符号，也核对两个旧验证目标的生成清单。原有验证目标未重复构建。

| 目标 | Code | RO | RW | ZI |
| --- | ---: | ---: | ---: | ---: |
| M1 `tank_gimbal` | 48,748 B | 956 B | 256 B | 242,848 B |
| M3 `board_diagnostics` | 49,204 B | 920 B | 256 B | 242,872 B |
| M4 `board_validation` | 50,508 B | 936 B | 256 B | 242,872 B |

M4 相对 M1 的静态差异为 Code +1,760 B、RO −20 B、RW 0 B、ZI +24 B。运行时栈余量与采样抖动还要用实板数据验收。

### 实板验收状态

用户确认了独立 MC_02 测试板及临时烧录授权。J-Link 可识别，测得目标参考电压约 3.3 V。通用 Cortex-M7 / SWD 1,000 kHz 和 STM32H723VG / SWD 100 kHz、5,000 kHz 均未连接到 CPU。设备专用连接在复位下仍报告 `Failed to initialize DAP`。备份脚本在首次停止 CPU 的命令处退出，未读取或写入 Flash。实板回环、约 100 ms 状态更新、USB 插拔和实时栈数据均待验证。

`board_validation.log`、Keil 工程与产物位于 `D:/RMCODE/SENTRY-worktrees/mc02-board-validation-359f930d/`。连接与备份尝试日志位于该目录的 `bench/` 子目录。

重新核对换板基线时，GIMBAL、CHASSIS、MC_02 Core 与板级库相对 `ac29a67` 的内容无差异。随后以 STM32H723VG / SWD 100 kHz 重试，VTref 为 3.319 V，仍无法初始化 DAP。连接在 Flash 备份前中止，日志为 `bench/backup-recheck-43158f6c.log`。

### 实板复测结果

- SWD 已恢复。J-Link 确认了 STM32H723 和 1 MiB Flash，先读取并逐字节验证原固件备份。临时固件只下载到芯片 Flash，试验后恢复并逐字节验证了完整的原 Flash，随后复位运行。
- 首次上板时，单帧 FDCAN 内部回环报告 `LOOPBACK_PASS`。诊断任务已创建，但未发布采样，三个断点的 PC 均落在 `USB_CoreInit` 内。随后仅在独立 `board_validation` 目标里去掉 USB 初始化调用，保留单独的 `board_diagnostics` 目标及正常工程入口。重新构建的合并目标为 0 错误、0 警告。USB 初始化停滞的原因和实际通道通信仍待核验。
- 使用调整后的合并验证固件重测一次。三次读数的发布序号为 12、24、34，采样间隔字段均为 100 ms，最小剩余栈为 412 B（配置 512 B），FDCAN 结果均为 `LOOPBACK_PASS`。本次为短时、空载独立台架观察。
- 最终构建与台架证据位于 `D:/RMCODE/SENTRY-worktrees/mc02-board-validation-bench-6e8a38e6/`。实测数据见 `bench/validation-measurements.json`，烧录和恢复分别见 `bench/program-sample.log`、`bench/restore.log`。

## 9. M5 GIMBAL 应用层全量迁移

在 `codex/feat-mc02-local-migration` 工作树（起点 `ac29a67` + M0–M4 成果）上完成了 `GIMBAL` 应用层向 `MC_02`（STM32H723VG）的全量迁移，保持 `GIMBAL/`、`CHASSIS/` 和 `shared/` 原样未改。

### 9.1 硬件与外设映射

| 子系统 | 原 GIMBAL (F427) | 现 MC_02 (H723) | 说明 |
| --- | --- | --- | --- |
| DM 基座 / Pitch / Roll | CAN1 (`base` 3/2, `pitch` 5/4, `roll` 7/6) | **FDCAN1** (`PD0/PD1`, Classic 1 Mbps) | `J6006_2EC` / `J4310_2EC`（含 2EC 无符号输出编码器解码），3 时隙 3 ms 周期 |
| Yaw (GM6020) + 摩擦轮 (3×GM2006) + 拨盘 (LK4005) | CAN2 (`0x206`/`0x1fe`, `0x201..0x203`/`0x200`, `0x141`) | **FDCAN2** (`PB5/PB6`, Classic 1 Mbps) | 提交 `945b9e3` 将 3×`GM2006<3>`（`reduction_ratio = 1.0`）合回 `FDCAN2`，沿用 `GIMBAL` 3 时隙布局；`LK4005` 显式绑定 `HAL_Fdcan2` |
| 预留总线 | — | **FDCAN3** (`PD12/PD13`, Classic 1 Mbps) | 预留暂未挂载电机 |
| DT7 遥控器 | USART1 | **UART5** (`PC12/PD2`, 100k 9E2, DMA Normal) | `HAL_UARTEx_ReceiveToIdle_DMA` |
| 主云台 IMU (HI12) | UART7 | **UART7** (`PE7/PE8`, 921600 8N1, DMA **Normal**) | `usart.c` 中 `hdma_uart7_rx` 由 Circular 改为 Normal 以匹配 `StartRx` 重装 |
| 基座 IMU (HI12) | USART6 | **USART10** (`PE2/PE3`, 256000 8N1, DMA Normal) | `HAL_UARTEx_ReceiveToIdle_DMA` |
| 双板通信 (CHASSIS↔GIMBAL) | USART3 (Circular RX DMA) | **USART1** (`PA9/PA10`, 230400 8N1, DMA **Circular** RX + TX) | `usart.c` 配置为 `230400 8N1`（对齐 `CHASSIS` `USART6` 与协议规范），`hdma_usart1_rx` 设为 Circular 以匹配 `shared/boards_communication.cpp` 512 B 环形缓冲 |
| VOFA 调试输出 | UART8 DMA | **SEGGER RTT 上行通道 1 (`"VOFA"`)** | `SEGGER_RTT_MODE_NO_BLOCK_SKIP` 非阻塞 JustFloat，不占用额外串口 |
| 上位机 USB CDC | USB_OTG_FS (`hUsbDeviceFS`) | **USB_OTG_HS 嵌入式 FS PHY (`hUsbDeviceHS`)** | 接入 `Sentry_UsbRx` / `Sentry_UsbDisconnected`；`HAL_PCD_MspInit` 补齐 PA11/PA12 AF10、等待 `PWR_FLAG_USB33RDY`（20 ms 上限）并关闭 ULPI 时钟；保留 `MC02_ENABLE_USB_HOST_COMM` 宏开关（默认 `1`） |

### 9.2 板级驱动与内存布局修复

- **MC_02 板级库对齐**（仅改 `MC_02/user/core/`，不触碰 `GIMBAL/user/core/`）：
  - 复制 `Alg/Omni/*.hpp`（13 个头文件）至 `MC_02/user/core/Alg/Omni/`。
  - `MotorBase.hpp` 补齐 `feedback_tick_[]`、`getFeedbackTick()`、`hasFeedback()` 与可选 `ValueType` 模板参数。
  - `DjiMotor.hpp` 补齐 `GM6020`/`GM2006` 的 `fdcan_device_id`、`GM2006` 的 `reduction_ratio`、首帧 `add_angle` 防跳变保护与帧合法性检查，去掉 `#define PI` 宏污染。
  - `DmMotor.hpp` 补齐 `J6006_2EC`/`J4310_2EC`、`unsigned_output_encoder_` 解码、`getError()` 与 `ctrl_Mit` NaN 防护。
  - `Lk_motor.hpp` 修正速度单位换算（协议为转子轴 `deg/s`，补正 6× 系数）、补齐非运动应答帧过滤（仅 `0x9C` 与 `0xA1..0xA8` 更新状态）并新增 `fdcan_device_id` 构造参数取代原 ID 硬编码分流。
  - `HI12Base.hpp` 补齐 `GetFeedbackTick()`。
- **STM32H723 DMA RAM 放置**：`tank_gimbal.uvprojx` 取消默认 DTCM (`0x20000000`) 勾选，仅启用 AXI SRAM (`0x24000000`, 320 KB)，确保所有 UART DMA 缓冲区（`dma_ring`、`tx_bytes`、`rx_dt7`、`rx_main_imu`、`rx_base_imu`）与 USB 缓冲全部位于 DMA1/DMA2 可访问地址空间（D-Cache 未开启）。
- **Keil 工程更新（`MC_02/MDK-ARM/tank_gimbal.uvprojx`）**：新增 `SENTRY_GIMBAL` 宏、`-fno-finite-math-only` 选项、`../RtosTask;../communication;../feeder_fsm;../../shared` 头文件搜索路径，并注册全部 10 个应用 `.cpp` 文件（`FileType=8`）与头文件组；`MC_02/Core/Src/freertos.c` 启动 `control_task`（1024 words, `osPriorityAboveNormal+2`）、`can_send_task`（2048 words, `osPriorityAboveNormal+1`）、`remote_task`（1024 words, `osPriorityAboveNormal`）。

### 9.3 构建与主机验证结果

| 验证项 | 工具/入口 | 结果 | 关键证据 |
| --- | --- | --- | --- |
| Keil 全量重建 `tank_gimbal` | Keil 5.39 / Arm Compiler 6.21 (`UV4.exe -r`) | **0 Error(s), 2 Warning(s)**（2 条为既有 `adrc.cpp` `[[nodiscard]]`） | `Code=151184 B, RO=2660 B, RW=568 B, ZI=257104 B`，生成 `tank_gimbal.axf`/`.hex`/`.map` |
| Scatter 与 MAP 链接核对 | `tank_gimbal.sct` / `tank_gimbal.map` | **通过** | 全部 RW/ZI 位于 `RW_IRAM2 0x24000000`：`dma_ring=0x2400253c`、`tx_bytes=0x24002944`、`rx_dt7=0x24001df1`、`rx_main_imu=0x240018f0`、`rx_base_imu=0x24001870`、`vofa_rtt_buffer=0x240019f0`；入口 `control_task`/`can_send_task`/`remote_task`/`HAL_FDCAN_RxFifo0Callback`/`HAL_UARTEx_RxEventCallback`/`Sentry_UsbRx` 全部正确链接 |
| 双板通信主机测试 | MSVC `cl.exe` + `tests/board_link/board_link_test.cpp` (`SENTRY_GIMBAL`, `MC_02`) | **PASS**（exit 0） | `gimbal-tx matches fixed wire bytes (82)` + DMA 导入/新鲜度/重启恢复通过 |
| 云台控制器基线对照 | MSVC `cl.exe` + `tests/controllers/gimbal_control_test.cpp` | **与 GIMBAL 基线逐行一致**（`DIFF_COUNT=0`） | 入口测试 PASS；注：`t=4051 BASE PID/MIT witness` 失败系原 GIMBAL 既有调参基线差异，两板输出完全一致 |
| MC_02 BSP 驱动单测 | MSVC `cl.exe` 自建单测（Dji/DM 2EC/LK4005/HI12） | **PASS**（exit 0） | 验证三总线路由、2EC 无符号编码器、LK4005 速度换算与命令过滤、首帧 `add_angle` 防跳变及反馈时间戳 |

### 9.4 实板待验收清单（上机前确认）

以下项目属于实机硬件验证，编译与主机单测不能替代：
1. 独立上电烧录 `tank_gimbal.hex`，核对 `MX_USB_DEVICE_Init` 不再卡在 `USB_CoreInit` 且 PC 可正常枚举虚拟串口、收发上位机视觉/导航帧（如需排查可临时置 `MC02_ENABLE_USB_HOST_COMM=0`）。
2. 分别确认 `FDCAN1`（DM base/pitch/roll）、`FDCAN2`（yaw 6020 + 3×摩擦轮 2006 + 拨盘 LK4005）实机反馈在线与控制方向正确（建议先失能电机核对 `sentry_data.*_fb`；`FDCAN3` 当前预留暂未挂载电机）。
3. 核对 `UART5`（DT7）、`UART7`（主 IMU）、`USART10`（基座 IMU）、`USART1`（双板通信）DMA 接收无丢包/无 TEIF 错误，以及 J-Link RTT Viewer 通道 1（`"VOFA"`）JustFloat 波形输出正常。
4. 实机检查各 RTOS 任务栈高水位与 1 kHz 控制周期抖动。
