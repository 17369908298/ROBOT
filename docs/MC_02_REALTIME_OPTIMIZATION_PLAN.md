# MC_02 实时性与 FreeRTOS 调度优化方案

编制于 2026-12-10。本次评审快照为本地 `main` 的 `945b9e3e6ec61113f223d690cc65339c4e4463dc`。

## 0. 适用范围与前置条件

本方案用于在 **MC_02 换板基础功能验收完成** 后，系统性提升 FreeRTOS 任务调度实时性、控制与电机发送频率及中断确定性。不与硬件迁移基础验收混作同一批次：

1. **前置 1**：以实施时选定的稳定基线在 MC_02 实板上完成基础通电、FDCAN1/2 电机反馈（FDCAN3 当前预留未挂载电机）、UART5/7/10/1 与 USB CDC 通信验收。旧版台架结论仅适用于其记录的版本和测试条件。
2. **前置 2**：评审快照的提交历史已通过 `00745cc` 纳入 `17e4e62`（`classic_can` FDCAN 加固重构），无需重复合并。提交祖先关系仅证明历史已纳入，具体实现需以实施基线的源码和工程引用逐项复核。
3. **实施策略**：实施时按仓库 Git 工作流核实稳定基线并新开独立功能分支，按 **Phase 0 → Phase 1 → Phase 2 → Phase 3** 分批实施、逐批实测对比并合入。第 2 至 5 节的架构、阶段和指标为拟议方案，当前实现和验收结果以对应版本的核查记录为准。

---

## 1. 评审核查、历史观察与核心原则

### 1.1 编译配置核查与历史观察

- **`HSE_VALUE` 编译配置一致性已核实**。此前使用当前 Keil `tank_gimbal` Target 的 `<Define>` 与 `<IncludePath>`，以 Arm Compiler 6.21 执行 `-E -dM`。`main.c` 和 `system_stm32h7xx.c` 的 `HSE_VALUE` 均为 `(24000000UL)`。`25 MHz` 是 `system_stm32h7xx.c` 在宏未定义时的条件回退值，原方案中的 `4.17%` 仅为基于该回退的假设偏差。预处理结果只覆盖这两个编译单元的宏取值，硬件实际频率仍待实测。当前 Target 无需重复定义该宏。

以下为原方案基于 `36062d1` 记录的观察，须按选定的实施基线复核。

- **控制与发送链路相位滞后**：`ControlTask`（1 kHz）与 `CAN_Send_Task`（1 ms / 3 时隙 = 333 Hz）各自独立延时；提交 `945b9e3` 已将 3×`GM2006` 摩擦轮合并回 `FDCAN2`（`FDCAN1` 挂载 DM×3、`FDCAN2` 挂载 Yaw+摩擦轮+拨盘、`FDCAN3` 预留未用），仍沿用 F427 双总线 3 时隙导致引入 `0~3 ms` 命令发送滞后，且未利用 `FDCAN` 独立 Tx FIFO 与 `FDCAN3` 硬件冗余。
- **VOFA / RTT 位于最高优先级控制路径**：`SEGGER_RTT_Conf.h` 在 Arm Compiler 6.21（`__clang__` + `__ARM_ARCH_7EM__`）下命中 `SEGGER_RTT_MAX_INTERRUPT_PRIORITY = 0x20`，每次 `SEGGER_RTT_Write()` 均会屏蔽 NVIC 优先级 `2~15` 的全部外设中断（包括当前优先级均为 5 的 FDCAN、UART、DMA、USB）。
- **外设 NVIC 中断与通信任务未分层**：所有 FDCAN、UART、DMA、USB 中断同挤在优先级 5；`Remote_Task`（USB 500 Hz）与 `BoardLink`（125 Hz）同为 `osPriorityAboveNormal`，且 USB 下行靠 2 ms 轮询解析。
- **部分电机缺少命令新鲜度检查**：DM 电机已有 `Class_Motor_Recovery_FSM` 的 `50 ms` 新鲜度门控，但 GM6020 Yaw、GM2006 摩擦轮与 LK4005 拨盘在 `can_send_task.cpp` 中尚未检查 `command.timestamp`。

### 1.2 核心架构原则
1. **统一 1 kHz 控制计算基准，按执行器动力学需求分配独立发送频率**，不机械追求全员 1 kHz。
2. **先建立实机 DWT 量化基线，再改调度与中断**，每一阶段只引入单一维度的变量并保留前后实测对比。
3. **性能监测模块保持旁路观察者定位**，不得反向阻塞或干扰实时控制任务。

---

## 2. 目标任务、中断与时间源架构

### 2.1 目标 RTOS 任务分层

| 层级 | 任务 | 目标频率 / 触发方式 | 优先级定位 | 核心职责 |
| --- | --- | --- | --- | --- |
| 实时控制层 | `ControlTask` | 1 kHz 周期 | 最高（`AboveNormal + 2`） | 云台/发射控制计算、状态更新、发布命令与 VOFA 快照、通知发送任务 |
| 实时控制层 | `CAN_Send_Task` | 事件驱动 + 2 ms 看门狗超时（500~1000 Hz） | 次高（`AboveNormal + 1`） | 消费最新电机命令快照、各路 FDCAN 独立调度（当前 FDCAN1/2 在用，FDCAN3 预留）、超时安全输出与发送统计 |
| 通信层 | `HostCommTask` | USB RX 事件唤醒 + 2 ms（500 Hz）周期上行 | 中高（`AboveNormal`） | 上位机视觉/导航帧解析与周期上行 |
| 通信层 | `BoardLink` | UART1 事件唤醒 + 8 ms（125 Hz）周期 | 中（`Normal + 2`） | 云台-底盘双板协议收发 |
| 辅助层 | `VofaTask` | 50~200 Hz（按 `vofa_profile`） | 低（`BelowNormal`） | 读取 `Snapshot<VofaFrame>`、组装 JustFloat、RTT 非阻塞输出 |
| 辅助层 | `PerformanceTask` | 100~500 ms 低频汇总 | 最低（`Low`） | 汇总各任务栈高水位、FreeRTOS Heap 余量与统计结构（供 Watch 查看） |

**内存预算**

| 资源 | 当前配置 | 配置来源 |
| --- | ---: | --- |
| C/C++ 运行库堆 | 128 KiB | [启动文件](../MC_02/MDK-ARM/startup_stm32h723xx.s) 中的 `Heap_Size = 0x20000` |
| 启动文件预留的系统栈 | 64 KiB | 同一启动文件中的 `Stack_Size = 0x10000` |
| FreeRTOS 堆 | 32 KiB | [FreeRTOSConfig.h](../MC_02/Core/Inc/FreeRTOSConfig.h) 的 `configTOTAL_HEAP_SIZE = 32768`，由 `heap_4.c` 管理 |

以上数值表示各自的预留容量。当前缺少完整运行期间的内存峰值记录。原方案提出的 48 KiB 仅为候选值，是否扩容取决于 FreeRTOS 堆的最低剩余量、新增任务所需空间及链接布局。

### 2.2 NVIC 硬件中断分层（`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`）

| 中断源 | 目标 NVIC 优先级 | 是否允许 FreeRTOS `FromISR` API | 说明 |
| --- | :---: | :---: | --- |
| `FDCAN1/2/3_IT0/IT1` | **4** | **否** | 纯硬件电机反馈接收与无锁 `Snapshot::publish` |
| `UART7` + `DMA1_Stream1`（主 IMU 921600） | **4** | **否** | UART 与对应 DMA 中断成对提级，防止被 RTOS 临界区延迟 |
| `UART5` + `DMA1_Stream0`（DT7） | **5** | 是 | 遥控器接收 |
| `USART1` + `DMA1_Stream3/4`（双板通信） | **5** | 是 | 回调中调用 `vTaskNotifyGiveFromISR` |
| `TIM6`（Phase 3 可选 1 kHz 节拍） | **5** | 是 | 若启用，通过 `vTaskNotifyGiveFromISR` 唤醒 `ControlTask` |
| `OTG_HS`（USB CDC） | **6** | 是 | 调用 `vTaskNotifyGiveFromISR`，不抢占 FDCAN 与主 IMU |
| `USART10` + `DMA1_Stream5`（基座 IMU 256000） | **6** | 是 | 低速辅 IMU |
| `TIM23`（HAL 1 ms 时基） | **6** | 否 | 由默认 15 适当提到 6，避免高负载下 `HAL_GetTick()` 饥饿 |

**强约束**：所有配置为 **优先级 4** 的 ISR 在 Phase 2 合入前必须经过完整静态调用链审查（含所有间接调用函数），严禁出现任何直接或间接的 FreeRTOS API 调用。

### 2.3 时间源分工

| 用途 | 时间源 | 分辨率 |
| --- | --- | --- |
| 普通 HAL 超时与新鲜度判定 | `HAL_GetTick()`（TIM23） | 1 ms |
| 任务周期、释放抖动与执行耗时测量 | `DWT->CYCCNT`（550 MHz，无符号差值防 7.81 s 回绕） | 1.818 ns |
| 电机反馈高精度间隔与命令-反馈时延 | `DWT->CYCCNT` 或专用硬件定时器 | 1.818 ns |
| 系统任务调度节拍 | FreeRTOS Tick（1 kHz），Phase 3 按实测决定是否改由 TIM6 唤醒 `ControlTask` | 1 ms |

---

## 3. 关键模块工程合同

### 3.1 `ControlTask` → `CAN_Send_Task` 执行链与安全边界
- **正常执行链**：`ControlTask` 完成控制律并发布命令 `Snapshot` 后调用 `xTaskNotifyGive(can_send_handle)`，紧接着通过 `vTaskDelayUntil(&tick, pdMS_TO_TICKS(1))` 阻塞让出 CPU，`CAN_Send_Task` 随即获得调度并消费最新指令（不插入 `taskYIELD()`）。
- **超期防饥饿保护**：`vTaskDelayUntil()` 在任务超期时不会阻塞让出 CPU，因此在 `ControlTask` 末尾增加跳过追赶保护：
  ```cpp
  const TickType_t now_tick = xTaskGetTickCount();
  if (static_cast<TickType_t>(now_tick - tick) >= pdMS_TO_TICKS(1))
  {
      ++control_perf.missed_deadline_count;
      tick = now_tick; // 跳过追赶，确保让出 CPU 给 CAN_Send_Task
  }
  vTaskDelayUntil(&tick, pdMS_TO_TICKS(1));
  ```
- **通知合并与四层安全边界**：
  - `CAN_Send_Task` 使用 `ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2))`，`pdTRUE` 自动清零通知计数以合并积压通知，只发最新 `Snapshot`；
  - 正常情况：通知驱动立即发送；
  - 控制任务偶发超期：记录 `missed_deadline_count`，跳过追赶，不积压过期指令；
  - 控制任务停止发布：`CAN_Send_Task` 2 ms 超时醒来，统一检查各命令 `timestamp` 新鲜度（`<= 50 ms`）并切入安全输出；
  - 控制任务彻底死循环：由独立硬件看门狗（IWDG）与执行器自身通信超时机制兜底。
- **电机发送频率规划与超时安全输出**：

| 电机组 | 总线 | Phase 1 目标频率 | 后续目标频率 | 超时（`> 50 ms`）安全输出行为 |
| --- | --- | --- | --- | --- |
| DM Base | FDCAN1 | 500 Hz | 500~1000 Hz | 沿用 `Class_Motor_Recovery_FSM` 自动 `Off()` 失能 |
| DM Pitch | FDCAN1 | 500 Hz | 500 Hz | 沿用 `Class_Motor_Recovery_FSM` 自动 `Off()` 失能 |
| DM Roll | FDCAN1 | 500 Hz | 500~1000 Hz | 沿用 `Class_Motor_Recovery_FSM` 自动 `Off()` 失能 |
| GM6020 Small Yaw | FDCAN2 | 500 Hz | **1000 Hz**（优先） | 统一入口判超时，下发 `0` 电流自由滑停 |
| LK4005 Dial | FDCAN2 | 333~500 Hz | 500 Hz | 统一入口判超时，下发 `0` 力矩 |
| GM2006 3×Friction | FDCAN2（与 `945b9e3` 一致；若后续硬件拆线可迁至 FDCAN3） | 500 Hz | 500 Hz | 统一入口判超时，下发 `0` 电流自由滑停（正常停机主动制动仍由在线的 `ShooterCtrl` 完成） |

### 3.2 VOFA 跨任务快照与 RTT 锁边界（Phase 2）
- 调整 `SEGGER_RTT_Conf.h`：`#define SEGGER_RTT_MAX_INTERRUPT_PRIORITY (0x50)`，与 FreeRTOS 临界区对齐（优先级 4 ISR 禁止访问 RTT，优先级 5~15 保留并发保护，不采用无保护 `NoLock`）。
- 新增平凡可拷贝快照结构体（静态断言 `std::is_trivially_copyable_v<VofaFrame>`）：
  ```cpp
  struct VofaFrame
  {
      uint32_t timestamp;
      uint32_t profile;
      uint32_t sequence;
      float data[29];
      uint8_t count;
  };
  ```
- `ControlTask` 仅在按 `vofa_profile` 到期时采集一次并发布 `Snapshot<VofaFrame>`（`Sentry::Snapshot` 内部通过短时 `PRIMASK` 拷贝 ~132 B，550 MHz 下约 `0.2~0.4 µs`，对优先级 4 中断无实质影响）；`VofaTask` 只读取最新快照组装 JustFloat 并调用 `SEGGER_RTT_Write()`，控制器对象不再暴露跨任务直读接口。

### 3.3 USB 上位机事件驱动接收 + 周期上行（Phase 2）
- 保持 `HostReceiveFromISR()` 仅搬运字节到 RingBuffer，新增 `vTaskNotifyGiveFromISR()` 唤醒 `HostCommTask`。
- `HostCommTask` 使用 `ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2))`：唤醒后**立即执行下行协议解析**，但**上行视觉（500 Hz）/ 导航（100 Hz）/ 状态帧仍严格按时间戳节拍发送**，避免收到下行包触发额外上行发包。
- `HostCommTask` 与 `BoardLink` 拆分为独立优先级，消除同优先级互相抢占。

### 3.4 DWT 性能监测与电机收发统计（Phase 0）
- 每个核心任务维护独立 `TaskPerformance`（Watch 可见）：
  ```cpp
  struct TaskPerformance
  {
      uint32_t period_us;
      uint32_t period_us_max;
      uint32_t exec_us;
      uint32_t exec_us_max;
      uint32_t release_jitter_us_max;
      uint32_t overrun_count;
      uint32_t missed_deadline_count;
      uint32_t stack_high_watermark; // 按对应任务句柄查询
  };
  ```
- 电机命令发送与实际反馈**分别统计**：每路电机记录命令发送计数/失败计数、Tx FIFO 满载计数、实际反馈计数/最大反馈间隔、离线次数、FDCAN Rx FIFO 溢出次数；Small Yaw 重点记录“命令提交 → 收到回包”的时延样本。

---

## 4. 四阶段实施与验收计划

### Phase 0：基础核查与实机性能基线（不改控制逻辑与 VOFA 架构）
- 将 `tank_gimbal` 当前 Target 的 `HSE_VALUE` 预处理检查记入基线。若实施基线的相关编译配置有变更，按相同入口复核两处宏取值。
- 核实当前 `configTOTAL_HEAP_SIZE`（`32768 B`）的运行期最低余量及新增任务所需空间，结合链接布局按需评审 FreeRTOS Heap 容量。
- 建立 DWT 计时模块、`TaskPerformance` 监控、`PerformanceTask`（栈高水位 + Heap 余量）及 CAN 发送/反馈独立统计。
- **保留原 VOFA 在 `ControlTask` 内运行**，在基础功能验收完成的实施基线上采集完整的实板“改前基线”数据（各任务实际周期、抖动、最大耗时、栈余量与 CAN 收发频次），并据此制定后续验收阈值。

### Phase 1：控制与 FDCAN 发送链路改造（不动 VOFA 架构）
- 移除三时隙轮询，改为 `ControlTask` 发布通知 + 跳过追赶保护 → `CAN_Send_Task` `ulTaskNotifyTake(pdTRUE, 2ms)`。
- 实现 `FDCAN1/2` 独立发送调度（`FDCAN3` 预留，若后续迁入摩擦轮再启用）：初始全轴统一 500 Hz，预留 Small Yaw 1000 Hz 开关。
- 补齐 GM6020 / GM2006 / LK4005 统一命令超时检查（`50 ms`）与安全输出，记录 Tx 失败与 FIFO 满载计数。
- **验收**：控制周期与发送延迟显著下降并可量化，电机不丢帧、拔掉控制源时各轴按预期进入安全态。

### Phase 2：VOFA 剥离、NVIC 中断分层与 USB 事件驱动
- 将 VOFA 迁出至 `VofaTask` + `Snapshot<VofaFrame>`，调整 `SEGGER_RTT_MAX_INTERRUPT_PRIORITY = 0x50`。
- 对所有拟设优先级 4 的 ISR（FDCAN1/2/3、UART7、DMA1_Stream1）执行静态调用链审查后，落实第 2.2 节 NVIC 分层（含 DMA IRQ 同步调整与 `TIM23` 调至 6）。
- 实现 `HostCommTask` USB 下行事件驱动唤醒 + 500 Hz 周期上行，并与 `BoardLink` 拆分优先级。
- **验收**：实测对比 Phase 0 基线，确认 `ControlTask` 抖动收窄、高优先级采集中断不被 RTT/USB 阻塞、USB 下行延迟降至亚毫秒级。

### Phase 3：H723 硬件性能优化（按 Phase 0–2 实测按需推进）
- 规划 DTCM（`0x20000000`, 128 KB）放置控制器实例与高频控制任务栈，**严格保证全部 UART/USB DMA 缓冲区继续留在 AXI SRAM（`0x24000000`）**。
- 结合 Phase 0–2 实测抖动决定是否启用 `TIM6` 1 kHz 硬件定时中断（优先级 5）唤醒 `ControlTask`。
- 评估并规划 MPU + D-Cache 方案（本阶段前保持 D-Cache 关闭）。
- **验收**：形成最终实机周期、耗时、抖动、总线负载与内存分布对照报告。

---

## 5. 改造项总览表

| 改造项目 | 决策 | 实施阶段 | 说明 |
| --- | --- | :---: | --- |
| `HSE_VALUE` 编译配置一致性 | 已核实 | Phase 0 | 当前 Target 两个编译单元均为 `(24000000UL)`，相关配置变更时复核 |
| DWT 性能监测、栈余量与 CAN 收发统计 | 必须 | Phase 0 | 采集实施基线的改前实测数据 |
| FreeRTOS Heap 容量评审 | 按需 | Phase 0 | 当前配置为 `32768 B`，容量调整依据待核实 |
| 控制→CAN 任务通知、500 Hz 提频与超时保护 | 必须 | Phase 1 | 补齐 DJI/LK 超时安全输出，预留 Small Yaw 1 kHz |
| VOFA 迁出至 `VofaTask + Snapshot<VofaFrame>` | 必须 | Phase 2 | RTT 锁调为 `0x50`，与 Phase 0 基线干净对比 |
| NVIC 优先级分层（含 DMA 配对与 TIM23=6） | 必须 | Phase 2 | 优先级 4 ISR 须先通过零 RTOS API 静态审查 |
| USB 下行事件驱动 + `HostCommTask`/`BoardLink` 分离 | 推荐 | Phase 2 | 保持上行按周期节拍发送 |
| DTCM 热路径布局 | 推荐 | Phase 3 | 严禁迁移任何 DMA 缓冲区至 DTCM |
| TIM6 1 kHz 硬件唤醒 `ControlTask` | 按实测决定 | Phase 3 | 若 `vTaskDelayUntil` 抖动已达标可暂缓 |
| MPU + D-Cache | 暂不开启 | Phase 3 评估 | 避免过早引入 DMA 缓存一致性复杂度 |
