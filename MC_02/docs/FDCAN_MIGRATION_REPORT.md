# MC_02 Classic CAN 迁移与验证

任务工作树为 `D:\RMCODE\SENTRY-worktrees\feat-mc02-fdcan-compat`，分支为 `codex/feat-mc02-fdcan-compat`。任务清单将基线及参数固定到远程 `main` 的 `56856e592c3f3a8f09007400fee2a916dbfe94d2`。本批交付未暂存、未提交。人工工作区保持干净，HEAD 和 Git 索引原字节复核一致。

## 迁移边界

原 Keil `tank_gimbal` 目标声明 57 个文件，其中没有 `user/core` 编译单元。生成的 [main.c](../Core/Src/main.c) 在第 107–109 行调用三路 CubeMX 初始化，原 FDCAN 包装的单例首次访问还会初始化过滤器、启动三路。原 CAN 包装依赖本板不存在的 bxCAN `can.h`，无效逻辑 ID 会返回 CAN1。原 FDCAN 的无效物理 ID 会返回 FDCAN1。

| 职责 | 当前实现 |
| --- | --- |
| 逻辑口绑定 | [can_bus.hpp](../user/core/HAL/CAN/interface/can_bus.hpp) 第 43 行公开 `bind_fdcan`。[can_bus_impl.cpp](../user/core/HAL/CAN/impl/can_bus_impl.cpp) 第 12–34 行检查 ID、拒绝重复占用物理口和改绑。单例访问及绑定均无 HAL 启动动作。 |
| 启动与发送 | [can_device_impl.cpp](../user/core/HAL/CAN/impl/can_device_impl.cpp) 第 30–67 行保持 BSP 调用和帧字段，使用原 FDCAN TX FIFO。原 `mailbox` 在 bxCAN 里只是 HAL 写回到局部变量的输出，兼容层 marker 固定为 0。FDCAN 在 [fdcan_device_impl.cpp](../user/core/HAL/FDCAN/impl/fdcan_device_impl.cpp) 第 34–81 行按口显式启动、检查调用结果、校验长度和 ID。发送成功仅表示 HAL 接受队列项。 |
| 读取与分发 | [fdcan_device_impl.cpp](../user/core/HAL/FDCAN/impl/fdcan_device_impl.cpp) 第 88–126 行先提供可容纳 64 字节的缓冲区，按本版 HAL 的未移位 DLC 校验 Classic CAN 帧和 ID。只对通过检查的帧调用已有 FDCAN 回调，兼容层再转换并分发一次。[fdcan_rx.cpp](../user/fdcan_rx.cpp) 是唯一用户 FIFO0 回调。 |
| 电机与工程 | [DjiMotor.hpp](../user/core/BSP/Motor/Dji/DjiMotor.hpp) 去掉单条无用的 bxCAN 头引用。DM、DJI、LK 的报文、解析、参数、逻辑 ID 和 LK 路由保持。原 bxCAN 原生头解码和句柄入口没有调用者，`can_device.cpp` 随该辅助函数移除。`tank_gimbal.uvprojx` 第 447 行开始的组新增 9 个 C++ 单元，包含原 StateWatch，复用既有工程设置。 |

MC_02 未获得原理图、收发器连接器对应表或实际接线证据。CAN1、CAN2、CAN3 默认均未绑定，没有生产路径启动 FDCAN 收发，CubeMX 原外设初始化照常执行。主机夹具的 CAN1→FDCAN1、CAN2→FDCAN2 只用于对照。GPIO 复用和位时序不足以确认接线。待确认实际物理口后，用户初始化应先绑定、注册回调，再调用 `init()` 和检查 `start()`。

## 中断边界

[生成的 FDCAN 配置](../Core/Src/fdcan.c) 第 59、107、155 行为每路设置 16 个 FIFO0 元素，第 60、108、156 行维持八字节 RAM 元素。三路现有 IT0/IT1 向量继续调用 HAL。在 [H7 HAL 源码](../Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c) 第 245、3093 行，HAL 依 DLC 解码写入最多 64 字节。第 5407–5417 行先清除对应中断标志，再调用用户回调。回调排空最多一个 FIFO 容量，拒绝的帧也计入预算。正常读取时，清除 RF0N 之前已经在 FIFO 的帧均落在这次容量预算内。预算耗尽仍在队列中的帧只能是随后到达的帧，由后续 RF0N 接续处理。HAL 读取出错时本次立即退出，队列需由随后有效中断或维修流程接续。主机测试模拟了新帧在处理期间到达与后续回调，芯片 IRQ 重入时序和真实负载待实测。

继承原 FDCAN 过滤意图，运行时初始化把标准/扩展数据送到 FIFO0 并拒收远程帧。驱动可表达 Classic CAN 远程发送及接收头语义。测试桩注入远程接收头只验证帧转换，实际默认过滤下远程帧不会进入 FIFO。

## 执行结果

证据根目录为 `%TEMP%\sentry-mc02-fdcan`。改前基线从固定 Git SHA 归档，改后从同一个归档加工作树白名单覆盖。以下为在同一机器上的实际执行，未连接板卡。

| 验证 | 结果 | 日志 |
| --- | --- | --- |
| Keil 原设置，改前和改后 | 两次退出 2。MDK 5.39.0.0 报默认 ARM Compiler 5 未安装。基线归档还缺少受根忽略规则覆盖的 `startup_stm32h723xx.s`。 | `before-as-tracked.log`、`after-as-tracked.log` |
| Arm Compiler 6.21 全量兼容尝试，改前和改后 | 两次退出 2。分别 161 错误及 2250/2844 警告。按日志文本比较，两边含 `error:` 的 164 条日志记录一致，失败来自既有 FreeRTOS RVDS 端口等基线问题，如 `__forceinline`。新增的九个项目单元生成对象。未生成完整目标，无法比较固件尺寸或执行目标验收。 | `before-ac6.log`、`after-ac6.log` |
| MSVC 19.44.35217.0 x64，AddressSanitizer，改前和改后 | 两次编译和两次运行均退出 0，最终编译输出无警告，ASan 无报错。四条发送帧及一条反馈轨迹的原始输出逐字节相同。 | `host/{before,after}/compile.log`、`run.log`、`run.stderr.log` 和各退出码 |
| Arm Compiler 6.21 独立链接探针 | 编译和链接均退出 0，链接诊断为空。实际项目编出的兼容层、StateWatch 与真实 HAL 对象一起链接。映射表包含强 `HAL_FDCAN_RxFifo0Callback`、真实 `HAL_FDCAN_IRQHandler` 和 `StateWatch::UpdateLastTime()`。探针只用于链接验证。 | `arm-probe/compile.log`、`link.log`、`probe.map`、`compile.args.txt`、`link.args.txt` |

基线兼容构建采用同目录历史项目 `D:\RMCODE\2026_tank\tank_gimbal\MDK-ARM\startup_stm32h723xx.s`。该项目与 MC_02 的 `fdcan.c` 和 HAL FDCAN 源原始 SHA-256 相同，Cube 固件版本同为 1.12.1。历史启动文件与同一历史项目的 Arm CMSIS 模板仅在栈/堆大小上有可见差异。使用实际历史工程文件，仅复制到两个临时构建目录，SHA-256 为 `73781bf845378803e9b8c61afb4af7b6b617f3967eac353ee4744d9181df1e10`。当前 Git 基线缺失该文件，尚不能证明其曾使用同一启动字节或相同栈/堆配置。临时工程再加入与历史工程一致的 `pArmCC`、`pCCUsed` 和 `uAC6` 选择工具链。未调整 RVDS 端口、优化、链接布局或 AfterMake。原工程 `RunUserProg2=1` 的命令串为空，构建输出位于各快照的 `MDK-ARM/tank_gimbal/`。

### 固定样本

```text
TX CAN2 201 8 00 00 80 3F 00 00 00 00
TX CAN1 200 8 FF 85 00 00 00 00 00 00
TX CAN2 141 8 A1 00 00 00 9C FF 00 00
TX CAN1 142 8 A1 00 00 00 C8 00 00 00
RX ticks 42 42 42, angles 0x1.67e39e0000000p-9 0x1.7016000000000p+5 0x1.9992000000000p+4
```

轨迹 SHA-256 为 `f770f2d8029356fcbf4d212d29eba27a34a42d8ea26ac6ed1253b061bfe9eb40`。夹具用改前实际 bxCAN 包装和改后实际 FDCAN 包装，统一链接实际 DM、DJI、LK 模板及 StateWatch。候选还运行未绑定和无效口、重复绑定和重复回调、启动通知回退、队列繁忙、标准和扩展 ID 上限、DLC 0/8/超限、远程帧、两种 DLC 15 触发 64 字节 HAL 写入、拒绝帧后继续、ISR 单次最多读取 16 帧、下一次入口处理新帧、HAL 读取失败及轮询仅分发一次。测试文件均位于 [tests/fdcan](../tests/fdcan)。

新夹具校准保留在证据目录。最初 MSVC 报 ArmClang 内建字节交换名称缺失，改用主机夹具内的 MSVC 同义内建。第一次样本断言错误地预期 DM 速度帧 DLC 为 4，实际原方法发送 8，按基线修正了夹具。第一次 ARM 链接探针缺少候选对象使用的短枚举和短 `wchar_t` 设置，补齐探针编译选项后链接成功。

### 复跑

从固定 SHA 各导出一个完整快照，再将候选文件覆盖到第二份快照。下例的 `before` 和 `after` 指各自的快照根目录。

```powershell
pwsh -NoProfile -File .\MC_02\tests\fdcan\check.ps1 -Baseline "$before\MC_02" -Candidate "$after\MC_02" -Output "$out\host"
# 分别在两个快照各自的 MC_02/MDK-ARM 目录执行
Start-Process D:\UV4\UV4.exe -ArgumentList '-r tank_gimbal.uvprojx -t tank_gimbal -j0 -o build.log' -WindowStyle Hidden -Wait -PassThru
```

ARM 探针对 [arm_link_probe.cpp](../tests/fdcan/arm_link_probe.cpp) 运行 `armclang --target=arm-arm-none-eabi -mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard -std=c++17 -fshort-wchar -fshort-enums -DUSE_HAL_DRIVER -DSTM32H723xx -c`。添加候选 `MC_02`、`MDK-ARM`、`Core/Inc`、HAL Inc、CMSIS Device Include 和 CMSIS Include 到搜索路径。使用 `armlink --entry=mc02_link_probe --info=sizes --map --symbols --output probe.axf`，输入探针对象、九个候选新增工程对象和 `stm32h7xx_hal_fdcan.o`。实跑的完整参数列表位于 `arm-probe`。该探针生成的 AXF SHA-256 为 `68ed10560f626b13c3407166f1ca917fd58fae76b3093377c621f014105549c3`，用于识别本机验证产物。

## 改动白名单与回退

- `MC_02/MDK-ARM/tank_gimbal.uvprojx`、`MC_02/user/fdcan_rx.cpp`、`MC_02/user/core/BSP/Motor/Dji/DjiMotor.hpp`。
- `MC_02/user/core/HAL/CAN/` 内的说明、`impl/can_{bus,device}_impl.{cpp,hpp}`、`interface/can_bus.{cpp,hpp}`、`interface/can_device.hpp` 及移除的 `interface/can_device.cpp`。
- `MC_02/user/core/HAL/FDCAN/` 内的说明、`impl/fdcan_bus_impl.{cpp,hpp}`、`impl/fdcan_device_impl.{cpp,hpp}`、`interface/fdcan_device.hpp`。
- `MC_02/tests/fdcan/` 内的两个夹具、三个桩头和一个 PowerShell 入口，以及本报告。

回退时先核对这份白名单，再在任务工作树逐路径还原本批的跟踪文件并移走本批新增文件。人工主工作区、生成层、协议、控制代码、两板板级库、Keil 个人配置和启动文件都在回退范围之外。机器可核对的原始及候选内容指纹位于证据根目录的 `scope-sha256.json`。
