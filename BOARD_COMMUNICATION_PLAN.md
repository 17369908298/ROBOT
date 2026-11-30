# 板间 UART 拼包改造方案

## 改动范围

云台板 `USART3` 与底盘板 `USART6` 各自把当轮数据拼成一帧，接收端校验后按固定字节偏移解包。保留八类数据，除 DT7 遥控外，其余七类 Payload 的**字段、类型、顺序、单位、保留字节和长度全部沿用当前协议**。DT7 改为转发云台板从遥控接收口收到的 **18 B 原始数据**，由底盘的 DT7 驱动独立解析。上位机 USB 和裁判输入协议沿用现有格式。

两端板间 UART 首轮按 **230400、8N1、8 ms 固定周期**联调。每个方向每轮发送一帧，八类快照均包含在相应方向的帧内，标称 **125 Hz**。改造前通过 2 ms 任务轮询，每轮最多启动一帧 DMA，各类消息单独限频。 [两端共用的板间实现](shared/boards_communication.cpp) · [现有数据结构](GIMBAL/communication/robot_data.hpp)

`CHASSIS/user/core` 和 `GIMBAL/user` 是驱动库目录。应用增加外设功能前先检查现有驱动封装，应用改动放在任务或 `shared` 中。两端使用 `CHASSIS/user` 的 DT7 驱动和 UART 设备层。云台使用自身的 UART 总线映射，以访问 `UART7/8`。原始 DT7 帧由应用校验后交给驱动解析，UART DMA 收发走库接口，库未提供的 DMA 状态和错误恢复由应用适配处理。 [DT7 驱动](CHASSIS/user/core/BSP/RemoteControl/DT7.cpp) · [DT7 应用适配](shared/dt7_snapshot.hpp) · [UART 应用适配](shared/uart_support.hpp)

## 线上格式

沿用 COBS、`00` 分隔符和 CRC-16/CCITT-FALSE。CRC 从 `A5` 计算到最后一个 Payload 字节，覆盖公共头、方向专用元数据和全部数据块。CRC 以小端存放，初值为 `0xFFFF`，多项式为 `0x1021`。按整帧做 COBS 编码，最后追加分隔符。每个方向的长度由版本和方向字节确定，接收端按下表检查解码后的精确长度。 [CRC 和 COBS 实现](GIMBAL/communication/wire_protocol.hpp)

```text
UART 字节流 = COBS(公共头 | 方向专用元数据 | Payload | CRC16) | 00
```

| 原始帧偏移 | 大小 | 字段 |
|---:|---:|---|
| 0 | 1 B | `0xA5` |
| 1 | 1 B | 版本与方向，`0x21` 云台 → 底盘，`0x22` 底盘 → 云台 |
| 2 | 2 B | `frame_seq`，本方向发送时隙序号，小端 `u16` |
| 4 | 4 B | `boot_id`，发送板启动会话号，小端 `u32`，重启后换值 |
| 8 | 4 B | `tx_tick_ms`，发送板组帧时刻，小端 `u32` |
| 12 | 4 B | `dt7_source_tick_ms`，仅 `0x21` 存在，表示这 18 B 在云台板的接收时刻。未收到有效遥控时填 `0` |

### 云台 → 底盘 `0x21`

Payload 从原始帧偏移 `16` 开始，共 **62 B**。DT7 的源时间放在公共头之后，DT7 数据块本身恰好 **18 B**。

| Payload 偏移 | 大小 | 数据块 | 底盘消费入口 |
|---:|---:|---|---|
| 0 | 18 B | DT7 原始帧 | DT7 驱动解析后发布 `sentry_data.remote`，供底盘模式和手动控制读取 |
| 18 | 8 B | `HeadingFeedback` | `sentry_data.heading`，底盘里程计 |
| 26 | 8 B | `GimbalYawJointFeedback` | `sentry_data.yaw_joint`，底盘坐标变换及跟随 |
| 34 | 8 B | `GimbalMotionGate` | `sentry_data.motion_gate`，运动和里程计门控 |
| 42 | 20 B | `HostMotionRequest` | `sentry_data.host`，底盘导航指令 |

CRC 位于原始帧偏移 `78`，原始帧 **80 B**，UART 线上 **82 B**。 [底盘控制的输入读取](CHASSIS/RtosTask/chassis_control.cpp)

### 底盘 → 云台 `0x22`

Payload 从原始帧偏移 `12` 开始，共 **116 B**。

| Payload 偏移 | 大小 | 数据块 | 云台消费入口 |
|---:|---:|---|---|
| 0 | 36 B | `ChassisOdometry` | `sentry_data.odometry`，导航反馈及底盘锁定状态 |
| 36 | 28 B | `RefereeRadarTarget` | `sentry_data.radar`，USB 导航上行 |
| 64 | 52 B | `RefereeData` | `sentry_data.referee`，裁判状态消费 |

CRC 位于原始帧偏移 `128`，原始帧 **130 B**，UART 线上 **132 B**。各块保留原有字节布局。编解码按固定偏移读写，小端整数和 `f32` 按字节取值，避免把未对齐的接收缓冲直接转换为结构体指针。 [云台导航上行消费](GIMBAL/communication/host_communication.cpp)

## 发送、接收与 DT7 解析

1. **云台保存原始遥控。** `RemoteReceive()` 每确认一帧有效 DT7，就把原始 18 B 和源时间戳作为同一个快照发布。板间任务复制这份快照。现有云台本地遥控解析继续服务云台控制。 [云台遥控接收](GIMBAL/RtosTask/remote_task.cpp)
2. **底盘用自己的驱动解析。** 底盘 Keil 目标编译自己的 `DT7.cpp`，在 `SENTRY_CHASSIS` 路径为板间数据使用独立的 `RemoteController` 实例。通过整帧校验、DT7 源时间和原始通道范围校验后，仅对新遥控样本调用原有的 `parseData(bytes)`。用驱动 getter 填充现有 `RemoteData` 并发布，底盘控制照常读取。该实例从板间解包入口取数据。 [底盘工程配置](CHASSIS/MDK-ARM/Board_C_F407.uvprojx) · [底盘 DT7 驱动](CHASSIS/user/core/BSP/RemoteControl/DT7.cpp)
3. **按固定时隙提交最新快照。** 每 8 ms 用一个 TX DMA 事务发送本方向完整帧。收齐所有源快照后记录 `tx_tick_ms`。DMA 完成前保留发送缓冲。若到时 UART 忙，记录错过的时隙，下一轮用最新快照重新组帧，序号按经过的时隙递增，接收端能看到缺口。
4. **循环 DMA 收流，任务解包。** 板间 UART 的 RX DMA 改成循环模式，建议初始缓冲 **512 B**。用 IDLE、DMA 半满和全满事件通知任务，按 DMA 写入位置消费字节。解析器保留跨回调的半帧，按 `00` 逐帧提取。先校验 COBS、帧头、版本、方向、长度和 CRC，再读每个固定数据块。长度超限或 CRC 错误时丢弃该帧并在后续分隔符恢复。解码缓冲、分隔符前的 COBS 累积缓冲和 TX 缓冲分别至少为 **130 B**、**131 B** 和 **132 B**。 [目前的 UART 接收回调](GIMBAL/RtosTask/remote_task.cpp) · [目前的板间解析与缓冲](shared/boards_communication.cpp)
5. **整帧序号和源时间各司其职。** `frame_seq` 用于统计链路缺帧，按 `u16` 回绕。收到经校验的新 `boot_id` 后，清除上一会话的跨板缓存和去重基准，再接收当前帧中有效的源样本。各数据块仍使用自己的源时间判断是否更新，DT7 使用 `dt7_source_tick_ms`。同一份遥控样本随多个拼包到达时，`parseData(bytes)` 只调用一次，避免同一鼠标相对位移被驱动重复累计。 [DT7 鼠标累加实现](CHASSIS/user/core/BSP/RemoteControl/DT7.cpp)

发送方用 `tx_tick_ms - source_tick_ms` 计算同一时钟域的样本年龄。接收侧再加按线上帧长计算的传输耗时，并从接收时刻继续累计。适配现有 `timestamp` 时使用本板时钟域，保留 `0` 的未初始化含义，重复帧不刷新源数据的有效期。里程计内的 `heading_timestamp`、雷达的 `radar_time_ms` 等嵌套字段按原值转发。外层链路仍通时，遥控或导航源停更也能按各自原有失联门限超时。 [现有接收时间戳处理](shared/boards_communication.cpp)

## 带宽和取舍

| 指标 | 当前逐类组帧 | 新版固定拼包 |
|---|---:|---:|
| 交付一轮八类数据 | 8 帧，280 B | 2 帧，214 B |
| 业务 Payload，双向合计 | 216 B | 178 B |
| 帧头、时间元数据、CRC 和 COBS 分隔，双向合计 | 64 B | 36 B |
| 双向 CRC 字段 | 16 B | 4 B |

每轮节省 **66 B（23.6%）**，其中 **38 B** 来自 DT7 改发原始帧，**28 B** 来自合并后的封装开销净减。当前各消息达到配置上限时，合计理论流量为 **17.48 kB/s**。新版将全部快照提到标称 125 Hz，合计为 **26.75 kB/s**，组帧和 DMA 提交次数从理论 **440 次/s** 降至 **250 次/s**。一轮的 CRC 失败会影响该方向全部数据块，下一有效帧即可恢复整组数据。

| 方向 | 125 Hz 下的数据量 | 230400 下占线 / 串行发送时间 | 460800 下占线 / 串行发送时间 |
|---|---:|---:|---:|
| 云台 → 底盘 | 10.25 kB/s | 44.5% / 3.56 ms | 22.2% / 1.78 ms |
| 底盘 → 云台 | 16.50 kB/s | 71.6% / 5.73 ms | 35.8% / 2.86 ms |

占线按 8N1 每字节 10 位、每个方向独立计算。现有 115200 下，底盘 → 云台的一帧需要约 **11.46 ms**，放不进 8 ms 时隙。两端先用 **230400** 联调。如果返回方向的时序余量不足，再成对试 **460800**，用实车线束和工作工况复核 UART 错误率。单次漏帧后标称有效帧间隔为 **16 ms**，预留 **4 ms** 给调度和接收抖动。

## 实施顺序与验收

1. 在两端 `communication` 模块实现同一份版本化布局与编解码规则。用现有 Payload 的字节样例验证七类非遥控数据在组帧、解包后逐字节一致，检查方向、长度、CRC、半帧和粘帧。 [云台板间模块](shared/boards_communication.cpp) · [底盘板间模块](shared/boards_communication.cpp)
2. 接入云台 DT7 原始快照和底盘驱动。用同一组原始 18 B 样例比较云台与底盘的通道、拨杆、归一化值、鼠标和键盘。重复送同一源时间的拼包，确认底盘驱动只解析一次。模拟遥控失联、导航停更和单板重启，核对旧样本不会被重新标成有效。
3. 在两端的 UART 初始化和 CubeMX 工程配置中同步调整波特率与板间 RX DMA 模式。两板配套启用新协议，回退时也成对恢复固件和波特率。 [云台 UART 配置](GIMBAL/Core/Src/usart.c) · [底盘 UART 配置](CHASSIS/Core/Src/usart.c)
4. 在控制、CAN 和 USB 双向满载时，记录每方向有效帧率、最大有效帧间隔、序号缺口、CRC 错误、UART 错误、DMA 溢出、发送忙和 1 ms 控制周期超期。稳定工况验收为每方向**每秒至少 50 个有效快照，连续有效帧间隔 ≤20 ms**。台架额外验证漏掉一个帧时的恢复间隔。各源的独立新样本率单独统计，源头低于 50 Hz 的数据按原样本年龄随帧传递。

## 已完成的对齐验证

- 两个 Keil 目标的源文件均已用 Arm Compiler 6 完整编译和链接，两端编译同一份板间实现。上位机 USB 仍在云台原 2 ms 任务运行，板间 UART 由独立任务处理。底盘在启动裁判接收后运行板间任务。
- 主机测试分别编译云台和底盘路径，将各端生产编解码器组出的 **82 B**、**132 B** 帧交给对端解码。验证通过的项目包括八类数据到达各自快照、DT7 原始帧解析、半帧和粘帧、CRC 错误后的恢复、序号回绕和缺帧、重复样本的时间戳、串口重启、对端启动会话变化及 DMA 环形缓冲回绕。
- 实车接线、UART 电气错误率、USB 满载下的收包间隔及 1 ms 控制周期超期仍需双板台架测量。固件的 `Communication::board_link_stats` 可用于读取板间有效帧、序号缺口、最大收包间隔、CRC 错误、DMA 溢出、UART 错误和 TX 错过时隙。
