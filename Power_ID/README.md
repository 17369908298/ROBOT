# Power_ID（A 板独立底盘功率采集与辨识工程）

基于 RoboMaster A 板（`STM32F427IIHx`）的独立方案 A 底盘功率采集与辨识固件工程，与 `CHASSIS` 比赛工程完全解耦。

## 硬件接口

| 外设 | 引脚 / 配置 | 用途 |
| --- | --- | --- |
| `USART1` | PB7(RX) / PB6(TX), `100000 9B EVEN`, DMA | DT7 / DBUS 遥控器（18 B 帧） |
| `UART8` | PE0(RX) / PE1(TX), `115200 8N1`, DMA | 外接串口功率计（12 B 小端裸三 `float`：`voltage, current, power`） |
| `CAN1` | PD0(RX) / PD1(TX), `1 Mbps` | 4 × GM3508 / C620（发 `0x200`，收 `0x203/0x204/0x202/0x201`） |
| `USB OTG FS` | CDC 虚拟串口 | 1 kHz 批量非阻塞上传 92 B 二进制采集帧 |

## 目录说明

- `RtosTask/power_id_config.hpp`：底盘几何、轮向符号、轮速 PID、电机换算、遥控/功率计超时配置。
- `RtosTask/power_id_data.hpp`：短关中断快照原语 `Snapshot<T>` 与 `PowerIdApp::power_id_watch`。
- `RtosTask/power_id_tasks.{hpp,cpp}`：HAL 中断回调、1 kHz 控制与采集入队任务、1 kHz CAN 发送任务、USB CDC 刷新。
- `../shared/power_id/`：纯 C++17 跨板复用采集组件（帧编解码、SPSC 环、功率计解析器、异步记录器、双模式情景播放器）。
- `../tools/power_id/`：主机端 Python 采集、对齐、拟合、报告工具链与 `profiles/default_omni.yaml`。
- `../tests/power_id/`：C++17 单元测试与 Python 端到端测试。

## Keil 工程与 Watch 控标

打开 `MDK-ARM/Hero_gimbal.uvprojx`（已配置 AC6 C++17）全量编译烧录；Debug Watch 添加：

```text
PowerIdApp::power_id_watch
```

- `cmd_mode`：
  - `0` = `Idle`（停机，不主动推帧）
  - `1` = `ManualGuided`（下地遥控完全控制底盘；摇杆左 XY 平移、滚轮或右 X 旋转；`S1=2 & S2=2` 为 `STOP`）
  - `2` = `AutoCurrentSweep`（架空电流扫频，15.5 s，无额外 1.0 A 软限流）
  - `3` = `AutoSpeedSweep`（架空 4 轮速度环闭环 21 阶段多工况扫频，54.0 s，直接复用轮速 PID）
- `cmd_scenario_id`：`0..7` 对应 `S0_StaticIdle..S7_HoldoutLoad`
- `cmd_recording`：`0 / 1` 启停录制（`ManualGuided` 下 `0 -> 1` 自动递增 `repeat_idx`）
- `cmd_advance_phase`：写 `1` 标记下一子阶段后自动清 `0`
- `cmd_clear_abort`：写 `1` 清除 `safety_abort` 后自动清 `0`
- `cmd_divider`：采样分频（默认 `1` = 1 kHz，`5` = 200 Hz）

更多主机端 CLI 与拟合说明见 [tools/power_id/README.md](../tools/power_id/README.md)。
