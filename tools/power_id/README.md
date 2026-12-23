# 方案 A 电机级功率辨识采集与拟合工具

高复用、低耦合组件，用于采集电机级 6 项功率模型数据并拟合参数：

$$P_i(I_i, \omega_i) = c_0 + c_1 I_i + c_2 \omega_{\text{loss}} + c_3 I_i \omega_i + c_4 I_i^2 + c_5 \omega_i^2$$

## 目录结构

- `Power_ID/`（STM32F427xx **A 板独立采集工程**，与 `CHASSIS` 比赛工程完全解耦）
  - `USART1`（PB7/PB6, `100000 9B EVEN` DMA）：DT7 DBUS 遥控器
  - `UART8`（PE0/PE1, `115200 8N1` DMA）：外接串口功率计（12 B 小端裸三 `float`：`voltage, current, power`，无帧头无 CRC，IDLE 整包校验）
  - `CAN1`（PD0/PD1, 1 Mbps）：4 × GM3508 / C620（发 `0x200`，收 `0x203/0x204/0x202/0x201`）
  - `USB OTG FS CDC`：1 kHz 批量非阻塞上传 92 B 二进制采集帧
- `shared/power_id/`（纯 C++17 头文件，无 HAL/FreeRTOS 依赖，可跨板复用）
  - `power_id_frame.hpp`：小端固定二进制帧（4 电机 = 92 B）与 CRC16-CCITT 编解码。
  - `power_id_ring.hpp`：静态内存 SPSC 无锁环形缓冲，统计满环丢帧。
  - `power_id_meter.hpp`：可插拔串口功率计解码器（`RawFloat3PowerMeterParser`、`AsciiPowerMeterParser`、`BinaryPowerMeterParser`）。
  - `power_id_recorder.hpp`：`record()` 1 kHz O(1) 无锁入队 + `flush()` 低优先级批量非阻塞发送（遇忙保留缓冲不丢包）。
  - `power_id_scenario.hpp`：多模式情景管理器（`ManualGuided` / `AutoCurrentSweep` / `AutoSpeedSweep`）。
- `tools/power_id/`（主机端 Python 工具链，仅依赖 `numpy`、`scipy`、`pyyaml`、`pyserial`、`matplotlib`）
  - `protocol.py`：与 `power_id_frame.hpp` 逐字节对齐的流式解码器、丢帧检测、CSV 与历史 `3508_power.csv` 读取。
  - `collector.py`：USB CDC 接收、实时状态显示、落盘 `frames.bin` / `frames.csv` / `meta.json`。
  - `align.py`：数据清洗、互相关时间延迟对齐、裁判 `0x0202` `buffer_energy` 非饱和窗口校核。
  - `fit.py`：支持 `w` vs `|w|`、`credit_regeneration` 开关、`i_cmd` vs `i_fb` 双轨对比、OLS/Ridge/Huber 鲁棒求解、物理非负约束、共线性 VIF、留一情景交叉验证（LOSO）及温度分桶分析。
  - `report.py`：生成 Markdown 报告、JSON 结果、4 合 1 残差/时序图及可直接粘贴到 `CHASSIS/RtosTask/chassis_config.hpp` 的 C++ 片段。
  - `profiles/default_omni.yaml`：标准 S0–S7 下地遥控引导手册与架空扫频配置。

## A 板 Keil Watch 控标（`PowerIdApp::power_id_watch`）

- `cmd_mode`：
  - `0=Idle`（停机，不主动推帧）
  - `1=ManualGuided`（下地遥控完全控制底盘速度，仅打标与录制；`S1=2 & S2=2` 为 `STOP`）
  - `2=AutoCurrentSweep`（架空电流扫频，15.5 s，无额外 1.0 A 软限流，仅受电机 `[-16384, 16384]` 限幅及超速/超温保护）
  - `3=AutoSpeedSweep`（架空 4 轮速度环闭环 21 阶段多工况扫频，54.0 s，直接复用轮速 PID 及其原始输出限幅）
- `cmd_scenario_id`：`0..7` 对应 `S0_StaticIdle..S7_HoldoutLoad`
- `cmd_recording`：`0/1` 启停录制（`ManualGuided` 下 `0 -> 1` 自动递增 `repeat_idx`）
- `cmd_advance_phase`：写 `1` 标记下一子阶段后自动清 `0`
- `cmd_clear_abort`：写 `1` 清除 `safety_abort` 后自动清 `0`
- `cmd_divider`：采样分频（默认 `1` = 1 kHz，`5` = 200 Hz）

> 启动 `cmd_mode=2/3` 前需先将遥控器拨至允许输出档位（非 `S1=2 & S2=2`）；随时切回 `STOP` 会立即触发 `safety_abort` 归零输出并停录。

## 主机端命令行用法

1. **USB 采集**（连接 A 板 USB CDC 虚拟串口）：
   ```powershell
   python -m tools.power_id.collector --port COM7 --tag cold_battery --battery-v 25.0 --surface carpet --meter raw3float_uart8
   ```
2. **拟合与出报告**（同时对比 `i_fb_a`）：
   ```powershell
   python -m tools.power_id.report captures/power_id/run_xxx/frames.bin --compare-fb --out-dir captures/power_id/run_xxx/report
   ```
3. **兼容拟合仓库历史 `3508_power.csv`**：
   ```powershell
   python -m tools.power_id.report CHASSIS/user/core/Alg/PowerControl-TestVersion/PythonProject/data/Fitting/3508_power.csv --legacy-3508 --out-dir /tmp/legacy_report
   ```
4. **运行验证**：
   ```powershell
   python tests/power_id/test_pipeline.py
   ```
