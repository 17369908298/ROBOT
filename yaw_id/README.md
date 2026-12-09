# GM6020 小 Yaw 参数辨识工程（SOP V3.0 混合三阶段版）

本工程是独立的小 Yaw 台架辨识固件，基于 STM32F427II + FreeRTOS + `user/core` 驱动构建，不接入视觉、发射机构或整车任务。完整辨识方法论与实机 SOP 见 [id_dosc.md](id_dosc.md)。

## 核心架构升级（V3.0）

- **混合三阶段辨识**：1 kHz 控制周期同步运行 **USB CDC 1 kHz Schema 6 全速日志导出**（供 MATLAB 深度三阶段分析）与 **板端 `prbs_isid` 纯 C11 三阶段模块**（20.32 s Live Watch 现场快检）。
- **USB CDC 1 kHz 无损链路**：替代原 UART8 115200 bps / 200 Hz 抽样；Schema 6 共 **16 通道 = 68 B/帧**（64 B 载荷 + 4 B JustFloat 帧尾，单帧及 `1..15` 帧批量发送均避开 USB FS 64 B ZLP 粘包），128 帧定长环形缓冲与 1 kHz 控制任务解耦，并带 USB 枚举与空指针守卫。
- **四步完备激励体系**（在 `app/yaw_id_config.hpp` 选择 `Config::mode`）：
  - `Mode::SlowSweep (5)` — **实验 0**：0.15 Hz 慢速双向扫角（核查零偏、弹性回复刚度 $K$、陀螺-编码器比值）；
  - `Mode::ConstSpeedScan (6)` — **实验 1**：$\pm 0.3 \sim \pm 3.0\text{ rad/s}$ 五档匀速往返（解耦 $B$ 与 $F_c$）；
  - `Mode::InverseRepeatPrbs (3)`（默认）— **实验 2**：7 级反码重复零直流 LFSR（508 拍，支持 3 组种子 `prbs_seed_index = 0/1/2` 与 `20/40 ms` 窗，同步驱动板端 `prbs_isid`）；
  - `Mode::SteppedSine (4)` — **实验 3**：`0.5–10 Hz` 分段稳态正弦（仅作独立频域验证集）。
- **ArmClang 6 安全编译契约**：`tools/build.py` 与 `MDK-ARM/Hero_gimbal.uvprojx` 均显式启用 `-fno-finite-math-only`，确保全工程 IEEE `isfinite()` 检查不被编译器优化消除。

## 文件入口

| 文件 | 用途 |
| --- | --- |
| `app/yaw_id_config.hpp` | 电机、USB CDC Schema 6、四步激励、行程保护与板端门限配置 |
| `app/yaw_id_core.hpp` | Schema 6 打包/CRC24、四步激励波形、状态机、软限位与 `BoardIdPipeline` |
| `app/yaw_id_app.cpp` / `.h` | 1 kHz 控制任务、CAN/IMU 接入、128 帧环形缓冲、USB CDC 批量发送、Live Watch 汇总 |
| `app/prbs_isid/*` | 移植自 `gimbal-lqr-eso` 的纯 C11 三阶段模块（Welch-Hann FRF + 双精度中心化 ISID） |
| `app/omni_reference_config.hpp` | `SENTRY/GIMBAL/RtosTask/gimbal_config.hpp` 的本地配置快照 |
| `tools/decode_yaw.py` | 离线 JustFloat 二进制解码器（默认 `--schema 6`，兼容 5/4/3，不打开串口） |
| `tools/identify_yaw_6020.m` | MATLAB 三阶段辨识套件（非参数 FRF/相干度/陀螺自检 + ISID/IV-ISID/$K$ 诊断/$\Delta t$ 扫描 + 6 重门控 + 精确 ZOH LQR + JSON 导出） |
| `id_dosc.md` | SENTRY 小 Yaw 参数辨识标准操作文档（SOP V3.0 定稿） |
| `MDK-ARM/Hero_gimbal.uvprojx` | Keil 工程，Target 名称 `YawId` |

## 硬件与连接

| 功能 | 接口 | 参数 |
| --- | --- | --- |
| GM6020 小 yaw | CAN2（PB12/PB13，1 Mbps） | 反馈 `0x206`，电流控制帧 `0x1FE` 第 2 槽（ID 2，必须确认电机为电流环模式） |
| Roll / Pitch J4310 | CAN1（PD0/PD1，1 Mbps） | Roll 反馈 `0x07`/发 `0x06`；Pitch 反馈 `0x05`/发 `0x04`（MIT 模式） |
| 大 yaw J6006 | CAN1（发 `0x02`） | 固件持续发送失能 `0xfd`，**实机必须额外使用机械工装刚性锁死** |
| DT7 遥控器 | USART1（PB7/PB6） | 100000 baud，9B + EVEN，1 停止位 |
| HI12 主 IMU | UART7（PE7/PE8） | 921600 baud，8N1，循环 DMA 接收 82 字节浮点帧 |
| VOFA+ 遥测 | **板载 USB FS CDC 虚拟串口** | **1 kHz，JustFloat，16 通道（Schema 6，68 B/帧）** |

## USB CDC Schema 6 通道表（16 通道，68 B/帧）

| 通道 | 列名 | 含义 / 单位 |
| --- | --- | --- |
| I0 | `time_s` | 1 kHz 控制周期时间戳（s，本轮起点为零） |
| I1 | `tau_cmd_nm` | 经限幅、斜率与 `int16` 量化后的最终下发总力矩（N·m） |
| I2 | `tau_id_nm` | 限幅前独立外生激励分量 $r(t)$（N·m） |
| I3 | `theta_imu_rad` | HI12 IMU 原始 yaw 角（rad） |
| I4 | `omega_imu_rad_s` | HI12 IMU 原始未滤波 yaw 角速度（rad/s） |
| I5 | `theta_enc_rad` | GM6020 电机编码器展开角（rad） |
| I6 | `omega_enc_rad_s` | GM6020 电机编码器转速（rad/s） |
| I7 | `pitch_rad` | HI12 IMU pitch 角（rad） |
| I8 | `roll_rad` | HI12 IMU roll 角（rad） |
| I9 | `imu_time_s` | 对应 HI12 完整帧接收时间戳（s） |
| I10 | `motor_raw_fb` | GM6020 反馈原始 `int16` 电流码（未私自乘换算系数） |
| I11 | `mode_stage` | `mode * 100 + stage` |
| I12 | `flags` | 状态与保护位掩码（bit15=32768 表示 USB 环形缓冲曾溢出） |
| I13 | `frame_sequence` | 24 位循环序号（1 kHz 逐帧 +1） |
| I14 | `schema_version` | 固定为 `6` |
| I15 | `frame_crc24` | `I0..I14` 原始 60 字节 CRC32/ISO-HDLC 低 24 位 |

Keil / EmberProbe Live Watch 观测变量：`yaw_id_live_summary`（板端三阶段 `valid, fail_reason, j_kg_m2, b_nm_s_rad, vaf_percent, nonparam_coherence_mean, gyro_scale, gyro_corr, frf_match_err_pct, sat_pct`）、`yaw_id_probe_channels[24]`、`yaw_id_state`、`yaw_id_fault`、`yaw_id_tx_drops`、`yaw_id_usb_tx_batches`、`yaw_id_ring_peak`、`yaw_id_can_errors`。

## 离线解码与 MATLAB 三阶段辨识

```powershell
# 离线解码 VOFA 保存的 Schema 6 原始二进制（无损保留 float32 与字节级 CRC24）
python tools/decode_yaw.py --decode data/prbs1.bin --out data/prbs1.csv
# 回放旧版 Schema 5 / 4 / 3：
python tools/decode_yaw.py --schema 5 --decode data/old.bin --out data/old.csv
```

```matlab
addpath('tools');
% 完整三阶段辨识 + 独立验证 + 6 重质量门控 + LQR 增益 + 候选 JSON 导出：
r = identify_yaw_6020(["data/prbs1.csv", "data/prbs2.csv"], ...
    ValFiles="data/prbs3.csv", ...
    SpeedScanFiles="data/speed_scan.csv", ...
    SineValFiles="data/stepped_sine.csv", ...
    ExportJson="data/candidate_small_yaw.json");

% 若直接读取 VOFA 导出的十进制 CSV（舍入导致字节 CRC 不匹配）：
r = identify_yaw_6020("data/vofa_prbs1.csv", VerifyCRC=false);
```

## 构建与回归验证

```powershell
# 1. 板级固件编译与链接（Arm Compiler 6.21）
python tools/build.py --toolchain D:/ARM/ARMCLANG

# 2. 主机回归测试（Python 解码器 + MSVC C11/C++17 状态机与 1 kHz BoardIdPipeline 闭环仿真）
python tools/run_host_tests.py

# 3. MATLAB 三阶段回归测试（Schema 3/4/5/6 + 故障注入反例检测）
python tests/make_fit_fixture.py
matlab -batch "run('tests/test_fit.m')"
```
