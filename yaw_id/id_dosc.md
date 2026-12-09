# SENTRY 云台小 Yaw（GM6020）系统参数辨识标准方法文档与工程改造方案（SOP V3.0 定稿）

> **适用对象**：SENTRY 哨兵云台控制算法与嵌入式开发人员  
> **适用硬件**：STM32F427II 云台主控 + 小 Yaw DJI GM6020（CAN2 ID 2，**电流环模式 `0x1FE`**）+ HI12 主 IMU（UART7）+ Roll/Pitch J4310（CAN1）+ 大 Yaw J6006（CAN1，**机械锁死**）  
> **参考基线**：`SENTRY` 仓库 `HEAD 56856e592c3f3a8f09007400fee2a916dbfe94d2`（`yaw_id` 与 `GIMBAL`），全面对标开源工程 `gimbal-lqr-eso`（`docs/gm6020_identification.md`、`docs/system_identification.md` 与 `experimental/prbs_isid`）。

---

## 一、已确定的方案选型总览

| 决策项 | 定稿选型 | 核心设计理由 |
| --- | --- | --- |
| **1. 总体辨识架构** | **混合模式（离线高采样 + 板端快检）** | 1 kHz 控制周期内同步运行 **Schema 6 高速日志导出**（供 PC 深度诊断/留档）与 **`prbs_isid` 纯 C11 板端三阶段模块**（20.3 s Live Watch 现场快检）。 |
| **2. 数据导出链路** | **板载 USB CDC 虚拟串口（1 kHz 全速无损）** | 彻底消除原 UART8 `115200 bps / 200 Hz` 抽样瓶颈与 5 ms 时延分辨率损失；采用 **16 通道 = 68 B/帧**（规避 USB FS 64 B ZLP 粘包停顿）+ 128 帧有界缓冲 + 枚举守卫。 |
| **3. 离线分析技术栈** | **MATLAB 主力套件**（升级 `tools/identify_yaw_6020.m`） | 沿用现有 MATLAB 工作流，一套完成 Stage 2 非参数体检 + Stage 3 ISID/IV-ISID/$K$ 诊断/$\Delta t$ 扫描 + 6 重门控 + 绘图 + JSON 导出 + 离散 ZOH LQR 求解；`tools/decode_yaw.py` 同步兼容 Schema 6 离线 `.bin` 解码。 |
| **4. 机械构型与模型策略** | **默认水平锁死 + 内置投影与弹性诊断** | 台架要求刚性机械锁死大 Yaw、Pitch/Roll 调至水平；实验 0 与分析脚本强制内置**陀螺-编码器比值校验**、**欧拉角速度投影校验**与 **$K\theta$ 弹性回复刚度诊断项**，现场实测后自动暴露隐患。 |
| **5. 实机激励实验体系** | **完整四步实验** | 实验 0 慢速双向扫角 → 实验 1 多速度匀速扫描（解耦 $B, F_c$）→ 实验 2 7 级反码重复 PRBS × 3 轮（专攻 $J$ 与宽频）→ 实验 3 优化 SteppedSine（1–10 Hz 独立频域验证）。 |
| **6. 工程落地与 Git 规范** | **独立 `codex/` Worktree 分批实施** | 定稿替换 `yaw_id/id_dosc.md`；代码改动全部在从远程 `main` 核实基线创建的独立 Worktree 中完成并经主机回归 + Arm Compiler 6.21 构建验收，不污染主工作区。 |

---

## 二、现状审查与实测数据根因总结（为什么必须改）

### 2.1 `yaw_id` 当前代码相对 `gimbal-lqr-eso` 的核心缺口

1. **遥测缺关键信号且抽样率过低**：当前 Schema 5（UART8 `115200 bps`，200 Hz，10 通道）删去了外生激励 `tau_id_nm`、GM6020 编码器角/速与 `pitch_rad`/`roll_rad`，无法做闭环无偏 FRF、相干度、IV-ISID 与陀螺-编码器自检；5 ms 抽样间隔掩盖 1–3 ms 级执行滞后。
2. **激励频段失衡且 PRBS 非零直流**：默认 SteppedSine（222 s）中 `0.2–0.5 Hz` 占 **75.7%** 样本，惯量主导的 `2–6 Hz` 仅占 13.5%；现有 PRBS 为 100 ms `xorshift32`（非零直流、带宽过低），且缺少多速度匀速扫描。
3. **拟合算法依赖平滑差分且无体检门控**：`tools/identify_yaw_6020.m` 使用 5 点滑动平均（25 ms 窗）+ `gradient()` 差分求导，缺少偏置项 $\tau_0$、缺少 Stage 2 非参数体检、无 $\Delta t$ 滞后扫描、无留出验证集，且自由搜索 `omega_s` 恶化 $B/F_c$ 共线性。
4. **应完整保留的原有优势**：1 kHz TIM6 节拍、8 ms 看门狗、遥控 3/3 防误触联锁、Governor 预测行程保护、硬限位/超速锁死、扩展 64 位 DWT 微秒时钟、CRC24 校验及 MSVC/Python/MATLAB 主机测试框架。

### 2.2 实机数据 `build/diagnostics/current_fit.mat` 的实证诊断结论

对当前实测数据（222 s SteppedSine，当前脚本拟合得 $J=0.01280,\; B=\mathbf{-0.03820},\; R^2=0.7895$）执行 Stage 2 非参数体检与 ISID 扫描，定量锁定三个实测根因：

| 根因 | 实测证据 | 对辨识结果的破坏 | 新方案中的根治措施 |
| --- | --- | --- | --- |
| **1. 陀螺与欧拉角存在 12% 比例偏差** | `gyro[2]` 相对 `d(theta)/dt` 回归斜率仅 **`0.8808`**（0.2–0.5 Hz 约 0.84，2–6 Hz 约 0.91） | 直接使 $J$ 与 $B$ 产生约 +13.5% 系统性标度误差 | Schema 6 补齐编码器角/速 + `pitch_rad`/`roll_rad`；Stage 2 强制检查 $\alpha_{\text{gyro}} \in [0.97, 1.03]$ 并校验欧拉角速度投影 |
| **2. 未建模物理回复刚度 $K \approx 0.93\text{ N}\cdot\text{m/rad}$** | `0.2–1.0 Hz` 相位超前 **$+19^\circ\text{–}+49^\circ$**；高频表观惯量严格遵循 $J_{\text{app}}(f)=J-K/(2\pi f)^2$（2→6 Hz：`0.00936 → 0.01533`）；加 $K\theta$ 后 2–6 Hz VAF 达 **99.43%** | 系统性低估惯量 $J$ 约 17%，且低频残差拉垮 $R^2$ | 实验 0 专门量化 $K$；现场排查供弹管/线束/滑环或底座倾斜；MATLAB 同步输出 5 参诊断解 |
| **3. 总回路与传感滞后约 $6\text{–}8\text{ ms}$** | 4 Hz 相位 $-94.4^\circ$、6 Hz 相位 **$-103.0^\circ$**（突破纯刚体 $-90^\circ$ 极限）；6 Hz 时 $-\omega^2 J T_d \approx -0.15$ | 将无约束最小二乘阻尼 $B$ 直接拉成负值（`-0.038`） | USB CDC 1 kHz 消除抽样滞后；改用原始陀螺 + ISID；内置 $\Delta t \in [-5, +15]\text{ ms}$ 扫描与编码器相位比对 |

---

## 三、物理模型、GM6020 标度铁律与坐标一致性

### 3.1 完整诊断动力学模型

在大 Yaw **刚性机械锁死**、Roll/Pitch 保持固定水平姿态的条件下，定义小 Yaw 辨识诊断模型：

$$\tau_{\text{eff}} = J\dot{\omega} + B\omega + F_c\tanh\!\left(\frac{\omega}{v_c}\right) + K(\theta - \theta_0) + \tau_0$$

- **核心发布参数**：惯量 $J$（$\text{kg}\cdot\text{m}^2$）、黏性阻尼 $B$（$\text{N}\cdot\text{m}\cdot\text{s/rad}$）、库仑摩擦 $F_c$（$\text{N}\cdot\text{m}$，在固定过零速度 $v_c = 0.10\text{ rad/s}$ 下由实验 1 解耦）。
- **必含偏置项**：$\tau_0$（$\text{N}\cdot\text{m}$），通过去均值中心化消除常量偏置对 $J, B$ 的污染。
- **专项诊断项**：$K$（$\text{N}\cdot\text{m/rad}$）。若实验 0 与 5 参 ISID 检出 $K > 0.1\text{ N}\cdot\text{m/rad}$，必须先排查机械走线/滑环/水平度；若机构无法消除，须在辨识中扣除 $K\theta$ 并在文档中声明工况条件。

### 3.2 GM6020 电流模式与标度铁律

1. **驱动模式确认**：使用 RoboMaster Assistant（$\ge 2.7$）确认小 Yaw 电机固件 $\ge 1.0.11.2$ 且设为**电流环模式**，保存截图归档。
2. **唯一控制组帧**：CAN2 反馈 `0x206`（ID 2），控制指令仅发 `0x1FE` 第 2 槽，严禁混用电压帧 `0x1FF`：
   $$I_{\text{cmd}} = \text{raw}_{\text{cmd}} \times \frac{3.0}{16384.0},\qquad \tau_{\text{cmd,nom}} = K_{t,\text{nom}} I_{\text{cmd}}\quad (K_{t,\text{nom}} = 0.741\text{ N}\cdot\text{m/A})$$
3. **有效模型语义**：未经外部扭矩传感器/砝码力臂标定前，以 $\tau_{\text{cmd,nom}}$ 为输入标签拟合得到的是**名义电流指令标度下的有效模型**（包含电流环静态增益 $K_a$）。只要 `GIMBAL` 正式控制器复用同一套 `TorqueCurrentConverter` 参数，可直接用于前馈与 LQR/ESO 整定；但报告必须标注为 `nominal_current_command_effective_model`。
4. **反馈电流原码禁令**：GM6020 反馈字节 `current_raw` 未经独立标定前，**禁止**按 `3/16384` 当作真实安培/力矩参与拟合；Schema 6 仅记录原始 `int16_t motor_raw_fb` 供电流跟随诊断。

### 3.3 坐标系与速度通道一致性校验

- 俯视逆时针为正：确认正电流指令 $\tau_{\text{cmd}} > 0$、电机编码器速度 $\omega_{\text{enc}} > 0$、IMU 角度增量 $\Delta\theta_{\text{imu}} > 0$、角速度 $\omega_{\text{imu}} > 0$ 四者同号。
- 采样前将 Pitch 调至水平（$|\theta_p| \le 0.03\text{ rad}$）且 Roll 稳定在水平目标位；分析脚本同时利用记录的 `pitch_rad`、`roll_rad` 与 `theta_enc_rad` 执行强制自检：
  $$\alpha_{\text{gyro}} = \frac{\sum \Delta q_{\text{enc},k}\cdot \int_k \omega_{\text{imu}}\,dt}{\sum (\Delta q_{\text{enc},k})^2} \in [0.97,\, 1.03],\qquad \rho_{\text{gyro,enc}} \ge 0.995$$
  若实测 $|\alpha_{\text{gyro}} - 1| > 3\%$，立即阻断发布并定位体轴倾角投影（$\omega_{\text{yaw,world}} = (\sin\phi\,\omega_y + \cos\phi\,\omega_z)/\cos\theta_p$）或大 Yaw 底座滑移问题。

---

## 四、整体工作流与三阶段技术架构

```mermaid
flowchart TD
    S0["Phase 0: 台架准备\n· GM6020 电流模式 0x1FE 确认\n· 大 Yaw 刚性机械锁死 + Pitch/Roll 水平锁定\n· 线束/供弹管弹性与同号自检"] --> S1

    S1["Phase 1: Stage 1 激励与 1 kHz 双轨采集\n· 实验 0: 慢速双向扫角\n· 实验 1: 多速度匀速往返\n· 实验 2: 7 级反码重复 PRBS x 3 轮\n· 实验 3: SteppedSine 1-10 Hz (仅验证)\n[USB CDC 1 kHz Schema 6 + 板端 prbs_isid 同步运行]"] --> S2

    S2["Phase 2: Stage 2 非参数体检 (板端 Live Watch + MATLAB)\n· 数据切片 (CRC24 / 序号 / 饱和<5% / 禁跨断口)\n· 陀螺 vs 编码器一致性 (gyro_scale, gyro_corr)\n· Welch-Hann 间接闭环 FRF: G_hat = S_rw / S_rt\n· 相干度 gamma^2(w) 划定有效频带 + 逆频响粗估 J/B\n· 低频相位超前(K)与高频超 -90 deg(滞后)告警"] --> G2{"Stage 2 体检通过?"}

    G2 -- "否: 修复机械/姿态/接线" --> S0
    G2 -- "是" --> S3

    S3["Phase 3: Stage 3 参数辨识与交叉验证 (MATLAB)\n· 实验 1 匀速段提取摩擦/阻尼基准 (B, Fc, K, tau0)\n· 20/40 ms 窗逐点梯形积分 ISID (严禁差分)\n· 双精度 QR/SVD: 3 参发布 + 4 参参考 + 5 参 K 诊断 + 锁定摩擦单 J\n· 两阶段工具变量 IV-ISID (以 r=tau_id 去闭环偏差)\n· Delta-t 滞后敏感性扫描 (-5..+15 ms) 诊断负 B"] --> G3{"6 重质量门控全部通过?"}

    G3 -- "否: 排查滞后/刚度/重采" --> S3
    G3 -- "是" --> S4

    S4["Phase 4: LQR/ESO 整定与 GIMBAL A/B 验收\n· 导出 candidate_small_yaw.json + 精确 ZOH DARE 求 K_theta/K_omega\n· 核算 LESO 带宽 w0 (防 J*w0^3 增益激增) 与 tau_bias_ki 消融\n· 4 工况同轨迹 A/B 对比 + 解锁大 Yaw 双轴耦合验证"]
```

---

## 五、定稿通信协议、激励设计与板端快检规格

### 5.1 USB CDC 1 kHz 遥测协议（Schema 6，16 通道，68 B/帧）

每帧固定为 **16 个 little-endian `float32`（64 B）+ JustFloat 帧尾 `00 00 80 7F`（4 B）= 68 字节**。

> **USB Full-Speed 关键约束**：USB FS Bulk IN 端点最大包长为 64 字节。单帧 68 B（`68 mod 64 = 4 ≠ 0`）**天然规避 64 字节整数倍 ZLP 粘包延迟**；发送任务批量合并上限设为 **15 帧**（$15 \times 68 = 1020\text{ B}$，$1\text{–}15$ 帧均不为 64 的整数倍），1 kHz 全速带宽仅 `68 KB/s`（约占 USB FS 实测吞吐 $< 9\%$）。

| 通道 | 列名 | 含义与单位 | 说明 |
| --- | --- | --- | --- |
| `I0` | `time_s` | 1 kHz 控制周期时间戳（s，以本轮起点为零） | DWT 64 位扩展时钟 |
| `I1` | `tau_cmd_nm` | 经软 PD、Governor、限幅、斜率与 `int16` 量化后的**最终下发总力矩**（N·m） | 回归输入 $u$ |
| `I2` | `tau_id_nm` | 限幅前的**独立外生激励分量** $r(t)$（N·m） | Stage 2 间接 FRF 与 IV-ISID 工具变量 |
| `I3` | `theta_imu_rad` | HI12 IMU Yaw 原始角（rad，含配置方向符号） | 未减控制器中心角 |
| `I4` | `omega_imu_rad_s` | HI12 IMU Yaw 原始角速度（rad/s，未软件低通） | 回归主速度输出 $y$ |
| `I5` | `theta_enc_rad` | GM6020 电机编码器展开角（rad，统一正方向） | Stage 2 陀螺-编码器自检 |
| `I6` | `omega_enc_rad_s` | GM6020 反馈转速（rad/s，由 RPM 换算） | 无 IMU 群延迟的相位基准对照 |
| `I7` | `pitch_rad` | HI12 IMU Pitch 姿态角（rad） | 核查 Pitch 水平与固定状态 |
| `I8` | `roll_rad` | HI12 IMU Roll 姿态角（rad） | 核查 Roll 水平与 3D 欧拉投影校验 |
| `I9` | `imu_time_s` | I3/I4 对应 HI12 完整帧接收时间戳（s，同零点） | 用于剔除重复帧与统计接收龄期 |
| `I10` | `motor_raw_fb` | GM6020 原始反馈电流码 `int16_t`（原样转 float，**不乘系数**） | 电流跟随与标度诊断 |
| `I11` | `mode_stage` | `mode * 100 + stage`（整数编码） | 区分实验 0–3 及分段编号 |
| `I12` | `flags` | 运行状态与保护位掩码（沿用现有位定义，新增 bit15 标记 USB 缓冲溢出） | 精确筛选无饱和/无异常样本 |
| `I13` | `frame_sequence` | 24 位循环采样序号（1 kHz 每周期 +1） | 精确检测丢帧缺口 |
| `I14` | `schema_version` | 固定为 `6` | 防旧布局混用 |
| `I15` | `frame_crc24` | `I0..I14` 原始 60 字节 CRC32/ISO-HDLC 低 24 位 | 字节级完整性校验 |

**USB CDC 实时无阻塞实现铁律**：
1. `control_task`（1 kHz，`osPriorityHigh`）仅向 **128 帧定长环形缓冲区（约 8.7 KB SRAM）** 写入 `TelemetryPacket`（临界区拷贝耗时 $< 2\ \mu\text{s}$），绝不直接调用 USB 发送；缓冲满则递增 `yaw_id_tx_drops` 并置溢出标志，绝不阻塞控制任务。
2. `telemetry_task`（`osPriorityNormal`）在 `hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED && hUsbDeviceFS.pClassData != nullptr` 条件下，从环形缓冲批量取出 `1..15` 帧调用 `CDC_Transmit_FS()`；未连接 USB 或 `USBD_BUSY` 时短退避不触发 HardFault，且控制任务停止超过 20 ms 时保持 50 Hz 无效状态心跳帧（`mode=0, flags|=8193`）供 VOFA 确认链路在线。
3. **上位机采集建议**：VOFA+ 直接打开 STM32 USB 虚拟串口（JustFloat，16 通道），优先保存原始 `.bin` 再用 `tools/decode_yaw.py --schema 6` 转为无损 CSV（强制通过 CRC24 校验）；直接导出 VOFA CSV 时同样保留全部 `I0..I15` 列。

### 5.2 四步激励模式规格（`app/yaw_id_config.hpp` / `app/yaw_id_core.hpp`）

| `Mode` 枚举 | 对应实验 | 波形与参数设计 | 用途与数据归属 |
| --- | --- | --- | --- |
| `SlowSweep = 5` | **实验 0：慢速双向扫角** | $0.15\text{–}0.20\text{ Hz}$ 小幅三角/正弦位置闭环扫角 $\pm 0.30\text{ rad}$，3 个完整周期（约 15–20 s） | 测零偏、静摩擦滞回、线束回复刚度 $K$ 与陀螺-编码器比值 $\alpha_{\text{gyro}}$ |
| `ConstSpeedScan = 6` | **实验 1：多速度匀速扫描** | 梯形速度/斜坡位置轨迹在 $\pm 0.35\text{ rad}$ 内往返，中间 $\pm 0.22\text{ rad}$ 匀速段；速度档位 **`±0.3, ±0.6, ±1.2, ±2.0, ±3.0 rad/s`**（5 档 × 正反 × 4 往返，约 60 s） | 匀速段 $|\dot\omega| < 0.2\text{ rad/s}^2$ 彻底解耦 $B, F_c, \tau_0$（及 $K$）；前 3 往返训练，第 4 往返留出验证 |
| `InverseRepeatPrbs = 3`（升级原 `Prbs`） | **实验 2：反码重复 PRBS** | **7 级 LFSR（$x^7+x^6+1$）反码重复 254 拍零直流 × 2 周期 = 508 拍**，起停 10 拍斜坡；整数节拍计数消除漂移；支持 `20 ms`（宽带档 10.16 s）与 `40 ms`（对标档 20.32 s，默认）；3 组预设种子（`0x7F / 0x55 / 0x3A`）动态幅值预算保证峰值 $\le 0.85\,\tau_{\max}$ | **核心训练与辨识集**：3 轮中前 2 轮训练，第 3 轮留出作时域独立验证；同步驱动板端 `prbs_isid` 快检 |
| `SteppedSine = 4`（优化） | **实验 3：分段稳态正弦** | 频点优化为 **`[0.5, 1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0]` Hz**，每频点按时长下限自适应周期数（每档稳定 4–6 s，总长约 50–70 s），避开 0.2 Hz 过度堆积 | **独立频域验证集**（严禁混入 PRBS 训练集），校验 1–10 Hz 幅频/相频精度 |

### 5.3 板端 `prbs_isid` 1 kHz 快检接入规格

直接将 `gimbal-lqr-eso/experimental/prbs_isid` 的 4 组纯 C11 源文件（`prbs_excitation.c`、`nonparametric_id.c`、`parametric_isid.c`、`prbs_isid.c`）隔离引入 `yaw_id/app/prbs_isid/`：
- 仅在 `Mode::InverseRepeatPrbs` 激活时启用，作为 Stage 1 激励生成器（或在 `Exciter` 与 `prbs_isid` 之间共享同一 PRBS 输出，确保板端 Live Watch 与 USB 日志的 `tau_id_nm` 完全逐拍一致）。
- 小 Yaw 专用默认门限：`window_s = 0.04f`（可切换 `0.02f`）、`yaw_travel_max_deg = 25.0f`（对应 `0.436 rad < hard_angle_rad`）、`j_min_kg_m2 = 0.003f`、`j_max_kg_m2 = 0.05f`、`b_min_nm_s_rad = 0.001f`、`b_max_nm_s_rad = 0.5f`、`coherence_min = 0.50f`、`sat_frac_max = 0.05f`、`vaf_min_percent = 80.0f`。
- 暴露全局 `volatile` 只读镜像结构体 `yaw_id_live_summary` 供 Keil Live Watch / EmberProbe 实时读取（**运行期严禁打断点或暂停 CPU**）：`valid, fail_reason, j_kg_m2, b_nm_s_rad, coulomb_nm, bias_nm, vaf_percent, nonparam_coherence_mean, nonparam_j_est, nonparam_b_est, gyro_scale, gyro_corr, frf_match_err_pct, sat_pct`。

---

## 六、实机标准操作规程（SOP）

### 6.1 实验前强制核查清单

1. **电机模式**：GM6020 固件 $\ge 1.0.11.2$ 且为电流环模式；CAN2 ID 2（`0x206` / `0x1FE` 槽 2）。
2. **大 Yaw 刚性锁死**：使用机械工装/卡箍锁死大 Yaw 与底盘底座（不仅依赖 CAN `0xfd` 失能）。
3. **姿态与负载锁定**：Roll 自动就位并稳定；通过 DT7 右 Y 将 Pitch 调至 **$0^\circ$ 水平**（在 VOFA 观察 `I7 pitch_rad ≈ 0 ± 0.03 rad`），之后全程不碰右 Y；记录整车负载与配重状态。
4. **弹性刚度手感预检**：零力矩下轻推小 Yaw 至 $\pm 0.3\text{ rad}$ 后松手，检查是否存在明显回弹；先理顺供弹管与线束预紧。
5. **同号与 USB 链路检查**：连接 USB 线到 PC，打开 VOFA+（JustFloat，16 通道），核对 `I14 = 6`、`I13` 以 1000 Hz 稳定增长、`yaw_id_tx_drops = 0`；零力矩手转小 Yaw 确认 `I3/I4/I5/I6` 同号。
6. **急停与联锁确认**：确认 `hard_angle_rad`（0.45 rad）小于机械余量；确认上电即 3/3 不启动，先拨离再置 3/3 才进入准备，拨离 3/3 立即停机归零。
7. **原始数据留存**：每次运行独立保存至 `hardware_data/run_YYYYMMDD_NN/`，附带 `metadata.json`（Git SHA、模式、种子、Pitch/Roll 角度、负载说明）与原始 `.bin`/`.csv`，绝不覆写原始文件。

### 6.2 现场采集顺序

1. **跑实验 0（`SlowSweep`，1 轮 ~20 s）**：立即在 MATLAB 运行 Stage 2 快检，确认 $\alpha_{\text{gyro}} \in [0.97, 1.03]$、$\rho \ge 0.995$、$K$ 值可接受；**此步不通过绝不进入后续实验**。
2. **跑实验 1（`ConstSpeedScan`，1 轮 ~60 s）**：采集 5 档正反向匀速段，确认各档无力矩饱和与限位触发。
3. **跑实验 2（`InverseRepeatPrbs`，3 轮 × 20.3 s）**：依次用 3 组种子跑 3 轮，实时在 Live Watch 记录每轮 `j_kg_m2 / b_nm_s_rad / valid / fail_reason / nonparam_coherence_mean / frf_match_err_pct`，同时在 PC 录下 3 份完整 1 kHz 日志（前 2 轮训练、第 3 轮验证）。
4. **跑实验 3（`SteppedSine`，1 轮 ~60 s）**：采集 `0.5–10 Hz` 稳态正弦数据，专门留作频域独立验证集。

---

## 七、MATLAB 三阶段离线辨识与质量门控规格（升级 `tools/identify_yaw_6020.m`）

升级后的 `tools/identify_yaw_6020.m` 保持向后兼容 Schema 3/4/5，并对 Schema 6 提供完整三阶段流水线（全程 `double` 运算）：

1. **Stage 1：预检与严禁跨断口切片**
   - 自动识别 VOFA `I0..I15` 或规范列名；强制检查版本、有限数、`frame_crc24`（可选关闭但报警）、`frame_sequence` 连续性、时间戳单调性、`flags` 异常位与饱和阈值（$|\tau_{\text{cmd}}| \ge 0.98\,\tau_{\max}$）。
   - 在任何缺帧、时间戳跳变、状态切换或饱和处**先分段再积分**；输出饱和率与丢帧统计。
2. **Stage 2：模型无关非参数体检**
   - **传感器一致性**：计算 IMU `gyro` vs 编码器 `d(theta_enc)`、IMU `gyro` vs `d(theta_imu)/dt` 的斜率 $\alpha$ 与相关系数 $\rho$，并利用 `pitch_rad / roll_rad` 核查倾角投影系数 $\cos\theta_p\cos\phi_r$。
   - **间接闭环 Welch-Hann FRF**（实验 2 PRBS）：以 $r = \tau_{\text{id}}$ 为外生变量，采用 50% 重叠 Hann 窗（$K \ge 7$ 段）计算 $\hat{G}(j\omega) = S_{r\omega}/S_{r\tau}$ 与相干度 $\gamma^2_{r\omega}(\omega)$；对实验 3 SteppedSine 逐频点做精确单频 DFT 验证。
   - **自动异常诊断**：输出逆频响直读 $J_{\text{frf}}, B_{\text{frf}}$、低频相位超前告警（疑似 $K > 0$）、高频超 $-90^\circ$ 相位滞后估算 $T_d$、高频柔性谐振峰提示与脉冲响应 `peak_lag`。
3. **Stage 3：积分形式参数辨识（ISID + IV-ISID + $\Delta t$ 扫描）**
   - **彻底弃用 `movmean + gradient()`**；按非重叠窗口（默认 $T_w = 40\text{ ms}$ 或 $20\text{ ms}$）执行窗口内逐点梯形积分（$\omega, \tanh(\omega/v_c), \theta$）与 ZOH 精确积分（$\tau_{\text{cmd}}$）：
     $$\int_{t_k}^{t_{k+1}}\tau_{\text{cmd}}\,dt = J\Delta\omega_k + B I_{\omega,k} + F_c I_{f,k} + K I_{\theta,k} + \tau_0 \Delta t_k$$
   - **对照求解（列归一化 + QR/SVD）**：
     - 实验 1 匀速段解：$(B_{\text{ss}}, F_{c,\text{ss}}, K_{\text{ss}}, \tau_{0,\text{ss}})$（固定 $v_c = 0.10\text{ rad/s}$）；
     - 实验 2 三参中心化发布解：$(J_3, B_3, \tau_{0,3})$；
     - 实验 2 摩擦锁定单惯量解：扣除实验 1 的 $(B_{\text{ss}}, F_{c,\text{ss}})$ 后估计 $J_{\text{locked}}$；
     - 实验 2 四参参考解 $(J_4, B_4, F_{c,4}, \tau_{0,4})$ 与五参弹性诊断解 $(J_5, B_5, F_{c,5}, K_5, \tau_{0,5})$；
     - **两阶段 IV-ISID**：以延迟外生激励窗口积分矩阵 $Z = [I_{r,k}, I_{r,k-1}, \dots, I_{r,k-m}]$ 投影回归矩阵 $\hat\Phi = P_Z\Phi$ 后做 QR/SVD 求解，检验是否存在闭环偏差。
   - **$\Delta t$ 滞后敏感性扫描**：在 $\Delta t \in [-5, +15]\text{ ms}$（步长 $0.5\text{ ms}$）扫描 $\tau_{\text{cmd}}(t - \Delta t)$ 相对 $\omega(t)$ 的拟合曲线，输出 $J(\Delta t), B(\Delta t), F_c(\Delta t)$ 与**留出测试集 VAF($\Delta t$)**；并与编码器速度 $\omega_{\text{enc}}$ 侧拟合结果比对，剥离 IMU 内部滤波群延迟 vs 电机电流环延迟。
4. **6 重质量门控与导出**
   - 门控全部通过（窗口 $\ge 100$ 且饱和 $\le 5\%$；$\alpha_{\text{gyro}} \in [0.97, 1.03]$ 且 $\rho \ge 0.995$；$\bar\gamma^2 \ge 0.70$；$J, B > 0$ 且 $F_c \ge 0$；3 轮 $J$ RSD $< 8\%$ 且留出集 VAF $\ge 85\%$；Stage 2 vs Stage 3 复频响误差 $< 15\%$）后，自动生成：
     - 诊断图集（Bode 幅相 + 相干度图、时域预测/残差图、$\Delta t$ 滞后扫描图、匀速摩擦曲线图）；
     - 候选参数文件 `candidate_small_yaw.json`（含 `approved_for_deployment: false`、实验元数据与精确 ZOH DARE 计算的参考 LQR 增益 `k_theta, k_omega`）。

---

## 八、部署至 `GIMBAL` 控制器与实机 A/B 验收规范

1. **参数映射**：将通过门控的 $J_{\text{eff}}, B_{\text{eff}}, F_{c,\text{eff}}, v_c$ 与离线 ZOH DARE 增益写入 `GIMBAL/RtosTask/gimbal_config.hpp` 的 `yaw.auto_control`（`j_kg_m2`, `b_nms_rad`, `tau_coulomb_nm`, `coulomb_smooth_rad_s`, `k_theta`, `k_omega`）。
2. **分阶段上电风险控制**：
   - 先关闭 `eso_comp_enable` 与 `k_i = 0`，验证纯 LQR 内环阶跃与低频跟踪稳定；
   - **LESO 带宽防护**：因为 $\tau_{\text{eso}} \propto J\cdot \omega_0^3$，上调 $J$ 后严禁同步拉高 `eso_bandwidth_rad_s`，先设 `eso_comp_gain = 0` 观测 `z3` 噪声后再渐进放开；
   - **反馈电流偏置消融**：未标定 GM6020 反馈 `current_raw` 前，上机验收先将 `tau_bias_ki` 置 0 对照，防止标度误差被积分；
   - 正常比赛固件绝对不包含或默认宏关闭一切辨识激励代码。
3. **4 工况同轨迹 A/B 验收**（交替测试 A 旧参数 / B 新候选，每组至少 3 次重复）：
   - 低速跟踪（$0.2\text{–}0.5\text{ rad/s}$）、阶跃/梯形加减速、高频跟车正弦（$2\text{–}4\text{ Hz}, \pm 5^\circ\text{–}10^\circ$）、急停反转与**解锁大 Yaw 后的双 Yaw 耦合工况**。
   - **合入判据**：无新增高频抖动、饱和率不上升的前提下，位置跟踪 RMSE/95% 误差与反馈力矩 RMS 均稳定下降，方可置 `approved_for_deployment: true`。

---

## 九、确定后的工程改造实施方案（独立 `codex/` Worktree 分批执行）

按仓库 `docs/GIT_WORKFLOW.md` 规范，确认方案后从远程 `main` 最新完整 SHA 创建独立分支与 Worktree（例如 `codex/feat-yaw-id-v3`），不改动人工主工作区中 `MC_02/` 等已有修改，按以下 3 个可独立验证的批次推进：

### Batch 1：MATLAB 三阶段离线辨识套件升级 + 离线解码器兼容
- **改动文件**：
  - `yaw_id/tools/identify_yaw_6020.m`：升级为完整 Stage 1–3 套件（兼容 Schema 3/4/5/6，内置 Welch-Hann FRF、相干度、陀螺-编码器与欧拉投影校验、ISID/IV-ISID、5 参 $K$ 诊断、$\Delta t$ 扫描、6 重门控、精确 ZOH LQR 计算与 JSON 导出）；
  - `yaw_id/tools/decode_yaw.py`：新增 `--schema 6`（16 通道，68 B/帧）解码与统计支持（兼容 3/4/5）；
  - `yaw_id/tests/make_fit_fixture.py`、`yaw_id/tests/test_decode.py`、`yaw_id/tests/test_fit.m`：新增 Schema 6 合成闭环数据（含已知 $J, B, F_c, K, T_d$ 与陀螺缩放故障反例）回归测试。
- **验证门控**：`python tools/run_host_tests.py` + `python tests/make_fit_fixture.py` + `matlab -batch "run('tests/test_fit.m')"` 全部通过，且用真实 `build/diagnostics/current_fit.mat` 复跑确认能自动检出 `gyro_scale`、$K$ 与滞后告警。

### Batch 2：`yaw_id` 嵌入式固件改造（USB CDC 1 kHz + Schema 6 + 四步激励 + 板端 `prbs_isid`）
- **改动文件**：
  - 新增 `yaw_id/app/prbs_isid/{prbs_excitation,nonparametric_id,parametric_isid,prbs_isid}.{h,c}`（直接移植 `gimbal-lqr-eso/experimental/prbs_isid` 脱敏纯 C11 源码，保持零堆内存、禁用 `-ffast-math`）；
  - 修改 `yaw_id/app/yaw_id_config.hpp`：更新为 Schema 6（16 通道）、`telemetry_divider = 1`（1 kHz USB CDC）、新增 `SlowSweep` / `ConstSpeedScan` / 升级 `InverseRepeatPrbs`（7 级反码重复 + 3 种子 + 20/40 ms 窗）与优化 `SteppedSine`（0.5–10 Hz）；
  - 修改 `yaw_id/app/yaw_id_core.hpp`：实现四步激励状态机、16 通道 `compact_packet` 与 `status_packet`、`motor_raw_fb` 原始传递、整数拍计数 PRBS 与匀速闭环轨迹；
  - 修改 `yaw_id/app/yaw_id_app.cpp` 与 `yaw_id/app/yaw_id_app.h`：
    - 保留 `sensors.gm` 原始 `current_raw` 与连续展开编码器角 `theta_enc_rad`、`omega_enc_rad_s`；
    - 在 1 kHz `control_task` 接入 `prbs_isid` 并更新 `yaw_id_live_summary`；
    - 将 `telemetry_task` 升级为 **128 帧定长环形缓冲 + USB CDC 批量发送（1..15 帧避开 64 B ZLP + 枚举与空指针守卫）**；
    - 保持实时性约束：无阻塞、无动态分配、无界循环，不降低 TIM6 / 看门狗 / 急停保护语义；
  - 修改 `yaw_id/MDK-ARM/Hero_gimbal.uvprojx`：把新增的 4 个 `prbs_isid` C11 源文件注册进 `YawId` Target 并核对头文件包含路径；
  - 修改 `yaw_id/tests/test_core.cpp`：补齐 Schema 6 打包/CRC24、USB 帧长非 64 整数倍断言、4 种激励模式遍历、板端 `prbs_isid` 闭环仿真回归测试。
- **验证门控**：
  - 主机回归：`python tools/run_host_tests.py`（MSVC C++17 + C11 编译运行全通过）；
  - 板级构建：`python tools/build.py --toolchain D:/ARM/ARMCLANG`（Arm Compiler 6.21 零错误编译链接生成 `yaw_id.axf/.hex/.bin`，报告 `.uvprojx` 变更与 RAM/Flash 占用增量）。

### Batch 3：文档与 README 同步收口
- **改动文件**：
  - 更新 `yaw_id/README.md` 与 `yaw_id/id_dosc.md` 使其与实装固件、USB CDC Schema 6、Live Watch 结构体和 MATLAB 脚本逐字一致；
  - 输出完整验证报告（工具版本、退出码、回归日志、覆盖缺口及实机首测检查表），供人工上机烧录与实机验收。
