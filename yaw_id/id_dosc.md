# GM6020 云台 Yaw 轴系统参数辨识标准操作文档（SOP V2.0）

**适用对象**：RoboMaster 哨兵/步兵云台控制算法与嵌入式开发人员

**适用硬件**：DJI GM6020 直流无刷电机（**电流环模式**）

**核心目标**：获取可直接用于动力学前馈控制的等效参数（$J_{ff}, B_{ff}, \tau_{c,ff}$），消除传统差分最小二乘辨识中常见的“黏性阻尼 $B$ 为负”、“参数随滤波剧烈漂移”及“离线拟合好但上机震荡”问题。

---

## 1. 系统架构与核心原则

本辨识系统严格遵循“上下位机解耦”**与**“辨识与在线控制隔离”原则：

1. **STM32 下位机职责**：仅负责确定性激励注入（PRBS / 正弦 / 速度阶跃）、安全边界保护及无阻塞快照采集，不在控制周期内运行矩阵求逆或频谱运算。
2. **PC Python 上位机职责**：负责时间戳对齐、Welch-Hann 非参数频响分析、积分形式系统辨识（ISID）、工具变量辨识（IV-ISID）、负 $B$ 诊断及质量门控校验。
3. **发布隔离原则**：正常比赛固件默认通过宏开关彻底关闭辨识激励模块；离线生成的候选参数必须经过**质量门控**与**实机 A/B 闭环验收**后，方可手动合并至正式控制配置。

---

## 2. 数学模型与 GM6020 协议标度

### 2.1 动力学与电流指令域等效模型

当 Yaw 轴转轴近似竖直且基座（或双 Yaw 架构下的父轴）固定时，重力矩可忽略，保留滑环与线束阻力引起的常量偏置诊断项 $\tau_0$：

$$\tau_m = J\dot{\omega} + B\omega + \tau_c \tanh\left(\frac{\omega}{v_c}\right) + \tau_0$$

* $q, \omega, \dot{\omega}$：Yaw 轴连续展开角（$\text{rad}$）、角速度（$\text{rad/s}$）与角加速度（$\text{rad/s}^2$）。
* $v_c$：摩擦过零平滑速度（固定超参数，通常取 $0.05 \sim 0.15\text{ rad/s}$）。

考虑电机名义转矩常数 $K_t$ 与电调电流环静态增益 $K_a$（$\tau_m \approx K_t K_a i_{\text{cmd}}$），定义**电流指令域等效参数** $\beta = [\beta_J, \beta_B, \beta_c, \beta_0]^T$：

$$i_{\text{cmd}} = \beta_J \dot{\omega} + \beta_B \omega + \beta_c \tanh\left(\frac{\omega}{v_c}\right) + \beta_0$$

### 2.2 GM6020 协议标度铁律

* **驱动模式确认**：使用 RoboMaster Assistant（$\ge \text{2.7}$）连接电机，确认固件版本 $\ge \text{1.0.11.2}$ 且工作模式已设为**电流环模式**。
* **控制帧与原码换算**：控制报文 ID 为 `0x1FE`（电机 ID 1–4）或 `0x2FE`（电机 ID 5–7），**严禁混用电压控制帧 `0x1FF` / `0x2FF**`。下发原码 $\text{raw} \in [-16384, 16384]$ 对应名义电流 $[-3.0\text{ A}, +3.0\text{ A}]$：

$$I_{\text{cmd}} = \text{raw} \times \frac{3.0}{16384.0}, \qquad \tau_{\text{cmd,nom}} = K_{t,\text{nom}} I_{\text{cmd}} \quad (K_{t,\text{nom}} \approx 0.741\text{ N}\cdot\text{m/A})$$

* **回传电流原码警告**：GM6020 反馈帧中的 `current_raw` 未必与下发指令采用相同的 `3/16384` 比例系数，未经独立标定前**禁止直接将反馈原码当做安培值参与拟合**。

---

## 3. 实验前准备与安全检查清单

在施加任何动态激励前，逐项核对以下条件：

| 检查项 | 核准标准与实操要求 |
| --- | --- |
| **1. CAN 组帧唯一性** | 同总线 `0x1FE`/`0x2FE` 仅有一个统一发送入口；辨识 Yaw 轴时，同帧内 Pitch 或其他电机的命令槽位必须维持正常闭环输出，不可清零覆盖。 |
| **2. 多轴构型锁定** | 若为哨兵非共轴双 Yaw，辨识 **Base Yaw** 时必须用机械工装或强闭环锁定 Small Yaw 与 Pitch 相对角度；记录当前整车配重与负载状态。 |
| **3. 坐标系与正方向** | 统一约定俯视逆时针为正方向；确认电机编码器速度 $\omega_{\text{enc}}$、IMU 陀螺仪 $\omega_{\text{IMU}}$ 与正电流产生的角加速度方向三者同号。 |
| **4. 传感器一致性验证** | 断电或零力矩下手动慢速往返转动 Yaw 轴，验证编码器角度增量 $\Delta q_{\text{enc}}$ 与 IMU 角速度积分 $\int \omega_{\text{IMU}}\,dt$ 比例一致（无未计入的减速比误差）且零偏已校准。 |
| **5. 状态机与安全保护** | 确认辨识状态机（`DISABLED → IDLE → ARMING → READY → RAMP_UP → RUNNING → RAMP_DOWN → COMPLETED`）已启用，且遥控器急停、软件行程限位、超速/过流保护、CAN 掉线检测均优先于激励输出。 |
| **6. 通信带宽与无阻塞** | 开启数据采集后，测量控制任务实际运行时间与周期抖动（`dt_s`），确认无 DMA 队列溢出或控制周期超时。 |

---

## 4. 嵌入式端数据采集与日志格式

### 4.1 紧凑型控制周期快照结构（推荐 $\le 64\text{ Bytes}$）

为保证 $1\text{ kHz}$ 控制频率下通过 USB CDC 或高速串口（$\ge 1.5\text{ Mbps}$）零丢包传输，控制周期内仅向无锁环形缓冲区写入以下精简结构体：

```c
#pragma pack(push, 1)
typedef struct {
    uint32_t timestamp_us;          // 相对于实验启动的单调微秒时间戳
    uint32_t sample_seq;            // 连续采样序号（用于检测丢包）

    uint8_t  axis_id;               // 辨识轴编号（如 0: base_yaw, 1: small_yaw）
    uint8_t  exp_type;              // 0: 正常, 1: 速度阶梯, 2: PRBS, 3: 正弦扫频
    uint8_t  exp_state;             // 状态机当前状态
    uint8_t  status_flags;          // bit0:限幅激活 bit1:斜率限制 bit2:IMU有效 bit3:电机在线

    float    angle_ref_rad;         // 参考角度 (rad)
    float    omega_ref_rad_s;       // 参考角速度 (rad/s)
    float    angle_enc_rad;         // 编码器连续展开角 (rad)
    float    omega_enc_rad_s;       // 编码器角速度 (rad/s)
    float    omega_imu_raw_rad_s;   // IMU 原始角速度 (rad/s)
    float    omega_imu_filt_rad_s;  // 控制器实际使用的滤波后角速度 (rad/s)

    float    excitation_applied_a;  // 实际叠加的独立激励电流 (A)
    float    current_req_a;         // 限幅前总请求电流 (A)
    float    current_sent_a;        // 最终下发给电机的名义电流 (A)
    int16_t  motor_raw_cmd;         // 实际写入 CAN 报文槽位的 int16 原码
    int16_t  motor_raw_fb;          // 电机回传的电流原码
    uint8_t  motor_temp_c;          // 电机反馈温度 (°C)
    uint8_t  reserved[3];           // 4字节对齐填充
} GimbalIdRecord_t;                 // 总计 60 Bytes
#pragma pack(pop)

```

### 4.2 实验数据归档目录

每次实验在 PC 端保存为独立目录 `identification_data/run_XXX/`：

* `data.csv`：由二进制快照解析得到的时序数据表（列名与上述字段一一对应）。
* `metadata.json`：记录 Git Commit、轴名称、机械构型编号、控制频率、IMU 滤波器截止频率、PRBS/扫频配置参数及实验完整性标记。

---

## 5. 实机分步辨识实验操作规程

在低速区间，$\tanh(\omega/v_c) \approx \omega/v_c$ 会导致库仑摩擦 $\beta_c$ 与黏性阻尼 $\beta_B$ 产生强共线性。必须分三组独立实验完成激励采集：

### 实验一：正反向多速度阶梯扫描（专攻摩擦 $\beta_c$ 与阻尼 $\beta_B$）

1. **控制器配置**：启用原有稳定位置/速度双环（关闭未知前馈或保持现有基线前馈），确保运动平稳无超调。
2. **轨迹设计**：在安全机械行程内（ $\pm 60^\circ$），下发多组不同斜率的斜坡位置指令，使 Yaw 轴在中间行程维持稳定的**正反向匀速运动段**。
3. **速度档位建议**：覆盖低、中、高速区间，推荐设置 $\pm 0.3, \pm 0.8, \pm 1.5, \pm 2.5, \pm 4.0\text{ rad/s}$ 共 5 档（10 个方向组合）。
4. **采集数量**：每个速度档位正反各采集 $3 \sim 5$ 次往返；完整留出其中 1 组往返数据作为独立验证集。

### 实验二：闭环独立 PRBS 激励（专攻惯量 $\beta_J$ 与宽频动力学）

1. **叠加方式**：在闭环控制器输出之后、最终电流限幅器之前注入独立 PRBS 电流激励 $r_{\text{prbs}}$：

$$I_{\text{total}} = I_{\text{feedback}} + I_{\text{ff,base}} + r_{\text{prbs}}$$


2. **PRBS 生成参数**：
* **序列类型**：7 阶或 9 阶 LFSR 生成的**正负反码重复序列**（Inverse-Repeat PRBS），消除直流分量防止单向漂移。
* **单拍保持时间（Hold Time）**：设为 $6 \sim 12\text{ ms}$（对应有效励磁频带约 $3 \sim 60\text{ Hz}$，充分激发刚体主模态并避开结构高频谐振）。
* **幅值预算**：激励幅值 $A_{\text{prbs}}$ 必须满足 $I_{\text{ctrl,peak}} + A_{\text{prbs}} \le 0.85 I_{\text{max}}$（通常取 $0.3 \sim 0.8\text{ A}$，视云台负载调整）；首尾设置 $0.5\text{ s}$ 线性渐入/渐出窗口。


3. **采集数量**：切换 3 组不同的随机种子重复实验（每组持续 $15 \sim 20\text{ s}$），其中 2 组用于训练集，1 组留作独立验证集。

### 实验三：分段稳态正弦扫频（独立频域验证集）

1. **激励信号**：在闭环稳定保持中心姿态下，注入单频正弦电流 $r(t) = A\sin(2\pi f t)$。
2. **频点设置**：选取 $1, 2, 4, 7, 10, 15, 20, 30, 45\text{ Hz}$ 共 9 个频点；每个频点先等待 $0.5\text{ s}$ 过渡至稳态，再记录 $1.5 \sim 2.0\text{ s}$ 有效数据。
3. **用途限制**：扫频数据**仅作为独立模型验证集**，不与 PRBS 训练数据混合拟合。

---

## 6. PC 端离线辨识与诊断流程

将数据导入 PC 端 Python（全程使用 `float64` 双精度运算），依次执行以下四个计算步骤：

### Step 1：数据切片与健康度预检

1. 检查 `sample_seq` 连续性与 `timestamp_us` 步长；自动切分并剔除发生电流限幅饱和、CAN 丢帧或触碰限位的区间，**严禁跨断流区间做插值或积分**。
2. 核对单次实验内饱和样本占比（通常要求小于 $2\%$），否则需减小激励幅值重采。

### Step 2：Welch-Hann 非参数频响分析（系统“体检”）

1. 利用外部独立激励 $r$ 与测量噪声统计独立的特性，计算从最终指令 $u = I_{\text{sent}}$ 到角速度 $y = \omega_{\text{IMU}}$ 的闭环无偏频率响应函数（FRF）及相干度：

$$\hat{G}(j\omega) = \frac{S_{ry}(j\omega)}{S_{ru}(j\omega)}, \qquad \gamma^2_{ry}(\omega) = \frac{\vert{}S_{ry}(\omega)\vert{}^2}{S_{rr}(\omega)S_{yy}(\omega)}$$



*(采用 Hann 窗、50% 重叠分段做 Welch 平均)*
2. **划定有效频带**：剔除 $\gamma^2_{ry}(\omega) \lt 0.8$ 的低信噪比或非线性主导频点；观察幅频曲线是否在高频段出现明显结构谐振尖峰，将刚体模型拟合频带限制在谐振频率以下。

### Step 3：分步摩擦提取与积分形式辨识（ISID + IV-ISID）

1. **摩擦与阻尼基准拟合**：从**实验一**截取角加速度 $\vert{}\dot{\omega}\vert{} \lt 0.2\text{ rad/s}^2$ 的匀速段，拟合 $I_{\text{sent}} \approx \beta_B \omega + \beta_c \tanh(\omega/v_c) + \beta_0$，获得摩擦基准值。
2. **构造积分回归方程（ISID）**：选定非重叠固定积分窗口（如 $T_w = 20\text{ ms}$ 或 $40\text{ ms}$），对动力学方程在 $[t_k, t_{k+1}]$ 上两端积分，**彻底规避对角速度求导**：

$$\underbrace{\int_{t_k}^{t_{k+1}} I_{\text{sent}}(t)\,dt}_{Y_k} = \beta_J \underbrace{\big(\omega(t_{k+1}) - \omega(t_k)\big)}_{\Delta\omega_k} + \beta_B \underbrace{\int_{t_k}^{t_{k+1}} \omega(t)\,dt}_{I_{\omega,k}} + \beta_c \underbrace{\int_{t_k}^{t_{k+1}} \tanh\left(\frac{\omega(t)}{v_c}\right)dt}_{I_{f,k}} + \beta_0 \Delta t_k$$


* **数值积分铁律**：$I_{\omega,k}$ 与 $I_{f,k}$ 必须在积分窗口内部按原始 $1\text{ kHz}$ 采样点**逐点梯形累加**（不可仅用窗口首尾两点算梯形，否则会严重低估窗口内正反穿零时的摩擦耗散）；$I_{\text{sent}}$ 按零阶保持（ZOH）分段精确积分。


3. **两阶段工具变量求解（IV-ISID）**：
* 由独立 PRBS 信号 $r$ 及其延迟序列 $[r_k, r_{k-1}, \dots, r_{k-m}]$ 在对应时间窗口内积分构建工具变量矩阵 $Z$（不含任何测量噪声）。
* 第一阶段将回归矩阵 $\Phi$ 投影到 $Z$ 张成的子空间 $\hat{\Phi} = P_Z \Phi$，第二阶段对归一化后的回归矩阵执行 **QR / SVD 分解**求得 $\hat{\beta}_{\text{IV}}$，消除闭环反馈噪声带来的最小二乘渐近偏差。
* 同时输出**三参数联合拟合**与**固定实验一摩擦参数后的单惯量 $\beta_J$ 拟合**结果进行对比。



### Step 4：负 $B$ 专项诊断与时间偏差（$\Delta t$）扫描

若无约束辨识出现 $\beta_B \lt 0$，**严禁直接将 $\beta_B$ 截断为零**，必须执行以下诊断：

1. **$\Delta t$ 敏感性扫描**：将 $I_{\text{sent}}$ 相对 $\omega_{\text{IMU}}$ 平移 $\Delta t \in [-10\text{ ms}, +10\text{ ms}]$（步长 $0.5\text{ ms}$），重新运行 ISID 并绘制 $\beta_J(\Delta t), \beta_B(\Delta t), \beta_c(\Delta t)$ 曲线。若在 $\Delta t \approx 1 \sim 3\text{ ms}$（典型 CAN 通信 + 电流环执行滞后）处 $\beta_B$ 稳定回正且**独立验证集预测误差显著下降**，可引入执行器滞后预处理 $H_i(s) = \frac{e^{-T_a s}}{1 + T_m s}$ 后重新辨识。
2. **共线性检查**：检查归一化回归矩阵的条件数及 $\beta_B$ 与 $\beta_c$ 的相关系数；若两者高度共线，直接采用**实验一锁定的摩擦阻尼参数 + 实验二辨识的惯量参数**作为降阶稳健结果。

---

## 7. 质量门控、参数导出与控制器导入

### 7.1 离线质量门控指标（全部通过方可生成候选文件）

* **参数符号与范围**：无约束估计下 $\beta_J \gt 0$、$\beta_B \ge 0$、$\beta_c \ge 0$。
* **多组实验重复性**：3 组独立 PRBS 实验辨识出的 $\beta_J$ 相对标准差（RSD）一般应小于 $5\% \sim 8\%$。
* **时域独立验证**：在留出测试集上运行正向动力学仿真与积分电流预测，方差解释率（VAF）通常应高于 $85\% \sim 90\%$，且残差无明显周期性结构。
* **频域交叉验证**：局部线性化传递函数 $G_{\text{model}}(s) = \frac{1}{\beta_J s + B_{\text{eq}}}$ 的 Bode 图与 Step 2 非参数 FRF 曲线在有效频带内幅频误差一般小于 $2\text{ dB}$、相频误差小于 $15^\circ$。

### 7.2 参数配置文件模板与力矩域换算

通过质量门后，导出标准 JSON 候选文件（未完成实机 A/B 验收前 `approved_for_deployment` 保持 `false`）：

```json
{
  "schema_version": "2.0",
  "axis": "base_yaw",
  "mechanical_configuration": "default_combat_posture",
  "parameter_domain": "current_command",
  "parameters": {
    "beta_J": null,
    "beta_B": null,
    "beta_c": null,
    "friction_velocity_rad_s": 0.10
  },
  "nominal_torque_constant": 0.741,
  "effective_torque_parameters": {
    "J_ff": null,
    "B_ff": null,
    "tau_c_ff": null
  },
  "valid_frequency_range_hz": [1.0, 35.0],
  "offline_validation_passed": false,
  "hardware_validation_passed": false,
  "approved_for_deployment": false
}

```

若云台控制器采用力矩单位计算前馈（$\tau_{ff} = J_{ff}\alpha_{\text{ref}} + B_{ff}\omega_{\text{ref}} + \tau_{c,ff}\tanh(\omega_{\text{ref}}/v_c)$），且底层通过 $I_{\text{cmd}} = \tau_{\text{total}} / K_{t,\text{nom}}$ 换算为电流指令，则映射关系为：

$$J_{ff} = K_{t,\text{nom}} \cdot \beta_J, \qquad B_{ff} = K_{t,\text{nom}} \cdot \beta_B, \qquad \tau_{c,ff} = K_{t,\text{nom}} \cdot \beta_c$$

*(注：在线前馈必须接入轨迹规划器输出的平滑参考量 $\alpha_{\text{ref}}, \omega_{\text{ref}}$，严禁直接将 IMU 差分角加速度接入在线前馈。)*

---

## 8. 实机闭环 A/B 验收与常见故障排查

### 8.1 实机 A/B 对比验收规范

保持反馈控制器（PID / LQR）、ESO 带宽及电流限幅完全一致，分别加载**旧参数（A 组）**与**新候选参数（B 组）**，在以下 4 种工况下采集同轨迹对比数据：

1. **低速精密跟踪**（$0.2 \sim 0.5\text{ rad/s}$ 正弦/斜坡，检验过零摩擦补偿效果）；
2. **中高速阶跃/梯形加减速**（检验惯量前馈 $J_{ff}\alpha_{\text{ref}}$ 是否消除加速段滞后）；
3. **小幅高频正弦跟踪**（$2 \sim 4\text{ Hz}, \pm 5^\circ$，模拟自瞄高频跟车）；
4. **急停与方向反转**（检验超调量与收敛稳定性）。

**合入判据**：在无新增高频振荡、电流饱和比例未增加的前提下，**位置跟踪误差 RMSE** 与 **反馈控制器输出电流 RMS** 均实现稳定下降，方可批准正式部署。

### 8.2 常见异常排查手册

| 异常现象 | 最可能原因 | 排查与解决措施 |
| --- | --- | --- |
| **无约束辨识 $\beta_B \lt 0$** | 1. 指令与 IMU 存在 $1 \sim 3\text{ ms}$ 通信/执行滞后；<br>

<br>2. 角速度滤波器相位滞后过大；<br>

<br>3. 低速段 $\beta_B$ 与 $\beta_c$ 共线。 | 运行 $\Delta t$ 敏感性扫描验证滞后量；改用原始未滤波角速度 `omega_imu_raw` 进行积分辨识；改用实验一锁定的摩擦阻尼参数。 |
| **不同轮次 $\beta_J$ 波动大** | 1. 双 Yaw 架构下 Small Yaw 未完全锁死，发生弹性摆动；<br>

<br>2. 积分窗口 $T_w$ 过长（如 $\gt 80\text{ ms}$）导致窗口首尾 $\Delta\omega_k \approx 0$。 | 检查机械工装锁定情况；缩短积分窗口至 $15 \sim 30\text{ ms}$ 并减小 PRBS 单拍保持时间。 |
| **FRF 在 $20 \sim 40\text{ Hz}$ 出现尖峰** | 云台机械结构件或双 Yaw 联轴器存在扭转柔性谐振模态。 | 将参数辨识的截止频率限制在谐振峰频率的 $0.6$ 倍以下，避免单刚体模型强行拟合柔性模态。 |
| **上机开启前馈后高频抖动** | 1. 参考加速度 $\alpha_{\text{ref}}$ 噪声过大（由离散差分求得）；<br>

<br>2. 过零速度 $v_c$ 设置过小导致静摩擦过补偿。 | 对参考轨迹启用二阶/三阶平滑规划器生成连续 $\alpha_{\text{ref}}$；适当增大 $v_c$ 至 $0.15 \sim 0.25\text{ rad/s}$。 |