# 非共轴双 Yaw 控制系统设计与动力学辨识方案 V1.2

**项目：SENTRY / GIMBAL**  
**文档版本：V1.2**  
**日期：2026-12-14**  
**状态：方案设计，待机械参数测量与实验验证**

---

# 1. 项目背景与设计目标

## 1.1 机械结构

本方案针对非共轴双 Yaw 云台结构，其机械特点为：

1. Base Yaw 和 Small Yaw 两个旋转轴相互平行。
2. 两个旋转中心存在固定空间偏置。
3. Small Yaw 随动组件包含 Pitch、发射机构、相机及其他附属结构。
4. Small Yaw 组件近似为一个刚体。
5. 首版暂时忽略惯量随 Small Yaw 相对角度变化的情况。
6. 摩擦、机械间隙、线缆拖拽及其他未知扰动统一作为扰动处理。

两个 Yaw 的执行器不同：

- Base Yaw：DM 电机，MIT 力矩控制。
- Small Yaw：GM6020，电流控制，通过电流与转矩关系得到名义输出力矩。

两个执行器的控制接口不同，但最终需要统一到关节输出端的物理力矩单位 N·m。

## 1.2 控制目标

本方案的核心目标不是简单实现两个 Yaw 的独立位置控制，而是建立具有明确分工的双 Yaw 协同控制系统。

**Small Yaw：**

- 高频视觉目标跟随。
- 保持较高的局部控制刚度。
- 提高目标附近的动态稳定性。
- 抑制机械间隙和高频扰动引起的抖动。

**Base Yaw：**

- 提供低频姿态稳定与高刚度支撑。
- 抑制 Small Yaw 运动对 Base 的反作用扰动。
- 改善低频抗扰能力。
- 在 Small Yaw 接近机械限位时接管目标跟随。

**双轴协调：**

- Small Yaw 优先承担高频视觉跟随。
- Base Yaw 负责低频稳定和角度范围管理。
- 通过相对角度完成机械限位、回中和接管。
- 两个控制器保持相对独立，避免不必要的状态耦合。

---

# 2. 坐标系与运动学定义

## 2.1 坐标系定义

采用三个主要机械坐标系：

- W：World / Chassis，固定参考坐标系。
- B：Base Yaw，Base 旋转后的坐标系。
- S：Small Yaw，Small 随动组件坐标系。

定义：

| 符号 | 物理意义 |
|---|---|
| θ_b | Base 相对底座的绝对 Yaw 角度 |
| ψ_s | Small 相对世界的绝对 Yaw 角度 |
| q | Small 相对 Base 的机械关节角度 |
| ω_b | Base 绝对角速度 |
| ω_s | Small 绝对角速度 |
| ω_q | Small 相对 Base 的角速度 |

两个旋转轴平行且正方向统一，因此：

\[
\psi_s=\theta_b+q+\psi_0
\]

其中 ψ₀ 为机械安装零位偏置。

角速度关系：

\[
\omega_s=\omega_b+\omega_q
\]

因此：

\[
\boxed{\omega_q=\omega_s-\omega_b}
\]

角加速度关系：

\[
\boxed{\alpha_q=\alpha_s-\alpha_b}
\]

## 2.2 IMU 零点处理

Base IMU 和 Small IMU 的 Yaw 方向一致，但各自在上电时独立校准零点。

因此：

\[
\theta_{b,imu}=\theta_b+C_b
\]

\[
\psi_{s,imu}=\psi_s+C_s
\]

C_b、C_s 为独立零偏。

由于两个零偏不一定相同，不能直接通过两个 IMU 的 Yaw 角度相减获得真实机械相对角度。

但是，常数零偏不影响角速度：

\[
\boxed{\omega_q=\omega_{s,imu}-\omega_{b,imu}}
\]

实际使用时仍需处理陀螺仪零速偏置、采样同步和轴向投影。

**传感器分工：**

| 功能 | 主要数据来源 |
|---|---|
| Base 角度、角速度 | Base IMU |
| Small 全局角度、角速度 | Small IMU |
| Small 相对机械角度 | Small 编码器 |
| Small 相对角速度 | 两路 IMU 角速度差 |
| 相对角速度校验 | 编码器速度 |

Small 编码器作为相对角度的主要参考。

两个 IMU 不要求上电时角度归零一致。

如果需要将 Small 的绝对角度与 Base 的绝对角度进行比较，应通过已知机械基准或编码器建立零位偏置。

---

# 3. 双 Yaw 控制架构

## 3.1 总体设计原则

本方案采用：

**Small Yaw 全局坐标控制 + Base Yaw 全局坐标控制 + 相对坐标协调层。**

不再将 Small Yaw 主控制器改为相对坐标控制器。

这样可以最大限度利用 Small IMU 直接测得的全局角速度，避免引入不必要的 Base 角速度微分补偿。

## 3.2 Small Yaw 控制器

采用现有 LQR + ESO 控制架构。

状态：

\[
x_s=
\begin{bmatrix}
\psi_s\\
\omega_s
\end{bmatrix}
\]

控制目标：

- 使用 Small IMU 的角度与角速度。
- 保持高频视觉跟随能力。
- 利用 ESO 估计未建模扰动。
- 控制输出转换为 GM6020 电流指令。

首版不再添加：

\[
J_s\hat{\alpha}_b
\]

作为 Small Yaw 的惯量交叉前馈。

在质心位于 Small Yaw 旋转轴的假设成立时，Small Yaw 的全局坐标动力学本身就是单轴惯量模型。

如果后续发现明显的偏心耦合，再单独评估模型补偿，不提前将 Base 加速度引入 Small 主控制器。

## 3.3 Base Yaw 控制器

采用现有 Base 角度/速度控制结构，并保留扰动观测器 DOB。

控制目标：

- 提高低频姿态刚度。
- 抑制 Small Yaw 运动带来的反作用扰动。
- 减少机械间隙和外部扰动引起的低频晃动。
- 保持稳定的高频阻抗，不盲目提高控制带宽。

Base 控制输出分为：

\[
\tau_{b,cmd}
=
\tau_{b,feedback}
+
\tau_{b,ff}
\]

其中：

- τ_b,feedback：Base 自身反馈控制输出。
- τ_b,ff：Small Yaw 电机反作用力矩前馈。

## 3.4 Small Yaw 反作用力矩前馈

Small Yaw 电机安装在 Base 组件上。

电机输出正向力矩时：

- Small 随动组件受到正向力矩。
- Base 定子安装组件受到反向力矩。

根据牛顿第三定律：

\[
\tau_{\mathrm{reaction}}=-\tau_s
\]

因此 Base 为抵消 Small 电机对自身的反作用，需要施加：

\[
\boxed{\tau_{b,ff}=+\hat{\tau}_s}
\]

最终：

\[
\boxed{
\tau_{b,cmd}
=
\tau_{b,feedback}
+
\hat{\tau}_s
}
\]

其中：

\[
\hat{\tau}_s
=
\gamma_s\tau_{s,nom}
\]

GM6020 名义力矩：

\[
\tau_{s,nom}=G_s\eta_s K_{t,s}I_{cmd}
\]

如果为直接驱动，G_s=1，传动效率按实际结构确定。

若使用原始电流指令：

\[
I_{cmd}=
\frac{I_{\max}}{I_{\mathrm{raw,max}}}
u_{s,\mathrm{raw}}
\]

因此：

\[
\boxed{
\hat{\tau}_s=
\gamma_sG_s\eta_sK_{t,s}
\frac{I_{\max}}{I_{\mathrm{raw,max}}}
u_{s,\mathrm{raw}}
}
\]

注意：

这里使用 Small Yaw 最终经过限幅、斜率限制和量化后的实际下发命令，而不是控制器最初计算的请求值。

γ_s 为执行器标定系数。

### 反作用前馈的适用边界

反作用前馈主要补偿 Small Yaw 电机传递给 Base 的力矩。

它不意味着已经补偿了全部机械扰动。

以下扰动仍然需要 DOB 或 ESO 处理：

- 轴承摩擦。
- 机械间隙。
- 线缆拖拽。
- 外部接触力。
- 未建模的传动损耗。

同时，电机命令到实际输出力矩仍存在电流环和通信延迟，需要进行时间对齐。

如果存在减速机构，应明确标定的是关节接口力矩还是电机电磁力矩，不能直接混用两者。

## 3.5 相对坐标协调层

相对坐标不再承担 Small Yaw 主控制任务，而是用于：

\[
q=\psi_s-\theta_b-\psi_0
\]

协调层负责：

1. Small Yaw 软限位。
2. Small Yaw 硬限位保护。
3. Base 回中。
4. Small Yaw 超限接管。
5. Base 与 Small 的目标分配。
6. 姿态切换时的参考轨迹管理。

相对角度优先使用编码器测量。

当编码器和 IMU 角速度数据不一致时，应进入数据质量诊断，不允许继续使用未经验证的相对状态进行限位或接管。

---

# 4. 双 Yaw 动力学模型

## 4.1 简化模型假设

首版采用以下假设：

1. 两个 Yaw 轴平行。
2. 两个旋转中心存在固定偏置。
3. Small 随动组件近似刚体。
4. Small 合成质心近似位于 Small Yaw 旋转轴上。
5. 暂时忽略惯量随相对角度变化。
6. 摩擦、间隙及其他未知扰动作为扰动项。

定义：

- J_b0：不包含 Small 随动组件的 Base 侧转动惯量。
- m_s：Small 随动组件总质量。
- r：两个旋转轴之间的垂直距离。
- J_s：Small 随动组件绕自身 Yaw 轴的转动惯量。

定义：

\[
\boxed{J_b=J_{b0}+m_sr^2}
\]

J_b 已包含 Small 随动组件质心随 Base 转动产生的平移惯量。

## 4.2 全局绝对坐标动力学

采用：

\[
x=
\begin{bmatrix}
\theta_b\\
\psi_s
\end{bmatrix}
\]

当 Small 随动组件质心位于 Small Yaw 旋转轴时，动能：

\[
T=
\frac12J_b\omega_b^2+
\frac12J_s\omega_s^2
\]

绝对坐标下的惯量矩阵：

\[
\boxed{
M=
\begin{bmatrix}
J_b&0\\
0&J_s
\end{bmatrix}
}
\]

定义：

- τ_b：Base 电机作用于 Base 组件的关节力矩。
- τ_s：Small 电机作用于 Small 随动组件的关节力矩。
- d_b、d_s：外部扰动。

暂时忽略内部摩擦时：

\[
\boxed{
J_b\alpha_b=\tau_b-\tau_s+d_b
}
\]

\[
\boxed{
J_s\alpha_s=\tau_s+d_s
}
\]

这是首版最重要的动力学模型。

它说明：

- Small Yaw 的自身转动惯量在全局坐标下天然解耦。
- Small 电机力矩通过反作用影响 Base。
- 两个绝对坐标的惯量矩阵是对角矩阵。

如果使用相对坐标，原来的非对角惯量矩阵仍然成立：

\[
M_q=
\begin{bmatrix}
J_b+J_s&J_s\\
J_s&J_s
\end{bmatrix}
\]

但该矩阵反映的是坐标变换，不意味着必须通过相对角加速度进行 Small 主控制器的补偿。

## 4.3 内部摩擦扰动模型

为进一步描述 Small 与 Base 之间的机械相对运动，定义内部摩擦力矩 f_q。

f_q 表示作用于 Small 随动组件的内部相对摩擦力矩，其对 Base 的作用方向相反。

于是：

\[
\boxed{
J_b\alpha_b=
\tau_b-\tau_s-f_q+d_b
}
\]

\[
\boxed{
J_s\alpha_s=
\tau_s+f_q+d_s
}
\]

其中 f_q 可以包含：

- 黏性摩擦。
- 库仑摩擦。
- 机械传动阻力。
- 部分未建模的内部相对扰动。

首版不要求准确辨识全部摩擦项，先由 ESO、DOB 处理，再根据实验残差决定是否增加显式摩擦模型。

---

# 5. Small Yaw 质心偏心风险分析

## 5.1 偏心问题

实际 Small Yaw 上挂载 Pitch、发射机构、相机及其他附属组件。

其合成质心不一定位于 Small Yaw 旋转轴上。

定义：

- l_c：Small 随动组件质心到 Small Yaw 旋转轴的径向偏心距离。
- r：Base 与 Small 两个旋转轴之间的垂直距离。
- m_s：Small 随动组件总质量。
- I_C：Small 随动组件绕自身质心的 Yaw 转动惯量。

Small Yaw 自身转动惯量：

\[
J_s=I_C+m_sl_c^2
\]

定义偏心耦合参数：

\[
\boxed{h=m_srl_c}
\]

如果两个偏置方向存在固定安装相位偏置 φ，定义：

\[
\chi=q+\phi
\]

## 5.2 偏心情况下的绝对坐标惯量矩阵

采用：

\[
x=
\begin{bmatrix}
\theta_b\\
\psi_s
\end{bmatrix}
\]

动能：

\[
T=
\frac12J_b\omega_b^2+
\frac12J_s\omega_s^2+
h\cos\chi\,\omega_b\omega_s
\]

惯量矩阵：

\[
\boxed{
M(q)=
\begin{bmatrix}
J_b&h\cos\chi\\
h\cos\chi&J_s
\end{bmatrix}
}
\]

当 h=0 时，恢复绝对坐标下的对角惯量矩阵。

当 h 不为零时，产生真实的构型相关交叉惯量。

## 5.3 完整偏心动力学方程

\[
\boxed{
J_b\alpha_b+
h\cos\chi\,\alpha_s-
h\sin\chi\,\omega_s^2
=
\tau_b-\tau_s-f_q+d_b
}
\]

\[
\boxed{
h\cos\chi\,\alpha_b+
J_s\alpha_s+
h\sin\chi\,\omega_b^2
=
\tau_s+f_q+d_s
}
\]

需要重点关注：

Small Yaw 的 Base 加速度耦合项：

\[
h\cos\chi\,\alpha_b
\]

Small Yaw 的 Base 角速度相关项：

\[
h\sin\chi\,\omega_b^2
\]

Base 的 Small 运动耦合项：

\[
h\cos\chi\,\alpha_s
\]

Base 的 Small 角速度相关项：

\[
h\sin\chi\,\omega_s^2
\]

这些项只有在偏心程度不可忽略时才需要显式加入控制模型。

首版不直接启用完整非线性补偿。

## 5.4 无量纲偏心风险指标

定义：

\[
\boxed{
\eta=\frac{m_srl_c}{J_s}
=\frac{h}{J_s}
}
\]

它衡量偏心交叉惯量相对于 Small 自身惯量的比例。

建议作为首轮筛查指标：

| η | 初步判断 | 工程处理 |
|---|---|---|
| 小于 0.15 | 偏心耦合较小 | 优先验证简化模型 |
| 0.15～0.30 | 耦合不可忽略 | 必须开展动态对照 |
| 大于 0.30 | 耦合较明显 | 不默认采用质心居中模型 |

上述阈值为初步工程筛查标准，不是普遍适用的物理安全界限。

还应增加：

\[
\eta_B=\frac{h}{J_b}
\]

以及离心项相对力矩尺度：

\[
\eta_{C,s}=
\frac{h\max|\sin\chi|\omega_{b,\max}^2}
{\tau_{s,\mathrm{scale}}}
\]

同时检查惯量矩阵的正定性：

\[
J_bJ_s-h^2\cos^2\chi>0
\]

## 5.5 质心测量要求

Phase 0 必须完成：

- Small 随动组件总质量测量。
- 两个旋转轴之间的垂直偏置距离测量。
- Small 随动组件合成质心位置测量。
- 不同 Pitch 构型下的质心变化检查。

如果 Pitch 运动导致质心明显变化，应将其视为不同机械构型，不能直接使用同一个固定 l_c。

对于多个附属组件，建议使用质量一阶矩：

\[
\mathbf p=\sum_i m_i\mathbf l_i
\]

\[
l_c=\frac{\|\mathbf p\|}{m_s}
\]

必要时保存质心偏置方向，以确定 φ。

---

# 6. 执行器力矩统一与标定

## 6.1 设计目标

Base 和 Small 使用不同的电机控制方式，但必须统一到关节接口的物理力矩单位 N·m。

需要区分：

- 原始控制命令。
- 名义力矩。
- 标定后的力矩估计。
- 电机反馈估计值。
- 独立测量参考值。

不能将不同来源的数据直接当成同一种真实力矩。

## 6.2 Base DM 力矩

定义：

\[
\tau_{b,nom}=u_{DM}
\]

经过比例修正：

\[
\boxed{\tau_b=\gamma_bu_{DM}}
\]

必须确认：

- DM MIT torque_nm 的物理定义。
- 指令对应电机轴还是关节输出轴。
- 内部减速比。
- 力矩限幅。
- 驱动器力矩估计与真实输出的差异。

如果协议已经确认输出单位为 N·m 且标度正确，γ_b 可接近 1，但需要实验验证。

## 6.3 Small GM6020 力矩

名义关系：

\[
\tau_{s,nom}=G_s\eta_sK_{t,s}I_{cmd}
\]

最终标定关系：

\[
\boxed{\tau_s=\gamma_s\tau_{s,nom}}
\]

其中 γ_s 用于修正电流比例、转矩常数和传动模型中的系统误差。

Small 反作用前馈使用经过验证的关节接口力矩估计，并保证其与实际下发命令时间对齐。

## 6.4 力矩比例标定

优先使用独立力矩参考：

\[
\tau_{ref}=F r_l
\]

其中 F 为切向力，r_l 为力臂长度。

分别进行：

- 正向多档幅值标定。
- 反向多档幅值标定。
- 重复测量。
- 零偏检查。
- 温度变化下的重复性检查。

拟合：

\[
\tau_{ref,b}=\gamma_bu_{b,nom}+c_b
\]

\[
\tau_{ref,s}=\gamma_su_{s,nom}+c_s
\]

截距用于检查零偏和静态误差，不应把全部摩擦误差都吸收到固定比例系数中。

**没有外部参考时，可以使用动力学耦合关系进行相对比例交叉校准，但不能仅凭双轴运动数据确定绝对力矩标度。**

---

# 7. 双 Yaw 参数辨识方案

## 7.1 辨识目标

首版需要得到：

| 参数 | 含义 |
|---|---|
| J_b | Base 绝对坐标等效惯量 |
| J_s | Small Yaw 自身惯量 |
| γ_b | Base 力矩标定系数 |
| γ_s | Small 力矩标定系数 |
| h | 偏心耦合参数，可选 |
| B_q | 相对速度黏性摩擦，可选 |
| τ_c | 库仑摩擦，可选 |

其中 J_b 已包含 Small 随动组件因轴间偏置产生的平移惯量 m_s r²。

## 7.2 Small Yaw 惯量辨识

质心居中简化模型：

\[
\tau_s=J_s\alpha_s+d_s
\]

使用积分形式：

\[
\boxed{
\int_{t_0}^{t_1}\tau_sdt
=
J_s\Delta\omega_s+
\epsilon_s
}
\]

优先使用 Small IMU 的全局角速度变化量。

不需要使用两路 IMU 的角速度差来辨识 Small 自身惯量。

如果加入相对速度摩擦模型：

\[
\tau_s=
J_s\alpha_s+
B_q\omega_q+
\tau_c\operatorname{sgn}(\omega_q)+d_s'
\]

则积分形式：

\[
\int\tau_sdt
=
J_s\Delta\omega_s+
B_q\int\omega_qdt+
\tau_c\int\operatorname{sgn}(\omega_q)dt+
\epsilon_s
\]

## 7.3 Base 惯量辨识

质心居中简化模型：

\[
J_b\alpha_b=\tau_b-\tau_s+d_b
\]

积分形式：

\[
\boxed{
\int(\tau_b-\tau_s)dt
=
J_b\Delta\omega_b+
\epsilon_b
}
\]

如果考虑相对速度摩擦：

\[
J_b\alpha_b=
\tau_b-\tau_s+B_q\omega_q+
\tau_c\operatorname{sgn}(\omega_q)+d_b
\]

对应积分模型：

\[
\begin{aligned}
\int(\tau_b-\tau_s)dt
=&J_b\Delta\omega_b\\
&-B_q\int\omega_qdt\\
&-\tau_c\int\operatorname{sgn}(\omega_q)dt\\
&+\epsilon_b
\end{aligned}
\]

辨识时应根据实际扰动情况决定是否加入摩擦项。

## 7.4 偏心模型辨识

如果 Phase 0 发现偏心影响明显，则使用：

\[
\begin{aligned}
\tau_s=&J_s\alpha_s+
h\cos\chi\,\alpha_b\\
&+h\sin\chi\,\omega_b^2+
\epsilon_s
\end{aligned}
\]

\[
\begin{aligned}
\tau_b-\tau_s=&J_b\alpha_b+
h\cos\chi\,\alpha_s\\
&-h\sin\chi\,\omega_s^2+
\epsilon_b
\end{aligned}
\]

通过同步双轴数据进行联合辨识。

如果 h 和 φ 均未知，可以将：

\[
h\cos(q+\phi),\quad h\sin(q+\phi)
\]

进行参数化，避免直接拟合非线性相位参数。

但必须保证激励覆盖足够的相对角度、速度和加速度范围。

## 7.5 辨识方法

首选积分最小二乘，避免直接差分角速度造成噪声放大。

必要时采用：

- 加权最小二乘。
- 鲁棒回归。
- 参数置信区间估计。
- 多实验重复拟合。
- 留出数据验证。

应特别注意闭环控制下命令与运动反馈存在相关性，普通最小二乘可能产生偏差。

因此最终参数必须通过独立激励数据验证，不能只看训练数据拟合度。

---

# 8. 数据采集与时间对齐

## 8.1 必须记录的数据

| 类别 | 数据字段 |
|---|---|
| 时间 | timestamp_us、序号 |
| Base IMU | Yaw 角度、Yaw 角速度 |
| Small IMU | Yaw 角度、Yaw 角速度 |
| Base 电机 | MIT 原始命令、力矩命令 |
| Small 电机 | 最终电流原始命令 |
| Small 编码器 | 相对角度、速度 |
| 反馈 | 电机反馈原码及估计值 |
| 状态 | 模式、限幅、故障、数据有效性 |
| 实验 | 构型、固件版本、实验编号 |

## 8.2 时间对齐原则

1. 两路 IMU 使用统一时间基准。
2. 记录电机最终命令的实际提交时间。
3. 记录遥测采样时刻。
4. 明确命令到执行器的响应延迟。
5. 不将缺帧区间直接当成有效连续数据。
6. 不对无效 IMU 样本进行积分或差分。

对于积分辨识，建议统一采用相邻有效 IMU 样本之间的区间：

\[
[t_0,t_1)
\]

并明确每个积分值覆盖的时间范围。

如果采用现有 yaw_id 工程升级采集协议，应以实际已实现的协议版本为准，不把计划中的 Schema 6 规格当作已经实现的功能。

---

# 9. 工程实施阶段

## Phase 0：机械结构确认

工作：

- 测量 m_s。
- 测量 r。
- 测量 l_c。
- 检查 Pitch 不同构型下的质心变化。
- 计算 h 和 η。
- 判断是否需要偏心模型。

交付物：

- 双 Yaw 机械参数表。
- 质心测量记录。
- 偏心风险评估报告。

## Phase 1：坐标与传感器对齐

工作：

- 确认两个 IMU 的 Yaw 轴正方向。
- 验证 Base 和 Small 角速度符号。
- 验证 Small 编码器相对角度正方向。
- 检查时间同步。
- 确认上电零点处理方式。

交付物：

- 坐标系定义文件。
- IMU 方向配置。
- 编码器零位与方向配置。
- 坐标一致性报告。

## Phase 2：执行器力矩标定

工作：

- DM 力矩命令比例核查。
- GM6020 电流与力矩标定。
- 正反向力矩标定。
- 执行器延迟测量。
- 统一 N·m 力矩接口。

交付物：

- γ_b、γ_s。
- 执行器标定报告。
- 统一力矩转换接口。

## Phase 3：Base 反作用力矩前馈

工作：

- 保留 Small 现有 LQR + ESO。
- 保留 Base 原反馈控制器和 DOB。
- 增加 Small 力矩估计接口。
- 在 Base 力矩域加入 +τ_s 前馈。
- 增加命令有效性和时间对齐检查。

交付物：

- 反作用前馈模块。
- 前馈开关。
- 前馈开启与关闭的对照实验数据。

## Phase 4：双轴参数辨识

工作：

- Small 单轴惯量辨识。
- Base 单轴惯量辨识。
- 双轴联合验证。
- 摩擦残差分析。
- 偏心模型验证。

交付物：

- J_b、J_s。
- 必要时的 h、B_q、τ_c。
- 参数置信度。
- 模型残差报告。

## Phase 5：控制性能提升

根据辨识结果：

- 调整 Small LQR 权重。
- 优化 Small ESO 带宽。
- 优化 Base 阻抗与 DOB。
- 调整反作用前馈比例。
- 优化双轴协调和接管轨迹。

交付物：

- 双 Yaw 控制参数。
- 动态性能测试报告。
- 最终控制架构说明。

---

# 10. 控制性能验证方案

所有测试应先在独立实验台架上进行，采用保守力矩限制，并设置急停与机械限位。

## 10.1 Small 独立控制测试

验证：

- 全局角度跟踪。
- 高频视觉跟随。
- ESO 扰动抑制。
- 不同 Base 运动状态下的 Small 控制稳定性。

## 10.2 Base 独立控制测试

验证：

- 角度保持。
- 外部扰动抑制。
- 低频刚度。
- 目标附近的稳定性。

## 10.3 反作用前馈对照测试

保持 Small 控制器、Base 控制器和激励条件不变。

分别测试：

A：关闭反作用前馈。

B：开启反作用前馈。

对比：

- Base 角速度扰动峰值。
- Base 角度偏移。
- Base 角速度 RMS。
- 高频扰动传递。
- Base 控制输出变化。
- 是否出现新的振荡。

## 10.4 偏心模型验证

在不同 q、不同 Base 速度及不同 Pitch 构型下进行对照。

判断：

- 简化模型是否仍能解释实验数据。
- 偏心交叉项是否具有统计显著性。
- 是否出现明显的速度相关残差。
- 是否需要增加构型相关补偿。

## 10.5 验收原则

不预设所有模型必须达到某个固定拟合度。

以重复实验、独立验证数据、参数置信度和控制性能改善为最终依据。

任何控制改动都必须与原控制器进行对照，不允许只凭单次实验判断性能提升。

---

# 11. 软件工程架构建议

建议保留原有 GIMBAL 控制模块，通过增量方式增加功能。

建议逻辑划分：

```text
DualYaw/
├── SmallYawController
│   ├── GlobalAngleLQR
│   └── ESO
│
├── BaseYawController
│   ├── BaseFeedback
│   └── DOB
│
├── SmallYawTorqueEstimator
│   ├── CurrentToTorque
│   └── Calibration
│
├── BaseReactionFeedforward
│
├── DualYawCoordinator
│   ├── RelativeAngle
│   ├── SoftLimit
│   ├── Recenter
│   └── Handoff
│
└── DualYawModel
    ├── AbsoluteDynamics
    ├── EccentricModel
    └── ParameterConfig
```

要求：

1. 不重写已经稳定的 Small LQR + ESO。
2. 不在首版引入不必要的复杂非线性控制器。
3. 反作用前馈单独封装，具有独立开关。
4. 执行器力矩标度统一管理。
5. 原始命令、标定系数和最终力矩估计分开保存。
6. 参数配置支持版本管理。
7. 所有实验参数与正式控制参数分离。
8. 偏心补偿默认关闭，经过验证后才能启用。

---

# 12. 风险与待确认事项

| 编号 | 风险 | 处理方式 |
|---|---|---|
| R1 | Small 质心偏心 | Phase 0 实测 |
| R2 | GM6020 力矩标度不准确 | 独立标定 |
| R3 | DM 力矩定义不明确 | 核查协议与输出端 |
| R4 | 两路 IMU 时间不同步 | 统一时间基准 |
| R5 | IMU 独立零点 | 不直接相减绝对角度 |
| R6 | 电机命令与真实输出存在延迟 | 时间戳与动态验证 |
| R7 | 机械摩擦被误认为电机反作用 | 分离电磁力矩与机械扰动 |
| R8 | 偏心随 Pitch 构型变化 | 分构型评估 |
| R9 | 前馈方向错误 | 低力矩条件下验证正负极性 |
| R10 | 前馈造成 Base 输出饱和 | 限幅、抗积分饱和和故障降级 |

---

# 13. 最终设计决策

V1.2 正式确定以下原则：

**1. 坐标系**

- Small 主控制使用全局绝对坐标。
- Base 主控制使用自身绝对坐标。
- 相对坐标只用于机械限位、回中、接管和任务协调。
- 两个 IMU 不要求上电时角度零点一致。

**2. 动力学模型**

- 首版采用质心居中的简化绝对坐标模型。
- 质心偏心通过 h = m_s r l_c 量化。
- 不默认偏心为零，必须完成 Phase 0 测量。
- 偏心明显时升级为构型相关惯量模型。

**3. 控制器**

- Small 保留 LQR + ESO。
- Base 保留反馈控制与 DOB。
- 删除 Small 主控制器中的 J_s α_b 惯量交叉前馈。
- Base 增加 Small 电机反作用力矩前馈。

**4. 执行器力矩**

- DM 和 GM6020 分别标定。
- 最终统一为 N·m。
- 使用最终下发命令进行命令域力矩估计。
- 反馈力矩只作为诊断和交叉验证，除非完成独立标定。

**5. 参数辨识**

- 优先使用绝对坐标下的双轴积分最小二乘。
- Small 使用自身 IMU 角速度。
- Base 使用自身 IMU 角速度。
- 相对速度只用于摩擦分析和协调层。
- 偏心参数根据实测结果决定是否纳入辨识。

**最终目标：**

建立一个 Small 高带宽跟随、Base 高稳定性支撑、通过真实执行器反作用力矩实现协调的非共轴双 Yaw 控制系统。

首版优先追求控制稳定性、模型可解释性和工程可验证性，不以复杂度或控制器数量作为性能提升标准。

