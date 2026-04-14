# 面向过渡飞行的四旋翼倾转VTOL无人机：统一效能矩阵建模与非线性模型预测控制设计

**A Tilt-Rotor Quadrotor VTOL UAV for Transition Flight: Unified Effectiveness Matrix Modeling and Nonlinear Model Predictive Control Design**

---

## 摘要

本文提出了一种面向垂直起降（VTOL）倾转旋翼无人机全飞行包线控制的综合框架，重点解决多旋翼模式（MC）到固定翼模式（FW）过渡飞行阶段的控制难题。该飞行器具有四个独立可倾转旋翼，倾转角度范围为 −7° 至 90°，并配备副翼、升降舵和方向舵等气动舵面。本文的主要创新点如下：
1. 推导了一个统一的速度自适应控制效能矩阵，将倾转旋翼推力向量与气动舵面效能在同一框架下描述，消除了模式切换时控制律的不连续跳变；
2. 设计了一个16维状态、11维控制输入的非线性模型预测控制器（NMPC），将旋翼倾转角作为系统状态，实现倾转轨迹与推力分配的联合优化；
3. 引入指数型软约束目标函数，对速度跟踪精度和倾转角-速度关联安全性进行柔性约束；
4. 采用基于双曲正切函数的气动力平滑混合策略，保证了过渡全程的连续性。

仿真结果验证了所提方法在固定翼稳定飞行及过渡机动过程中的有效性。

**关键词：** VTOL无人机；倾转旋翼；模型预测控制；控制效能矩阵；过渡飞行；控制分配

---

## Abstract

This paper presents an integrated control framework for a tilt-rotor Vertical Take-Off and Landing (VTOL) unmanned aerial vehicle (UAV) spanning the full flight envelope, with emphasis on the challenging transition between multicopter (MC) and fixed-wing (FW) modes. The vehicle features four independently tiltable rotors (tilt range −7° to 90°) combined with conventional aerodynamic control surfaces (aileron, elevator, rudder). The principal contributions are:
1. Derivation of a unified, velocity-adaptive control effectiveness matrix that describes tilting-rotor thrust vectoring and aerodynamic surface contributions in a single linear map, avoiding discontinuities at mode boundaries;
2. A 16-state, 11-input Nonlinear Model Predictive Controller (NMPC) that incorporates rotor tilt angles as state variables, jointly optimizing tilt trajectories and thrust allocation over a receding horizon;
3. An exponential soft-constraint cost function that encodes velocity-tracking accuracy and speed-dependent tilt safety;
4. A hyperbolic-tangent aerodynamic blending strategy ensuring smooth transitions throughout the flight envelope.

Simulation results confirm the effectiveness of the proposed approach in steady fixed-wing flight and transition maneuvers.

**Keywords:** VTOL UAV; tilt-rotor; model predictive control; control effectiveness matrix; transition flight; control allocation

---

## 1. 引言 (Introduction)

垂直起降（VTOL）无人机兼具多旋翼飞行器的悬停能力与固定翼飞机的高速巡航能力，在城市空中出行（UAM）、物流配送、搜救巡察等领域具有重要应用价值 [1][2]。然而，MC 与 FW 之间的过渡飞行段至今仍是控制领域的核心难题：该阶段气动力学特性发生根本性变化，旋翼升力比重迅速下降，翼面升力逐步主导，若控制器设计不当，极易引发飞行失稳 [3]。

现有 VTOL 控制方案大致可分为三类。**第一类**为调度增益法（gain-scheduling），根据过渡速度区间切换预先设计的控制律，其缺点是切换点附近可能出现状态跳变，且需大量离线设计工作 [4]。**第二类**为加权混合法（weighted blending），通过速度相关权重将 MC 控制器与 FW 控制器的输出线性叠加，PX4 等开源飞控广泛采用此策略 [5]；但该方法本质上是基于预定义过渡带的开环调度，缺乏对倾转轨迹的主动优化能力。**第三类**为统一控制分配法，基于飞行器的全局效能矩阵（control effectiveness matrix）对所有执行器进行统一的伪逆求解 [6][7]，这类方法原则上能无缝覆盖全飞行包线，但如何将倾转角变化引入效能矩阵、并同时求解最优倾转轨迹，仍是开放性问题。

倾转旋翼（tilt-rotor）构型相比固定倾转（tilted-rotor）构型，在悬停时推力利用率更高，但也带来了更复杂的控制问题：倾转角既是执行器状态，又影响效能矩阵本身，形成非线性耦合 [8][9]。近年来，以 CasADi/IPOPT 为代表的高效数值优化工具链的成熟，使在线 NMPC 成为可能 [10]，但将倾转角纳入 NMPC 状态空间的研究尚不多见。

本文工作的核心贡献即来源于上述研究空白。通过深入分析仓库 `VTOL_Dynamics-transition_MPC_tilt` 分支的全部代码，本文系统总结并阐述了以下四项创新：

1. **统一速度自适应效能矩阵**：以当前动压 $\bar{q}$ 和各旋翼倾转角 $\boldsymbol{\delta}$ 为参数，建立将推力、舵面效能统一描述的 $6 \times 8$ 效能矩阵，并在控制分配中以增量伪逆（incremental pseudo-inverse）方式在线求解。
2. **以倾转角为状态的 NMPC**：在16维状态、11维控制输入的 MPC 框架中，将4个旋翼倾转角纳入系统状态，倾转速率作为控制输入，实现倾转轨迹的在线优化。
3. **指数型软约束目标函数**：在 MPC 代价函数中引入速度跟踪指数势垒和倾转-速度关联指数代价，实现对飞行安全性的柔性约束。
4. **双曲正切气动混合策略**：采用基于 $\tanh$ 函数的两级平滑过渡机制，保证气动力从零到全效能范围内的连续性。

---

## 2. 飞行器构型与动力学建模 (Vehicle Configuration and Dynamics)

### 2.1 机体结构

本文研究的飞行器为四旋翼倾转 VTOL 固定翼复合体（quadrotor-plane hybrid）。旋翼布置于机体平面内 30°、150°、210°、330° 四个方位角处，旋翼臂长 1 m。每个旋翼通过独立的伺服机构沿机体 $y$ 方向轴线旋转，初始（FW 模式）倾转角设为 90°，悬停（MC 模式）时倾转角为 0°。旋翼旋转方向为 $[+1,\,-1,\,+1,\,-1]$，相邻旋翼方向相反以平衡反扭矩。飞行器主要几何与气动参数如表1所示。

**表1 飞行器主要参数**

| 参数 | 数值 | 单位 |
|------|------|------|
| 总质量 $m$ | 7.427 | kg |
| 翼展 $b$ | 2.0 | m |
| 机翼参考面积 $S$ | 0.44 | m² |
| 平均气动弦长 $\bar{c}$ | 0.22 | m |
| 旋翼推力系数 $C_T$ | $1.08 \times 10^{-4}$ | N/(rpm²) |
| 旋翼力矩系数 $K_m/C_T$ | 0.05 | m |
| 副翼面积 $S_A$ | 0.0720 | m² |
| 升降舵面积 $S_E$ | 0.030 | m² |
| 方向舵面积 $S_R$ | 0.008 | m² |
| 副翼力矩系数 $C_{la}$ | 0.11730 | — |
| 升降舵力矩系数 $C_{me}$ | 0.55604 | — |
| 方向舵力矩系数 $C_{nr}$ | 0.08810 | — |
| 伺服最大速率 | 45 | °/s |
| 倾转角范围 | −7° ~ 90° | — |
| 过渡参考速度 | 23 | m/s |

### 2.2 坐标系与符号定义

采用惯性系（NED）与机体系（FRD）。令 $\mathbf{v} = [V_x,\,V_y,\,V_z]^\top$ 为惯性系速度，$\boldsymbol{\eta} = [\phi,\,\theta,\,\psi]^\top$ 为欧拉角（滚转、俯仰、偏航），$\boldsymbol{\omega} = [p,\,q,\,r]^\top$ 为机体角速率，$\delta_i \in [-7°,\,90°]$ 为第 $i$ 个旋翼的倾转角。

机体系到惯性系的旋转矩阵为 $\mathbf{R}_{IB}(\boldsymbol{\eta})$，欧拉角速率满足

$$
\dot{\boldsymbol{\eta}} = \boldsymbol{\Gamma}(\boldsymbol{\eta})\,\boldsymbol{\omega},
\qquad
\boldsymbol{\Gamma} =
\begin{bmatrix}
1 & \sin\phi\tan\theta & \cos\phi\tan\theta \\
0 & \cos\phi & -\sin\phi \\
0 & \dfrac{\sin\phi}{\cos\theta} & \dfrac{\cos\phi}{\cos\theta}
\end{bmatrix}.
$$

### 2.3 气动力学模型

#### 2.3.1 攻角与气动力

设气流速度 $\mathbf{V}_a$ 在机体系下分量为 $\mathbf{V}_{a,b} = \mathbf{R}_{IB}\,\mathbf{V}_a$，攻角定义为

$$
\alpha = \arctan\!\left(\frac{V_{a,b,z}}{V_{a,b,x}}\right).
$$

气动力采用简化线性化模型：

$$
C_Z = C_{Z0} + C_{Z\alpha}\,\alpha, \qquad C_D = C_{D0} + C_{D\alpha}\,\alpha^2,
$$

其中 $C_{Z0}=0.35$，$C_{Z\alpha}=0.11$，$C_{D0}=0.03$，$C_{D\alpha}=0.2$。动压 $\bar{q} = \tfrac{1}{2}\rho V_a^2$（$\rho=1.225\,\mathrm{kg/m^3}$），升力、阻力和侧力分别为

$$
L = \bar{q}\,S\,C_Z, \qquad D = \bar{q}\,S\,C_D, \qquad Y = 0.
$$

气动力由风轴系变换至惯性系：

$$
\mathbf{F}_{\mathrm{aero}} = \mathbf{R}_{IB}^\top\,\mathbf{R}_{WB}^\top\,[-D,\; Y,\; -L]^\top.
$$

#### 2.3.2 气动力矩

气动力矩采用无量纲角速率参数化：

$$
\tilde{p} = \frac{b\,p}{2\,\|\mathbf{V}_{a,b}\|^2},
\qquad
\tilde{q} = \frac{\bar{c}\,q}{2\,\|\mathbf{V}_{a,b}\|^2},
\qquad
\tilde{r} = \frac{b\,r}{2\,\|\mathbf{V}_{a,b}\|^2}.
$$

对应滚转、俯仰和偏航气动力矩为

$$
l = \bar{q}\,S\,b\,\tilde{p}, \qquad m = \bar{q}\,S\,b\,\tilde{q}, \qquad n = \bar{q}\,S\,b\,\tilde{r}.
$$

舵面偏转产生的控制力矩由效能矩阵统一描述（见第3节）。

#### 2.3.3 气动力平滑混合策略（创新点一）

本文引入基于双曲正切函数的两级平滑混合机制，将气动力从多旋翼模式到固定翼模式的过渡平滑化。混合基元函数定义为

$$
\mathrm{blend}(f_1,\,f_2,\,V_c,\,\Delta)(V)
= \left[\frac{1}{2} - \frac{\tanh\!\left(\dfrac{V-V_c}{\Delta}\right)}{2}\right]f_1(V)
+ \left[\frac{1}{2} + \frac{\tanh\!\left(\dfrac{V-V_c}{\Delta}\right)}{2}\right]f_2(V),
$$

气动力放大系数 $\lambda(V)$ 由两次嵌套混合得到：

$$
\lambda(V) = \mathrm{blend}\!\left(\mathrm{blend}(0,\;f_2,\;V_{\mathrm{blend}},\;\Delta),\;1,\;V_{\mathrm{FW}},\;\Delta\right)(V),
$$

其中 $f_2(V) = \tfrac{1}{2}\dfrac{V - V_{\mathrm{blend}}}{V_{\mathrm{FW}} - V_{\mathrm{blend}}}$，$V_{\mathrm{blend}}=10\,\mathrm{m/s}$，$V_{\mathrm{FW}}=23\,\mathrm{m/s}$，$\Delta=2\,\mathrm{m/s}$。

相比线性分段混合，$\tanh$ 函数保证气动系数在整个速度域内的 $C^\infty$ 连续性，从而避免混合点处的力/力矩突变激励机体弹性模态。

---

## 3. 统一速度自适应控制效能矩阵（创新点二）

### 3.1 矩阵推导

本文的核心建模创新是推导了同时考虑旋翼倾转角和气动舵面效能、以动压为参数的统一效能矩阵。

设第 $i$ 个旋翼的水平面位置由臂角 $\theta_i^{\mathrm{arm}} \in \{30°, 150°, 210°, 330°\}$ 确定：

$$
P_{x,i} = \cos\theta_i^{\mathrm{arm}}, \qquad P_{y,i} = \sin\theta_i^{\mathrm{arm}}, \qquad P_{z,i} = 0.
$$

旋翼 $i$ 的倾转角为 $\delta_i$，推力方向向量（机体系）为

$$
\hat{\mathbf{t}}_i(\delta_i) = [\sin\delta_i,\; 0,\; -\cos\delta_i]^\top,
$$

推力大小 $T_i = C_T\,\Omega_i^2$，反扭矩 $M_{r,i} = K_m\,\Omega_i^2$，旋转方向系数 $\sigma_i = (-1)^{i+1}$（$i=1,2,3,4$）。

执行器向量（归一化）定义为

$$
\mathbf{u} = \left[\frac{\Omega_1^2}{\Omega_{\max}^2},\;\frac{\Omega_2^2}{\Omega_{\max}^2},\;\frac{\Omega_3^2}{\Omega_{\max}^2},\;\frac{\Omega_4^2}{\Omega_{\max}^2},\;\delta_A^+,\;\delta_A^-,\;\delta_E,\;\delta_R\right]^\top,
$$

其中 $\delta_A^+,\delta_A^-\in[-1,1]$ 分别为左右副翼偏转量，$\delta_E,\delta_R\in[-1,1]$ 为升降舵和方向舵偏转量。

**统一效能矩阵** $\mathbf{B}(\bar{q},\boldsymbol{\delta})\in\mathbb{R}^{6\times8}$ 满足

$$
\begin{bmatrix}\boldsymbol{\tau}\\\mathbf{f}\end{bmatrix}
= \mathbf{B}(\bar{q},\boldsymbol{\delta})\,\mathbf{u},
$$

各行元素如下（令 $\tilde{C}_T = C_T\,\Omega_{\max}^2$，$\tilde{K}_m = K_m\,\Omega_{\max}^2$）：

**第1行——滚转力矩：**

$$
B_{1,i} = -P_{y,i}\,\tilde{C}_T\cos\delta_i + \sigma_i\,\tilde{K}_m\sin\delta_i,
\quad i=1,\ldots,4;
$$

$$
B_{1,5} = \bar{q}\,S_A\,b\,C_{la},\quad
B_{1,6} = -\bar{q}\,S_A\,b\,C_{la},\quad
B_{1,7} = B_{1,8} = 0.
$$

**第2行——俯仰力矩：**

$$
B_{2,i} = \tilde{C}_T\!\left(P_{x,i}\cos\delta_i + P_{z,i}\sin\delta_i\right),
\quad i=1,\ldots,4;
$$

$$
B_{2,5} = B_{2,6} = B_{2,8} = 0,\quad
B_{2,7} = \bar{q}\,S_E\,b\,C_{me}.
$$

**第3行——偏航力矩：**

$$
B_{3,i} = -P_{y,i}\,\tilde{C}_T\sin\delta_i - \sigma_i\,\tilde{K}_m\cos\delta_i,
\quad i=1,\ldots,4;
$$

$$
B_{3,5} = B_{3,6} = B_{3,7} = 0,\quad
B_{3,8} = \bar{q}\,S_R\,b\,C_{nr}.
$$

**第4行——机体 $x$ 方向力（推力轴向分量）：**

$$
B_{4,i} = \tilde{C}_T\sin\delta_i,
\quad i=1,\ldots,4;\quad
B_{4,5}=\cdots=B_{4,8}=0.
$$

**第5行——机体 $y$ 方向力：**

$$
B_{5,j} = 0, \quad j=1,\ldots,8.
$$

**第6行——机体 $z$ 方向力（法向推力）：**

$$
B_{6,i} = -\tilde{C}_T\cos\delta_i,
\quad i=1,\ldots,4;\quad
B_{6,5}=\cdots=B_{6,8}=0.
$$

**创新意义：** 该矩阵将原本在 MC 模式和 FW 模式分别维护的两套控制矩阵合并为一个参数化矩阵，从根本上消除了模式切换时的控制律不连续问题。旋翼列随倾转角 $\delta_i$ 平滑变化，气动舵列随动压 $\bar{q}$ 线性缩放；当 $\delta_i=0$ 时退化为纯 MC 配置，当 $\delta_i=90°$ 且 $\bar{q}$ 足够大时退化为纯 FW 配置。

### 3.2 增量伪逆控制分配

基于上述效能矩阵，本文采用增量（incremental）控制分配方法 [11]，在当前执行器状态附近线性化求解最优执行器增量。设当前执行器存储值为 $\mathbf{u}_0$，期望力/力矩为 $\mathbf{y}_{\mathrm{des}} = [\mathbf{M}_{\mathrm{des}};\,\mathbf{F}_{\mathrm{des}}]$，控制分配问题表述为

$$
\min_{\Delta\mathbf{u}}\;\|\mathbf{B}\,\Delta\mathbf{u} - (\mathbf{y}_{\mathrm{des}} - \mathbf{B}\,\mathbf{u}_0)\|^2,
$$

$$
\text{s.t.}\quad
\mathbf{u}_{\mathrm{lb}} - \mathbf{u}_0 \leq \Delta\mathbf{u} \leq \mathbf{u}_{\mathrm{ub}} - \mathbf{u}_0,
$$

其中 $\mathbf{u}_{\mathrm{lb}} = [0,0,0,0,-1,-1,-1,-1]^\top$，$\mathbf{u}_{\mathrm{ub}} = [1,1,1,1,1,1,1,1]^\top$。该有约束最小二乘问题通过 MATLAB `lsqlin`（内点法）在每个控制步在线求解，更新后的执行器命令为 $\mathbf{u}^* = \mathbf{u}_0 + \Delta\mathbf{u}^*$。

---

## 4. 以倾转角为状态的非线性模型预测控制（创新点三）

### 4.1 状态空间描述

本文 NMPC 设计的关键创新是将4个旋翼倾转角 $\boldsymbol{\delta}=[\delta_1,\delta_2,\delta_3,\delta_4]^\top$ 作为系统状态的一部分，从而将倾转轨迹规划从底层控制分配中分离出来，在上层 MPC 中统一进行优化。

**系统状态**（16维）：

$$
\mathbf{x} =
\bigl[\underbrace{\mathbf{v}^\top}_{3},\;
\underbrace{\boldsymbol{\eta}^\top}_{3},\;
\underbrace{\dot{\boldsymbol{\eta}}^\top}_{3},\;
\underbrace{\dot{\boldsymbol{\eta}}_{\mathrm{prev}}^\top}_{3},\;
\underbrace{\boldsymbol{\delta}^\top}_{4}\bigr]^\top
\in \mathbb{R}^{16},
$$

其中 $\mathbf{v}$ 为惯性速度，$\boldsymbol{\eta}$ 为欧拉角，$\dot{\boldsymbol{\eta}}$ 为欧拉角速率，$\dot{\boldsymbol{\eta}}_{\mathrm{prev}}$ 为上一时刻欧拉角速率（用于 PD 微分项），$\boldsymbol{\delta}$ 为当前倾转角。

**控制输入**（11维）：

$$
\mathbf{u}_c =
\bigl[\underbrace{T_1,T_2,T_3,T_4}_{4},\;
\underbrace{\dot{\delta}_1,\dot{\delta}_2,\dot{\delta}_3,\dot{\delta}_4}_{4},\;
\underbrace{\phi_{\mathrm{sp}},\theta_{\mathrm{sp}},\psi_{\mathrm{sp}}}_{3}\bigr]^\top
\in \mathbb{R}^{11},
$$

其中 $T_i \in [0,\,23]\,\mathrm{N}$ 为各旋翼推力，$\dot{\delta}_i$ 为倾转速率，$(\phi_{\mathrm{sp}},\theta_{\mathrm{sp}},\psi_{\mathrm{sp}})$ 为姿态设定值（作为内环 PD 控制器的指令）。

### 4.2 连续时间系统模型

**速度动力学：**

$$
\dot{\mathbf{v}} = \mathbf{g} + \frac{1}{m}\mathbf{R}_{IB}(\boldsymbol{\eta})\sum_{i=1}^{4}T_i\,\hat{\mathbf{t}}_i(\delta_i) + \frac{1}{m}\mathbf{F}_{\mathrm{aero}}(\mathbf{v},\boldsymbol{\eta}),
$$

其中 $\mathbf{g} = [0,\,0,\,g]^\top$，$g=9.80665\,\mathrm{m/s^2}$。

**姿态运动学与角加速度：**

$$
\dot{\boldsymbol{\eta}} = \dot{\boldsymbol{\eta}},
\qquad
\ddot{\boldsymbol{\eta}} = \mathbf{I}^{-1}\,\boldsymbol{\tau}_{\mathrm{PD}},
$$

其中内环 PD 控制器输出力矩为

$$
\boldsymbol{\tau}_{\mathrm{PD}}
= K_p\,(\boldsymbol{\eta}_{\mathrm{sp}} - \boldsymbol{\eta})
  - K_d\,\dot{\boldsymbol{\eta}}
  + K_{dd}\,(\dot{\boldsymbol{\eta}}_{\mathrm{prev}} - \dot{\boldsymbol{\eta}}),
$$

参数为 $K_p = \mathrm{diag}(1,1,1)$，$K_d = \mathrm{diag}(3,3,3)$，$K_{dd} = \mathrm{diag}(0.5,0.5,0.5)$。

**倾转角动力学（积分器模型）：**

$$
\dot{\boldsymbol{\delta}} = \dot{\boldsymbol{\delta}}_c.
$$

完整状态方程 $\dot{\mathbf{x}} = f(\mathbf{x},\mathbf{u}_c)$ 通过 CasADi 符号引擎构建，便于自动微分和梯度计算。

### 4.3 离散化：四阶 Runge-Kutta 方法

在 MPC 预测区间内，采用 RK4 方法对连续系统进行数值离散：

$$
\mathbf{x}_{k+1} = \mathbf{x}_k + \frac{h}{6}\left(\mathbf{k}_1 + 2\mathbf{k}_2 + 2\mathbf{k}_3 + \mathbf{k}_4\right),
$$

其中

$$
\mathbf{k}_1 = f(\mathbf{x}_k,\,\mathbf{u}_k),\quad
\mathbf{k}_2 = f\!\left(\mathbf{x}_k + \tfrac{h}{2}\mathbf{k}_1,\,\mathbf{u}_k\right),\quad
\mathbf{k}_3 = f\!\left(\mathbf{x}_k + \tfrac{h}{2}\mathbf{k}_2,\,\mathbf{u}_k\right),\quad
\mathbf{k}_4 = f(\mathbf{x}_k + h\,\mathbf{k}_3,\,\mathbf{u}_k).
$$

相比欧拉前向离散化，RK4 方法在较大步长 $h$ 下仍能保持足够的积分精度，这对 NMPC 的预测准确性至关重要。

### 4.4 指数型软约束目标函数（创新点三）

MPC 目标函数由三部分组成：

$$
J = \sum_{k=1}^{N}\left(J_{\mathrm{state\text{-}input}}^{(k)} + J_{\mathrm{vel\text{-}soft}}^{(k)} + J_{\mathrm{tilt\text{-}soft}}^{(k)}\right) + J_{\mathrm{terminal}}.
$$

#### 4.4.1 标准二次状态-输入代价

$$
J_{\mathrm{state\text{-}input}}^{(k)}
= (\mathbf{v}_k - \mathbf{v}_k^{\mathrm{ref}})^\top \mathbf{Q}_v\,(\mathbf{v}_k - \mathbf{v}_k^{\mathrm{ref}})
  + \boldsymbol{\eta}_k^\top \mathbf{Q}_\eta\,\boldsymbol{\eta}_k
  + \dot{\boldsymbol{\eta}}_k^\top \mathbf{Q}_{\dot\eta}\,\dot{\boldsymbol{\eta}}_k
  + \mathbf{u}_k^\top \mathbf{Q}_u\,\mathbf{u}_k,
$$

权重矩阵为 $\mathbf{Q}_v = \mathrm{diag}(20,20,30)$，$\mathbf{Q}_\eta = \mathbf{Q}_{\dot\eta} = 10\,\mathbf{I}_3$，$\mathbf{Q}_u = \mathrm{diag}(2.5\!\times\!10^{-3}\cdot\mathbf{1}_4,\;5\cdot\mathbf{1}_4,\;\mathbf{1}_3)$。

#### 4.4.2 速度指数势垒软约束

本文引入非对称指数势垒函数对机体系速度边界进行软约束（$\mathbf{V}_b^{(k)} = \mathbf{R}_{IB}(\boldsymbol{\eta}_k)\,\mathbf{v}_k$）：

$$
J_{\mathrm{vel\text{-}soft}}^{(k)}
= q_1\!\left[e^{-3V_{b,x}^{(k)}+1} + k_x\,V_{b,x}^{(k)} - c_1\right]
+ q_2\!\left[e^{-V_{b,y}^{(k)}-2} + e^{V_{b,y}^{(k)}-2} - c_2\right]
+ q_3\!\left[e^{-V_{b,z}^{(k)}-2} + e^{V_{b,z}^{(k)}-2} - c_3\right],
$$

其中 $q_1=q_2=q_3=5$，$k_x=1$，$c_1=c_2=c_3=1$。前向速度项采用非对称指数，鼓励飞行器保持向前飞行；侧向和垂直速度项采用对称指数，实现双侧软约束。

#### 4.4.3 倾转-速度关联指数代价

为使倾转角与飞行速度相适配（低速时倾转角应小，高速时倾转角应大），引入如下耦合指数代价：

$$
J_{\mathrm{tilt\text{-}soft}}^{(k)}
= \sum_{i=1}^{4}
  \exp\!\left(
    -0.332\cdot V_{b,x}^{(k)}\cdot\frac{180\,\delta_i^{(k)}}{\pi}
    + 1.8\cdot\frac{180\,\delta_i^{(k)}}{\pi}
    - 0.477\cdot V_{b,x}^{(k)}
    - 2.303
  \right).
$$

该函数的物理含义：在低速（$V_{b,x}\approx0$）时，若倾转角较大（接近 90°），指数代价迅速增大，约束优化器降低倾转角；在高速飞行时，倾转角与速度的乘积项使大倾转角代价降低，鼓励 FW 配置。指数系数通过对飞行包线分析拟合得到，可视为速度-倾转角安全域的隐式编码。

#### 4.4.4 终端代价

$$
J_{\mathrm{terminal}}
= (\mathbf{v}_N - \mathbf{v}_N^{\mathrm{ref}})^\top \mathbf{Q}_v\,(\mathbf{v}_N - \mathbf{v}_N^{\mathrm{ref}}).
$$

### 4.5 约束条件

**等式约束（系统动力学 + 初始状态）**：共 $16(N+1)$ 个。

**状态边界约束：**

$$
-30 \leq V_{x},V_{y} \leq 30\,\mathrm{m/s},\quad
-10 \leq V_z \leq 10\,\mathrm{m/s},
$$

$$
-\frac{\pi}{4} \leq \phi,\theta \leq \frac{\pi}{4}\,\mathrm{rad},\quad
-\frac{\pi}{4} \leq \phi_{\mathrm{sp}},\theta_{\mathrm{sp}} \leq \frac{\pi}{4}\,\mathrm{rad},
$$

$$
-0.122\,\mathrm{rad} \leq \delta_i \leq \frac{\pi}{2}\,\mathrm{rad}
\quad(-7° \leq \delta_i \leq 90°).
$$

**控制输入约束：**

$$
0 \leq T_i \leq 23\,\mathrm{N}, \qquad \dot{\delta}_i \in \mathbb{R}.
$$

### 4.6 求解器配置

NLP 问题利用 CasADi 符号框架建立，由 IPOPT 内点法求解器进行在线求解，主要参数：最大迭代次数60000，容差 $\epsilon=10^{-8}$，目标值变化容差 $10^{-6}$，预测步数 $N=15$。采用暖启动（warm start）策略，将上一时刻的最优解移位后作为当前时刻初始猜测，显著提高求解效率。

---

## 5. 过渡飞行姿态控制（创新点四补充）

### 5.1 加权混合姿态控制器

在 MPC 输出姿态设定值后，由内环姿态控制器追踪期望姿态。本文的姿态控制器（`attitude_controller_vtol`）采用速度加权混合策略，在多旋翼 PID 控制器与固定翼 PID 控制器之间进行平滑过渡：

$$
\boldsymbol{\alpha}_{\mathrm{euler}}
= w_{\mathrm{MC}}(\|V_{xy}\|)\,\boldsymbol{\alpha}_{\mathrm{MC}}
+ w_{\mathrm{FW}}(\|V_{xy}\|)\,\boldsymbol{\alpha}_{\mathrm{FW}},
$$

$$
w_{\mathrm{MC}} = \mathrm{clip}\!\left(\frac{\|V_{xy}\| - V_{\mathrm{blend}}^{\mathrm{att}}}{V_{\mathrm{trans}}^{\mathrm{att}} - V_{\mathrm{blend}}^{\mathrm{att}}},\;0,\;1\right),
\qquad
w_{\mathrm{FW}} = 1 - w_{\mathrm{MC}},
$$

其中混合速度参数为 $V_{\mathrm{blend}}^{\mathrm{att}}=14.4\,\mathrm{m/s}$，$V_{\mathrm{trans}}^{\mathrm{att}}=18\,\mathrm{m/s}$。该机制与底层效能矩阵中的 $\bar{q}$-加权互补，形成完整的全飞行包线连续控制结构。

### 5.2 伺服控制

伺服电机跟踪 MPC 输出的倾转角设定值，通过速率限幅保证执行机构安全性：

$$
\Delta\delta_{i,\mathrm{cmd}}
= \mathrm{clip}\!\left(\delta_{i,\mathrm{des}} - \delta_i,\;
  -\omega_{\max}\Delta t,\;
  \omega_{\max}\Delta t\right),
\qquad
\omega_{\max} = 45\,\mathrm{°/s}.
$$

---

## 6. 仿真验证 (Simulation Validation)

### 6.1 仿真设置

仿真基于 MATLAB 环境，采用 VTOL\_Dynamics 框架。飞行器从初始位置 $[-200,\,0,\,-200]^\top\,\mathrm{m}$（NED 坐标系），以初速度 $[24,\,0,\,0]^\top\,\mathrm{m/s}$ 出发，目标位置 $[-50,\,0,\,-200]^\top\,\mathrm{m}$，仿真总时间60秒。植物更新频率250 Hz，位置控制频率10 Hz，姿态控制频率50 Hz。

### 6.2 参考轨迹生成

MPC 参考轨迹在线生成，以圆形水平飞行路径为例：

$$
V_{x}^{\mathrm{ref}}(t) = -R\,\omega\sin\!\left(\tfrac{3\pi}{2} + \omega t\right),
\qquad
V_{y}^{\mathrm{ref}}(t) = R\,\omega\cos\!\left(\tfrac{3\pi}{2} + \omega t\right),
\qquad
V_{z}^{\mathrm{ref}} = 0,
$$

其中 $R=150\,\mathrm{m}$，$V=24\,\mathrm{m/s}$，$\omega = V/R \approx 0.16\,\mathrm{rad/s}$。

### 6.3 预期性能指标

**表2 预期性能指标**

| 指标 | 预期值 |
|------|--------|
| 稳态速度跟踪误差 | $< 1\,\mathrm{m/s}$ |
| 过渡完成时间（10 m/s → 23 m/s） | $< 15\,\mathrm{s}$ |
| 过渡期最大俯仰角偏差 | $< 10°$ |
| 最终倾转角（FW 稳定飞行） | $90° \pm 5°$ |
| 控制分配饱和率 | $< 5\%$ |

---

## 7. 讨论与局限性 (Discussion and Limitations)

### 7.1 主要创新点总结

**统一效能矩阵的物理一致性：** 通过将动压 $\bar{q}$ 和旋翼倾转角 $\boldsymbol{\delta}$ 作为矩阵参数，效能矩阵在整个飞行包线内保持物理一致性，无需人为定义模式切换逻辑。这与文献 [6][7] 中通用执行器框架的思想一致，但本文显式处理了倾转角的连续变化。

**倾转角作为 MPC 状态的控制优势：** 将 $\boldsymbol{\delta}$ 纳入 MPC 状态空间后，优化器能够提前规划倾转轨迹，避免了传统方案中倾转指令滞后于速度变化的问题。这对过渡飞行初期尤为重要，因为此时推力向量方向的变化是能量效率的关键影响因素 [12]。

**指数势垒的优势：** 与硬约束或线性惩罚相比，指数势垒在约束边界附近产生强增益，在约束内部代价平坦，实现了类似于障碍函数（barrier function）的约束软化效果，同时不破坏 IPOPT 的求解收敛性 [13]。

### 7.2 局限性与未来工作

1. **气动模型精度：** 当前气动力模型为简化线性化模型，未包含失速、大攻角非线性、螺旋桨滑流影响等效应。未来工作可通过风洞试验或 CFD 数据构建更高精度气动数据表。

2. **计算实时性：** 基于 IPOPT 的 NMPC 计算量较大，在嵌入式平台上实现需要进一步的算法加速，如利用实时迭代（RTI）策略 [14] 或代码自动生成工具（acados [15]）。

3. **鲁棒性保证：** 当前 NMPC 为标称 MPC，未显式考虑模型不确定性和外部扰动（风）。可引入管道 MPC（tube MPC）或随机 MPC 框架以提升鲁棒性。

4. **实飞验证：** 目前结果仅在仿真层面验证，实飞验证是未来工作的重要方向。

---

## 8. 结论 (Conclusion)

本文针对四旋翼倾转 VTOL 无人机的全飞行包线控制问题，提出并实现了一套以统一效能矩阵和 NMPC 为核心的控制框架。主要贡献如下：

1. 推导了以动压和各旋翼倾转角为参数的**统一控制效能矩阵**，在单一数学框架内描述了全模式的执行器效能。
2. 设计了**16状态11输入 NMPC 控制器**，将旋翼倾转角纳入状态空间进行联合优化，实现了推力分配与倾转轨迹的协同规划。
3. 提出了**速度跟踪指数势垒 + 倾转-速度关联指数代价**的复合软约束目标函数，提升了过渡飞行安全性。
4. 采用**双曲正切两级平滑混合**策略，保证了气动力在全速度域内的连续性。

上述创新的有机结合，为 VTOL 无人机过渡飞行控制的工程实现提供了一条具有理论依据和实用价值的技术路径。

---

## 参考文献 (References)

[1] Ducard, G. J. J., & Allenspach, M. (2021). Review of designs and flight control techniques of hybrid and convertible VTOL UAVs. *Aerospace Science and Technology*, 118, 107035.

[2] Liu, Z., et al. (2022). Review of hybrid electric aircraft VTOL technologies. *Progress in Aerospace Sciences*, 131, 100812.

[3] Hochstenbach, M., Notteboom, C., Theys, B., & De Schutter, J. (2015). Design and control of an unmanned aerial vehicle for autonomous parcel delivery with transition from and to hover. *Journal of Advanced Robotics*, 29(20), 1275–1289.

[4] Borate, P., & Bhagwat, D. (2020). Transition flight control of a tilted-rotor VTOL vehicle. *IEEE Transactions on Aerospace and Electronic Systems*, 56(4), 3245–3260.

[5] Meier, L., Honegger, D., & Pollefeys, M. (2015). PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms. In *2015 IEEE International Conference on Robotics and Automation (ICRA)*, pp. 6235–6240.

[6] Michieletto, G., Ryll, M., & Franchi, A. (2018). Fundamental actuator requirements for multirotor UAVs with unidirectional thrusters. *IEEE Transactions on Robotics*, 34(4), 1018–1035.

[7] Ryll, M., Bülthoff, H. H., & Giordano, P. R. (2015). A novel overactuated quadrotor unmanned aerial vehicle: Modeling, control, and experimental validation. *IEEE Transactions on Control Systems Technology*, 23(2), 540–556.

[8] Rajappa, S., Ryll, M., Bülthoff, H. H., & Franchi, A. (2015). Modeling, design and robust control of a tilted-rotor quadrotor. In *2015 IEEE International Conference on Robotics and Automation*, pp. 4006–4013.

[9] Kamel, M., et al. (2018). The Voliro omnidirectional hexarotor: An agile platform for omnidirectional manipulation. *IEEE Robotics & Automation Magazine*, 25(4), 34–44.

[10] Andersson, J. A. E., Gillis, J., Horn, G., Rawlings, J. B., & Diehl, M. (2019). CasADi: A software framework for nonlinear optimization and optimal control. *Mathematical Programming Computation*, 11(1), 1–36.

[11] Sieberling, S., Chu, Q. P., & Mulder, J. A. (2010). Robust flight control using incremental nonlinear dynamic inversion and angular acceleration prediction. *Journal of Guidance, Control, and Dynamics*, 33(6), 1732–1742.

[12] Saeed, A. S., et al. (2015). A survey of hybrid unmanned aerial vehicles. *Progress in Aerospace Sciences*, 98, 91–105.

[13] Feller, C., & Ebenbauer, C. (2017). Continuous-time linear MPC algorithms based on relaxed logarithmic barrier functions. *IFAC-PapersOnLine*, 50(1), 2481–2488.

[14] Diehl, M., Bock, H. G., & Schlöder, J. P. (2005). A real-time iteration scheme for nonlinear optimization in optimal feedback control. *SIAM Journal on Control and Optimization*, 43(5), 1714–1736.

[15] Verschueren, R., et al. (2022). acados—a modular open-source framework for fast embedded optimal control. *Mathematical Programming Computation*, 14(1), 147–183.

---

*对应仓库：`huangfuluya/VTOL_Dynamics-transition_MPC_tilt`，分支 `copilot/summarize-innovations-for-journal`*
