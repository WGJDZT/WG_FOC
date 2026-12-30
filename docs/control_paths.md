# WG_FOC 控制路径、全链路流程图与状态机详解

> 返回主介绍：[README.md](../README.md)

`WG_FOC` 将控制算法解耦为 **“编译期外环路径 × 运行/编译期内环路径 × 工作模式”** 的正交组合架构：
- **外环控制路径**（运行在中环 `1 ~ 4 kHz`）：由 `FOC_CTRL_PATH` 在编译期三选一，分别对应独立源文件，彼此零代码耦合、零未用 Flash/RAM；
- **内环执行路径**（运行在快环 `16 ~ 40 kHz`）：由 `FOC_ENABLE_CURRENT_LOOP` 或运行期开关在 **高带宽 d/q 电流 PI 闭环** 与 **无电流环 PMSM 稳态模型** 之间自由选择；
- **公共后处理与前馈链路**：2 级机械谐振陷波、再生限流、IPMSM MTPA、温升软降额、摩擦/齿槽前馈、6 次谐波 Quasi-PR 与死区补偿对**全部控制路径透明复用**。

---

## 目录

- [1. 编译期控制路径架构与选型总览](#1-编译期控制路径架构与选型总览)
- [2. 外环路径 1：CASCADE_PID（纯 PID 串级，默认）](#2-外环路径-1cascade_pid纯-pid-串级默认)
- [3. 外环路径 2：HYBRID_LQR（全状态反馈 LQI + DARE 自整定）](#3-外环路径-2hybrid_lqr全状态反馈-lqi--dare-自整定)
- [4. 外环路径 3：ADRC（位置 PID + 速度一阶 LADRC 自抗扰）](#4-外环路径-3adrc位置-pid--速度一阶-ladrc-自抗扰)
- [5. 公共特殊模式与中环四级后处理链路](#5-公共特殊模式与中环四级后处理链路)
- [6. 内环双路径：高带宽电流闭环 vs 无电流环电机稳态模型](#6-内环双路径高带宽电流闭环-vs-无电流环电机稳态模型)
- [7. FOC 全链路控制与非线性补偿流程图](#7-foc-全链路控制与非线性补偿流程图)
- [8. 电机运行状态机（含飞车无冲击启动）](#8-电机运行状态机含飞车无冲击启动)

---

## 1. 编译期控制路径架构与选型总览

顶层总控 [`core/controller.c`](../core/controller.c) 仅依赖 [`control/ctrl_path.h`](../control/ctrl_path.h) 声明的纯 C 函数契约，编译期通过 `CMake` 选项 `-DFOC_CTRL_PATH=...` 或 [`foc_config.h`](../foc_config.h) 宏决定实际参与链接的 `.c` 文件：

```mermaid
flowchart LR
    CTRL["core/controller.c<br/>总控调度（中环 / 快环）"] --> IF["control/ctrl_path.h<br/>统一纯 C 契约（零虚函数开销）"]
    IF -->|"FOC_CTRL_PATH=1 (默认)"| P1["path_cascade_pid.c<br/>pid.c + current_loop.c"]
    IF -->|"FOC_CTRL_PATH=2"| P2["path_hybrid_lqr.c<br/>lqr.c + current_loop.c"]
    IF -->|"FOC_CTRL_PATH=3"| P3["path_adrc.c<br/>adrc.c + pid.c + current_loop.c"]
    P1 -->|"中环输出 Iq_ref"| POST["中环公共后处理<br/>2 级陷波 → 再生限流 → MTPA → 温升降额"]
    P2 -->|"中环输出 Iq_ref"| POST
    P3 -->|"中环输出 Iq_ref"| POST
    POST -->|"快环叠加摩擦/齿槽前馈"| IN{"内环路径选择"}
    IN -->|"FOC_ENABLE_CURRENT_LOOP=1"| CL["d/q 电流 PI 闭环<br/>+ 解耦 + 6 次谐波 PR + 可选弱磁"]
    IN -->|"FOC_ENABLE_CURRENT_LOOP=0<br/>或 use_voltage_model=true"| MM["PMSM 稳态电压模型<br/>core/motor_model.c"]
```

| 维度 | `CASCADE_PID`（路径 1，默认） | `HYBRID_LQR`（路径 2） | `ADRC`（路径 3） |
| :--- | :--- | :--- | :--- |
| **编译开关** | `-DFOC_CTRL_PATH=CASCADE_PID` (`1`) | `-DFOC_CTRL_PATH=HYBRID_LQR` (`2`) | `-DFOC_CTRL_PATH=ADRC` (`3`) |
| **链接源码** | [`path_cascade_pid.c`](../control/path_cascade_pid.c) + [`pid.c`](../control/pid.c) | [`path_hybrid_lqr.c`](../control/path_hybrid_lqr.c) + [`lqr.c`](../control/lqr.c) | [`path_adrc.c`](../control/path_adrc.c) + [`adrc.c`](../control/adrc.c) + [`pid.c`](../control/pid.c) |
| **速度环算法** | 离散速度 PI（条件抗饱和） | 二态全状态反馈速度 LQI | 一阶 LADRC + 二阶扩张观测器 LESO |
| **位置环算法** | 多圈位置 PI → 串级速度 PI（含轨迹速度前馈） | 三态全状态反馈位置 LQI（直出 $I_q$，含速度+加速度前馈） | 多圈位置 PI → 串级速度 LADRC（含轨迹速度前馈） |
| **结构体 RAM** | `foc_ctrl_path_t` = **268 B** | `foc_ctrl_path_t` = **232 B** | `foc_ctrl_path_t` = **252 B** |
| **推荐场景** | 通用伺服、云台、入门与基准验证 | 机械臂关节、精密转台、高速点位定位 | 变惯量机械爪、卷绕机、强外部冲击现场 |

---

## 2. 外环路径 1：`CASCADE_PID`（纯 PID 串级，默认）

**实现文件**：[`control/path_cascade_pid.h`](../control/path_cascade_pid.h)、[`control/path_cascade_pid.c`](../control/path_cascade_pid.c)、[`control/pid.c`](../control/pid.c)

### 2.1 信号流与控制框图

```mermaid
flowchart LR
    subgraph POS_MODE["位置模式 (FOC_MODE_POSITION)"]
        PREF["多圈目标位置 pos_ref"] --> TRAJ["T 型 / 7 段 S 型轨迹规划<br/>core/traj"]
        TRAJ -->|"pos_traj"| PDIFF(("−"))
        PFBK["多圈位置反馈 pos_fbk"] --> PDIFF
        PDIFF -->|"有界误差 e_θ"| PPID["位置 PI 控制器<br/>pid_pos (±speed_max)"]
        TRAJ -->|"vel_traj × vel_ff_gain"| VFF(("＋"))
        PPID --> VFF
    end

    subgraph SPD_MODE["速度模式 (FOC_MODE_SPEED)"]
        SREF["目标角速度 speed_ref"] --> RAMP["速度斜坡限幅<br/>speed_ramp"]
    end

    VFF -->|"speed_cmd"| SDIFF(("−"))
    RAMP -->|"ramped_ref"| SDIFF
    SFBK["机械角速度 speed_fbk"] --> LPF["一阶低通滤波<br/>speed_lpf (默认 100 Hz)"]
    LPF -->|"filt_fbk"| SDIFF
    SDIFF --> SPID["速度 PI 控制器<br/>pid_speed (±i_max)"]
    SPID -->|"Iq_ref"| OUT["中环后处理 → 内环"]
```

### 2.2 核心算法与工程细节
- **无溢出多圈误差计算**：先调用 `foc_pos_diff_rad(active_ref, pos_fbk, FOC_POS_ERR_CLAMP)` 计算有界相对误差 $e_\theta \in [-100, +100]\,\text{rad}$，再送入 `pid_pos`，在 IQ20 定点下连续旋转数百万圈亦无溢出。
- **轨迹速度前馈**：开启 `traj.enabled` 后，[`core/traj.c`](../core/traj.c) 输出平滑位置与速度 $(\theta_{\text{traj}}, \omega_{\text{traj}})$，位置环输出叠加速度前馈（默认 $k_{\text{vff}} = 1.0$）：
  $$\omega_{\text{cmd}} = \text{sat}_{\pm\omega_{\max}}\!\left(K_{p,\theta}\,e_\theta + K_{i,\theta}\!\int e_\theta\,dt + k_{\text{vff}}\,\omega_{\text{traj}}\right)$$
- **条件抗积分饱和（Conditional Clamping）**：[`control/pid.c`](../control/pid.c) 在输出触及 $\pm I_{\max}$ 且误差同向推高饱和时冻结积分器，误差反向时立即退饱和。
- **无扰切模式**：运行中切换模式时，`foc_ctrl_path_reset_outer()` 自动用当前位置 `cur_pos` 与转速 `cur_speed` 对齐 `speed_ramp`、`speed_lpf` 与 `traj`，杜绝阶跃冲击。

### 2.3 默认参数与整定建议

| 组件 | 成员 | 默认值 | 通用调参 / KPCD 映射 |
| :--- | :--- | :--- | :--- |
| 位置环 `pid_pos` | `kp`, `ki`, 限幅 | `15.0 (rad/s)/rad`, `0.0`, `±speed_max` | `foc_ctrl_path_set_pos_gains(kp, ki)` ↔ KPCD `pid_pos` |
| 速度环 `pid_speed` | `kp`, `ki`, 限幅 | `0.15 A/(rad/s)`, `2.0 A/rad`, `±i_max` | `foc_ctrl_path_set_speed_gains(kp, ki)` ↔ KPCD `pid_speed` |
| 速度滤波 / 前馈 | `speed_lpf`, `vel_ff_gain` | 截止 `100 Hz` (`dt=1 ms`), 前馈 `1.0` | 直接访问 `path->speed_lpf` / `path->vel_ff_gain` |
| 内环 `current_loop` | `pid_id`, `pid_iq` | 按 `500 Hz` 带宽极零点自整定 | `foc_ctrl_path_set_current_gains()` ↔ KPCD `pid_i_sq` |

- **整定顺序**：① 辨识 $R_s/L_d/L_q$ → 极零点自整定电流环（带宽取载波频率的 `1/20 ~ 1/10`，如 20 kHz 下取 `500 ~ 1000 Hz`）；② 调速度环 `Kp` 至轻微超调后退 20%，再加 `Ki` 消静差；③ 调位置环 `Kp`（一般保持 `Ki = 0` 靠速度环积分消静差，高静刚度定位时再小幅加 `Ki`）。

---

## 3. 外环路径 2：`HYBRID_LQR`（全状态反馈 LQI + DARE 自整定）

**实现文件**：[`control/path_hybrid_lqr.h`](../control/path_hybrid_lqr.h)、[`control/path_hybrid_lqr.c`](../control/path_hybrid_lqr.c)、[`control/lqr.h`](../control/lqr.h)、[`control/lqr.c`](../control/lqr.c)

`HYBRID_LQR` 打破了传统“位置环→速度环”两级串联的相位滞后瓶颈：**外环直接采用全状态反馈线性二次积分调节器（LQI），一步输出最优转矩电流指令 $I_{q,\text{ref}}$ 给内环 FOC 电流环**，同时内置离线双精度离散代数黎卡提方程（DARE）求解器，可直接衔接 [`calib_inertia.c`](../calibration/calib_inertia.c) 辨识出的机械转动惯量 $J$ 与阻尼 $B$ 实现理论最优自整定。

### 3.1 信号流与控制框图

```mermaid
flowchart LR
    subgraph LQR_POS["位置模式：三态全状态反馈 LQI (直接输出 Iq_ref，无串级滞后)"]
        PREF["多圈目标 pos_ref"] --> TRAJ["T 型 / 7 段 S 型轨迹<br/>输出 pos / vel / accel"]
        TRAJ -->|"pos_traj"| E_P["有界位置误差 e_θ"]
        PFBK["pos_fbk"] --> E_P
        E_P --> KP["K_pos × e_θ<br/>(大阶跃限幅 ≤ K_vel·ω_max)"]
        E_P --> IZ{"积分分离窗<br/>|e_θ| ≤ int_zone"}
        IZ --> KI["K_int × ∫e_θ dt<br/>(条件抗饱和)"]
        TRAJ -->|"vel_traj"| E_V(("−"))
        LPF["speed_lpf (120 Hz)"] -->|"ω_fbk"| E_V
        E_V --> KV["K_vel × (ω_ref − ω_fbk)"]
        TRAJ -->|"acc_traj"| KA["加速度前馈<br/>K_acc_ff = J / Kt"]
        KP --> SUM(("＋"))
        KI --> SUM
        KV --> SUM
        KA --> SUM
        SUM --> CLAMP["±i_max 限幅 → Iq_ref"]
    end

    subgraph LQR_SPD["速度模式：二态速度 LQI"]
        SREF["speed_ref → speed_ramp"] --> SV(("−"))
        LPF2["speed_lpf (120 Hz)"] --> SV
        SV -->|"e_ω"| LQS["Iq_ref = K_vel·e_ω + K_int·∫e_ω dt"]
    end
```

### 3.2 物理建模、精确离散化与 DARE 离线自整定
1. **机械轴动力学模型**（`foc_lqr_plant_t`）：
   $$J\,\frac{d\omega}{dt} + B\,\omega = K_t\,i_q, \qquad K_t = \frac{3}{2}\,N_p\,\psi_f$$
2. **精确零阶保持（ZOH）离散化**：在采样周期 $T_s$ 下，[`control/lqr.c`](../control/lqr.c) 解析计算阻尼惯量比 $a = B/J$ 的积分核 $(\phi, \psi_1, \psi_2, \psi_3)$（$a T_s \le 10^{-4}$ 时自动切换三阶泰勒展开避免除零），构造三态位置 LQI $x = [\,e_\theta,\; e_\omega,\; \int e_\theta\,dt\,]^T$ 与二态速度 LQI $x = [\,e_\omega,\; \int e_\omega\,dt\,]^T$。
3. **离线双精度 DARE 求解器**：调用 `foc_path_lqr_design_pos()` / `foc_path_lqr_design_speed()`（仅在初始化/调参时运行，绝不进入中断），以 `double` 精度迭代求解：
   $$K_k = (R + B^T P_k B)^{-1} B^T P_k A, \qquad P_{k+1} = Q + A^T P_k A - A^T P_k B K_k$$
   收敛后自动写入 $K_{\text{pos}}, K_{\text{vel}}, K_{\text{int}}$，并同步生成物理加速度前馈增益 $K_{\text{acc,ff}} = J / K_t$。
4. **在线运行控制律（中环零浮点）**：
   $$I_{q,\text{ref}} = \text{sat}_{\pm I_{\max}}\!\Big(\text{sat}_{\pm K_{\text{vel}}\omega_{\max}}(K_{\text{pos}} e_\theta) + K_{\text{vel}}(\omega_{\text{ref}} - \omega_{\text{fbk}}) + I_{\text{int}} + K_{\text{acc,ff}}\,\alpha_{\text{ref}} + I_{q,\text{ff}}\Big)$$
   大阶跃隐式限速将位置比例项钳位在 $\pm K_{\text{vel}}\omega_{\max}$ 内；积分分离窗 `int_zone` 既消除大阶跃超调又保证到位后零静差。

### 3.3 默认参数与自整定闭环

| 模式 / 接口 | 默认初始增益 | KPCD / 通用接口映射 | 离线最优自整定接口 |
| :--- | :--- | :--- | :--- |
| 速度 LQI (`speed_lqr`) | `K_vel=0.18`, `K_int=2.5` | `set_speed_gains(kp, ki)` → `K_vel`, `K_int` | `foc_path_lqr_design_speed(&path, &plant, &w, dt)` |
| 位置 LQI (`pos_lqr`) | `K_pos=4.0`, `K_vel=0.22`, `K_int=1.5` | `set_pos_gains(kp, ki)` → `K_pos`, `K_int`（保护 `K_vel` 不被覆写） | `foc_path_lqr_design_pos(&path, &plant, &w, dt)` |

- **推荐流程**：运行 [`calib_inertia.c`](../calibration/calib_inertia.c) 辨识 $J, B$ → 固定 $R = 1.0$，调节 $Q_{\text{pos}} / Q_{\text{vel}} / Q_{\text{int}}$ 权重 → 调用 `foc_path_lqr_design_pos()` 一步生成无超调最优增益与加速度前馈。

---

## 4. 外环路径 3：`ADRC`（位置 PID + 速度一阶 LADRC 自抗扰）

**实现文件**：[`control/path_adrc.h`](../control/path_adrc.h)、[`control/path_adrc.c`](../control/path_adrc.c)、[`control/adrc.h`](../control/adrc.h)、[`control/adrc.c`](../control/adrc.c)

`ADRC` 路径采用带宽参数化 **一阶线性自抗扰速度控制器（LADRC）** 替换传统速度 PI 环：**不依赖精确惯量与摩擦模型，而是将未建模动态与外部负载突变打包为“总扰动” $f$，由二阶线性扩张状态观测器（LESO）实时估计并在控制律中前馈抵消**。

### 4.1 信号流与控制框图

```mermaid
flowchart LR
    subgraph ADRC_POS["位置外环 (FOC_MODE_POSITION)"]
        PREF["pos_ref → 轨迹 traj"] --> PDIFF(("−"))
        PFBK["pos_fbk"] --> PDIFF
        PDIFF --> PPID["位置 PI (pid_pos)<br/>+ 轨迹速度前馈"]
    end

    subgraph ADRC_SPD["速度一阶 LADRC (control/adrc.c)"]
        SREF["speed_ref → speed_ramp"] --> SEL["ω_ref"]
        PPID --> SEL
        SEL --> U0["比例误差反馈<br/>u0 = ωc · (ω_ref − z1)"]
        U0 --> SUB(("−"))
        LESO["二阶线性扩张状态观测器 (LESO)<br/>β1 = 2ωo, β2 = ωo²<br/>输出估计转速 z1 与总扰动 z2"] -->|"z1"| U0
        LESO -->|"扰动前馈 z2 (限幅 ±b0·I_max)"| SUB
        SUB --> DIV["÷ b0 (控制增益)"]
        DIV --> CLAMP["±i_max 限幅 → Iq_ref"]
        CLAMP -->|"last_out (u)"| LESO
        LPF["speed_lpf (100 Hz)"] -->|"ω_fbk (y)"| LESO
    end

    CLAMP --> OUT["中环后处理 → 内环"]
```

### 4.2 扩张状态方程与 IQ20 工程加固
1. **扩张状态模型**：将外负载转矩 $T_L$、摩擦、齿槽脉动及惯量摄动 $\Delta J$ 统归为总扰动 $f$：
   $$\dot{\omega} = b_0\,i_q + f, \qquad \dot{f} = h, \qquad b_0 \approx \frac{K_t}{J}$$
2. **二阶 LESO 观测器**（观测器极点配置于 $-\omega_o$，$\beta_1 = 2\omega_o,\; \beta_2 = \omega_o^2$）：
   $$\begin{cases}
   e = z_1 - \omega_{\text{fbk}} \\
   z_1[k+1] = z_1[k] + \big(z_2[k] + b_0\,u[k]\big)\,T_s - 2\,\omega_o T_s\,e \\
   z_2[k+1] = \text{sat}_{\pm b_0 I_{\max}}\!\Big(z_2[k] - \omega_o^2 T_s\,e\Big)
   \end{cases}$$
3. **总扰动主动抵消控制律**：
   $$I_{q,\text{ref}} = \text{sat}_{\pm I_{\max}}\!\left(\frac{\omega_c\,(\omega_{\text{ref}} - z_1) - z_2}{b_0}\right)$$
4. **IQ20 定点加固**：
   - **毫秒量纲缩放**：内部统一将 $b_0$ 与 $z_2$ 缩放到 `rad/(s·ms)`（`b0_ms = b0 * 1e-3`），避免角加速度 $10^4\,\text{rad/s}^2$ 超过 IQ20 上限 `2048`；
   - **离散稳定性护栏**：限制 $\lambda = \omega_o T_s \le 0.25$（`ADRC_MAX_LAMBDA`），防止过高 `wo_hz` 导致离散欧拉发散；
   - **扰动抗饱和**：钳位 $|z_{2,\text{ms}}| \le b_{0,\text{ms}} I_{\max}$，杜绝堵转期间扰动估计漂移。

### 4.3 默认参数与三步调参

| 参数 | 物理含义 | 默认值 | 调参接口 / KPCD 映射 |
| :--- | :--- | :--- | :--- |
| `wc_hz` | 速度闭环控制器带宽 $f_c$（Hz） | `20.0 Hz` | `set_speed_gains(kp, ki)` 的 **`kp`** ↔ `wc_hz` |
| `wo_hz` | LESO 观测器带宽 $f_o$（Hz，典型 $2 \sim 4 f_c$） | `35.0 Hz` | `set_speed_gains(kp, ki)` 的 **`ki`** ↔ `wo_hz` |
| `b0_ms` | 缩放控制增益 $K_t / (1000 J)$ | `1.0 rad/(s·ms·A)` | `foc_path_adrc_set_speed_params()` 单独精调 |
| `pid_pos` | 位置外环 PI 增益 | `Kp=15.0, Ki=0.0` | `foc_ctrl_path_set_pos_gains(kp, ki)` |

- **三步极简调参**：① 估算 $b_{0,\text{ms}} \approx K_t / (1000 J)$（未知惯量时从偏大值开始，偏大更稳）；② 设 `wo_hz ≈ 2 ~ 3 × wc_hz`；③ 同步抬高 `wc_hz` 与 `wo_hz` 直至在测速噪声可接受范围内达到目标抗扰刚度。

---

## 5. 公共特殊模式与中环四级后处理链路

无论编译选中哪条外环控制路径，[`core/controller.c`](../core/controller.c) 在中环都提供一致的多模式调度与四级安全/效率管道：

1. **MIT 阻抗模式（`FOC_MODE_IMPEDANCE`）与 CAN MIT 直连**：
   $$I_{q,\text{ref}} = I_{q,\text{ff}} + K_p\,e_\theta + K_d\,(\omega_{\text{ref}} - \omega_{\text{filt}})$$
   通过 [`comm/can_mit.c`](../comm/can_mit.c) 的 `foc_can_mit_handle_motor()` 一站式对接机器人关节标准 8 字节 CAN MIT 帧。
2. **直接力矩/电流模式（`FOC_MODE_TORQUE_IQ`）**：跳过外环与陷波器直通内环，实现最高力矩带宽。
3. **中环四级后处理管道**（顺序执行于 `medium_run_outer_loop()`）：
   - **① 2 级机械谐振陷波器（`FOC_ENABLE_NOTCH`）**：Direct Form II 转置二阶陷波滤波（定点零浮点），切除谐波减速器/同步带共振峰；
   - **② 再生制动母线过压限流（`FOC_ENABLE_REGEN_LIMIT`）**：当 $V_{\text{bus}} > V_{\text{regen,start}}$ 且发电制动（$I_q \cdot \omega_m < 0$）时线性衰减制动力矩；
   - **③ IPMSM 最大转矩电流比（`FOC_ENABLE_MTPA`）**：当 $L_q > L_d$ 时解析计算最优负向 $I_d^*$ 并执行电流圆限幅，表贴式（$L_q \le L_d$）零开销旁路：
     $$k = \frac{L_q - L_d}{\psi_f}, \qquad I_d^* = -\frac{2 k I_q^2}{1 + \sqrt{1 + (2 k I_q)^2}}$$
   - **④ 功率管 / 绕组温升软降额（`FOC_ENABLE_THERMAL_DERATING`）**：逼近过温阈值前线性收窄合成电流圆上限 $I_{\max,\text{eff}}$。

---

## 6. 内环双路径：高带宽电流闭环 vs 无电流环电机稳态模型

快环（`16 ~ 40 kHz`）在叠加完静/动摩擦前馈与 256 点齿槽转矩前馈后，支持两条完全兼容的内环执行路径：

```mermaid
flowchart LR
    IQ_IN["(Id_ref, Iq_ref)<br/>外环 + 摩擦/齿槽前馈"] --> SW{"内环路径选择<br/>FOC_ENABLE_CURRENT_LOOP<br/>& use_voltage_model"}

    subgraph INNER_CL["内环路径 A：高带宽 d/q 电流 PI 闭环 (control/current_loop.c)"]
        SW -->|"电流闭环 (默认)"| DEC["交叉耦合 + 反电势前馈解耦<br/>ud_ff = −ωe·Lq·iq<br/>uq_ff = ωe·(Ld·id + ψf)"]
        DEC --> PI_DQ["d 轴优先动态电压圆限幅 PI<br/>先算 ud → vq_lim = √(Vlim²−ud²)"]
        PI_DQ --> HPR["可选 6 次谐波 Quasi-PR / SOGI<br/>control/harmonic_pr.c"]
        PI_DQ -. "矢量逼近电压圆阈值" .-> FW["可选电压裕度弱磁<br/>FOC_ENABLE_FIELD_WEAKENING"]
        FW -. "负向 fw_id_out" .-> PI_DQ
    end

    subgraph INNER_MM["内环路径 B：无电流环稳态模型电压型 FOC (core/motor_model.c)"]
        SW -->|"FOC_ENABLE_CURRENT_LOOP=0<br/>或运行期热切电压模型"| MM_CALC["解析前馈计算<br/>Ud = Rs·Id − ωe·Lq·Iq<br/>Uq = Rs·Iq + ωe·Ld·Id + ωe·ψf"]
        MM_CALC --> MM_LIM["母线电压圆限幅 (V_bus/√3)"]
        MM_LIM -. "无电流采样时反解遥测" .-> MM_EST["foc_motor_model_est_idq()"]
    end

    HPR -->|"Ud, Uq"| IPARK["反 Park → SVPWM → 死区补偿"]
    MM_LIM -->|"Ud, Uq"| IPARK
```

### 6.1 内环路径 A：d/q 电流 PI 闭环（[`control/current_loop.c`](../control/current_loop.c) + [`control/harmonic_pr.c`](../control/harmonic_pr.c)）
- **极零点对消自整定**：$K_{p,d} = L_d \omega_c,\; K_{p,q} = L_q \omega_c,\; K_{i,d} = K_{i,q} = R_s \omega_c$，自动衔接 $R_s(T)$ 铜阻温补。
- **d 轴优先动态电压圆限幅**：先在 $[-V_{\lim}, +V_{\lim}]$ 内算 $u_d$，动态收窄 $V_{q,\lim} = \sqrt{(V_{\lim}-|u_d|)(V_{\lim}+|u_d|)}$ 送入 `pid_iq` 抗饱和。
- **可选电压裕度弱磁（`FOC_ENABLE_FIELD_WEAKENING=1`）**：电压幅值逼近 `fw_v_ratio * V_lim`（默认 `0.95`）时积分注入负向去磁电流 $i_{d,\text{fw}}$。
- **可选 6 次谐波 Quasi-PR（`FOC_ENABLE_HARMONIC_PR=1`）**：无除法 SOGI 实时跟踪 $6|\omega_e|$，抑制死区与 5/7 次空间谐波引发的 6 次转矩脉动。
- **飞车反电势预加载**：`foc_current_loop_preload_bemf()` 在高速飞车切环首拍预置反电势电压，实现零冲击接管。

### 6.2 内环路径 B：无电流环稳态电压模型（[`core/motor_model.c`](../core/motor_model.c)）
基于 PMSM 稳态电磁方程（全链路 IQ20 零浮点、自动衔接 $R_s(T)$ 温补与温升软降额 $I_{\max,\text{eff}}$）：

$$U_d = R_s I_d - \omega_e L_q I_q, \qquad U_q = R_s I_q + \omega_e L_d I_d + \omega_e \psi_f$$

| 工作场景 | 接口 / 宏开关 | 核心机制 |
| :--- | :--- | :--- |
| **无电流采样电压型 FOC** | `FOC_ENABLE_CURRENT_LOOP=0` 或运行期 `foc_controller_set_voltage_model(&m, true)` | 旁路电流 PI 环，外环输出 $(I_{d,\text{ref}}, I_{q,\text{ref}})$ 直接解析换算为 $(U_d, U_q)$；无电流采样时由 `foc_motor_model_est_idq()` 反解遥测电流 |
| **电压直驱 / 开环 / 预定位安全包络** | `FOC_ENABLE_MOTOR_MODEL=1`（默认开启） | 以反电动势 $(0, \omega_e \psi_f)$ 为圆心、稳态阻抗 $Z_d/Z_q$ 为尺度约束 $|I_{dq}| \le I_{\max,\text{eff}}$：低速堵转压在 $\pm I_{\max} R_s$ 防烧管，高速随反电动势自动平移不误限速 |

---

## 7. FOC 全链路控制与非线性补偿流程图

```mermaid
flowchart LR
    REF["目标指令<br/>位置 / 速度 / 力矩 / 阻抗 / 电压"] --> TRAJ["公共多圈轨迹规划<br/>core/traj (T 型 / 7 段无超调 S 型)"]
    TRAJ --> OUTER{"编译期可选外环路径<br/>CASCADE_PID / HYBRID_LQR / ADRC"}
    OUTER --> NOTCH["2 级机械谐振陷波<br/>control/notch"]
    NOTCH --> LIMIT["再生限流 + IPMSM MTPA<br/>+ 温升软降额限幅"]
    LIMIT --> SUM_IQ(("＋"))

    FRIC["静摩擦 + 库仑 + 粘滞<br/>摩擦前馈 core/comp"] --> SUM_IQ
    COG["256 点齿槽转矩查表<br/>Anti-Cogging LUT"] --> SUM_IQ

    SUM_IQ -->|"Id_ref, Iq_ref"| INNER{"内环模式选择<br/>电流 PI 闭环 vs 无电流环电机稳态模型"}
    INNER -->|"常规电流闭环"| CURR["d/q 电流 PI 环 + 解耦<br/>+ 6 次谐波 PR + 可选弱磁"]
    INNER -->|"无电流环 / 电压模式"| MODEL["PMSM 稳态模型 core/motor_model<br/>前馈 Ud/Uq + 阻抗/反电势安全包络"]

    CURR -->|"Ud, Uq"| IPARK["反 Park 变换"]
    MODEL -->|"Ud, Uq"| IPARK
    IPARK -->|"Uα, Uβ"| SVPWM["SVPWM 调制<br/>7 段 / 5 段 + 六边形过调制<br/>(可选单电阻非对称移相)"]
    SVPWM --> DT["死区补偿<br/>实测/参考电流平滑过零"]
    DT -->|"Ta, Tb, Tc"| INV["逆变器 & PMSM"]

    INV -->|"Ia, Ib, Ic"| ADC["ADC 采样与电流重构<br/>(三电阻 / 单电阻 / 模型估算)"]
    ADC --> CLARKE["Clarke 变换"]
    CLARKE -->|"Iα, Iβ"| PARK["Park 变换"]
    PARK -->|"Id, Iq"| CURR

    INV -->|"温度 T_motor"| RST["Rs(T) 铜阻在线温补"]
    RST -. 实时更新 Rs .-> CURR
    RST -. 实时更新 Rs .-> MODEL

    INV -->|"转子位置 / 电压电流"| SENS{"电角度源与全速域测速<br/>磁编 / 线性霍尔 / 开关霍尔 / 无感观测器"}
    SENS -->|"θe, ωe"| PARK
    SENS -->|"θe"| IPARK
    SENS -->|"θm, ωm"| OUTER
    SENS -->|"θm"| COG
    SENS -->|"ωm"| FRIC
```

---

## 8. 电机运行状态机（含飞车无冲击启动）

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CALIB_OFFSET: 请求 ADC 零偏校准
    IDLE --> CALIB_MOTOR: 请求 Rs / Ls 辨识
    IDLE --> CALIB_ENCODER: 请求编码器/霍尔对齐
    IDLE --> CALIB_ANTICOG: 请求齿槽转矩双向标定
    IDLE --> FLYING_START: 请求高速飞车捕获 (高阻态测初速)
    IDLE --> ALIGN: 请求预定位 / 无感启动 (复位观测器零点)
    IDLE --> RUNNING: 有感直接使能 (foc_enable)

    CALIB_OFFSET --> IDLE: 校准完成
    CALIB_MOTOR --> IDLE: 辨识完成并自整定电流环
    CALIB_ENCODER --> IDLE: 写入方向与零偏
    CALIB_ANTICOG --> IDLE: 生成 256 点表并自动启用

    FLYING_START --> RUNNING: 捕捉初速 ≥ 阈值 (预加载反电势直切闭环)
    FLYING_START --> ALIGN: 初速过低 (平稳转入常规预定位启动)
    ALIGN --> OPENLOOP_START: 无感模式吸合完成
    ALIGN --> RUNNING: 有感预定位完成
    OPENLOOP_START --> RUNNING: 达到切环转速且观测器锁定

    RUNNING --> IDLE: 停机指令 (foc_disable)

    CALIB_OFFSET --> FAULT: 校准异常
    CALIB_MOTOR --> FAULT: 辨识失败
    CALIB_ENCODER --> FAULT: 对齐失败
    CALIB_ANTICOG --> FAULT: 标定超限或失败
    FLYING_START --> FAULT: 致命故障
    ALIGN --> FAULT: 致命故障
    OPENLOOP_START --> FAULT: 致命故障
    RUNNING --> FAULT: 过流 / 过欠压 / 断相 / 过温 / 堵转 / 跟随超差 / 硬件 nFAULT

    FAULT --> IDLE: 故障解除并调用 foc_clear_fault
```
