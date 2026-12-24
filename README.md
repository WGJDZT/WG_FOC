<div align="center">

# WG_FOC

**纯 C99、硬件解耦、支持浮点 / IQ20 定点双精度、三控制路径可插拔与无电流环模型前馈的永磁同步电机（PMSM / BLDC）矢量控制框架**

![Language](https://img.shields.io/badge/Language-C99-00599C?style=flat-square&logo=c)
![Style](https://img.shields.io/badge/Style-Linux%20Kernel-FCC624?style=flat-square&logo=linux&logoColor=black)
![Precision](https://img.shields.io/badge/Math-Float%20%7C%20IQ20%20Fixed--Point-2EA043?style=flat-square)
![Control](https://img.shields.io/badge/Control-PID%20%7C%20LQR%20%7C%20ADRC-8B5CF6?style=flat-square)
![Protocol](https://img.shields.io/badge/Protocol-KPCD%20Rev4.4-FF6F00?style=flat-square)
![Build](https://img.shields.io/badge/Build-CMake%20%2B%20CTest-064F8C?style=flat-square&logo=cmake)

</div>

---

## 目录

- [核心特性](#核心特性)
- [总体分层架构](#总体分层架构)
- [编译期可选三大控制算法路径](#编译期可选三大控制算法路径)
- [FOC 控制与非线性补偿流程图](#foc-控制与非线性补偿流程图)
- [电机稳态模型与无电流环电压型 FOC](#电机稳态模型与无电流环电压型-foc)
- [电机运行状态机](#电机运行状态机)
- [实时调度模型](#实时调度模型)
- [全速域传感器电角度锁相与速度解算](#全速域传感器电角度锁相与速度解算)
- [非线性补偿与机械谐振抑制](#非线性补偿与机械谐振抑制)
- [编译期功能宏裁剪速查表](#编译期功能宏裁剪速查表)
- [目录结构与文件功能总览](#目录结构与文件功能总览)
- [KPCD Rev4.4 串口协议速查](#kpcd-rev44-串口协议速查)
- [PC 端编译与物理仿真验收](#pc-端编译与物理仿真验收)
- [静态内存占用基线（RAM）与 MCU 算力评估](#静态内存占用基线ram与-mcu-算力评估)
- [MCU 移植指南](#mcu-移植指南)

---

## 核心特性

- **纯 C99、多实例、零动态分配与中断安全**：全部模块以 `foc_motor_t *` / `foc_app_t *` 句柄传参，零 `malloc`/`free`；遥测快照、控制模式与目标指令通过 `foc_hal_time_t` 临界区原子保护；严格遵循 Linux 内核 C 风格（`.clang-format`）与中文工程注释。
- **编译期可插拔三大控制算法路径**：`control/` 层通过统一契约 [control/ctrl_path.h](control/ctrl_path.h) 与 `FOC_CTRL_PATH` 在编译期择一链接（零未用代码、零虚函数开销）：
  - **`CASCADE_PID`（默认）**：纯 PID 串级（位置 PID → 速度 PI → 电流 d/q PI）；
  - **`HYBRID_LQR`**：外环全状态反馈 LQI/LQR（内置离线 2×2/3×3 DARE 黎卡提求解自整定与轨迹加速度前馈）+ 内环 FOC 电流环；
  - **`ADRC`**：一阶线性自抗扰速度控制（LADRC，二阶 LESO 主动估计并抵消负载/摩擦/参数摄动）+ 内环 FOC 电流环。
- **浮点 / IQ20 定点无缝切换 + CI 零浮点热路径强制断言**：通过 `FOC_USE_FLOAT` 一键切换单精度浮点与 `int32_t` IQ20 定点；快环与中环全部核心热路径在定点模式下经 `objdump` 反汇编断言**零浮点指令**，配合 `foc_sin_cos` 单次互补查表 2× 提速、64 位 `foc_hypot`/`foc_sqrt_mul`、多圈无溢出 `foc_pos_t` 与 `FOC_SPEED_EST_DIV` 低端 MCU 测速分频，全速域无溢出、不拖死低主频芯片。
- **电流闭环与无电流环电机稳态模型双兼容**：新增 [core/motor_model.h](core/motor_model.h) / [core/motor_model.c](core/motor_model.c)，既支持常规高带宽 d/q 电流 PI 闭环（含解耦前馈、d 轴优先圆限幅与可选弱磁），又支持**无电流采样电压型 FOC**（编译期 `FOC_ENABLE_CURRENT_LOOP=0` 或运行期 `foc_controller_set_voltage_model()`），并在电压直驱、开环拉转、预定位下自动叠加基于 $(R_s, L_d, L_q, \psi_f, I_{\max,\text{eff}})$ 的**安全电压包络限幅**。
- **有感全覆盖 + 无感闭环切环 + 双模热备容错**：
  - 有感同时兼容 **磁编码器/ABZ**（含 64 点单圈 INL/偏心查表补偿）、**线性霍尔**（3 路 120° / 2 路 90°，独立高速正交 PLL 锁相与在线量程标定）与 **开关霍尔**（6 扇区约束自适应正交 PLL + 硬件周期捕获接口）；
  - 无感内置 **归一化非线性磁链观测器（`obs_flux`）**、**滑模观测器（`obs_smo`，动态 LPF 相位滞后解析补偿 + 正反转极性自适应）** 与 **高频注入（`obs_hfi`，含 N/S 极性判别）**，并配套 [sensor_redundancy.c](observer/sensor_redundancy.c) 双模热备容错切换。
- **精确 7 段式 S 型 / T 型轨迹 + 全链路补偿 + 纵深热/电保护**：
  - 公共轨迹规划器 [core/traj.c](core/traj.c) 同时支持 **T 型（梯形）** 与 **精确 7 段式在线无超调 S 型（加加速度受限）** 规划；
  - 内置死区补偿、静/动/粘滞摩擦前馈、256 点齿槽转矩双向自标定补偿、2 级级联机械谐振陷波器、IPMSM MTPA 分配、再生制动主动限流、功率管/绕组**温升软降额**与**定子铜阻 $R_s(T)$ 温度在线补偿**；
  - 原生实现 KPCD Rev4.4 协议、VOFA+ 8 帧无锁 SPSC 环形波形队列、双轴 180° 错相调度与四类离线参数辨识（ADC 零偏、$R_s/L_s$、编码器对齐、转动惯量 $J$）。

---

## 总体分层架构

```mermaid
flowchart TD
    subgraph APP_LAYER["应用与通信层"]
        APP["app/motor_app + dual_motor + param_store<br/>单/双轴 180° 错相调度 / 五类自校准钩子 / CRC32 掉电参数"]
        COMM["comm/kpcd_protocol + kpcd_regmap + scope<br/>KPCD Rev4.4 帧路由 / 稀疏默认表 / VOFA+ 8 帧无锁 SPSC 队列"]
    end

    subgraph CTRL_PATH_LAYER["可插拔控制算法路径层（control/，编译期择一链接）"]
        CONTRACT["control/ctrl_path.h<br/>统一控制路径契约（零虚函数开销）"]
        PATH_PID["path_cascade_pid（默认）<br/>纯 PID 串级：位置 PID → 速度 PI → 电流 PI"]
        PATH_LQR["path_hybrid_lqr + lqr<br/>外环三态/二态 LQI (DARE 自整定) + 内环 FOC 电流环"]
        PATH_ADRC["path_adrc + adrc<br/>位置 PID → 速度 LADRC (二阶 LESO) + 内环 FOC 电流环"]
    end

    subgraph CORE_LAYER["核心基础设施与安全层（纯 C99，硬件无关）"]
        CORE["core/<br/>controller 总控 / motor_model 稳态电压模型 / traj 7 段 S/T 规划<br/>fsm 状态机 / Clarke-Park / SVPWM / comp 补偿 / 防溢出数学库"]
        CALIB["calibration/<br/>ADC 零偏 / Rs-Ls 辨识 / 编码器对齐 / 齿槽双向标定 / 正弦惯量 J 辨识"]
        PROT["protection/<br/>32 位故障位图 / 快慢过流 / 再生限流 / 温升软降额 / 过温堵转跟随超差"]
    end

    subgraph OBS_LAYER["传感器与观测器层（统一 sensor_if 接口）"]
        SPD["speed_est<br/>低/中/高速 M/T + 自适应三阶 ESO（可选 FOC_SPEED_EST_DIV 分频）"]
        ENC["encoder<br/>磁编 / ABZ（64 点 INL 补偿 + CPR 自适配）"]
        LHALL["linear_hall<br/>三路 120° / 两路 90° 线性霍尔（独立高速正交 PLL）"]
        HALL["hall<br/>开关霍尔（扇区约束正交 PLL + 6 扇区均值 + 硬件捕获）"]
        SLESS["obs_flux / obs_smo / obs_hfi + sensor_redundancy<br/>归一化磁链 / 动态相位补偿 SMO / HFI 极性判别 / 有感+无感热备"]
    end

    subgraph HW_LAYER["硬件抽象与平台移植层"]
        HAL["hal/<br/>hal_pwm / hal_adc / hal_encoder / hal_time 纯接口契约"]
        BSP["bsp/template & bsp/stm32g4 & bsp/cdfoc_v4<br/>具体 MCU/板卡外设驱动（含 CDFOC v4.3.1 + DRV8323RS + TLE5014）"]
        SIM["tests/sim_pmsm<br/>PC 端 RK4 PMSM 连续物理仿真器"]
    end

    APP --> CORE
    APP --> COMM
    APP --> CALIB
    COMM --> CORE
    CORE --> CONTRACT
    CONTRACT -. 默认路径 .-> PATH_PID
    CONTRACT -. HYBRID_LQR .-> PATH_LQR
    CONTRACT -. ADRC .-> PATH_ADRC
    CORE --> PROT
    CORE --> OBS_LAYER
    ENC --> SPD
    LHALL --> SPD
    CALIB --> CORE
    CORE --> HAL
    OBS_LAYER --> HAL
    HAL -. 实机移植 .-> BSP
    HAL -. PC 仿真 .-> SIM
```

---

## 编译期可选三大控制算法路径

通过 `CMake` 选项 `-DFOC_CTRL_PATH=...` 或 [foc_config.h](foc_config.h) 宏 `FOC_CTRL_PATH` 在编译期择一链接，未选中的控制器既不占用 Flash 也不占用 `foc_motor_t` RAM：

| 编译路径值 | 对应实现文件 | 算法结构与适用场景 |
| :--- | :--- | :--- |
| **`CASCADE_PID`（默认）** | [control/path_cascade_pid.c](control/path_cascade_pid.c) + [control/pid.c](control/pid.c) + [control/current_loop.c](control/current_loop.c) | 经典三环串级（位置 PID → 速度 PI → 电流 d/q PI），参数物理意义直观、与 KPCD 寄存器 1:1 映射，通用性最强 |
| **`HYBRID_LQR`** | [control/path_hybrid_lqr.c](control/path_hybrid_lqr.c) + [control/lqr.c](control/lqr.c) + [control/current_loop.c](control/current_loop.c) | 外环全状态反馈 LQI/LQR（统一协调位置误差、速度阻尼、积分抗扰与轨迹加速度前馈，内置离线 2×2/3×3 DARE 自整定）+ 内环 FOC 电流环，高动态跟踪与突加负载跌落最小 |
| **`ADRC`** | [control/path_adrc.c](control/path_adrc.c) + [control/adrc.c](control/adrc.c) + [control/current_loop.c](control/current_loop.c) | 位置 PID → 速度一阶 LADRC（二阶 LESO 主动估计并前馈抵消未知负载、摩擦与参数摄动）+ 内环 FOC 电流环，免精细建模、带载稳态误差最小 |

---

## FOC 控制与非线性补偿流程图

```mermaid
flowchart LR
    REF["目标指令<br/>位置 / 速度 / 力矩 / 阻抗 / 电压"] --> TRAJ["公共多圈轨迹规划<br/>core/traj (T 型 / 7 段无超调 S 型)"]
    TRAJ --> OUTER{"编译期可选外环路径<br/>CASCADE_PID / HYBRID_LQR / ADRC"}
    OUTER --> NOTCH["2 级机械谐振陷波<br/>control/notch"]
    NOTCH --> LIMIT["MTPA + 再生限流<br/>+ 温升软降额限幅"]
    LIMIT --> SUM_IQ(("＋"))

    FRIC["静摩擦 + 库仑 + 粘滞<br/>摩擦前馈 core/comp"] --> SUM_IQ
    COG["256 点齿槽转矩查表<br/>Anti-Cogging LUT"] --> SUM_IQ

    SUM_IQ -->|"Id_ref, Iq_ref"| INNER{"内环模式选择<br/>电流 PI 闭环 vs 无电流环电机稳态模型"}
    INNER -->|"常规电流闭环"| CURR["d/q 电流 PI 环<br/>解耦前馈 + d 轴优先圆限幅 + 可选弱磁"]
    INNER -->|"无电流环 / 电压模式"| MODEL["PMSM 稳态模型 core/motor_model<br/>前馈 Ud/Uq + 阻抗/反电势安全包络限幅"]

    CURR -->|"Ud, Uq"| IPARK["反 Park 变换"]
    MODEL -->|"Ud, Uq"| IPARK
    IPARK -->|"Uα, Uβ"| SVPWM["SVPWM 调制<br/>7 段 / 5 段 + 六边形过调制"]
    SVPWM --> DT["死区补偿<br/>实测/参考电流平滑过零"]
    DT -->|"Ta, Tb, Tc"| INV["逆变器 & PMSM"]

    INV -->|"Ia, Ib, Ic"| ADC["ADC 采样与电流重构<br/>（无电流采样时由模型估算）"]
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

## 电机稳态模型与无电流环电压型 FOC

模块位于 [core/motor_model.h](core/motor_model.h) / [core/motor_model.c](core/motor_model.c)，基于 PMSM 稳态电磁方程（全链路 IQ20 零浮点、自动衔接 $R_s(T)$ 铜阻温补与温升软降额 $I_{\max,\text{eff}}$）：

$$U_d = R_s I_d - \omega_e L_q I_q, \qquad U_q = R_s I_q + \omega_e L_d I_d + \omega_e \psi_f$$

| 工作场景 | 调用接口 / 宏开关 | 核心机制与保护效果 |
| :--- | :--- | :--- |
| **无电流采样电压型 FOC** | `FOC_ENABLE_CURRENT_LOOP=0` 或运行期 `foc_controller_set_voltage_model(&m, true)` | 旁路电流 PI 环，由外环输出 $(I_{d,\text{ref}}, I_{q,\text{ref}})$ 与 $\omega_e$ 直接解析算出 $(U_d, U_q)$ 并做母线圆限幅；若硬件未接电流采样，自动由 `foc_motor_model_est_idq()` 反解稳态电流供遥测与母线功率估算使用，**摩擦/齿槽/陷波/温升降额/再生限流全部无缝复用** |
| **电压直驱 / 开环拉转 / 预定位安全包络** | `FOC_ENABLE_MOTOR_MODEL=1`（默认开启，自动作用于 `FOC_MODE_VOLTAGE_DQ`、`FOC_MODE_OPENLOOP_VOLTAGE`、`FOC_STATE_ALIGN`） | 以反电动势矢量 $(0, \omega_e \psi_f)$ 为圆心、稳态阻抗 $Z_d = \sqrt{R_s^2+(\omega_e L_d)^2}$ 与 $Z_q = \sqrt{R_s^2+(\omega_e L_q)^2}$ 为尺度约束等效稳态电流 $|I_{dq}| \le I_{\max,\text{eff}}$：**低速/堵转自动压在 $\pm I_{\max} R_s$ 防烧管，高速窗口随反电动势自动平移不误限速** |

---

## 电机运行状态机

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CALIB_OFFSET: 请求 ADC 零偏校准
    IDLE --> CALIB_MOTOR: 请求 Rs / Ls 辨识
    IDLE --> CALIB_ENCODER: 请求编码器/霍尔对齐
    IDLE --> CALIB_ANTICOG: 请求齿槽转矩双向标定
    IDLE --> ALIGN: 请求预定位 / 无感启动（复位观测器零点）
    IDLE --> RUNNING: 有感使能 (foc_enable)

    CALIB_OFFSET --> IDLE: 校准完成
    CALIB_MOTOR --> IDLE: 辨识完成并自整定电流环
    CALIB_ENCODER --> IDLE: 写入方向与零偏
    CALIB_ANTICOG --> IDLE: 生成 256 点表并自动启用

    ALIGN --> OPENLOOP_START: 无感模式吸合完成
    ALIGN --> RUNNING: 有感预定位完成
    OPENLOOP_START --> RUNNING: 达到切环转速且观测器锁定

    RUNNING --> IDLE: 停机指令 (foc_disable)

    CALIB_OFFSET --> FAULT: 校准异常
    CALIB_MOTOR --> FAULT: 辨识失败
    CALIB_ENCODER --> FAULT: 对齐失败
    CALIB_ANTICOG --> FAULT: 标定超限或失败
    ALIGN --> FAULT: 致命故障
    OPENLOOP_START --> FAULT: 致命故障
    RUNNING --> FAULT: 过流 / 过欠压 / 过温 / 堵转 / 跟随超差 / 传感器失效

    FAULT --> IDLE: 故障解除并调用 foc_clear_fault
```

---

## 实时调度模型

| 调度层级 | 典型频率 | 触发源 | 核心执行内容 |
| :--- | :---: | :--- | :--- |
| **Fast Loop（快环）** | 16 ~ 40 kHz | PWM 谷底触发 ADC 注入中断 | 相电流采样重构（定点零浮点）→ 快速过流保护 → Clarke → 传感器/无感电角度与全速域速度解算（可选 `FOC_SPEED_EST_DIV` 分频）→ 单次互补查表 `foc_sin_cos` → 母线瞬时超压临时抑止 → 摩擦+齿槽前馈 → d/q 电流环或稳态电压模型 → 反 Park → SVPWM + 死区补偿 → 写 CCR → VOFA+ 无锁 SPSC 队列零浮点入队 |
| **Medium Loop（中环）** | 1 ~ 4 kHz | 定时器中断或快环分频 | 温度采样、$R_s(T)$ 铜阻在线温补与功率守恒母线电流估算 → 过欠压/慢速过流/温升软降额/过温/堵转/跟随超差监测 → 状态机流转 → 多圈 T 型 / 7 段 S 型轨迹规划 / 外环（PID/LQR/ADRC） / 2 级陷波 / MTPA / 再生限流 / 齿槽标定扫描 → 纯整数微秒推进 KPCD 延时回复与通讯超时计时 |
| **Slow Loop（慢环）** | 10 ~ 200 Hz | `main()` 主循环 / RTOS 任务 | 临界区原子抓取遥测 → KPCD 串口帧解析、条件查找错峰回包 → VOFA+ 无锁环形队列批量出队转浮点发送 → CRC32 参数表写入 Flash |

---

## 全速域传感器电角度锁相与速度解算

针对磁编码器/ABZ 编码器、线性霍尔、开关霍尔与无感观测器，框架通过统一 [observer/sensor_if.h](observer/sensor_if.h) 契约无缝切换：

| 传感器 / 观测器 | 实现文件 | 电角度解算（含 PLL 锁相） | 全速域速度解算 |
| :--- | :--- | :--- | :--- |
| **磁编 / ABZ 编码器** | [observer/encoder.c](observer/encoder.c)<br>[observer/speed_est.c](observer/speed_est.c) | 原始机械角 + 64 点单圈 INL/偏心查表补偿 × $N_p - \theta_{\text{off}}$ + 1.5 拍相位超前补偿，多圈无溢出计数 | CPR 自动推导 2-LSB M/T 低速死区 + 转速/误差双触发自适应带宽三阶 ESO（快起缓降 + 飞车重同步），支持 `FOC_SPEED_EST_DIV` 分频降负载 |
| **线性霍尔（3 路 120° / 2 路 90°）** | [observer/linear_hall.c](observer/linear_hall.c)<br>[observer/speed_est.c](observer/speed_est.c) | 归一化 Clarke / 正交 `atan2` 解算原始角，再经**独立高速正交 PLL**（`angle_pll`，默认 120 Hz，与测速解耦）抑制 ADC 噪声与空间谐波 + 1.5 拍相位超前 | 独立全速域自适应 M/T + 三阶 ESO（默认 12~100 Hz），支持 `FOC_SPEED_EST_DIV` 分频 |
| **三路开关霍尔（6 扇区）** | [observer/hall.c](observer/hall.c) | 6 扇区解码 + **扇区安全窗（±35°）约束自适应正交 PLL**（正交鉴相 + 6 扇区速度锚定 + 换向/失锁重同步），消除 60° 换相跳变 | 低速单扇区 M/T（支持可选硬件微秒捕获 `read_hall_period_us`）+ 中高速 6 扇区 360° 整周期滑动均值 + 1.25× 减速包络归零 |
| **无感磁链 / SMO / HFI + 热备** | [observer/obs_flux.c](observer/obs_flux.c)<br>[observer/obs_smo.c](observer/obs_smo.c)<br>[observer/obs_hfi.c](observer/obs_hfi.c)<br>[observer/sensor_redundancy.c](observer/sensor_redundancy.c) | 归一化磁链（防 IQ20 小磁链平方下溢）、SMO（动态 LPF 相位滞后解析补偿 + 正反转极性自适应）、HFI（脉冲饱和 N/S 极性判别） | 正交锁相环输出平滑电角速度；`sensor_redundancy` 支持有感为主 + 无感热备防抖平滑切换 |

---

## 非线性补偿与机械谐振抑制

| 模块 | 实现文件 | 原理与工程处理 | 关键接口 / 宏 |
| :--- | :--- | :--- | :--- |
| **死区补偿** | [core/comp.c](core/comp.c) / [core/svpwm.c](core/svpwm.c) | 按 $\Delta D = t_{\text{dead}} \cdot f_{\text{pwm}}$ 叠加过零平滑死区补偿，支持切换至**参考电流方向模式**消除轻载采样噪声抖动 | `foc_comp_set_deadtime()`<br>`foc_comp_set_deadtime_ref_mode()` |
| **静/库仑/粘滞摩擦前馈** | [core/comp.c](core/comp.c) | 静止意图启动突破静摩擦 $I_{\text{static}}$，低速区 Stribeck 平滑过渡至库仑动摩擦 $I_{\text{coulomb}}$ + 粘滞项 $K_v \omega_m$ | `foc_comp_set_friction()` |
| **256 点齿槽转矩补偿** | [core/comp.c](core/comp.c) / [calib_anticog.c](calibration/calib_anticog.c) | 机械单圈 256 点归一化 `int8_t` 查表线性插值；内置正反转均值消摩擦自动标定状态机与 Modbus CRC16 校验 | `foc_app_start_anticog_calib()`<br>KPCD `0x00E0..0x00E6` |
| **2 级机械谐振陷波器** | [control/notch.c](control/notch.c) | 2 级级联 Direct Form II 转置二阶陷波滤波器（定点热路径零浮点），作用于外环输出 $I_{q,\text{ref}}$ 抑制弹性传动共振峰 | `foc_controller_set_notch()`<br>`FOC_ENABLE_NOTCH` |

---

## 编译期功能宏裁剪速查表

所有功能均可在 [foc_config.h](foc_config.h) 或编译器 `-D` 选项中自由组合裁剪，未启用模块零 Flash / 零 RAM 开销：

| 宏名称 | 默认值 | 说明 |
| :--- | :---: | :--- |
| `FOC_USE_FLOAT` | `1` | `1` = 单精度 `float`（带 FPU MCU）；`0` = `int32_t` IQ 定点（无 FPU MCU，全热路径零浮点） |
| `FOC_FIXED_Q` / `FOC_FIXED_SATURATE` | `20` / `1` | IQ 定点小数位宽与 64 位防回卷饱和乘法开关 |
| `FOC_CTRL_PATH` | `1` | `1` = `CASCADE_PID`（串级 PID）；`2` = `HYBRID_LQR`；`3` = `ADRC` |
| `FOC_ENABLE_CURRENT_LOOP` | `1` | `1` = 常规 d/q 电流 PI 闭环；`0` = 编译期旁路电流环，纯电机稳态模型电压型 FOC |
| `FOC_ENABLE_MOTOR_MODEL` | `1` | 电机稳态前馈模型与电压直驱/开环/预定位安全电压包络限幅 |
| `FOC_ENABLE_SINGLE_SHUNT` | `1` | 单电阻母线非对称移相采样窗口计算与三相电流重构模块 |
| `FOC_ENABLE_CAN_MIT` | `1` | 机器人关节 CAN 8 字节 MIT 运控协议编解码与阻抗模式一站式桥接 |
| `FOC_ENABLE_FLYING_START` | `1` | 高速飞车无冲击启动（高阻态捕捉初速 + 反电动势积分预加载直切闭环） |
| `FOC_ENABLE_HARMONIC_PR` | `1` | 自适应频率 6 次谐波准比例谐振（Quasi-PR / SOGI）电流脉动抑制器 |
| `FOC_ENABLE_BLACKBOX` / `FOC_BLACKBOX_DEPTH` | `1` / `64U` | 故障黑匣子循环录波器（快环零浮点录制，致命故障前 75%+后 25% 冻结） |
| `FOC_ENABLE_DECOUPLING` / `FOC_ENABLE_FIELD_WEAKENING` | `1` / `0` | 电流环交叉耦合+反电势前馈解耦 / 高速电压裕度弱磁拓速 |
| `FOC_ENABLE_MTPA` / `FOC_ENABLE_NOTCH` | `1` / `1` | 内置式 IPMSM 最大转矩电流比分配 / 2 级机械谐振陷波滤波器 |
| `FOC_ENABLE_REGEN_LIMIT` / `FOC_ENABLE_THERMAL_DERATING` | `1` / `1` | 再生制动母线防过压主动限流 / 功率管与绕组温升软降额 |
| `FOC_ENABLE_RS_TEMP_COMP` | `1` | 定子绕组铜阻 $R_s(T)$ 温度在线补偿（铜温度系数 `0.00393/°C`） |
| `FOC_ENABLE_COMP` / `FOC_ENABLE_ENC_INL` | `1` / `1` | 死区/摩擦/齿槽补偿模块 / 64 点磁编单圈 INL 偏心修正表 |
| `FOC_ENABLE_SMO` / `FOC_ENABLE_FLUX_OBS` / `FOC_ENABLE_HFI` | `0` / `0` / `0` | 无感滑模 / 归一化非线性磁链 / 高频注入观测器（按需置 `1` 启用） |
| `FOC_SPEED_EST_DIV` | `1U` | 快环全速域测速分频比（低端 MCU 设为 `2U`/`4U` 可降快环 ~20%~25% 负载） |
| `FOC_ENABLE_SCOPE` / `FOC_SCOPE_RING_DEPTH` | `1` / `8U` | VOFA+ JustFloat 波形上报开关与无锁 SPSC 环形队列深度（2 的幂） |

---

## 目录结构与文件功能总览

```text
WG_FOC/
├── CMakeLists.txt                   # 顶层构建脚本（支持 -DFOC_USE_FLOAT 与 -DFOC_CTRL_PATH）
├── Doxyfile                         # Doxygen 一键离线中文 HTML API 参考手册生成配置（doxygen Doxyfile）
├── foc_config.h                     # 全局编译期宏开关（精度、控制路径、电流环/电机模型、弱磁、陷波、谐波 PR、黑匣子、飞车启动等）
├── .clang-format                    # Linux 内核 C 代码风格配置
│
├── core/                            # 【核心基础设施层】纯 C99，硬件无关且与具体控制算法解耦
│   ├── types.h                      # 基础类型、零双精度 IQ 定点原语（饱和乘/除）、多圈 foc_pos_t 与枚举
│   ├── math_util.h / .c             # 单次互补查表 2× 提速 sin/cos、三阶定点 atan2、防溢出 hypot/sqrt_mul、多圈位置、CRC16、正交 PLL
│   ├── transform.h / .c             # 等幅值 Clarke / Park / 反变换
│   ├── svpwm.h / .c                 # 7 段/5 段 SVPWM、六边形等相角过调制与死区补偿
│   ├── comp.h / .c                  # 死区（实测/参考电流）、静/动摩擦、齿槽转矩查表插值补偿
│   ├── traj.h / .c                  # 公共无溢出多圈 T 型（梯形）/ 精确 7 段式在线无超调 S 型轨迹规划器（含加速度前馈）
│   ├── fsm.h / .c                   # 电机运行状态机（含四类自校准态、高速飞车无冲击捕捉、无感预定位/IF 拖转切环与故障停机）
│   ├── motor_model.h / .c           # PMSM 稳态电磁电压模型（无电流环前馈解算、阻抗/反电势安全电压包络限幅、稳态电流估算）
│   ├── single_shunt.h / .c          # 单电阻非对称移相采样窗口计算（零基波畸变）与三相电流重构（零浮点）
│   └── controller.h / .c            # 单轴 FOC 总控调度（临界区锁、无扰切模式、电流环/模型切换、2 级陷波、MTPA、再生限流、温升降额与 Rs 温补）
│
├── control/                         # 【独立控制器与编译期可选控制路径层】
│   ├── ctrl_path.h                  # 控制路径统一契约（电流/速度/位置/阻抗，编译期择一绑定，零虚函数开销）
│   ├── pid.h / .c                   # 独立积木：离散 PID（条件钳位/回算抗饱和、微分低通、前馈）
│   ├── current_loop.h / .c          # 独立积木：d/q 电流环（极零点自整定、解耦、飞车反电势预加载、d 轴优先动态圆限幅、可选弱磁）
│   ├── notch.h / .c                 # 独立积木：2 级级联机械谐振抑制二阶陷波滤波器（DF-II 转置零浮点）
│   ├── harmonic_pr.h / .c           # 独立积木：自适应频率 6 次谐波准比例谐振（Quasi-PR / SOGI）电流脉动抑制器（零浮点）
│   ├── lqr.h / .c                   # 独立积木：LQR/LQI 状态反馈控制器（含离线双精度 2x2/3x3 DARE 求解器）
│   ├── adrc.h / .c                  # 独立积木：一阶线性自抗扰速度控制器（LADRC，二阶 LESO 主动抗扰）
│   ├── path_cascade_pid.h / .c      # 【默认控制路径】纯 PID 串级：位置 PID -> 速度 PI -> 电流 d/q PI
│   ├── path_hybrid_lqr.h / .c       # 【混用 LQR 路径】外环全状态反馈 LQI/LQR + 内环 FOC 电流环
│   └── path_adrc.h / .c             # 【ADRC 自抗扰路径】位置 PID -> 速度 LADRC + 内环 FOC 电流环
│
├── observer/                        # 【传感器与观测器层】
│   ├── sensor_if.h                  # 统一传感器/观测器虚函数表接口
│   ├── speed_est.h / .c             # 低/中/高速全覆盖自适应速度解算器（M/T + 自适应三阶 ESO）
│   ├── encoder.h / .c               # 磁编/ABZ 解算、64 点单圈 INL/偏心查表补偿、多圈计数、CPR 自适配与可选分频测速
│   ├── linear_hall.h / .c           # 线性霍尔（3 路 120° / 2 路 90°）独立高速正交 PLL 锁相、量程标定与可选分频全速域测速
│   ├── hall.h / .c                  # 开关霍尔 6 扇区解码、扇区约束自适应正交 PLL 锁相、6 扇区均值测速与硬件捕获接口
│   ├── obs_{smo,flux,hfi}.h / .c    # 无感观测器（滑模动态 LPF+相位补偿+反转自适应 / 归一化非线性磁链 / 高频注入+N/S 极性判别）
│   └── sensor_redundancy.h / .c     # 双模传感器热备容错聚合器（有感为主 + 无感热备防抖平滑切换）
│
├── calibration/                     # 【参数辨识与自校准层】
│   ├── calib_offset.h / .c          # ADC 电流零偏自动校准（float 计数防 IQ20 溢出）
│   ├── calib_motor.h / .c           # 相电阻 Rs、零压泄放与扣电阻压降的相电感 Ls 离线辨识
│   ├── calib_encoder.h / .c         # 编码器/线性霍尔方向检测、极对数校验与双向圆平均消摩擦零偏对齐
│   ├── calib_anticog.h / .c         # 正反转均值消摩擦的 256 点齿槽转矩自动标定
│   └── calib_inertia.h / .c         # 正弦激励锁相解调机械转动惯量 J 与阻尼 B 辨识（直连 LQR DARE）
│
├── protection/                      # 【安全与故障保护层】
│   ├── fault.h / .c                 # 32 位故障位图、锁存与清除管理（含三相断相/不平衡致命故障）
│   ├── monitor.h / .c               # 快/慢过流、超压瞬时抑止与定时过欠压、再生限流、温升软降额、三相不平衡/断相、过温、堵转与跟随超差
│   └── blackbox.h / .c              # 故障黑匣子循环录波器（快环零浮点录制，致命故障前 75%+后 25% 窗口冻结与时间正序读取）
│
├── hal/                             # 【硬件抽象接口层】纯头文件契约
│   └── hal_{pwm,adc,encoder,time}.h # PWM、ADC、编码器/霍尔（含硬件周期捕获）、微秒时间与临界区接口
│
├── bsp/                             # 【板级移植模板与参考实现】
│   ├── template/                    # 最小编译验证桩模板（bsp_board_cfg.h, bsp_*.c）
│   ├── stm32g4/                     # STM32G4 (G431/G474) 参考 BSP（TIM1 PWM + ADC 注入 + SPI 磁编 + Hall 捕获）
│   └── cdfoc_v4/                    # CDFOC v4.3.1 (STM32G431+DRV8323RS 3x PWM) + TLE5014 磁编 + CDCTL01A CDBUS 完整 BSP（浮点+电流环）
│
├── comm/                            # 【通信与调试层】
│   ├── comm_if.h                    # UART/RS-485/USB/CAN 传输抽象接口
│   ├── kpcd_regmap.h / .c           # KPCD Rev4.4 寄存器表、Flash 稀疏默认表（省 1.2 KB RAM）与临界区双向同步
│   ├── kpcd_protocol.h / .c         # KPCD 帧重组、端口路由、错峰条件查找与超时看门狗
│   ├── scope.h / .c                 # VOFA+ JustFloat 波形上报（快环零浮点 8 帧无锁 SPSC 环形队列、慢环批量发送）
│   └── can_mit.h / .c               # 机器人关节 CAN 8 字节 MIT 运控协议编解码（使能/失能/设零/阻抗控制与状态回包）
│
├── app/                             # 【应用集成层】
│   ├── param_store.h / .c           # 带 CRC32 的掉电参数表 v2（支持控制路径 ID 校验、LQR 与摩擦参数持久化）
│   ├── motor_app.h / .c             # 单轴顶层装配入口（电角度源切换、1.5 拍相位超前、掉电参数还原与四类校准）
│   └── dual_motor.h / .c            # 双轴 FOC 错相 180° 同步调度、跨轴故障联动急停与总母线电流估算
│
├── .github/workflows/ci.yml         # GitHub Actions CI（8 任务：六矩阵构建/测试/零浮点断言 + 宏裁剪 + BSP 校验 + clang-format）
│
└── tests/                           # 【PC 仿真与单元测试】
    ├── sim_pmsm.h / .c              # RK4 PMSM 连续物理模型（含编码器与线性霍尔模拟）
    ├── test_transform_svpwm.c       # 数学库、变换、SVPWM、PID、补偿、S/T 轨迹、温升降额、Rs 温补、电机模型包络与 VOFA+ 队列单测
    ├── test_closedloop.c            # 磁编 + 3路/2路线性霍尔完整三环闭环仿真测试
    ├── test_kpcd_protocol.c         # KPCD Rev4.4 官方文档十六进制报文逐字节测试
    └── test_sensorless_calib.c      # 无感磁链/SMO 启动切环抗扰 + 离线 Rs/Ls、编码器对齐、惯量 J 辨识 + 无电流采样电压型 FOC 闭环仿真
```

---

## KPCD Rev4.4 串口协议速查

帧格式（小端模式，Modbus CRC-16 覆盖包头到负载）：

```text
+---------+---------+-----+----------+----------+-----------------+-------+-------+
| SRC_MAC | DST_MAC | LEN | SRC_PORT | DST_PORT | PAYLOAD (0~251) | CRC_L | CRC_H |
+---------+---------+-----+----------+----------+-----------------+-------+-------+
```

| 端口 | 名称 | 核心功能 |
| :---: | :--- | :--- |
| `0x01` | 信息查询与查找 | 空包查询设备型号/序列号/版本；子命令 `0x10` 支持按地址段与字符串查找并静音非目标设备端口 `0x05` |
| `0x05` | 寄存器读写 | 支持 `read (0x00)`、`read_dft (0x01)`、`write (0x20)`、`write_nr (0xA0)`，按真实字节偏移存取 |
| `0x06` | 寄存器快速读写 | 单轴 `write` 与多轴组播 `write_multi`（`src_port bit4`），支持部分写入与无回复位（`bit3`） |
| `0x08` | IAP 固件升级 | 支持 `erase (0x2F)`、`write (0x20)`、`write_nr (0xA0)`、`read (0x00)`、`cal_crc (0x10)` |
| `0x09` | 调试打印上报 | `dbg_en != 0` 时主动向主机上报文本日志 |
| `0x0A` | 波形调试上报 | `dbg_raw_en != 0` 时按波形号 `index` 主动上报 Type 0 / Type 1 波形数据 |

> 常用控制寄存器：`0x0400 state`（0 悬空 / 1 电压开环 / 2 电流环 / 3 速度环 / 4 位置环 / 5 梯形/S 规划 / 6 阻抗模式）、`0x0150 tp_pos`、`0x0440 tgt_pos`、`0x0444 tgt_speed`、`0x0448 tgt_iq`、`0x00B0..0x00BD` 线性霍尔标定、`0x00E0..0x00E6` 消齿槽转矩、`0x0480..0x04A4` 实时遥测。

---

## PC 端编译与物理仿真验收

```bash
# 1. 默认纯 PID 串级路径（单精度浮点 / IQ20 定点）
cmake -S . -B build_pid_float -DFOC_USE_FLOAT=ON  -DFOC_CTRL_PATH=CASCADE_PID
cmake --build build_pid_float && ctest --test-dir build_pid_float --output-on-failure

cmake -S . -B build_pid_fixed -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=CASCADE_PID
cmake --build build_pid_fixed && ctest --test-dir build_pid_fixed --output-on-failure

# 2. 混用 LQR 路径（外环 LQI + 内环 FOC 电流环）
cmake -S . -B build_lqr_fixed -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=HYBRID_LQR
cmake --build build_lqr_fixed && ctest --test-dir build_lqr_fixed --output-on-failure

# 3. 线性自抗扰 ADRC 路径（位置 PID -> 速度 LADRC + 内环 FOC 电流环）
cmake -S . -B build_adrc_fixed -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=ADRC
cmake --build build_adrc_fixed && ctest --test-dir build_adrc_fixed --output-on-failure

# 4. 按需组合裁剪示例：无感全开 + 弱磁 + 低端 MCU 4 分频测速 + 无电流采样电压型 FOC
cmake -S . -B build_custom -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=CASCADE_PID \
      -DCMAKE_C_FLAGS="-DFOC_ENABLE_SMO=1 -DFOC_ENABLE_FLUX_OBS=1 -DFOC_ENABLE_HFI=1 -DFOC_ENABLE_FIELD_WEAKENING=1 -DFOC_ENABLE_CURRENT_LOOP=0 -DFOC_SPEED_EST_DIV=4U"
cmake --build build_custom
```

---

## 静态内存占用基线（RAM）与 MCU 算力评估

### ① 静态内存占用基线（64 位主机实测，32 位 ARM Cortex-M 上总 RAM 还将减少约 200~300 B）

以下为默认开启全部有感模块、64 点编码器 INL 表、256 点齿槽补偿表、2 级陷波器、d/q 轴 6 次谐波 Quasi-PR、电机稳态模型、$R_s$ 铜阻温补、温升软降额、64 帧故障黑匣子录波器、KPCD 协议与 VOFA+ 8 帧无锁 SPSC 波形队列时的核心结构体占用（若小 RAM MCU 关闭 `FOC_ENABLE_BLACKBOX=0`，`foc_motor_t` 可立即缩减约 2 KB 至 `~1.1 KB`）：

| 编译配置 | `foc_ctrl_path_t` | `foc_motor_t`（纯核控含黑匣子） | `foc_app_t`（含协议/校准/波形） | `foc_nv_params_t`（Flash 参数表 v2） |
| :--- | :---: | :---: | :---: | :---: |
| **`CASCADE_PID`（浮点 / IQ20 定点）** | 268 B | 3264 B | 8472 B | 92 B |
| **`HYBRID_LQR`（浮点 / IQ20 定点）** | 232 B | 3224 B | 8432 B | 92 B |
| **`ADRC`（浮点 / IQ20 定点）** | 252 B | 3248 B | 8456 B | 92 B |

### ② 典型 MCU 中断耗时与负载参考（基于 `-O2` 实测指令量与周期模型，按 20 kHz 快环 = `50 µs`、1 kHz 中环 = `1000 µs`）

| MCU 平台 | 推荐精度 | 快环单次耗时 | 20 kHz 负载 (`50 µs`) | 40 kHz 负载 (`25 µs`) | 中环单次耗时 (`1 kHz`) | 工程建议 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **STM32G431 / G474** (M4F @ 170 MHz) | 浮点 (`1`) | **6.5 ~ 9.0 µs** | **13% ~ 18%** | **26% ~ 36%** | **5 ~ 8 µs** (<1%) | 余量极充裕，支持双轴 180° 错相 20 kHz |
| **STM32F405 / F407** (M4F @ 168 MHz) | 浮点 (`1`) | **6.5 ~ 9.5 µs** | **13% ~ 19%** | **26% ~ 38%** | **5 ~ 9 µs** (<1%) | 充裕 |
| **STM32F103** (M3 @ 72 MHz，无 FPU) | IQ20 定点 (`0`) | **19 ~ 26 µs** | **38% ~ 52%** | 不建议 | **18 ~ 30 µs** (~2.5%) | 建议 16~20 kHz，配合 `FOC_SPEED_EST_DIV=4U` 可再降 ~25% |
| **Cortex-M0+ @ 64 MHz** (无 FPU/硬除) | IQ20 定点 (`0`) | **50 ~ 75 µs** | 超时风险 | 超时 | **45 ~ 70 µs** (~6%) | 建议 10~12 kHz + `FOC_SPEED_EST_DIV=4U` |

> **上板防超时提示**：SPI 磁编建议 ≥ 10 MHz 或采用 DMA 提前触发，避免低速轮询 SPI 在快环内阻塞；快环（ADC 注入中断）抢占优先级须高于中环与串口 DMA。

---

## MCU 移植指南

1. **参考或复制模板**：可直接参考 [bsp/cdfoc_v4/](bsp/cdfoc_v4/README.md)（CDFOC v4.3.1 + DRV8323RS 3x PWM + TLE5014 完整浮点电流环板级适配）与 [bsp/stm32g4/](bsp/stm32g4/README.md) 的 STM32G4 外设接入示例，或拷贝 `bsp/template/` 为 `bsp/<your_mcu>/`，在 `bsp_board_cfg.h` 中填入采样电阻、运放增益、母线分压与 PWM 频率。
2. **实现 4 个外设驱动**：
   - `bsp_pwm.c`：三相互补中心对齐 PWM 占空比更新与 MOE 使能/封锁；
   - `bsp_adc.c`：PWM 谷底触发 ADC 注入采样与三电阻/双电阻电流重构（无电流采样硬件可将 `get_phase_currents` 置 `NULL` 并启用电压型 FOC）；
   - `bsp_encoder.c`：SPI/I2C/ABZ 磁编读取、线性霍尔 ADC 通道读取，或可选霍尔硬件捕获周期回调（`read_hall_period_us`）；
   - `bsp_time.c`：微秒计数与临界区中断开关（`PRIMASK`）。
3. **选择精度、控制路径、电角度源与内环模式**：
   - 无 FPU 芯片设 `FOC_USE_FLOAT=0`（默认 `FOC_FIXED_SATURATE=1` 防溢出）；低主频芯片可设 `FOC_SPEED_EST_DIV=4U`；
   - 编译期通过 `-DFOC_CTRL_PATH=CASCADE_PID` / `HYBRID_LQR` / `ADRC` 选择控制路径；
   - 无电流采样硬件设 `FOC_ENABLE_CURRENT_LOOP=0` 或运行期调用 `foc_controller_set_voltage_model(&app.motor, true)`；
   - 初始化 `foc_app_hw_t` 时指定 `elec_sensor_type = FOC_ELEC_SENSOR_ENCODER` 或 `FOC_ELEC_SENSOR_LINEAR_HALL`（或直接挂载 `obs_flux` / `obs_smo` / `sensor_redundancy`）。
4. **挂载入口函数**：
   - ADC 注入中断调用 `foc_app_fast_isr(&g_app)`；
   - 1 kHz 定时器中断调用 `foc_app_medium_isr(&g_app)`；
   - `main()` 主循环调用 `foc_app_slow_loop(&g_app)`。