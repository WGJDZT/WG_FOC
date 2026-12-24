<div align="center">

# WG_FOC

**纯 C99、硬件解耦、支持浮点 / IQ 定点双精度的永磁同步电机（PMSM / BLDC）矢量控制框架**

![Language](https://img.shields.io/badge/Language-C99-00599C?style=flat-square&logo=c)
![Style](https://img.shields.io/badge/Style-Linux%20Kernel-FCC624?style=flat-square&logo=linux&logoColor=black)
![Precision](https://img.shields.io/badge/Math-Float%20%7C%20IQ20%20Fixed--Point-2EA043?style=flat-square)
![Protocol](https://img.shields.io/badge/Protocol-KPCD%20Rev4.4-FF6F00?style=flat-square)
![Build](https://img.shields.io/badge/Build-CMake%20%2B%20CTest-064F8C?style=flat-square&logo=cmake)

</div>

---

## 目录

- [核心特性](#核心特性)
- [总体分层架构](#总体分层架构)
- [编译期可选控制算法路径](#编译期可选控制算法路径)
- [FOC 控制与非线性补偿流程图](#foc-控制与非线性补偿流程图)
- [电机运行状态机](#电机运行状态机)
- [实时调度模型](#实时调度模型)
- [全速域传感器速度解算](#全速域传感器速度解算)
- [非线性补偿算法](#非线性补偿算法)
- [目录结构与模块索引](#目录结构与模块索引)
- [KPCD Rev4.4 串口协议速查](#kpcd-rev44-串口协议速查)
- [PC 端编译与仿真测试](#pc-端编译与仿真测试)
- [MCU 移植指南](#mcu-移植指南)

---

## 核心特性

- **纯 C99 与多实例、线程/中断安全设计**：全部算法模块以 `foc_motor_t *` 句柄传参，零动态内存分配（无 `malloc`）；遥测快照与目标指令写入经 `foc_hal_time_t` 临界区原子保护，避免跨中断撕裂；采用 Linux 风格按层组织的精简文件命名与根相对 `#include`。
- **编译期可插拔双控制算法路径**：`control/` 层将不同控制器按独立文件隔离，通过统一契约 [`control/ctrl_path.h`](control/ctrl_path.h) 与 `FOC_CTRL_PATH` 在编译期择一链接（零未用代码、零虚函数开销）：
  - **默认路径（`CASCADE_PID`）**：纯 PID 串级路径（[path_cascade_pid.c](control/path_cascade_pid.c)，位置 PID → 速度 PI → d/q 电流 PI）；
  - **混用 LQR 路径（`HYBRID_LQR`）**：外环全状态反馈 LQI/LQR（[lqr.c](control/lqr.c) + [path_hybrid_lqr.c](control/path_hybrid_lqr.c)，内置 2×2/3×3 离线 DARE 黎卡提求解自整定与加速度前馈）+ 内环 FOC d/q 电流环；后续可无痛扩展 ADRC / MPC / SMC 等独立路径文件。
- **浮点 / 定点编译期无缝切换**：通过 `FOC_USE_FLOAT` 一键在 `float`（带 FPU 主控）与 `int32_t` IQ 定点（无 FPU 主控，默认 IQ20，可配置 `FOC_FIXED_Q`）之间切换；快环与中环 ISR（含 LQR/PID 控制、速度解算、波形捕获与 BSP 电流重构模板）在定点模式下**零浮点指令**，无双精度软浮点库依赖，并通过 `foc_pos_t` 多圈结构体、饱和 `foc_div` 与 64 位 `foc_hypot`/`foc_sqrt_mul` 彻底消除溢出。
- **双电角度源兼容 + 低/中/高速全覆盖速度解算 + 无感预留**：
  - 有感方案同时兼容 **磁编码器 / 正交编码器**（SPI/I2C/ABZ）、**线性霍尔**（三路 120° / 两路 90°，含在线量程标定与断线检测）与 **开关霍尔**（6 扇区插值）；
  - 内置统一全速域自适应速度解算器 [`observer/speed_est`](observer/speed_est.h)：低速段采用有符号 M/T 事件测速与连续减速包络衰减抑制量化抖动，加减速/中高速段由转速与相位误差双触发快起缓降带宽并启用防溢出三阶加速度 ESO 消除稳态滞后，高速段支持飞车重同步与相位超前补偿；开关霍尔支持 6 扇区整周期均值融合与连续减速包络。
  - 预留 **SMO 滑模观测器**、**非线性磁链观测器** 与 **HFI 高频注入** 模块，默认宏裁剪关闭，按需开启。
- **全链路非线性补偿与自动标定**：内置 **死区补偿**（支持实测相电流或参考电流方向过零防抖）、**静摩擦 / 库仑 + 粘滞摩擦前馈补偿** 与 **齿槽转矩查表线性插值补偿（Anti-Cogging）**，并提供正反转均值消摩擦的齿槽自动标定状态机（`FOC_STATE_CALIB_ANTICOG`）。
- **完整控制模式、纵深安全保护与 KPCD Rev4.4 协议**：支持开环电压、电流力矩环、速度环、直接位置环、梯形规划位置模式与 **阻抗（混合）控制模式**；内置快/慢速过流、母线瞬时超压临时抑止与定时过欠压、过温、堵转、位置跟随超差保护；原生实现 KPCD Rev4.4 协议（端口 `#01/#05/#06/#08/#09/#0a`、`kpcd_regmap` 独立解耦与 Flash 稀疏默认表省 1.2 KB RAM）。
- **先仿真后上板**：内置 4 阶龙格-库塔（RK4）PMSM 物理仿真器，可在 PC 端完成三环、补偿与协议逐字节验证后再移植 MCU。

---

## 总体分层架构

```mermaid
flowchart TD
    subgraph APP_LAYER["应用与通信层"]
        APP["app/motor_app & param_store<br/>多模块装配 / 四类自校准钩子 / CRC32 掉电参数"]
        COMM["comm/kpcd_protocol + kpcd_regmap + scope<br/>KPCD Rev4.4 帧路由 / 稀疏默认寄存器表 / 零浮点波形捕获"]
    end

    subgraph CTRL_PATH_LAYER["可插拔控制算法路径层（control/，编译期择一链接）"]
        CONTRACT["control/ctrl_path.h<br/>统一控制路径契约（路径无关调用）"]
        PATH_PID["path_cascade_pid（默认）<br/>纯 PID 串级：位置 PID → 速度 PI → 电流 PI"]
        PATH_LQR["path_hybrid_lqr + lqr<br/>外环三态/二态 LQI(DARE 自整定) + 内环 FOC 电流环"]
        PATH_EXT["未来可扩展 path_adrc / path_mpc ..."]
    end

    subgraph CORE_LAYER["核心基础设施与安全层（纯 C99，硬件无关）"]
        CORE["core/<br/>controller 骨架 / traj 多圈规划 / fsm 状态机<br/>Clarke-Park / SVPWM / comp 补偿 / 防溢出数学库"]
        CALIB["calibration/<br/>ADC 零偏 / Rs-Ls 辨识 / 编码器对齐 / 齿槽双向自标定"]
        PROT["protection/<br/>32 位故障位图 / 快慢过流-超压抑止-过温-堵转-跟随超差"]
    end

    subgraph OBS_LAYER["传感器与观测器层（统一 sensor_if 接口）"]
        SPD["speed_est<br/>低/中/高速 M/T + 自适应三阶 ESO 速度解算"]
        ENC["encoder<br/>磁编 / 正交编（CPR 自适配）"]
        LHALL["linear_hall<br/>三路120° / 两路90° 线性霍尔"]
        HALL["hall<br/>开关霍尔（6 扇区整周期均值 + 减速包络）"]
        SLESS["obs_smo / flux / hfi<br/>无感观测器（宏预留）"]
    end

    subgraph HW_LAYER["硬件抽象与平台移植层"]
        HAL["hal/<br/>hal_pwm / hal_adc / hal_encoder / hal_time 纯接口契约"]
        BSP["bsp/template & bsp/&lt;mcu&gt;<br/>具体 MCU 外设驱动实现（含定点零浮点 ADC 模板）"]
        SIM["tests/sim_pmsm<br/>PC 端 RK4 PMSM 物理仿真器"]
    end

    APP --> CORE
    APP --> COMM
    APP --> CALIB
    COMM --> CORE
    CORE --> CONTRACT
    CONTRACT -. 默认编译路径 .-> PATH_PID
    CONTRACT -. HYBRID_LQR 编译路径 .-> PATH_LQR
    CONTRACT -. 扩展路径 .-> PATH_EXT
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

## 编译期可选控制算法路径

通过 `CMake` 选项 `-DFOC_CTRL_PATH=...` 或 `foc_config.h` 宏 `FOC_CTRL_PATH` 在编译期择一链接，未选中的控制器既不占用 Flash 也不占用 `foc_motor_t` RAM：

| 编译路径值 | 对应实现文件 | 算法结构与适用场景 |
| :--- | :--- | :--- |
| **`CASCADE_PID`（默认）** | [control/path_cascade_pid.c](control/path_cascade_pid.c) + [control/pid.c](control/pid.c) + [control/current_loop.c](control/current_loop.c) | 经典三环串级（位置 PID → 速度 PI → 电流 d/q PI），参数物理意义直观、与 KPCD 寄存器 1:1 映射，通用性最强 |
| **`HYBRID_LQR`** | [control/path_hybrid_lqr.c](control/path_hybrid_lqr.c) + [control/lqr.c](control/lqr.c) + [control/current_loop.c](control/current_loop.c) | 外环全状态反馈 LQI/LQR（统一协调位置误差、速度阻尼、积分抗扰与轨迹加速度前馈，内置离线 2×2/3×3 DARE 黎卡提求解自整定）+ 内环 FOC d/q 电流环 |
| **自定义扩展（如 ADRC / MPC）** | 新增 `control/path_<name>.h/.c` 实现 [control/ctrl_path.h](control/ctrl_path.h) 契约 | 无需改动 `core/controller.c`、`comm/kpcd_regmap.c` 与 `app/motor_app.c`，在 `CMakeLists.txt` 与 `foc_config.h` 注册路径即可 |

---

## FOC 控制与非线性补偿流程图

```mermaid
flowchart LR
    REF["目标指令<br/>位置 / 速度 / 力矩 / 阻抗"] --> TRAJ["公共梯形轨迹规划<br/>core/traj (pos, vel, accel)"]
    TRAJ --> OUTER{"编译期可选外环路径<br/>CASCADE_PID: 位置PID→速度PI<br/>HYBRID_LQR: 状态反馈 LQI+加速度前馈"}
    OUTER --> SUM_IQ(("＋"))

    FRIC["静摩擦 + 库仑 + 粘滞<br/>摩擦前馈 core/comp"] --> SUM_IQ
    COG["齿槽转矩查表插值<br/>Anti-Cogging LUT"] --> SUM_IQ

    SUM_IQ -->|"Iq_ref（限幅）"| CURR["内环 d/q 电流控制<br/>control/current_loop<br/>解耦前馈 + 圆形电压限幅"]
    CURR -->|"Ud, Uq"| IPARK["反 Park 变换"]
    IPARK -->|"Uα, Uβ"| SVPWM["SVPWM 调制<br/>7 段 / 5 段"]
    SVPWM --> DT["死区补偿<br/>实测/参考电流平滑过零"]
    DT -->|"Ta, Tb, Tc"| INV["逆变器 & PMSM"]

    INV -->|"Ia, Ib, Ic"| ADC["ADC 采样与三电阻重构"]
    ADC --> CLARKE["Clarke 变换"]
    CLARKE -->|"Iα, Iβ"| PARK["Park 变换"]
    PARK -->|"Id, Iq"| CURR

    INV -->|"转子位置"| SENS{"电角度源与全速域测速<br/>磁编 / 线性霍尔 / 开关霍尔"}
    SENS -->|"θe, ωe"| PARK
    SENS -->|"θe"| IPARK
    SENS -->|"θm, ωm"| OUTER
    SENS -->|"θm"| COG
    SENS -->|"ωm"| FRIC
```

---

## 电机运行状态机

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> CALIB_OFFSET: 请求 ADC 零偏校准
    IDLE --> CALIB_MOTOR: 请求 Rs / Ls 辨识
    IDLE --> CALIB_ENCODER: 请求编码器/霍尔对齐
    IDLE --> CALIB_ANTICOG: 请求齿槽转矩双向标定
    IDLE --> ALIGN: 请求预定位 / 无感启动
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
| **Fast Loop（快环）** | 16 ~ 40 kHz | PWM 谷底触发 ADC 注入中断 | 相电流采样重构（定点零浮点）→ 快速过流保护 → Clarke → 磁编/线性霍尔电角度与全速域速度解算 → 母线瞬时超压临时抑止 → 摩擦+齿槽前馈 → d/q 电流环 → 反 Park → SVPWM + 死区补偿 → 写 CCR → 原始波形零浮点捕获 |
| **Medium Loop（中环）** | 1 ~ 4 kHz | 定时器中断或快环分频 | 温度采样与功率守恒母线电流估算 → 过欠压/慢速过流/过温/堵转/跟随超差监测 → 状态机流转 → 多圈梯形规划 / 位置环 / 速度环 / 阻抗模式 / 齿槽标定扫描 → 纯整数微秒推进 KPCD 延时回复与通讯超时计时 |
| **Slow Loop（慢环）** | 10 ~ 200 Hz | `main()` 主循环 / RTOS 任务 | 临界区原子抓取遥测 → KPCD 串口帧解析、条件查找错峰回包 → VOFA+ 波形浮点转换与发送 → CRC32 参数表写入 Flash |

---

## 全速域传感器电角度锁相与速度解算

针对磁编码器/ABZ 编码器、线性霍尔与开关霍尔，框架将**电角度平滑锁相（PLL）**与**低/中/高速全覆盖测速**有机结合：

| 传感器类型 | 实现文件 | 电角度解算（含 PLL 锁相） | 全速域速度解算 |
| :--- | :--- | :--- | :--- |
| **磁编 / ABZ 编码器** | [observer/encoder.c](observer/encoder.c)<br>[observer/speed_est.c](observer/speed_est.c) | 原始机械角 $\times N_p - \theta_{\text{off}}$ + 1.5 拍相位超前补偿（`phase_lead_s`），多圈无溢出计数 | CPR 自动推导 2-LSB M/T 低速死区 + 转速/误差双触发自适应带宽三阶 ESO（快起缓降 + 飞车重同步） |
| **线性霍尔（3 路 120° / 2 路 90°）** | [observer/linear_hall.c](observer/linear_hall.c)<br>[observer/speed_est.c](observer/speed_est.c) | 归一化 Clarke / 正交 `atan2` 解算原始角，再经**独立高速正交 PLL**（`angle_pll`，默认 120 Hz，与测速带宽解耦）抑制 ADC 噪声与空间谐波 + 1.5 拍相位超前 | 独立全速域自适应 M/T + 三阶 ESO（默认 12~100 Hz），兼顾低速静噪与动态无滞后 |
| **三路开关霍尔（6 扇区）** | [observer/hall.c](observer/hall.c) | 6 扇区解码 + **扇区安全窗（±35°）约束自适应正交 PLL**（`hall_step_pll`，正交鉴相 $\sin(\theta_{\text{ref}}-\theta_{\text{pll}})$ + 6 扇区速度锚定 + 换向/失锁重同步），消除 60° 换相跳变与电流纹波 | 低速单扇区 M/T（支持可选硬件微秒捕获 `read_hall_period_us`）+ 中高速 6 扇区 360° 整周期滑动均值 + 1.25× 减速包络归零 |

---

## 非线性补偿算法

所有补偿逻辑集中实现于 [core/comp.h](core/comp.h) / [core/comp.c](core/comp.c)，默认关闭，标定后可独立开启：

| 补偿算法 | 原理与工程处理 | 关键接口 / 寄存器 |
| :--- | :--- | :--- |
| **死区补偿** | 根据死区时间与载波频率计算 $\Delta D = t_{\text{dead}} \cdot f_{\text{pwm}}$，在三相占空比上叠加 $\Delta D \cdot \text{sat}(i_{\text{phase}} / I_{\text{th}})$，过零区线性平滑过渡；支持切换至**参考电流方向模式**消除轻载采样噪声抖动。 | `foc_comp_set_deadtime()`<br>`foc_comp_set_deadtime_ref_mode()` |
| **静摩擦 / 动摩擦补偿** | 静止且存在意图运动力矩时施加静摩擦突破前馈 $I_{\text{static}}$；低速区 `[0, speed_th]` 按 Stribeck 曲线平滑过渡至库仑动摩擦 $I_{\text{coulomb}}$，高速叠加粘滞摩擦 $K_v \cdot \omega_m$。 | `foc_comp_set_friction()`<br>`foc_comp_calc_friction_iq()` |
| **齿槽转矩补偿** | 将机械单圈 `[0, 2π)` 划分为 `FOC_ANTICOG_LUT_SIZE`（默认 256 点）归一化 `int8_t` 查表，快环按机械角线性插值输出前馈 $I_{q,\text{cog}}$；内置正反转均值消摩擦自动标定状态机，带 Modbus CRC16 校验。 | `foc_app_start_anticog_calib()`<br>`foc_comp_anticog_set_table()`<br>KPCD `0x00E0..0x00E6` (`anticog_*`) |

---

## 目录结构与文件功能总览

```text
WG_FOC/
├── CMakeLists.txt                   # 顶层构建脚本（支持 -DFOC_USE_FLOAT 与 -DFOC_CTRL_PATH）
├── foc_config.h                     # 全局编译期宏开关（精度、定点饱和、控制路径、弱磁、陷波、MTPA、再生限流、温升降额、Rs 温补、测速分频、INL、波形队列深度、功能裁剪）
├── .clang-format                    # Linux 内核 C 代码风格配置
│
├── core/                            # 【核心基础设施层】纯 C99，硬件无关且与具体控制算法解耦
│   ├── types.h                      # 基础类型、零双精度 IQ 定点原语（饱和乘/除）、多圈 foc_pos_t 与枚举
│   ├── math_util.h / .c             # 单次互补查表 2× 提速 sin/cos、三阶定点 atan2、防溢出 hypot/sqrt_mul、多圈位置、CRC16、正交 PLL
│   ├── transform.h / .c             # 等幅值 Clarke / Park / 反变换
│   ├── svpwm.h / .c                 # 7 段/5 段 SVPWM、六边形等相角过调制与死区补偿
│   ├── comp.h / .c                  # 死区（实测/参考电流）、静/动摩擦、齿槽转矩查表插值补偿
│   ├── traj.h / .c                  # 公共无溢出多圈梯形 / 精确 7 段式在线无超调 S 型轨迹规划器（含加速度前馈）
│   ├── fsm.h / .c                   # 电机运行状态机（含四类自校准态与故障停机）
│   └── controller.h / .c            # 单轴 FOC 总控调度（临界区锁、无扰切模式、2 级陷波、MTPA、再生限流、温升软降额与 Rs 铜阻在线温补）
│
├── control/                         # 【独立控制器与编译期可选控制路径层】
│   ├── ctrl_path.h                  # 控制路径统一契约（电流/速度/位置/阻抗，编译期择一绑定，零虚函数开销）
│   ├── pid.h / .c                   # 独立积木：离散 PID（条件钳位/回算抗饱和、微分低通、前馈）
│   ├── current_loop.h / .c          # 独立积木：d/q 电流环（极零点自整定、解耦、d 轴优先动态圆限幅、可选弱磁）
│   ├── notch.h / .c                 # 独立积木：2 级级联机械谐振抑制二阶陷波滤波器（DF-II 转置零浮点）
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
│   ├── obs_{smo,flux,hfi}.h / .c    # 预留无感观测器（滑模动态 LPF+相位滞后补偿 / 归一化非线性磁链 / 高频注入+N/S 极性判别）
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
│   ├── fault.h / .c                 # 32 位故障位图、锁存与清除管理
│   └── monitor.h / .c               # 快/慢过流、超压瞬时抑止与定时过欠压、再生限流、功率管/绕组温升软降额、过温、堵转与跟随超差
│
├── hal/                             # 【硬件抽象接口层】纯头文件契约
│   └── hal_{pwm,adc,encoder,time}.h # PWM、ADC、编码器/霍尔（含硬件周期捕获）、微秒时间与临界区接口
│
├── bsp/                             # 【板级移植模板与参考实现】
│   ├── template/                    # 最小编译验证桩模板（bsp_board_cfg.h, bsp_*.c）
│   └── stm32g4/                     # STM32G4 (G431/G474) 参考 BSP（TIM1 PWM + ADC 注入 + SPI 磁编 + Hall 捕获）
│
├── comm/                            # 【通信与调试层】
│   ├── comm_if.h                    # UART/RS-485/USB/CAN 传输抽象接口
│   ├── kpcd_regmap.h / .c           # KPCD Rev4.4 寄存器表、Flash 稀疏默认表（省 1.2 KB RAM）与临界区双向同步
│   ├── kpcd_protocol.h / .c         # KPCD 帧重组、端口路由、错峰条件查找与超时看门狗
│   └── scope.h / .c                 # VOFA+ JustFloat 波形上报（快环零浮点 8 帧无锁 SPSC 环形队列、慢环批量发送）
│
├── app/                             # 【应用集成层】
│   ├── param_store.h / .c           # 带 CRC32 的掉电参数表 v2（支持控制路径 ID 校验、LQR 与摩擦参数持久化）
│   ├── motor_app.h / .c             # 单轴顶层装配入口（电角度源切换、1.5 拍相位超前、掉电参数还原与四类校准）
│   └── dual_motor.h / .c            # 双轴 FOC 错相 180° 同步调度、跨轴故障联动急停与总母线电流估算
│
├── .github/workflows/ci.yml         # GitHub Actions CI（六矩阵构建、零浮点指令断言与 clang-format 检查）
│
└── tests/                           # 【PC 仿真与单元测试】
    ├── sim_pmsm.h / .c              # RK4 PMSM 连续物理模型（含编码器与线性霍尔模拟）
    ├── test_transform_svpwm.c       # 数学库、变换、SVPWM、PID、补偿、S 型轨迹、温升降额、Rs 温补与 VOFA+ 队列单测
    ├── test_closedloop.c            # 磁编 + 3路/2路线性霍尔完整闭环仿真测试
    ├── test_kpcd_protocol.c         # KPCD Rev4.4 官方文档十六进制报文逐字节测试
    └── test_sensorless_calib.c      # 无感磁链/SMO 启动切环抗扰 + 离线 Rs/Ls、编码器对齐与惯量 J 辨识端到端物理仿真测试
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

> 常用控制寄存器：`0x0400 state`（0 悬空 / 1 电压开环 / 2 电流环 / 3 速度环 / 4 位置环 / 5 梯形规划 / 6 阻抗模式）、`0x0150 tp_pos`、`0x0440 tgt_pos`、`0x0444 tgt_speed`、`0x0448 tgt_iq`、`0x00B0..0x00BD` 线性霍尔标定、`0x00E0..0x00E6` 消齿槽转矩、`0x0480..0x04A4` 实时遥测。

---

## PC 端编译与仿真测试

```bash
# 1. 默认纯 PID 串级路径（单精度浮点）
cmake -S . -B build_pid_float -DFOC_USE_FLOAT=ON -DFOC_CTRL_PATH=CASCADE_PID
cmake --build build_pid_float
ctest --test-dir build_pid_float --output-on-failure

# 2. 默认纯 PID 串级路径（IQ20 定点，模拟无 FPU MCU）
cmake -S . -B build_pid_fixed -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=CASCADE_PID
cmake --build build_pid_fixed
ctest --test-dir build_pid_fixed --output-on-failure

# 3. 混用 LQR 路径（外环 LQI + 内环 FOC 电流环，浮点 / 定点均可切换）
cmake -S . -B build_lqr_fixed -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=HYBRID_LQR
cmake --build build_lqr_fixed
ctest --test-dir build_lqr_fixed --output-on-failure

# 4. 线性自抗扰 ADRC 路径（位置 PID -> 速度 LADRC + 内环 FOC 电流环）
cmake -S . -B build_adrc_fixed -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=ADRC
cmake --build build_adrc_fixed
ctest --test-dir build_adrc_fixed --output-on-failure

# 5. 按需裁剪/组合全部功能宏（示例：开启无感+弱磁，关闭不需要的扩展模块）
cmake -S . -B build_custom -DFOC_USE_FLOAT=OFF -DFOC_CTRL_PATH=CASCADE_PID \
      -DCMAKE_C_FLAGS="-DFOC_ENABLE_SMO=1 -DFOC_ENABLE_FLUX_OBS=1 -DFOC_ENABLE_HFI=1 -DFOC_ENABLE_FIELD_WEAKENING=1"
cmake --build build_custom
ctest --test-dir build_custom --output-on-failure
```

---

## 静态内存占用基线（RAM）

以下为默认开启全部有感模块、64 点编码器 INL 表、256 点齿槽补偿表、2 级陷波器、温升软降额、KPCD 协议与 VOFA+ 8 帧无锁 SPSC 波形队列时的核心结构体占用（64 位主机实测，32 位 ARM Cortex-M 上因指针由 8B 缩为 4B，总 RAM 还将减少约 200~300 字节）：

| 编译配置 | `foc_ctrl_path_t` | `foc_motor_t`（纯核控） | `foc_app_t`（含协议/校准/波形） | `foc_nv_params_t`（Flash 参数表 v2） |
| :--- | :---: | :---: | :---: | :---: |
| **`CASCADE_PID`（浮点 / IQ20 定点）** | 268 B | 1112 B | 6320 B | 92 B |
| **`HYBRID_LQR`（浮点 / IQ20 定点）** | 232 B | 1080 B | 6288 B | 92 B |
| **`ADRC`（浮点 / IQ20 定点）** | 252 B | 1096 B | 6304 B | 92 B |

> 全工程零动态内存分配（无 `malloc`/`free`）；实际产品固件可在 `foc_config.h` 中按需开关 `FOC_ENABLE_SCOPE` / `FOC_SCOPE_RING_DEPTH` / `FOC_ENABLE_COMP` / `FOC_ENABLE_NOTCH` / `FOC_ENABLE_MTPA` / `FOC_ENABLE_REGEN_LIMIT` / `FOC_ENABLE_THERMAL_DERATING` / `FOC_ENABLE_RS_TEMP_COMP` / `FOC_SPEED_EST_DIV` / `FOC_ENABLE_ENC_INL` / `FOC_ENABLE_FIELD_WEAKENING` 自由组合裁剪。

---

## MCU 移植指南

1. **参考或复制模板**：可直接参考 [bsp/stm32g4/](bsp/stm32g4/README.md) 的 STM32G4 完整外设接入示例，或拷贝 `bsp/template/` 为 `bsp/<your_mcu>/`，在 `bsp_board_cfg.h` 中填入采样电阻、运放增益、母线分压与 PWM 频率。
2. **实现 4 个外设驱动**：
   - `bsp_pwm.c`：三相互补中心对齐 PWM 占空比更新与 MOE 使能/封锁；
   - `bsp_adc.c`：PWM 谷底触发 ADC 注入采样与三电阻/双电阻电流重构；
   - `bsp_encoder.c`：SPI/I2C/ABZ 磁编读取、线性霍尔 ADC 通道读取，或可选霍尔硬件捕获周期回调（`read_hall_period_us`）；
   - `bsp_time.c`：微秒计数与临界区中断开关（`PRIMASK`）。
3. **选择精度、控制路径与电角度源**：
   - 无 FPU 芯片在编译选项或 `foc_config.h` 中设 `FOC_USE_FLOAT=0`（默认开启 `FOC_FIXED_SATURATE=1` 防乘法溢出回卷）；
   - 高速拓速场景可在 `foc_config.h` 中开启 `FOC_ENABLE_FIELD_WEAKENING=1` 启用电压裕度弱磁控制；
   - 编译期通过 `-DFOC_CTRL_PATH=CASCADE_PID`（默认）或 `-DFOC_CTRL_PATH=HYBRID_LQR` 选择对应控制路径（非 CMake IDE 可直接配置 `FOC_CTRL_PATH` 宏并加入对应 `control/path_*.c`）；
   - 初始化 `foc_app_hw_t` 时指定 `elec_sensor_type = FOC_ELEC_SENSOR_ENCODER` 或 `FOC_ELEC_SENSOR_LINEAR_HALL`。
4. **挂载入口函数**：
   - ADC 注入中断调用 `foc_app_fast_isr(&g_app)`；
   - 1 kHz 定时器中断调用 `foc_app_medium_isr(&g_app)`；
   - `main()` 主循环调用 `foc_app_slow_loop(&g_app)`。