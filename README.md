<div align="center">

# WG_FOC

**纯 C99、硬件解耦、支持浮点 / IQ20 定点双精度、三大编译期控制路径可插拔与双内环（电流闭环 / 电机稳态模型）兼容的永磁同步电机（PMSM / BLDC）矢量控制框架**

![Language](https://img.shields.io/badge/Language-C99-00599C?style=flat-square&logo=c)
![Style](https://img.shields.io/badge/Style-Linux%20Kernel-FCC624?style=flat-square&logo=linux&logoColor=black)
![Precision](https://img.shields.io/badge/Math-Float%20%7C%20IQ20%20Fixed--Point-2EA043?style=flat-square)
![Control](https://img.shields.io/badge/Control-PID%20%7C%20LQR%20%7C%20ADRC-8B5CF6?style=flat-square)
![Protocol](https://img.shields.io/badge/Protocol-KPCD%20Rev4.4%20%7C%20CAN%20MIT-FF6F00?style=flat-square)
![Build](https://img.shields.io/badge/Build-CMake%20%2B%20CTest-064F8C?style=flat-square&logo=cmake)

<a href="hardware/WG-Dual-R5/02_Drawings/look-front.png">
  <img src="hardware/WG-Dual-R5/02_Drawings/look-front.png" width="560" alt="WG Dual FOC R5 三维装配图，顶边从左到右是 A 轴电机、A 轴编码器、B 轴编码器、B 轴电机，左侧为电源和 RS-485，右侧为 CAN，底边为 USB-C">
</a>

**[WG Dual FOC R5 双轴控制板](hardware/WG-Dual-R5/)** · AT32F435RGT7 · 最高 288 MHz · 12–24 V DC · 99 × 98 mm

<sub>三维装配渲染图 · 工程样板，尚未投板验证 · 点击图片查看原图</sub>

[硬件参数](#r5-双轴控制板) · [接口与线序](#电机与反馈接口) · [通信与调试](#通信与调试接口) · [嘉立创工程](hardware/WG-Dual-R5/01_EDA/WG-Dual-R5-JLCEDA.zip?raw=true) · [原理图](hardware/WG-Dual-R5/02_Drawings/Schematic.pdf) · [软件框架](#核心特性)

</div>

---

## 目录

- [R5 双轴控制板](#r5-双轴控制板)
  - [电机与反馈接口](#电机与反馈接口)
  - [通信与调试接口](#通信与调试接口)
- [核心特性](#核心特性)
- [总体分层架构](#总体分层架构)
- [控制路径详解（逐条剖析）](#控制路径详解逐条剖析)
  - [一、控制路径编译期架构与选型总览](#一控制路径编译期架构与选型总览)
  - [二、外环路径 1：CASCADE_PID（纯 PID 串级，默认）](#二外环路径-1cascade_pid纯-pid-串级默认)
  - [三、外环路径 2：HYBRID_LQR（全状态反馈 LQI + DARE 自整定）](#三外环路径-2hybrid_lqr全状态反馈-lqi--dare-自整定)
  - [四、外环路径 3：ADRC（位置 PID + 速度一阶 LADRC 自抗扰）](#四外环路径-3adrc位置-pid--速度一阶-ladrc-自抗扰)
  - [五、公共特殊模式与中环后处理链路（阻抗 / 力矩 / 陷波 / MTPA / 再生 / 降额）](#五公共特殊模式与中环后处理链路阻抗--力矩--陷波--mtpa--再生--降额)
  - [六、内环双路径：高带宽电流闭环 vs 无电流环电机稳态模型](#六内环双路径高带宽电流闭环-vs-无电流环电机稳态模型)
  - [七、三大外环路径横向对比与工程选型指南](#七三大外环路径横向对比与工程选型指南)
- [FOC 全链路控制与非线性补偿流程图](#foc-全链路控制与非线性补偿流程图)
- [电机运行状态机（含飞车无冲击启动）](#电机运行状态机含飞车无冲击启动)
- [实时调度模型](#实时调度模型)
- [全速域传感器电角度锁相与速度解算](#全速域传感器电角度锁相与速度解算)
- [非线性补偿、单电阻移相与故障黑匣子](#非线性补偿单电阻移相与故障黑匣子)
- [编译期功能宏裁剪速查表](#编译期功能宏裁剪速查表)
- [目录结构与文件功能总览](#目录结构与文件功能总览)
- [通信协议与板级支持包（KPCD / CAN MIT / CDFOC v4.3.1）](#通信协议与板级支持包kpcd--can-mit--cdfoc-v431)
- [PC 端编译与物理仿真验收](#pc-端编译与物理仿真验收)
- [静态内存占用基线（RAM）与 MCU 算力评估](#静态内存占用基线ram与-mcu-算力评估)
- [MCU 移植指南](#mcu-移植指南)

---

## R5 双轴控制板

R5 用一颗主控驱动两台三相 PMSM / BLDC 电机。两轴共用直流母线，各有独立的三相桥、电流采样、反馈接口和故障关断电路。每轴可选 SPI 磁编码器、ABZ 增量编码器或数字霍尔，也可用相电流和母线电压做无感观测。

[硬件资料首页](hardware/WG-Dual-R5/) · [四层走线](hardware/WG-Dual-R5/02_Drawings/Layers.pdf) · [装配位号](hardware/WG-Dual-R5/02_Drawings/Assembly.pdf) · [BOM 与贴装坐标](hardware/WG-Dual-R5/04_BOM/) · [制板要求](hardware/WG-Dual-R5/03_CAM/) · [首件检查表](hardware/WG-Dual-R5/02_Drawings/Bringup.pdf)

| 硬件参数 | R5 设计 |
|---|---|
| 主控 | [雅特力 AT32F435RGT7](https://www.arterychip.com/en/product/AT32F435.jsp)，LQFP64，Cortex-M4F，单精度 FPU，最高 288 MHz，1 MB Flash，默认 384 KB SRAM |
| PCB | 99 × 98 mm，四层，板厚 1.6 mm，内外层均为 1 oz 铜。卧插连接器及插头需在板框外留空间 |
| 供电 | J6 输入 12–24 V DC，11 颗 220 µF / 50 V 母线电容。LMR51610 降压至 5 V，TLV1117LV33 提供 3.3 V |
| 功率级 | 每轴 1 颗 [DRV8323H](https://www.ti.com/product/DRV8323) 和 6 颗 S125N06F MOSFET，采用 3 路 PWM 控制。两轴按 20 kHz 中心对齐 PWM 设计 |
| 相电流 | 每轴 3 个 5 mΩ 低侧分流电阻，标称增益 10 V/V，灵敏度 50 mV/A。三个 12 位 ADC 同步采集同一轴的 U、V、W 相电流，先 A 轴再 B 轴 |
| 慢速采样 | PC2 采集母线电压，PC0 / PC1 测 A / B 轴电机温度，PC3 / PA6 测 A / B 轴功率区板温。连同六路相电流，共 11 路信号接入片内 ADC |

> **每轴 10 A 是正弦相电流有效值的设计目标。** 双轴连续带载、堵转和温升尚待实测。[散热分析](hardware/WG-Dual-R5/02_Drawings/Cooling.pdf)按风冷、绝缘导热垫与共用铝底板建模。J6 初步按两轴及附件合计平均电流不超过 18 A 规划，需外接限流、熔断、防反接、预充、放电、回灌吸能和独立断电措施。详见[供电与保护](hardware/WG-Dual-R5/06_Checks/Power_limits.md)。

### 电机与反馈接口

按上图方向看，**板顶由左到右为 J2、J7、J8、J3**。三相输出采用 AMASS MR60PW-M.G.B 卧插，反馈和测温共用 JST ZH 1.5 mm 八芯卧插。J6 是左侧的主电源焊线位，1 脚接直流正极，2 脚接地。下表按板端脚号列出，制作线束时请对照[插口正视图](hardware/WG-Dual-R5/02_Drawings/Wiring-01-03.pdf)和[对插件清单](hardware/WG-Dual-R5/04_BOM/Harness_parts.csv)。

| 功能 | A 轴 | B 轴 |
|---|---|---|
| 三相输出 | J2，1 / 2 / 3 脚为 U / V / W | J3，1 / 2 / 3 脚为 U / V / W |
| 反馈与测温 | J7，SPI1 | J8，SPI3 |
| PWM 通道 CH1 / CH2 / CH3 | TMR4，PB6 / PB7 / PB8 对应 W / V / U | TMR1，PA8 / PA9 / PA10 对应 W / V / U |
| 使能 EN / 低有效故障输入 | PC4 / PC14 | PC8 / PC7 |

**J7 和 J8 在 SPI 模式下线序相同，切换到 ABZ 或数字霍尔时线序不同。** 两座均用 3.3 V 单端信号，每轴传感器供电按 40 mA 预算。每轴独立选择一种反馈模式，差分编码器和线性霍尔需要外部接口电路。

| 脚号 | 两轴 SPI | J7 · ABZ / 霍尔 | J8 · ABZ / 霍尔 |
|:---:|---|---|---|
| 1 | 3.3 V | 3.3 V | 3.3 V |
| 2 | GND | GND | GND |
| 3 | CS，低有效 | Z / H3 | A / H1 |
| 4 | SCK | 留空 | B / H2 |
| 5 | MISO，编码器输出 | A / H1 | Z / H3 |
| 6 | MOSI，主控输出 | B / H2 | 留空 |
| 7 | NTC 回线，板上接地 | NTC 回线 | NTC 回线 |
| 8 | 电机 NTC 输入 | PC0 | PC1 |

7、8 脚跨接与电机绕组绝缘的 NTC，默认按 10 kΩ、B3950 换算。无感模式可只接这两脚保留测温。双轴适配示例默认检查两只电机探头和两路板温。详见[逐芯核线表](hardware/WG-Dual-R5/04_BOM/Harness_Check.csv)和[主控引脚表](hardware/WG-Dual-R5/05_WG_FOC/U1_Pinout.csv)。

### 通信与调试接口

左右两侧均用 Molex Mini-SPOX 2.50 mm 四芯卧插座。同侧两个插座共用一条总线，便于串接下一块板。通信与调试口共地，未做电气隔离。**左侧 1 脚在上，右侧 1 脚在下。**

| 总线 | 板端插座 | 1 → 4 脚 | 读图方向 |
|---|---|---|---|
| RS-485 | J1 / J10 | V、GND、485A、485B | 左侧从上往下 |
| CAN | J11 / J12 | V、GND、CANL、CANH | 右侧从下往上 |

- **RS-485**　主控通过 SPI2 连接 U6 [CDCTL01A](https://dukelec.com/en/cdctl01a.html)，由它处理 CDBUS 仲裁、组帧和校验。U4 THVD1420 负责半双工差分收发。
- **CAN**　CAN2 通过 U7 TJA1051T/3 收发经典 CAN 2.0A/B 帧，最高 1 Mbit/s。主控不支持 CAN FD 帧。
- **级联供电**　四个 V 脚各经独立保险接 12–24 V 母线。每口下游辅助负载合计按不超过 1 A 规划。只通信时 1 脚留空，禁止从这里给电机供电或并联独立电源。
- **终端电阻**　JP1 对应 RS-485，JP2 对应 CAN。短接后接入 120 Ω，仅在各自总线的两端启用。
- **普通串口接入 RS-485**　默认装 U6，R80、R81、R82 留空。改用 USART3 直连 U4 时，须移除 U6、装入三只 0 Ω 电阻并换用匹配固件。两种装法互斥，见[装配说明](hardware/WG-Dual-R5/04_BOM/README.md)。

| 调试点 | 用法 |
|---|---|
| J5 · USB-C | CH343P 转 USART6。诊断程序按 115200 bit/s、8N1 每 250 ms 输出一行 CSV，可查母线电压、温度和故障。USB 不给主板供电 |
| J4 · SWD | 1–6 脚依次为 NRST、3.3 V 参考、GND、PA15、SWCLK、SWDIO。2 脚仅供读取参考电压。逻辑分析仪高阻输入接 4 脚，地线接 3 脚，用于测量中断脉宽 |
| D2 / D6 · 0603 指示灯 | D2 绿灯接 PB1，D6 红灯接 PB2。诊断程序每 250 ms 翻转绿灯，启动、故障锁存或板温越限时点亮红灯 |

[调试口与测点图](hardware/WG-Dual-R5/02_Drawings/Wiring-04.pdf) · [无电机上电诊断](hardware/WG-Dual-R5/05_WG_FOC/bench/README.md) · [双轴控制适配](hardware/WG-Dual-R5/05_WG_FOC/README.md) · [采样时序](hardware/WG-Dual-R5/06_Checks/Sampling.md)

- **首次调试**　R5 诊断程序保持两轴禁用。绿灯闪烁表示软件节拍在运行，PA15 默认标记 SysTick。测 FOC 中断用时，可在双轴控制中断入口拉高 PA15、退出前拉低，读取高电平脉宽。
- **闭环与停机**　R5 使用独立的 [AT32 适配代码](hardware/WG-Dual-R5/05_WG_FOC/)，闭环运行前仍需完成板级驱动、采样同步、传感器标定和保护验证。软件停机先撤两轴 EN，再停止 PWM 并清除命令。每轴保留独立硬件故障关断，板上没有 STOP 跳线。

---

## 核心特性

- **纯 C99、多实例、零动态分配与中断安全**：全部模块以 `foc_motor_t *` / `foc_app_t *` 句柄传参，零 `malloc`/`free`；遥测快照、控制模式与目标指令经 `foc_hal_time_t` 临界区原子保护；严格遵循 Linux 内核 C 风格（`.clang-format`），全仓 `.c` 函数覆盖统一格式中文 kernel-doc 注释并支持 `doxygen Doxyfile` 一键生成离线手册。
- **三大编译期可插拔控制算法路径 + 双内环兼容**：
  - 外环经统一契约 [control/ctrl_path.h](control/ctrl_path.h) 与 `FOC_CTRL_PATH` 编译期择一链接（零未用 Flash/RAM、零虚函数开销）：**`CASCADE_PID`（默认纯 PID 串级）**、**`HYBRID_LQR`（全状态反馈 LQI + 离线 DARE 黎卡提自整定）**、**`ADRC`（一阶 LADRC + 二阶 LESO 主动抗扰）**；
  - 内环同时支持 **常规高带宽 d/q 电流 PI 闭环**（极零点自整定、解耦、d 轴优先动态圆限幅、6 次谐波 Quasi-PR、可选弱磁）与 **无电流环 PMSM 稳态模型电压型 FOC**（编译期 `FOC_ENABLE_CURRENT_LOOP=0` 或运行期一键热切），电压直驱/开环/预定位均受稳态阻抗+反电势安全电压包络保护。
- **浮点 / IQ20 定点无缝切换 + CI 零浮点热路径强制断言**：通过 `FOC_USE_FLOAT` 一键切换单精度浮点与 `int32_t` IQ20 定点；定点模式下快/中环核心目标文件与热路径函数在 GitHub Actions CI 中通过 `objdump` 反汇编强制断言**零浮点指令**，配合 `foc_sin_cos` 单次互补查表 2× 提速、64 位 `foc_hypot`/`foc_sqrt_mul`、多圈无溢出 `foc_pos_t` 与 `FOC_SPEED_EST_DIV` 测速分频，无 FPU 芯片亦可稳定运行。
- **有感全覆盖 + 无感闭环切环 + 双模热备容错**：
  - 有感兼容 **磁编码器/ABZ**（64 点单圈 INL/偏心查表补偿）、**线性霍尔**（3 路 120° / 2 路 90°，独立高速正交 PLL 锁相与量程标定）、**开关霍尔**（6 扇区约束自适应正交 PLL + 硬件周期捕获接口）；
  - 无感内置 **归一化非线性磁链观测器（`obs_flux`）**、**滑模观测器（`obs_smo`，动态 LPF 相位滞后解析补偿 + 正反转自适应）** 与 **高频注入（`obs_hfi`，脉冲饱和 N/S 极性判别）**，并配套 [sensor_redundancy.c](observer/sensor_redundancy.c) 有感+无感热备无缝切环。
- **工业与机器人关节级完备生态**：
  - 公共 **T 型 / 精确 7 段式在线无超调 S 型** 多圈轨迹规划、**高速飞车无冲击启动**（`FOC_STATE_FLYING_START`）、**单电阻非对称移相采样重构**、死区/静动摩擦/256 点齿槽补偿、2 级机械谐振陷波、6 次谐波 Quasi-PR、IPMSM MTPA、再生限流、温升软降额、铜阻 $R_s(T)$ 在线温补、**三相断相/不平衡保护**、**64 帧故障黑匣子循环录波器**；
  - 原生实现 **KPCD Rev4.4 协议**、**机器人关节 CAN 8 字节 MIT 运控协议**、**VOFA+ 8 帧无锁 SPSC 波形队列**、**双轴 180° 错相调度**，并内置 **CDFOC v4.3.1（STM32G431 + DRV8323RS 3x PWM + TLE5014 15 位磁编 + CDCTL01A CDBUS RS-485）** 完整实机板级支持包。

---

## 总体分层架构

```mermaid
flowchart TD
    subgraph APP_LAYER["应用与通信层"]
        APP["app/motor_app + dual_motor + param_store<br/>单/双轴 180° 错相调度 / 六类自校准钩子 / CRC32 掉电参数表 v4（含齿槽+INL 表）"]
        COMM["comm/kpcd_protocol + kpcd_regmap + can_mit + scope<br/>KPCD Rev4.4（动态改参/复位）/ CAN 8B MIT / VOFA+ 8 帧无锁队列"]
    end

    subgraph CTRL_PATH_LAYER["可插拔控制算法路径层（control/，编译期择一链接）"]
        CONTRACT["control/ctrl_path.h<br/>统一控制路径契约（零虚函数开销）"]
        PATH_PID["path_cascade_pid（默认）<br/>纯 PID 串级：位置 PID → 速度 PI → 电流 PI"]
        PATH_LQR["path_hybrid_lqr + lqr<br/>外环三态/二态 LQI (DARE 自整定) + 内环 FOC 电流环"]
        PATH_ADRC["path_adrc + adrc<br/>位置 PID → 速度 LADRC (二阶 LESO) + 内环 FOC 电流环"]
        INNER_EXT["current_loop + notch + harmonic_pr<br/>d 轴优先圆限幅 / 弱磁 / 2 级陷波 / 6 次谐波 Quasi-PR"]
    end

    subgraph CORE_LAYER["核心基础设施与安全层（纯 C99，硬件无关）"]
        CORE["core/<br/>controller 总控 / motor_model 稳态模型 / single_shunt 单电阻移相<br/>traj 7 段 S-T 规划 / fsm 状态机 / Clarke-Park / SVPWM / comp 补偿"]
        CALIB["calibration/<br/>ADC 零偏 / Rs-Ls 辨识 / 编码器对齐 / 齿槽双向标定 / 正弦惯量 J 辨识"]
        PROT["protection/<br/>32 位故障位图 / 断相保护 / 再生限流 / 温升软降额 / 64 帧故障黑匣子"]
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
        BSP["bsp/template & bsp/stm32g4 & bsp/cdfoc_v4<br/>STM32G4 模板 / CDFOC v4.3.1 (DRV8323RS + TLE5014 + CDCTL01A CDBUS)"]
        SIM["tests/sim_pmsm<br/>PC 端 RK4 PMSM 连续物理仿真器"]
    end

    APP --> CORE
    APP --> COMM
    APP --> CALIB
    COMM --> CORE
    CORE --> CONTRACT
    CONTRACT -. "FOC_CTRL_PATH=1" .-> PATH_PID
    CONTRACT -. "FOC_CTRL_PATH=2" .-> PATH_LQR
    CONTRACT -. "FOC_CTRL_PATH=3" .-> PATH_ADRC
    PATH_PID --> INNER_EXT
    PATH_LQR --> INNER_EXT
    PATH_ADRC --> INNER_EXT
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

## 控制路径详解（逐条剖析）

`WG_FOC` 将控制算法解耦为 **“编译期外环路径 × 运行/编译期内环路径 × 工作模式”** 的正交组合架构：
- **外环控制路径**（运行在中环 `1 ~ 4 kHz`）：由 `FOC_CTRL_PATH` 在编译期三选一，分别对应独立源文件，彼此零代码耦合；
- **内环执行路径**（运行在快环 `16 ~ 40 kHz`）：由 `FOC_ENABLE_CURRENT_LOOP` 或运行期开关在 **高带宽 d/q 电流 PI 闭环** 与 **无电流环 PMSM 稳态模型** 之间自由选择；
- **公共后处理与前馈链路**：2 级机械谐振陷波、再生限流、IPMSM MTPA、温升软降额、摩擦/齿槽前馈、6 次谐波 Quasi-PR 与死区补偿对**全部控制路径透明复用**。

### 一、控制路径编译期架构与选型总览

顶层总控 [core/controller.c](core/controller.c) 仅依赖 [control/ctrl_path.h](control/ctrl_path.h) 声明的纯 C 函数契约，编译期通过 `CMake` 选项 `-DFOC_CTRL_PATH=...` 或 [foc_config.h](foc_config.h) 宏决定实际参与链接的 `.c` 文件：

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
| **链接源码** | [path_cascade_pid.c](control/path_cascade_pid.c) + [pid.c](control/pid.c) | [path_hybrid_lqr.c](control/path_hybrid_lqr.c) + [lqr.c](control/lqr.c) | [path_adrc.c](control/path_adrc.c) + [adrc.c](control/adrc.c) + [pid.c](control/pid.c) |
| **速度环算法** | 离散速度 PI（条件抗饱和） | 二态全状态反馈速度 LQI | 一阶 LADRC + 二阶扩张观测器 LESO |
| **位置环算法** | 多圈位置 PI → 串级速度 PI（含轨迹速度前馈） | 三态全状态反馈位置 LQI（直出 $I_q$，含速度+加速度前馈） | 多圈位置 PI → 串级速度 LADRC（含轨迹速度前馈） |
| **内环（快环）** | d/q 电流 PI 闭环 或 稳态电压模型 | d/q 电流 PI 闭环 或 稳态电压模型 | d/q 电流 PI 闭环 或 稳态电压模型 |
| **结构体 RAM** | `foc_ctrl_path_t` = **268 B** | `foc_ctrl_path_t` = **232 B** | `foc_ctrl_path_t` = **252 B** |

---

### 二、外环路径 1：`CASCADE_PID`（纯 PID 串级，默认）

**实现文件**：[control/path_cascade_pid.h](control/path_cascade_pid.h)、[control/path_cascade_pid.c](control/path_cascade_pid.c)、[control/pid.c](control/pid.c)

#### 1. 信号流与控制框图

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

#### 2. 核心算法与工程细节
- **无溢出多圈误差计算**：位置环输入不直接对绝对多圈角度做浮点减法，而是先调用 `foc_pos_diff_rad(active_ref, pos_fbk, FOC_POS_ERR_CLAMP)` 计算有界相对误差 $e_\theta \in [-100, +100]\,\text{rad}$，再送入 `pid_pos`，在 IQ20 定点下连续旋转数百万圈亦无溢出。
- **轨迹速度前馈**：开启 `traj.enabled` 后，[core/traj.c](core/traj.c) 输出平滑位置与速度 $(\theta_{\text{traj}}, \omega_{\text{traj}})$，位置环输出叠加速度前馈：
  $$\omega_{\text{cmd}} = \text{sat}_{\pm\omega_{\max}}\!\left(K_{p,\theta}\,e_\theta + K_{i,\theta}\!\int e_\theta\,dt + k_{\text{vff}}\,\omega_{\text{traj}}\right)$$
  默认 $k_{\text{vff}} = 1.0$，在恒速段大幅压缩跟随滞后误差。
- **速度环条件抗积分饱和（Conditional Clamping）**：[control/pid.c](control/pid.c) 在输出触及 $\pm I_{\max}$ 且误差继续同向推高饱和时冻结积分器，允许误差反向时立即退饱和，避免大阶跃或短时堵转后严重超调。
- **无扰切模式**：运行中在速度/位置/力矩/阻抗之间切换时，`foc_ctrl_path_reset_outer()` 自动用当前位置 `cur_pos` 与转速 `cur_speed` 对齐 `speed_ramp`、`speed_lpf` 与 `traj`，杜绝阶跃冲击。

#### 3. 默认参数与接口映射

| 组件 | 成员 | 默认值 | 通用调参 / KPCD 映射 |
| :--- | :--- | :--- | :--- |
| 位置环 `pid_pos` | `kp`, `ki`, 限幅 | `15.0 (rad/s)/rad`, `0.0`, `±speed_max` | `foc_ctrl_path_set_pos_gains(kp, ki)` ↔ KPCD `pid_pos` |
| 速度环 `pid_speed` | `kp`, `ki`, 限幅 | `0.15 A/(rad/s)`, `2.0 A/rad`, `±i_max` | `foc_ctrl_path_set_speed_gains(kp, ki)` ↔ KPCD `pid_speed` |
| 速度滤波 / 前馈 | `speed_lpf`, `vel_ff_gain` | 截止频率 `100 Hz` (`dt=1 ms`), 前馈 `1.0` | 直接访问 `path->speed_lpf` / `path->vel_ff_gain` |
| 内环 `current_loop` | `pid_id`, `pid_iq` | 按 `500 Hz` 带宽极零点自整定 | `foc_ctrl_path_set_current_gains()` ↔ KPCD `pid_i_sq` |

#### 4. 整定建议与适用场景
- **整定顺序**：① 辨识 $R_s/L_d/L_q$ → 极零点自整定电流环（带宽取载波频率的 `1/20 ~ 1/10`，如 20 kHz 下取 `500 ~ 1000 Hz`）；② 调速度环 `Kp` 至轻微超调后退 20%，再加 `Ki` 消静差；③ 调位置环 `Kp`（一般先保持 `Ki = 0` 靠速度环积分消静差，仅高静刚度定位时小幅增加 `Ki`）。
- **最适用场景**：通用伺服驱动、风机泵类、云台/滑台、需要与 KPCD 上位机 PID 寄存器 1:1 直观联调的工程。

---

### 三、外环路径 2：`HYBRID_LQR`（全状态反馈 LQI + DARE 自整定）

**实现文件**：[control/path_hybrid_lqr.h](control/path_hybrid_lqr.h)、[control/path_hybrid_lqr.c](control/path_hybrid_lqr.c)、[control/lqr.h](control/lqr.h)、[control/lqr.c](control/lqr.c)

`HYBRID_LQR` 打破了传统“位置环→速度环”两级串联的相位滞后瓶颈：**外环直接采用全状态反馈线性二次积分调节器（LQI），一步输出最优转矩电流指令 $I_{q,\text{ref}}$ 给内环 FOC 电流环**，同时内置离线双精度离散代数黎卡提方程（DARE）求解器，可直接衔接 [calib_inertia.c](calibration/calib_inertia.c) 辨识出的机械转动惯量 $J$ 与阻尼 $B$ 实现理论最优自整定。

#### 1. 信号流与控制框图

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

#### 2. 物理建模、精确离散化与 DARE 离线自整定
1. **机械轴动力学模型**（`foc_lqr_plant_t`）：
   $$J\,\frac{d\omega}{dt} + B\,\omega = K_t\,i_q, \qquad K_t = \frac{3}{2}\,N_p\,\psi_f$$
2. **精确零阶保持（ZOH）离散化**：在采样周期 $T_s$ 下，[control/lqr.c](control/lqr.c) 解析计算阻尼惯量比 $a = B/J$ 的积分核 $(\phi, \psi_1, \psi_2, \psi_3)$（当 $a T_s \le 10^{-4}$ 时自动切换三阶泰勒展开避免除以近零 $a$），分别构造：
   - **三态位置 LQI 状态向量** $x = [\,e_\theta,\; e_\omega,\; \int e_\theta\,dt\,]^T$（$3 \times 3$ 离散系统）；
   - **二态速度 LQI 状态向量** $x = [\,e_\omega,\; \int e_\omega\,dt\,]^T$（$2 \times 2$ 离散系统）。
3. **离线双精度 DARE 求解器**：调用 [`foc_path_lqr_design_pos()`](control/path_hybrid_lqr.c#L411-L417) 或 [`foc_path_lqr_design_speed()`](control/path_hybrid_lqr.c#L428-L434)（仅在初始化/调参时运行，绝不进入中断），以 `double` 精度迭代求解最小化代价泛函 $J_{\text{cost}} = \sum (x_k^T Q x_k + R u_k^2)$ 的离散黎卡提方程：
   $$K_k = (R + B^T P_k B)^{-1} B^T P_k A, \qquad P_{k+1} = Q + A^T P_k A - A^T P_k B K_k$$
   收敛后自动写入 $K_{\text{pos}}, K_{\text{vel}}, K_{\text{int}}$，并同步生成物理加速度前馈增益 $K_{\text{acc,ff}} = J / K_t$。
4. **在线运行控制律（中环零浮点）**：
   $$I_{q,\text{ref}} = \text{sat}_{\pm I_{\max}}\!\Big(\text{sat}_{\pm K_{\text{vel}}\omega_{\max}}(K_{\text{pos}} e_\theta) + K_{\text{vel}}(\omega_{\text{ref}} - \omega_{\text{fbk}}) + I_{\text{int}} + K_{\text{acc,ff}}\,\alpha_{\text{ref}} + I_{q,\text{ff}}\Big)$$
   - **大阶跃隐式限速**：将位置比例项钳位在 $\pm K_{\text{vel}}\omega_{\max}$ 内，使阶跃趋近速度天然受限于 $\omega_{\max}$；
   - **积分分离（`int_zone`）**：仅当 $|e_\theta| \le \text{int\_zone}$ 时累积位置积分状态，既消除大角度阶跃超调，又保留到位后的零静差抗外力矩能力。

#### 3. 默认参数与通用调参接口映射

| 模式 / 接口 | 默认初始增益 | KPCD / 通用接口映射 | 离线最优自整定接口 |
| :--- | :--- | :--- | :--- |
| 速度 LQI (`speed_lqr`) | `K_vel=0.18`, `K_int=2.5` | `set_speed_gains(kp, ki)` → `K_vel`, `K_int` | `foc_path_lqr_design_speed(&path, &plant, &w, dt)` |
| 位置 LQI (`pos_lqr`) | `K_pos=4.0`, `K_vel=0.22`, `K_int=1.5` | `set_pos_gains(kp, ki)` → `K_pos`, `K_int`（保护已整定的阻尼 `K_vel` 不被误覆写） | `foc_path_lqr_design_pos(&path, &plant, &w, dt)` |

#### 4. 整定建议与适用场景
- **推荐自整定闭环流程**：① 运行 [calib_inertia.c](calibration/calib_inertia.c) 正弦扫频辨识轴端惯量 $J$ 与阻尼 $B$；② 固定 $R = 1.0$，增大 $Q_{\text{pos}}$ 提高定位刚度、增大 $Q_{\text{vel}}$ 增强速度阻尼消振荡、增大 $Q_{\text{int}}$ 加快恒载静差收敛；③ 调用 `foc_path_lqr_design_pos()` 一步生成无超调最优增益与加速度前馈。
- **最适用场景**：机械臂关节、高速点位定位平台、激光振镜/精密直驱转台等已知负载惯量、追求极高动态响应与最小加减速跟随误差的场合。

---

### 四、外环路径 3：`ADRC`（位置 PID + 速度一阶 LADRC 自抗扰）

**实现文件**：[control/path_adrc.h](control/path_adrc.h)、[control/path_adrc.c](control/path_adrc.c)、[control/adrc.h](control/adrc.h)、[control/adrc.c](control/adrc.c)

`ADRC` 路径采用韩京清 / 高志强带宽参数化 **一阶线性自抗扰速度控制器（LADRC）** 替换传统速度 PI 环。其核心思想是：**不依赖精确的负载转动惯量、摩擦或外力矩模型，而是将所有未建模动态与外部负载突变打包为“总扰动” $f$，由二阶线性扩张状态观测器（LESO）实时在线估计并在控制律中主动前馈抵消**。

#### 1. 信号流与控制框图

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

#### 2. 扩张状态方程、毫秒量纲防溢出与离散稳定保护
1. **扩张状态模型**：将外负载转矩 $T_L$、库仑/粘滞摩擦、齿槽脉动及惯量摄动 $\Delta J$ 统归为总扰动 $f$：
   $$\dot{\omega} = b_0\,i_q + f, \qquad \dot{f} = h, \qquad b_0 \approx \frac{K_t}{J}$$
2. **二阶 LESO 观测器**（观测器极点统一配置于 $-\omega_o$，$\beta_1 = 2\omega_o, \beta_2 = \omega_o^2$）：
   $$\begin{cases}
   e = z_1 - \omega_{\text{fbk}} \\
   z_1[k+1] = z_1[k] + \big(z_2[k] + b_0\,u[k]\big)\,T_s - 2\,\omega_o T_s\,e \\
   z_2[k+1] = \text{sat}_{\pm b_0 I_{\max}}\!\Big(z_2[k] - \omega_o^2 T_s\,e\Big)
   \end{cases}$$
3. **总扰动主动抵消控制律**：
   $$I_{q,\text{ref}} = \text{sat}_{\pm I_{\max}}\!\left(\frac{\omega_c\,(\omega_{\text{ref}} - z_1) - z_2}{b_0}\right)$$
4. **IQ20 定点专属工程加固**：
   - **毫秒量纲缩放**：电机角加速度 $b_0 I_{\max}$ 常达 $10^4\,\text{rad/s}^2$（远超 IQ20 上限 `2048`），框架内部统一将 $b_0$ 与 $z_2$ 缩放到 `rad/(s·ms)`（即 `b0_ms = b0 * 1e-3`、`z2_ms = z2 * 1e-3`），使定点全链路零溢出、零浮点；
   - **离散稳定性护栏**：强制限制 $\lambda = \omega_o T_s \le 0.25$（`ADRC_MAX_LAMBDA`），防止用户将观测器带宽 `wo_hz` 设得过高导致离散欧拉发散；
   - **扰动估计抗饱和**：将 $|z_{2,\text{ms}}|$ 钳位在 $b_{0,\text{ms}}\,I_{\max}$ 内，杜绝堵转或电流饱和期间观测器扰动项无限漂移。

#### 3. 默认参数与通用调参接口映射

| 参数 | 物理含义 | 默认值 | 调参接口 / KPCD 映射 |
| :--- | :--- | :--- | :--- |
| `wc_hz` | 速度闭环控制器带宽 $f_c$（Hz） | `20.0 Hz` | `foc_ctrl_path_set_speed_gains(kp, ki)` 中的 **`kp`** ↔ `wc_hz` |
| `wo_hz` | LESO 观测器带宽 $f_o$（Hz，典型 $2 \sim 4 f_c$） | `35.0 Hz` | `foc_ctrl_path_set_speed_gains(kp, ki)` 中的 **`ki`** ↔ `wo_hz` |
| `b0_ms` | 缩放控制增益 $b_0 \times 10^{-3} \approx K_t / (1000 J)$ | `1.0 rad/(s·ms·A)` | [`foc_path_adrc_set_speed_params()`](control/path_adrc.c#L398-L404) 单独精调 |
| `pid_pos` | 位置外环 PI 增益 | `Kp=15.0, Ki=0.0` | `foc_ctrl_path_set_pos_gains(kp, ki)` |

#### 4. 整定建议与适用场景
- **三步极简调参**：① 估算 $b_{0,\text{ms}} \approx K_t / (1000 J)$（不知惯量时从偏大值开始，偏大更保守稳定）；② 设 `wo_hz ≈ 2 ~ 3 × wc_hz`；③ 同步抬高 `wc_hz` 与 `wo_hz` 直至在编码器测速噪声可接受范围内达到目标抗扰刚度。
- **最适用场景**：负载惯量大幅时变（如机械爪抓放重物、卷绕机变卷径）、外部冲击负载频繁、不方便离线做惯量 $J$ 辨识的工业现场。

---

### 五、公共特殊模式与中环后处理链路（阻抗 / 力矩 / 陷波 / MTPA / 再生 / 降额）

无论编译选中哪条外环控制路径，[core/controller.c](core/controller.c) 在中环都提供一致的**多模式调度**与**四级安全/效率后处理管道**：

1. **MIT 阻抗模式（`FOC_MODE_IMPEDANCE`）与 CAN MIT 协议直连**：
   - 三条控制路径均实现统一的阻抗控制律（输出限幅于 $\pm I_{\max}$）：
     $$I_{q,\text{ref}} = I_{q,\text{ff}} + K_p\,e_\theta + K_d\,(\omega_{\text{ref}} - \omega_{\text{filt}})$$
   - 可通过 [comm/can_mit.h](comm/can_mit.h) / [comm/can_mit.c](comm/can_mit.c) 的 `foc_can_mit_handle_motor()` 一站式对接机器人关节标准 8 字节 CAN MIT 运控帧（`0xFC` 使能、`0xFD` 失能、`0xFE` 设零及实时力位混合控制 + 8 字节状态回包）。
2. **直接力矩/电流模式（`FOC_MODE_TORQUE_IQ`）**：直接将限幅后的 $(I_{d,\text{ref}}, I_{q,\text{ref}})$ 下发内环，跳过外环与陷波器，实现最高力矩带宽。
3. **中环四级后处理管道**（顺序执行于 `medium_run_outer_loop()`）：
   - **① 2 级级联机械谐振陷波器（`FOC_ENABLE_NOTCH`）**：对速度/位置/阻抗模式输出的 $I_{q,\text{ref}}$ 进行 2 级 Direct Form II 转置二阶陷波滤波（定点零浮点），精准切除谐波减速器或同步带传动的机械共振峰；
   - **② 再生制动母线过压主动限流（`FOC_ENABLE_REGEN_LIMIT`）**：当母线电压 $V_{\text{bus}} > V_{\text{regen,start}}$ 且电机处于发电制动象限（$I_q \cdot \omega_m < 0$）时，线性衰减回馈制动力矩，平滑抑制泵升电压防误触发硬过压；
   - **③ IPMSM 最大转矩电流比分配（`FOC_ENABLE_MTPA`）**：当 $L_q > L_d$（内置式凸极电机）时解析计算最优负向 $I_d^*$ 并执行合成电流圆限幅；表贴式电机（$L_q \le L_d$）零开销自动旁路保持 $I_d = 0$：
     $$k = \frac{L_q - L_d}{\psi_f}, \qquad I_d^* = -\frac{2 k I_q^2}{1 + \sqrt{1 + (2 k I_q)^2}}$$
   - **④ 功率管 / 绕组温升软降额（`FOC_ENABLE_THERMAL_DERATING`）**：逼近过温阈值前按 `thermal_derate_scale` 线性收窄合成电流圆上限 $I_{\max,\text{eff}}$，平滑降温避免突断力矩。

---

### 六、内环双路径：高带宽电流闭环 vs 无电流环电机稳态模型

快环（`16 ~ 40 kHz`）在叠加完**静/动摩擦前馈 + 256 点齿槽转矩前馈**后，支持两条完全兼容的内环执行路径，以及电压直驱/开环模式下的安全包络保护：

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

#### 1. 内环路径 A：d/q 电流 PI 闭环（[control/current_loop.c](control/current_loop.c) + [control/harmonic_pr.c](control/harmonic_pr.c)）
- **极零点对消带宽自整定**：`foc_current_loop_auto_tune()` 按 $K_{p,d} = L_d \omega_c,\; K_{p,q} = L_q \omega_c,\; K_{i,d} = K_{i,q} = R_s \omega_c$ 自动配置，配合 [calib_motor.c](calibration/calib_motor.c) 辨识结果与 $R_s(T)$ 铜阻在线温补保持全温域一致带宽。
- **d 轴优先动态电压圆限幅**：先在 $[-V_{\lim}, +V_{\lim}]$ 内计算 $u_d$（保障去磁/励磁优先权），随即动态收窄 q 轴限幅为 $V_{q,\lim} = \sqrt{(V_{\lim}-|u_d|)(V_{\lim}+|u_d|)}$ 并送入 `pid_iq` 抗积分饱和逻辑，彻底消除高速电压饱和时的跨轴退饱和滞后。
- **可选电压裕度弱磁拓速（`FOC_ENABLE_FIELD_WEAKENING=1`）**：当电压矢量幅值 $\sqrt{u_d^2 + u_q^2}$ 逼近阈值 `fw_v_ratio * V_lim`（默认 `0.95`）时，积分注入负向去磁电流 $i_{d,\text{fw}} \in [i_{d,\min}, 0]$，低速回落时自动平滑归零。
- **可选自适应频率 6 次谐波准比例谐振器（`FOC_ENABLE_HARMONIC_PR=1`）**：采用无除法二阶广义积分器（SOGI）实时跟踪 $6|\omega_e|$，精准抑制死区非线性与 5/7 次空间谐波引发的 6 次转矩脉动（低速自动旁路，快环零浮点）。
- **飞车切环反电势预加载**：`foc_current_loop_preload_bemf()` 在高速自由旋转切入闭环首拍精准预置反电势电压，实现零冲击、无过流尖峰平滑接管。

#### 2. 内环路径 B：无电流环电机稳态模型电压型 FOC（[core/motor_model.c](core/motor_model.c)）
基于 PMSM 稳态电磁方程（全链路 IQ20 零浮点、自动衔接 $R_s(T)$ 铜阻温补与温升软降额 $I_{\max,\text{eff}}$）：

$$U_d = R_s I_d - \omega_e L_q I_q, \qquad U_q = R_s I_q + \omega_e L_d I_d + \omega_e \psi_f$$

| 工作场景 | 调用接口 / 宏开关 | 核心机制与保护效果 |
| :--- | :--- | :--- |
| **无电流采样电压型 FOC** | `FOC_ENABLE_CURRENT_LOOP=0` 或运行期 `foc_controller_set_voltage_model(&m, true)` | 旁路电流 PI 环，由外环（PID / LQR / ADRC）输出 $(I_{d,\text{ref}}, I_{q,\text{ref}})$ 与 $\omega_e$ 直接解析算出 $(U_d, U_q)$ 并做母线圆限幅；若硬件未接电流采样，自动由 `foc_motor_model_est_idq()` 反解稳态电流供遥测与母线功率估算使用，**全部外环/补偿/保护功能无缝复用** |
| **电压直驱 / 开环拉转 / 预定位安全包络** | `FOC_ENABLE_MOTOR_MODEL=1`（默认开启，自动作用于 `FOC_MODE_VOLTAGE_DQ`、`FOC_MODE_OPENLOOP_VOLTAGE`、`FOC_STATE_ALIGN`） | 以反电动势矢量 $(0, \omega_e \psi_f)$ 为圆心、稳态阻抗 $Z_d = \sqrt{R_s^2+(\omega_e L_d)^2}$ 与 $Z_q = \sqrt{R_s^2+(\omega_e L_q)^2}$ 为尺度约束等效稳态电流 $|I_{dq}| \le I_{\max,\text{eff}}$：**低速/堵转自动压在 $\pm I_{\max} R_s$ 防烧管，高速窗口随反电动势自动平移不误限速** |

---

### 七、三大外环路径横向对比与工程选型指南

| 对比维度 | `CASCADE_PID`（纯 PID 串级） | `HYBRID_LQR`（全状态反馈 LQI） | `ADRC`（速度一阶 LADRC） |
| :--- | :--- | :--- | :--- |
| **调参难度** | 低（经典 Kp/Ki，直觉最强） | 中（配合惯量辨识 + DARE 一键求解后极简） | 低（仅 2 个带宽 `wc/wo` + `b0`） |
| **模型依赖度** | 无需机械模型 | 建议已知 $J, B, K_t$（支持离线正弦辨识） | 弱依赖（仅需粗估 $b_0 \approx K_t/J$） |
| **位置动态跟踪** | 良好（依赖轨迹速度前馈） | **最优**（无串级滞后 + 速度/加速度双前馈） | 优秀（内层速度抗扰能力极强） |
| **突加负载 / 变惯量抗扰** | 中等（依赖积分缓慢恢复） | 优秀（最优状态反馈抑制跌落） | **最优**（LESO 直接观测并前馈抵消总扰动） |
| **对测速噪声敏感度** | 低（含 100 Hz LPF） | 低（含 120 Hz LPF） | 中（观测器带宽 `wo_hz` 过高会放大噪声） |
| **典型推荐应用** | 通用伺服、电动工具、云台、入门与基准验证 | 机械臂关节、精密转台、高速点位定位平台 | 变载机械爪、卷绕/纺织、大外扰工业现场 |

---

## FOC 全链路控制与非线性补偿流程图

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

## 电机运行状态机（含飞车无冲击启动）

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
    RUNNING --> FAULT: 过流 / 过欠压 / 断相 / 过温 / 堵转 / 跟随超差 / 传感器失效

    FAULT --> IDLE: 故障解除并调用 foc_clear_fault
```

---

## 实时调度模型

| 调度层级 | 典型频率 | 触发源 | 核心执行内容 |
| :--- | :---: | :--- | :--- |
| **Fast Loop（快环）** | 16 ~ 40 kHz | PWM 谷底触发 ADC 注入中断 | 相电流采样重构（三电阻/单电阻，定点零浮点）→ 快速过流保护 → Clarke → 传感器/无感电角度与全速域速度解算（可选 `FOC_SPEED_EST_DIV` 分频）→ 单次互补查表 `foc_sin_cos` → 母线瞬时超压临时抑止 → 摩擦+齿槽前馈 → d/q 电流环（+6 次谐波 PR/弱磁）或稳态电压模型 → 反 Park → SVPWM + 死区补偿 → 写 CCR → 故障黑匣子录波 + VOFA+ 无锁 SPSC 队列零浮点入队 |
| **Medium Loop（中环）** | 1 ~ 4 kHz | 定时器中断或快环分频 | 温度采样、$R_s(T)$ 铜阻在线温补与功率守恒母线电流估算 → 过欠压/慢速过流/三相断相/温升软降额/过温/堵转/跟随超差监测 → 状态机流转 → 多圈 T 型 / 7 段 S 型轨迹规划 / 外环（PID/LQR/ADRC） / 2 级陷波 / 再生限流 / MTPA / 温升降额 / 齿槽标定扫描 → 纯整数微秒推进 KPCD 延时回复与通讯超时计时 |
| **Slow Loop（慢环）** | 10 ~ 200 Hz | `main()` 主循环 / RTOS 任务 | 临界区原子抓取遥测 → KPCD / CDBUS / CAN MIT 协议帧解析与条件查找错峰回包 → VOFA+ 无锁环形队列批量出队转浮点发送 → 故障黑匣子快照导出 → CRC32 参数表写入 Flash |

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

## 非线性补偿、单电阻移相与故障黑匣子

| 模块 | 实现文件 | 原理与工程处理 | 关键接口 / 宏 |
| :--- | :--- | :--- | :--- |
| **死区补偿** | [core/comp.c](core/comp.c) / [core/svpwm.c](core/svpwm.c) | 按 $\Delta D = t_{\text{dead}} \cdot f_{\text{pwm}}$ 叠加过零平滑死区补偿，支持切换至**参考电流方向模式**消除轻载采样噪声抖动 | `foc_comp_set_deadtime()`<br>`foc_comp_set_deadtime_ref_mode()` |
| **静/库仑/粘滞摩擦前馈** | [core/comp.c](core/comp.c) | 静止意图启动突破静摩擦 $I_{\text{static}}$，低速区 Stribeck 平滑过渡至库仑动摩擦 $I_{\text{coulomb}}$ + 粘滞项 $K_v \omega_m$ | `foc_comp_set_friction()` |
| **256 点齿槽转矩补偿** | [core/comp.c](core/comp.c) / [calib_anticog.c](calibration/calib_anticog.c) | 机械单圈 256 点归一化 `int8_t` 查表线性插值；内置正反转均值消摩擦自动标定状态机与 Modbus CRC16 校验 | `foc_app_start_anticog_calib()`<br>KPCD `0x00E0..0x00E6` |
| **2 级机械谐振陷波器** | [control/notch.c](control/notch.c) | 2 级级联 Direct Form II 转置二阶陷波滤波器（定点零浮点），作用于外环输出 $I_{q,\text{ref}}$ 抑制弹性传动共振峰 | `foc_controller_set_notch()`<br>`FOC_ENABLE_NOTCH` |
| **6 次谐波 Quasi-PR 抑制** | [control/harmonic_pr.c](control/harmonic_pr.c) | 自适应频率 SOGI 准谐振器实时跟踪 $6|\omega_e|$，抑制死区与 5/7 次空间谐波引发的 d/q 电流脉动（快环零浮点） | `foc_controller_set_harmonic_pr()`<br>`FOC_ENABLE_HARMONIC_PR` |
| **单电阻非对称移相重构** | [core/single_shunt.c](core/single_shunt.c) | 左半周期移相保证最小 ADC 建立窗口、右半周期等量反向补偿（零基波电压畸变），基尔霍夫定律重构三相电流 | `foc_single_shunt_calc_window()`<br>`foc_single_shunt_reconstruct()` |
| **64 帧故障黑匣子录波** | [protection/blackbox.c](protection/blackbox.c) | 快环零浮点循环录波（`id/iq/ud/uq/v_bus/θe/ωm/fault`），致命故障自动保留前 75% + 续录后 25% 后冻结，按时间正序导出 | `foc_blackbox_read()`<br>`FOC_ENABLE_BLACKBOX` |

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
| `FOC_ENABLE_DECOUPLING` / `FOC_ENABLE_FIELD_WEAKENING` | `1` / `0` | 电流环交叉耦合+反电势前馈解耦 / 高速电压裕度弱磁拓速（含零软浮点 d 轴优先电流圆限幅） |
| `FOC_ENABLE_MTPA` / `FOC_ENABLE_NOTCH` | `1` / `1` | 内置式 IPMSM 最大转矩电流比分配 / 2 级机械谐振陷波滤波器 |
| `FOC_ENABLE_REGEN_LIMIT` / `FOC_ENABLE_THERMAL_DERATING` | `1` / `1` | 再生制动母线防过压主动限流 / 功率管与绕组温升软降额 |
| `FOC_ENABLE_RS_TEMP_COMP` | `1` | 定子绕组铜阻 $R_s(T)$ 温度在线补偿（铜温度系数 `0.00393/°C`） |
| `FOC_ENABLE_COMP` / `FOC_ENABLE_ENC_INL` | `1` / `1` | 死区/摩擦/齿槽补偿模块 / 64 点磁编单圈 INL 偏心修正表 |
| `FOC_ENABLE_NV_LUTS` | `1` | 参数表 v4 持久化 256 点齿槽表 + 64 点编码器 INL 表（约 332 B，Flash 极小 MCU 可置 `0`） |
| `FOC_ENABLE_SMO` / `FOC_ENABLE_FLUX_OBS` / `FOC_ENABLE_HFI` | `0` / `0` / `0` | 无感滑模 / 归一化非线性磁链 / 高频注入观测器（按需置 `1` 启用） |
| `FOC_SPEED_EST_DIV` | `1U` | 快环全速域测速分频比（低端 MCU 设为 `2U`/`4U` 可降快环 ~20%~25% 负载） |
| `FOC_ENABLE_SCOPE` / `FOC_SCOPE_RING_DEPTH` | `1` / `8U` | VOFA+ JustFloat 波形上报开关与无锁 SPSC 环形队列深度（2 的幂） |

---

## 目录结构与文件功能总览

```text
WG_FOC/
├── CMakeLists.txt                   # 顶层构建脚本（支持 -DFOC_USE_FLOAT 与 -DFOC_CTRL_PATH）
├── Doxyfile                         # Doxygen 一键离线中文 HTML API 参考手册生成配置（doxygen Doxyfile）
├── foc_config.h                     # 全局编译期宏开关（精度、控制路径、电流环/电机模型、弱磁、陷波、谐波 PR、黑匣子、NV LUTs 等）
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
│   ├── current_loop.h / .c          # 独立积木：d/q 电流环（极零点自整定、解耦、飞车反电势预加载、d 轴优先电压圆与弱磁电流圆限幅）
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
│   ├── calib_motor.h / .c           # 相电阻 Rs、零压泄放/扣电阻压降相电感 Ls 与恒速稳态永磁磁链 psi_f 辨识
│   ├── calib_encoder.h / .c         # 编码器/线性霍尔方向检测、极对数校验与双向圆平均消摩擦零偏对齐
│   ├── calib_anticog.h / .c         # 正反转均值消摩擦的 256 点齿槽转矩自动标定
│   └── calib_inertia.h / .c         # 正弦激励锁相解调机械转动惯量 J 与阻尼 B 辨识（直连 LQR DARE / ADRC b0）
│
├── protection/                      # 【安全与故障保护层】
│   ├── fault.h / .c                 # 32 位故障位图、锁存与清除管理（含三相断相/不平衡致命故障）
│   ├── monitor.h / .c               # 快/慢过流、超压瞬时抑止与定时过欠压、再生限流、温升软降额、三相不平衡/断相、过温、堵转与跟随超差
│   └── blackbox.h / .c              # 故障黑匣子循环录波器（快环零浮点录制，致命故障前 75%+后 25% 窗口冻结与时间正序读取）
│
├── hal/                             # 【硬件抽象接口层】纯头文件契约
│   └── hal_{pwm,adc,encoder,time}.h # PWM、ADC、编码器/霍尔（含硬件周期捕获）、微秒时间与临界区接口
│
├── hardware/WG-Dual-R5/             # AT32F435RGT7 双轴控制板（四层，12–24 V）
│   ├── 01_EDA/                      # 嘉立创 EDA 专业版工程及独立 ZIP
│   ├── 02_Drawings/                 # 三维渲染、原理图、铜层、装配、线序和首件检查表
│   ├── 03_CAM/                      # Gerber、钻孔、钢网与工艺说明
│   ├── 04_BOM/                      # 采购清单、贴装坐标、线束和成本估算
│   ├── 05_WG_FOC/                   # 双轴适配、上电诊断和主机测试
│   ├── 06_Checks/                   # 电气、制造、采样时序和验证记录
│   └── 07_Source/                   # 手工走线、过孔与铜区坐标
│
├── bsp/                             # 【板级移植模板与实机支持包】
│   ├── template/                    # 最小编译验证桩模板（bsp_board_cfg.h, bsp_*.c）
│   ├── stm32g4/                     # STM32G4 通用参考 BSP（6x 互补 PWM + ADC 注入 + DWT 自动开启/微秒延时 + SPI 磁编 + Hall 捕获）
│   ├── cdfoc_v4/                    # CDFOC v4.3.1 单轴实机 BSP（STM32G431 + DRV8323RS + TLE5014 + CDCTL01A + A/B Flash）
│   └── wg_dual_r5/                  # WG Dual FOC R5 双轴实机 BSP（AT32F435RGT7 + 链接脚本 + 7 路中断例程 + CAN2 MIT + 0x08 IAP + 双 MAC 路由 + 一键参数辨识 + 双轴 A/B Flash）
│
├── comm/                            # 【通信与调试层】
│   ├── comm_if.h                    # UART/RS-485/USB/CAN 传输抽象接口
│   ├── kpcd_regmap.h / .c           # KPCD Rev4.4 寄存器表、Flash 稀疏默认表、临界区双向同步与应答后总线改参/软复位延迟派发
│   ├── kpcd_protocol.h / .c         # KPCD/CDBUS L0 帧重组、端口路由（兼容 0x01..0x0A + WG-CDNP v2 0x10..0x14）与超时看门狗
│   ├── wg_cdnp_schema.json          # WG-CDNP v2 单一真相源协议 Schema（与上位机共享 SHA-256 指纹，scripts/gen_wg_cdnp.py 生成 C/Python）
│   ├── wg_cdnp_defs.h               # 由 Schema 自动生成的 WG-CDNP v2 端口、25 位能力掩码与 0x0500..0x073F 扩展 SI 寄存器地址表
│   ├── wg_cdnp.h / .c               # WG-CDNP v2 协议扩展引擎（能力自发现、零 RAM 稀疏 SI 寄存器、RPC、BLOB、DIAG 与多轴广播 SYNC）
│   ├── scope.h / .c                 # VOFA+ JustFloat 波形上报（快环零浮点 8 帧无锁 SPSC 环形队列、支持 16 路动态信号切换）
│   └── can_mit.h / .c               # 机器人关节 CAN 8 字节 MIT 运控协议编解码（使能/失能/设零/阻抗控制与状态回包）
│
├── scripts/
│   └── gen_wg_cdnp.py               # 单一真相源协议代码生成器（同步输出固件 C 头文件与 WG_FOC_Studio Python 定义）
│
├── tools/
│   └── wg_dual_r5_hil_bridge.c      # 真 C 固件 ↔ WG_FOC_Studio Linux POSIX PTY 跨语言联调桥（双轴 RK4 PMSM + 真实 wg_dual_r5_app.c）
│
├── app/                             # 【应用集成层】
│   ├── param_store.h / .c           # 带 CRC32 的掉电参数表 v4（PID/LQR/ADRC、Rs 参考温度、摩擦、256 点齿槽表与 64 点编码器 INL 表持久化）
│   ├── motor_app.h / .c             # 单轴顶层装配入口（独立 scope_comm、六类自校准/磁链/惯量自整定、WG-CDNP v2 RPC/动态示波器与零 printf 黑匣子导出）
│   └── dual_motor.h / .c            # 双轴 FOC 错相 180° 同步调度、跨轴故障联动急停与总母线电流估算
│
├── .github/workflows/ci.yml         # GitHub Actions CI（9 任务：六矩阵构建/测试/零浮点 + 宏裁剪 + ARM M4F/AT32F435 HAL/M3 交叉编译与零软浮点 + clang-format）
│
└── tests/                           # 【PC 仿真与单元测试】
    ├── at32f435_hal_stub/           # Artery AT32F435/437 CMSIS/外设库编译体检桩头文件（覆盖 -DWG_FOC_USE_AT32F435_HAL -Werror）
    ├── sim_pmsm.h / .c              # RK4 PMSM 连续物理模型（含编码器与线性霍尔模拟）
    ├── test_transform_svpwm.c       # 数学库、变换、SVPWM、弱磁电流圆、补偿、S/T 轨迹、单电阻、MIT、谐波 PR、黑匣子与 CDFOC 全链路/Flash v4 单测
    ├── test_closedloop.c            # 磁编 + 3路/2路线性霍尔完整三环闭环仿真测试
    ├── test_kpcd_protocol.c         # KPCD Rev4.4 官方十六进制报文 + WG-CDNP v2 能力/SI寄存器/BLOB/RPC/DIAG/SYNC 全套单元测试
    ├── test_sensorless_calib.c      # 无感磁链/SMO 切环 + Rs/Ls、永磁磁链 psi_f、编码器对齐、惯量 J 辨识 + 电压型 FOC + 飞车启动仿真
    └── test_wg_dual_r5.c            # WG Dual FOC R5 10 套全链路测试（安全联锁、5 款 SPI/ABZ/霍尔、双轴 Flash、双 MAC、一键辨识、SYNC、CAN2 MIT 与 0x08 IAP）
```

---

## 通信协议与板级支持包（KPCD + WG-CDNP v2 / CAN MIT / 实机 BSP）

> **官方配套桌面调试上位机**：**[WG_FOC_Studio](https://github.com/WGJDZT/WG_FOC_Studio)**（PySide6 + pyqtgraph 跨平台界面 & 零 Qt 产测 CLI `wg-foc-cli`，完整支持下方 KPCD Rev4.4 + WG-CDNP v2 + VOFA+ + CAN MIT 协议，并已通过 `tools/wg_dual_r5_hil_bridge.c` 真 C 固件 ↔ Python PTY 跨语言端到端联调验收）。

### 1. KPCD Rev4.4 + WG-CDNP v2 双层向后兼容协议（串口 / RS-485 CDBUS）

帧格式（100% 沿用 Duke CDBUS/CDNET L0，Modbus CRC-16 覆盖包头到负载；在 CDFOC v4.3.1 与 WG Dual FOC R5 上自动与 `CDCTL01A` 硬件 CRC 无缝桥接）：

```text
+---------+---------+-----+----------+----------+-----------------+-------+-------+
| SRC_MAC | DST_MAC | LEN | SRC_PORT | DST_PORT | PAYLOAD (0~251) | CRC_L | CRC_H |
+---------+---------+-----+----------+----------+-----------------+-------+-------+
```

| 端口 | 名称 | 归属 | 核心功能 |
| :---: | :--- | :-: | :--- |
| `0x01` | 信息查询与查找 | KPCD 兼容 | 空包查询设备型号/序列号/版本；子命令 `0x10` 支持按地址段与字符串错峰查找 |
| `0x05` | 寄存器读写 | 兼容 + 扩展 | `0x0000..0x04B4` 100% 兼容原版；**`0x0500..0x073F` 零 RAM 稀疏映射 WG_FOC 全量 SI 物理寄存器**（电机模型/温补、LQR/ADRC 专属增益、2 级陷波、谐波 PR、死区/摩擦/齿槽/INL、S 型 Jerk、动态 4 通道波形选择与 64B 连续 SI 遥测） |
| `0x06` | 寄存器快速读写 | KPCD 兼容 | 单轴 `write` 与多轴组播 `write_multi`（`src_port bit4`），支持部分写入与无回复位 |
| `0x08` | IAP 固件升级 | KPCD 兼容 | 支持 `erase (0x2F)`、`write (0x20)`、`write_nr (0xA0)`、`read (0x00)`、`cal_crc (0x10)`（R5 硬件严格写保护 `BOOT 32 KB` 与 `NV_PARAM 16 KB`） |
| `0x09` / `0x0A` | 调试打印 / 波形 | KPCD 兼容 | 文本日志上报与 Type 0 / Type 1 二进制波形上报 |
| **`0x10`** | **`CAPABILITY`** | **WG-CDNP v2** | **32B 结构化能力自发现**：连接 1 帧返回协议版本、编译控制路径、电角度源、25 位 `WG_CAP_*` 编译特征位图、Schema SHA-256 指纹 (`0xB63FCCFD`) 与快/中环频率，上位机毫秒级自动适配 |
| **`0x11`** | **`RPC`** | **WG-CDNP v2** | **统一异步校准/系统任务 RPC**：`START / STATUS / ABORT` 调度 6 类自校准、转动惯量 $J/B$ 辨识、离线重算 LQR DARE、重装黑匣子与**一键全套有感参数辨识 (`WG_RPC_TASK_FULL_MOTOR_ID = 9`)**，实时返回进度 `0..100%` 与辨识结果 |
| **`0x12`** | **`BLOB`** | **WG-CDNP v2** | **分片大块二进制对象传输（带 CRC-16）**：单根 RS-485 线直接拉取 64 帧二进制黑匣子（`BLOB_ID=1`），双向读写并校验提交 256 点齿槽表（`BLOB_ID=2`）与 64 点 INL 表（`BLOB_ID=3`） |
| **`0x13`** | **`DIAG`** | **WG-CDNP v2** | **32B 实时诊断快照**：原子返回 32 位活动/锁存故障、DRV8323 状态/R5 联锁码、状态机/模式、黑匣子状态、温升降额系数与快环 ISR 平均/峰值耗时（$\mu\text{s}$） |
| **`0x14`** | **`SYNC`** | **WG-CDNP v2** | **多轴同步触发**：各轴单播 `ARM_TARGET` 预装 SI 模式与目标值，主站 1 帧广播 `0xFF EXEC_SYNC` 实现全总线微秒级同步启动（R5 自动汇聚至单次 `PC9 ARM` 上升沿） |

> 单一真相源维护：修改 [comm/wg_cdnp_schema.json](comm/wg_cdnp_schema.json) 后运行 `python3 scripts/gen_wg_cdnp.py`，即可同步刷新固件 [comm/wg_cdnp_defs.h](comm/wg_cdnp_defs.h) 与上位机 `wg_cdnp_defs.py`，杜绝协议偏移漂移。

### 2. 机器人关节 CAN 8 字节 MIT 运控协议（[comm/can_mit.h](comm/can_mit.h)）
- **控制帧（8B 大端位打包）**：`pos[16] | vel[12] | kp[12] | kd[12] | torque_ff[12]`；
- **特殊指令帧**（前 7 字节全 `0xFF`）：`0xFC` 使能、`0xFD` 失能、`0xFE` 设当前位置为零位；
- **反馈帧（8B）**：`id[8] | pos[16] | vel[12] | torque[12] | temp_mos[8] | fault_low[8]`。

### 3. 实机板级支持包对比

| 板级支持包 | 主控 MCU | 轴数与功率级 | 有感反馈支持 | 通信与掉电存储 | 一键特色功能 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **[`bsp/wg_dual_r5/`](bsp/wg_dual_r5/README.md)**（**WG Dual FOC R5**） | `AT32F435RGT7` (144/288 MHz M4F, 1 MB Flash, 含 `at32f435rg_r5.ld` 与 7 路中断例程) | **双轴** `2× DRV8323H` (3x PWM `TMR4`/`TMR1` 相位锁定, `EN->ARM->PWM` 单边沿锁存, `50 mV/A` 3-ADC 抢占同步) | **SPI 磁编** (`AS5047P`/`MT6816`/`MT6825`/`MA730`/`TLE5014`) + **ABZ** (`TMR3`/`TMR5`, ES0003 防错向) + **120° 开关霍尔** | USB-C (`USART6`) / RS-485 (`CDCTL01A` 16 MHz 双 MAC 滤波 & `USART3`) / `CAN2` 双轴 MIT (ES0003 锁死) + `0x08 IAP` + 双轴独立 `4×4 KB` A/B Flash | **一键有感参数辨识流水线** + **POSIX PTY 真 C 固件联调桥** + **`-DWG_FOC_USE_AT32F435_HAL -Werror` CI 体检** |
| **[`bsp/cdfoc_v4/`](bsp/cdfoc_v4/README.md)**（CDFOC v4.3.1） | `STM32G431CBUx` (170 MHz M4F, 128 KB Flash) | 单轴 `DRV8323RS` (SPI3 + 3x PWM `TIM1` + `0x06 CSA_CAL` 短接零偏 + `PB6 nFAULT`) | `TLE5014SP16` 15 位 SPI1 磁编（直采/DMA 零等待 + CRC-8） | `CDCTL01A` 12 MHz RS-485 + `PB10 DBG_TX` + 末两页 `2×2 KB` A/B Flash | 开箱上板例程 `cdfoc_v4_app_example.c` + CSA 内部短接高精度校准 |
| **[`bsp/stm32g4/`](bsp/stm32g4/README.md)** | STM32G4 通用 | 6x 互补 PWM + 注入采样 | SPI 磁编 + Hall 捕获 | 通用参考模板 | 快速移植至任意 STM32G4 自研板 |

- **推荐构建路径**：`FOC_USE_FLOAT=1` + `FOC_ENABLE_CURRENT_LOOP=1` + 任意一条控制路径（`CASCADE_PID` / `HYBRID_LQR` / `ADRC`）。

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

# 5. 生成离线中文 HTML API 参考手册（需安装 doxygen）
doxygen Doxyfile
```

---

## 静态内存占用基线（RAM）与 MCU 算力评估

### ① 静态内存与真实 ARM Cortex-M Flash 占用基线

以下同时给出核心结构体 RAM 占用（64 位主机实测，32 位 ARM 上再少约 200~300 B；若小 RAM/Flash 芯片关闭 `FOC_ENABLE_BLACKBOX=0` 与 `FOC_ENABLE_NV_LUTS=0`，`foc_motor_t` 立即缩减约 2 KB 至 `~1.1 KB`，`foc_nv_params_t` 从 `432 B` 缩减至 `100 B`）以及 `arm-none-eabi-gcc 13.2.1 -O2` 实测真实 **ARM Cortex-M4F（全框架 + CDFOC v4.3.1 BSP + 上板示例工程）** 与 **Cortex-M3（IQ20 含弱磁零软浮点核心热路径）** `.text` Flash 体积：

| 编译配置 | `foc_ctrl_path_t` | `foc_motor_t`（含黑匣子） | `foc_app_t`（含协议/校准/波形） | `foc_nv_params_t`（v4 含查表） | Cortex-M4F 全量 Flash | Cortex-M3 IQ20 核心 Flash |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`CASCADE_PID`** | 268 B | 3264 B | 8960 B | 432 B（关 LUT 100 B） | **51.5 KB** | **27.4 KB**（零软浮点） |
| **`HYBRID_LQR`** | 232 B | 3224 B | 8920 B | 432 B（关 LUT 100 B） | **55.1 KB** | **31.1 KB**（零软浮点） |
| **`ADRC`** | 252 B | 3248 B | 8944 B | 432 B（关 LUT 100 B） | **52.2 KB** | **28.7 KB**（零软浮点） |

### ② 典型 MCU 中断耗时与负载参考（基于 `-O2` 实测指令量与周期模型，按 20 kHz 快环 = `50 µs`、1 kHz 中环 = `1000 µs`）

| MCU 平台 | 推荐精度 | 快环单次耗时 | 20 kHz 负载 (`50 µs`) | 40 kHz 负载 (`25 µs`) | 中环单次耗时 (`1 kHz`) | 工程建议 |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **STM32G431 / G474** (M4F @ 170 MHz) | 浮点 (`1`) | **6.5 ~ 9.0 µs** | **13% ~ 18%** | **26% ~ 36%** | **5 ~ 8 µs** (<1%) | 余量极充裕，支持双轴 180° 错相 20 kHz |
| **STM32F405 / F407** (M4F @ 168 MHz) | 浮点 (`1`) | **6.5 ~ 9.5 µs** | **13% ~ 19%** | **26% ~ 38%** | **5 ~ 9 µs** (<1%) | 充裕 |
| **STM32F103** (M3 @ 72 MHz，无 FPU) | IQ20 定点 (`0`) | **19 ~ 26 µs** | **38% ~ 52%** | 不建议 | **18 ~ 30 µs** (~2.5%) | 建议 16~20 kHz，配合 `FOC_SPEED_EST_DIV=4U` 可再降 ~25% |
| **Cortex-M0+ @ 64 MHz** (无 FPU/硬除) | IQ20 定点 (`0`) | **50 ~ 75 µs** | 超时风险 | 超时 | **45 ~ 70 µs** (~6%) | 建议 10~12 kHz + `FOC_SPEED_EST_DIV=4U` |

> **上板防超时提示**：SPI 磁编建议 ≥ 8~10 MHz 或采用 DMA 提前触发，避免低速轮询 SPI 在快环内阻塞；快环（ADC 注入中断）抢占优先级须高于中环与串口/SPI 通信 DMA。

---

## MCU 移植指南

1. **参考或复制模板**：可直接参考 [bsp/cdfoc_v4/](bsp/cdfoc_v4/README.md)（CDFOC v4.3.1 + DRV8323RS 3x PWM + TLE5014 + CDCTL01A CDBUS 完整浮点电流环板级适配）与 [bsp/stm32g4/](bsp/stm32g4/README.md) 的 STM32G4 通用 6x PWM 外设接入示例，或拷贝 `bsp/template/` 为 `bsp/<your_mcu>/`，在 `bsp_board_cfg.h` 中填入采样电阻、运放增益、母线分压与 PWM 频率。
2. **实现 4 个外设驱动（+ 可选通信接口）**：
   - `bsp_pwm.c`：三相中心对齐 PWM（6x 互补或 3x 驱动芯片模式）占空比更新与 MOE 使能/封锁；
   - `bsp_adc.c`：PWM 谷底触发 ADC 注入采样与三电阻/双电阻/单电阻电流重构（无电流采样硬件可将 `get_phase_currents` 置 `NULL` 并启用电压型 FOC）；
   - `bsp_encoder.c`：SPI/I2C/ABZ 磁编读取、线性霍尔 ADC 通道读取，或可选霍尔硬件捕获周期回调（`read_hall_period_us`）；
   - `bsp_time.c`：微秒计数（`DWT->CYCCNT`）与临界区中断开关（`PRIMASK`）。
3. **选择精度、控制路径、电角度源与内环模式**：
   - 无 FPU 芯片设 `FOC_USE_FLOAT=0`（默认 `FOC_FIXED_SATURATE=1` 防溢出）；低主频芯片可设 `FOC_SPEED_EST_DIV=4U`；
   - 编译期通过 `-DFOC_CTRL_PATH=CASCADE_PID` / `HYBRID_LQR` / `ADRC` 选择外环控制路径；
   - 无电流采样硬件设 `FOC_ENABLE_CURRENT_LOOP=0` 或运行期调用 `foc_controller_set_voltage_model(&app.motor, true)`；
   - 初始化 `foc_app_hw_t` 时指定 `elec_sensor_type = FOC_ELEC_SENSOR_ENCODER` 或 `FOC_ELEC_SENSOR_LINEAR_HALL`（或直接挂载 `obs_flux` / `obs_smo` / `sensor_redundancy`）。
4. **挂载入口函数**：
   - ADC 注入中断调用 `foc_app_fast_isr(&g_app)`；
   - 1 kHz 定时器中断调用 `foc_app_medium_isr(&g_app)`；
   - `main()` 主循环调用 `foc_app_slow_loop(&g_app)`。