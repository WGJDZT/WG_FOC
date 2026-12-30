# WG Dual FOC R5 硬件接口线序与通用 MCU 移植指南

> 返回主介绍：[README.md](../README.md) · R5 完整硬件设计工程包：[hardware/WG-Dual-R5/](../hardware/WG-Dual-R5/) · R5 固件 BSP 说明：[bsp/wg_dual_r5/README.md](../bsp/wg_dual_r5/README.md)

---

## 目录

- [1. WG Dual FOC R5 核心硬件规格](#1-wg-dual-foc-r5-核心硬件规格)
- [2. 电机与反馈接口线序（J2 / J3 / J7 / J8）](#2-电机与反馈接口线序j2--j3--j7--j8)
- [3. 通信总线与调试接口（RS-485 / CAN / USB-C / SWD）](#3-通信总线与调试接口rs-485--can--usb-c--swd)
- [4. 通用 MCU 移植四步指南](#4-通用-mcu-移植四步指南)

---

## 1. WG Dual FOC R5 核心硬件规格

R5 用一颗主控驱动两台三相 PMSM / BLDC 电机。两轴共用直流母线，各有独立的三相桥、电流采样、反馈接口和硬件故障关断电路。

[硬件资料首页](../hardware/WG-Dual-R5/) · [原理图](../hardware/WG-Dual-R5/02_Drawings/Schematic.pdf) · [四层走线](../hardware/WG-Dual-R5/02_Drawings/Layers.pdf) · [装配位号](../hardware/WG-Dual-R5/02_Drawings/Assembly.pdf) · [BOM 与贴装坐标](../hardware/WG-Dual-R5/04_BOM/) · [制板要求](../hardware/WG-Dual-R5/03_CAM/) · [首件检查表](../hardware/WG-Dual-R5/02_Drawings/Bringup.pdf)

| 硬件参数 | R5 设计 |
| :--- | :--- |
| **主控** | [雅特力 AT32F435RGT7](https://www.arterychip.com/en/product/AT32F435.jsp)，LQFP64，Cortex-M4F，单精度 FPU，最高 288 MHz，1 MB Flash，384 KB SRAM |
| **PCB** | 99 × 98 mm，四层，板厚 1.6 mm，内外层均为 1 oz 铜；卧插连接器及插头需在板框外留空间 |
| **供电** | J6 输入 12–24 V DC，11 颗 220 µF / 50 V 母线电容；LMR51610 降压至 5 V，TLV1117LV33 提供 3.3 V |
| **功率级** | 每轴 1 颗 [DRV8323H](https://www.ti.com/product/DRV8323) 和 6 颗 S125N06F MOSFET（3x PWM，20 kHz 中心对齐，共享 `PC9 ARM` 单上升沿触发器联锁） |
| **相电流** | 每轴 3 颗 5 mΩ 低侧分流电阻，标称增益 10 V/V，灵敏度 50 mV/A；ADC1/2/3 三路抢占同步采集 U/V/W（Rank1=A 轴，Rank2=B 轴） |
| **慢速采样** | `PC2` 母线电压（15.7 倍分压）、`PC0`/`PC1` A/B 轴电机绕组 NTC、`PC3`/`PA6` A/B 轴功率区板载 NTC（合计 11 路片内 ADC） |

> **电流与电源约束**：每轴 10 A（正弦相电流有效值）为设计目标，双轴连续带载与温升待实测（[散热分析](../hardware/WG-Dual-R5/02_Drawings/Cooling.pdf)）。J6 初步按两轴及附件合计平均电流 ≤ 18 A 规划，需外接限流、熔断、防反接、预充与回灌吸能措施，详见[供电与保护](../hardware/WG-Dual-R5/06_Checks/Power_limits.md)。

---

## 2. 电机与反馈接口线序（J2 / J3 / J7 / J8）

按顶视图方向，**板顶由左到右为 J2、J7、J8、J3**。三相输出采用 AMASS MR60PW-M.G.B 卧插，反馈与测温共用 JST ZH 1.5 mm 八芯卧插。J6 是左侧主电源焊线位（1 脚直流正极，2 脚接地）。制作线束请对照[插口正视图](../hardware/WG-Dual-R5/02_Drawings/Wiring-01-03.pdf)与[对插件清单](../hardware/WG-Dual-R5/04_BOM/Harness_parts.csv)。

| 功能 | A 轴 | B 轴 |
| :--- | :--- | :--- |
| **三相输出** | J2，1 / 2 / 3 脚为 U / V / W | J3，1 / 2 / 3 脚为 U / V / W |
| **反馈与测温** | J7，`SPI1` / `TMR3` | J8，`SPI3` / `TMR5` |
| **PWM 通道 CH1 / CH2 / CH3** | `TMR4`，`PB6 / PB7 / PB8`（W / V / U） | `TMR1`，`PA8 / PA9 / PA10`（W / V / U） |
| **使能 EN / 低有效故障 nFAULT** | `PC4` / `PC14`（`EXINT14` 下降沿锁存） | `PC8` / `PC7`（`EXINT7` 下降沿锁存） |

**注意：J7 和 J8 在 SPI 模式下线序相同，切换到 ABZ 或数字霍尔时线序不同。** 两座均用 3.3 V 单端信号，每轴传感器供电按 40 mA 预算。

| 脚号 | 两轴 SPI 磁编 | J7 · ABZ / 开关霍尔 | J8 · ABZ / 开关霍尔 |
| :---: | :--- | :--- | :--- |
| 1 | 3.3 V | 3.3 V | 3.3 V |
| 2 | GND | GND | GND |
| 3 | CS（低有效） | Z / H3 | A / H1 |
| 4 | SCK | 留空 | B / H2 |
| 5 | MISO（编码器输出） | A / H1 | Z / H3 |
| 6 | MOSI（主控输出） | B / H2 | 留空 |
| 7 | NTC 回线（板上接地） | NTC 回线 | NTC 回线 |
| 8 | 电机 NTC 输入 | `PC0` | `PC1` |

7、8 脚跨接 10 kΩ B3950 绝缘绕组 NTC（裸电机辨识可在固件中设 `require_motor_ntc = false`，板载功率区 NTC 仍强制保护）。详见[逐芯核线表](../hardware/WG-Dual-R5/04_BOM/Harness_Check.csv)和[主控引脚表](../hardware/WG-Dual-R5/05_WG_FOC/U1_Pinout.csv)。

---

## 3. 通信总线与调试接口（RS-485 / CAN / USB-C / SWD）

左右两侧均用 Molex Mini-SPOX 2.50 mm 四芯卧插座，同侧两座共用总线便于菊花链级联；通信与调试口共地，未做电气隔离。**左侧 1 脚在上，右侧 1 脚在下。**

| 总线 | 板端插座 | 1 → 4 脚 | 读图方向 | 芯片与参数 |
| :--- | :--- | :--- | :--- | :--- |
| **RS-485** | J1 / J10 | V、GND、485A、485B | 左侧从上往下 | `SPI2` → U6 [CDCTL01A](https://dukelec.com/en/cdctl01a.html)（16 MHz 晶振，硬件双 MAC 滤波）+ U4 THVD1420；备选去 U6 焊 R80–R82 改 `USART3` 直连 |
| **CAN** | J11 / J12 | V、GND、CANL、CANH | 右侧从下往上 | `CAN2`（`PB12/PB13`）+ U7 TJA1051T/3，经典 CAN 2.0A/B（最高 1 Mbit/s，不支持 CAN FD；固件强制禁自动重传与 ES0003 故障锁死） |

- **级联供电与终端电阻**：四个 V 脚各经独立保险接 12–24 V 母线（单口下游辅助负载 ≤ 1 A，仅通信时 1 脚留空，严禁由此给电机供电）；`JP1`（RS-485）与 `JP2`（CAN）短接接入 120 Ω 终端电阻，仅在总线两端启用。

| 调试点 | 用法 |
| :--- | :--- |
| **J5 · USB-C** | CH343P 转 `USART6`（`PA11/PA12`），直连 `WG_FOC_Studio` / `wg-foc-cli` 或输出诊断 CSV；USB 不给主板供电 |
| **J4 · SWD** | 1–6 脚：`NRST`、`3.3 V 参考`、`GND`、`PA15 (SCOPE_OUT)`、`SWCLK`、`SWDIO`；逻辑分析仪接 4 脚与 3 脚可直接实测 20 kHz 快环 ISR 耗时脉宽 |
| **D2 / D6 指示灯** | `D2` 绿灯接 `PB1`（正常），`D6` 红灯接 `PB2`（故障锁存/超温告警） |

相关参考：[调试口与测点图](../hardware/WG-Dual-R5/02_Drawings/Wiring-04.pdf) · [无电机上电诊断](../hardware/WG-Dual-R5/05_WG_FOC/bench/README.md) · [采样时序](../hardware/WG-Dual-R5/06_Checks/Sampling.md) · [R5 固件烧录入口与中断挂接](../bsp/wg_dual_r5/README.md)

---

## 4. 通用 MCU 移植四步指南

若需将 `WG_FOC` 移植至其他自研板卡（AT32 / STM32 / GD32 / TI C2000 等）：

1. **拷贝参考模板**：
   - 双轴 AT32F435 参考 [`bsp/wg_dual_r5/`](../bsp/wg_dual_r5/README.md)；
   - 单轴 STM32G4 + DRV8323RS + TLE5014 + CDBUS 参考 [`bsp/cdfoc_v4/`](../bsp/cdfoc_v4/README.md)；
   - 通用 6x 互补 PWM 参考 [`bsp/stm32g4/`](../bsp/stm32g4/README.md) 或直接复制 [`bsp/template/`](../bsp/template/) 为 `bsp/<your_mcu>/`，在 `bsp_board_cfg.h` 中填写采样电阻、运放增益、母线分压与 PWM 频率。
2. **实现 4 个 HAL 驱动（+ 可选通信口）**：
   - `bsp_pwm.c`：中心对齐三相 PWM 占空比更新与安全封锁/使能；
   - `bsp_adc.c`：PWM 谷底触发 ADC 注入采样与三相电流重构（无电流采样硬件可将 `get_phase_currents` 置 `NULL` 并启用电压型 FOC）；
   - `bsp_encoder.c`：SPI/ABZ 磁编、线性霍尔 ADC 或开关霍尔电平/硬件周期捕获读取；
   - `bsp_time.c`：微秒计数（`DWT->CYCCNT`）与临界区中断开关（`PRIMASK`）。
3. **选择编译配置**：
   - 无 FPU MCU 设 `FOC_USE_FLOAT=0`（默认 `FOC_FIXED_SATURATE=1` 防溢出），低主频 MCU 可设 `FOC_SPEED_EST_DIV=4U`；
   - 通过 `-DFOC_CTRL_PATH=CASCADE_PID` / `HYBRID_LQR` / `ADRC` 选择外环路径；
   - 无电流采样硬件设 `FOC_ENABLE_CURRENT_LOOP=0` 或运行期调用 `foc_controller_set_voltage_model(&app.motor, true)`。
4. **挂接三级实时入口**：
   - **ADC 注入中断（16–40 kHz）** → `foc_app_fast_isr(&g_app)`；
   - **中环定时中断（1–4 kHz）** → `foc_app_medium_isr(&g_app)`；
   - **`main()` 主循环** → `foc_app_slow_loop(&g_app)`。

> 生成离线中文 HTML API 参考手册（需安装 `doxygen`）：在仓库根目录运行 `doxygen Doxyfile`。
