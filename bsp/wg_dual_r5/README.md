# WG Dual FOC R5 板级支持包（AT32F435RGT7 双轴有感 + 一键参数辨识）

本目录为自研双轴 FOC 驱动板 **WG Dual FOC R5**（硬件设计工程包位于 [`hardware/WG-Dual-R5/`](../../hardware/WG-Dual-R5/README.md)）的 `WG_FOC` 完整板级适配包，**优先完整支持三类有感反馈**（SPI 磁编码器 / ABZ 正交编码器 / 120° 开关霍尔），并内置严格遵循 R5 硬件安全联锁的**一键全自动有感电机参数辨识流水线**，开箱支持通过 **USB-C (`USART6`)** 或 **RS-485 (`CDCTL01A` / `USART3`)** 直连 **[WG_FOC_Studio](https://github.com/WGJDZT/WG_FOC_Studio)**。

---

## 1. 模块组成

| 文件 | 核心职责 |
| :--- | :--- |
| `bsp_wg_dual_r5_cfg.h` | `AT32F435RGT7` 完整引脚定义、安全门禁参数、5 款 SPI 磁编/ABZ/霍尔枚举与硬件端口抽象 |
| `bsp_wg_dual_r5_foc.c` | 双轴 `EN -> ARM -> PWM` 关断联锁、共享 `PC9 ARM` 单上升沿授权、1024 帧零偏筛查、6 通道 DC 斜率、2/3 相电流重构、34 点板载 NTC 查表、5 款 SPI 磁编解码器、ES0003 防错向 ABZ 展开、开关霍尔与 AT32F435 寄存器级平台初始化 |
| `bsp_wg_dual_r5_comm.h/.c` | USB-C (`USART6` CH343P)、RS-485 `CDCTL01A` (`SPI2` + 16 MHz 晶振，支持双 MAC 硬件滤波 `REG_FILTER`/`REG_FILTER_M0` 与 PLL 高速计算)、RS-485 `USART3` 备选通路，以及单物理口双 MAC (`0x01`/`0x02`/`0xFF`) 无碰撞路由器 |
| `bsp_wg_dual_r5_flash.h/.c` | `AT32F435RGT7` 1 MB Flash 末尾 `4 × 4 KB` 双轴独立 A/B 乒乓防掉电写坏存储（轴 A: `0x080FC000/0x080FD000`；轴 B: `0x080FE000/0x080FF000`） |
| `wg_dual_r5_app.h/.c` | 双轴应用总装配（`foc_app_t[2]` + `foc_dual_motor_t` + `foc_hall_t[2]` + `WG-CDNP v2` `hw_rev=0x0500`）与**一键有感参数辨识状态机**及零 `printf` ASCII 报告生成器 |

---

## 2. 硬件引脚与关键安全不变量（严格对应 `U1_Pinout.csv`）

### 2.1 功率级、同步电流采样与监视通道

| 功能模块 | 轴 A (`BSP_WG_R5_AXIS_A = 0`) | 轴 B (`BSP_WG_R5_AXIS_B = 1`) | 说明 |
| :--- | :--- | :--- | :--- |
| **3x PWM (W/V/U 顺序)** | `TMR4`: `PB6=W(CH1)`, `PB7=V(CH2)`, `PB8=U(CH3)` (MUX2) | `TMR1`: `PA8=W(CH1)`, `PA9=V(CH2)`, `PA10=U(CH3)` (MUX1) | 中心对齐 20 kHz，占空比硬限 `[0.10, 0.90]`；TMR1 主同步 TMR4 (`IS0`) |
| **使能 / 故障 / 锁存** | `PC4=A_EN`, `PC14=A_FLT` | `PC8=B_EN`, `PC7=B_FLT` | 共享 `PC9=ARM` 单上升沿触发；停机严格先清 `EN` -> `__DSB()` -> 清 `ARM` -> 拉低 6 路 `INHx` |
| **三电阻同步采样** | Rank 1: `PA2(ADC1_IN2)=U`, `PA1(ADC2_IN1)=V`, `PA0(ADC3_IN0)=W` | Rank 2: `PA5(ADC1_IN5)=U`, `PA4(ADC2_IN4)=V`, `PA3(ADC3_IN3)=W` | 3-ADC 抢占同步 (`MSSEL=10101`, 47.5 cycles)，`50 mV/A` 非反相，支持 2/3 相重构 |
| **母线与温度 (ADC1 普通)** | `PC3(IN13)=板载 NTC`, `PC0(IN10)=电机 NTC` | `PA6(IN6)=板载 NTC`, `PC1(IN11)=电机 NTC` | 共享 `PC2(IN12)=VDC` (`147k/10k`, 15.7 倍)，母线窗口 `10.5~25.5 V`；裸电机辨识可设 `require_motor_ntc=false`（板载功率 NTC 仍强制 `75 °C` 保护） |

> **安全红线**：
> 1. 严禁单独拉低 `PC9 (ARM)` 当作停机，必须先清 `PC4/PC8 (EN)` 复位触发器；
> 2. 禁止在另一轴运行时再次脉冲 `PC9 (ARM)`；双轴同时启动请使用 `wg_dual_r5_app_arm_and_enable(&app, BSP_WG_R5_AXIS_MASK_BOTH)`，底层会收集两轴就绪后输出**唯一一次**上升沿；
> 3. 上电（即使从 Flash 重载了电机参数）仍强制要求先完成一次实时 **1024 帧静态零偏筛查**（`mean ∈ [1800, 2296]`, `sigma <= 4`, `pp <= 32`）后方可授权出力。

### 2.2 优先适配的有感反馈接口（J7 轴 A / J8 轴 B，3.3V 逻辑）

| 有感模式 | 轴 A (`J7`) | 轴 B (`J8`) | 内置支持与特性 |
| :--- | :--- | :--- | :--- |
| **`BSP_WG_R5_FB_SPI_ENCODER`**（推荐） | `SPI1`: `PB9=CS`, `PB3=SCK`, `PB4=MISO`, `PB5=MOSI` (MUX5) | `SPI3`: `PH2=CS`, `PC10=SCK`, `PC11=MISO`, `PC12=MOSI` (MUX6) | 原生内置 **AS5047P (14b)**、**MT6816 (14b)**、**MT6825 (18b)**、**MA730 (14b)**、**TLE5014 (15b CRC-8)** 及自定义解码钩子，全部带奇偶/CRC/失磁校验 |
| **`BSP_WG_R5_FB_ABZ`** | `TMR3`: `PB4=A(CH1)`, `PB5=B(CH2)` (MUX2), `PB9=Z(EXINT9)` | `TMR5`: `PH2=A(CH1)`, `PC10=B(CH2)` (MUX2), `PC11=Z(EXINT11)` | 采用有符号 16 位模差 `(int16_t)(cnt - prev)` 展开，彻底规避 AT32F435 ES0003 溢出错向缺陷；支持 Z 相零位锁存 |
| **`BSP_WG_R5_FB_DIGITAL_HALL`** | `PB4=H1`, `PB5=H2`, `PB9=H3` | `PH2=H1`, `PC10=H2`, `PC11=H3` | 接入 `observer/hall.c` 自适应 PLL 锁相解算，并支持**正反转自动学习 6 扇区电角度中心表**（免人工查霍尔相序） |

### 2.3 通信、诊断与双轴 Flash 布局

- **USB-C (`J5`, CH343P)**：`USART6` (`PA11=TX MUX8`, `PA12=RX MUX8`)，开箱即用连 `WG_FOC_Studio` 并可同时打印参数辨识 ASCII 摘要。
- **RS-485 (`J1/J10`)**：默认装贴 **CDCTL01A (U6)** 挂 `SPI2`（`PB10=SCK`, `PB14=MISO`, `PB15=MOSI`, `PB11=CD_CS`, `PC5=IRQ`，**16 MHz 晶振 Y2**），硬件自动配置 `FILTER=0x01`（轴 A）与 `FILTER_M0=0x02`（轴 B），单芯片收发双轴单播与 `0xFF` 广播；支持去 U6 焊 R80–R82 的 `USART3` 备选直连。
- **CAN2 (`J11/J12`, TJA1051T/3)**：`PB12=RX`, `PB13=TX` (MUX9)，提供 `bsp_wg_r5_on_can2_error_irq()` 遵循 ES0003 断线立即急停锁死。
- **时序与状态灯**：`PA15=SCOPE_OUT` (`J4.4`) 自动在 20 kHz 快环入口拉高、出口拉低，并同步用 `DWT->CYCCNT` 写入 WG-CDNP 端口 `0x13 DIAG`；`PB1=LED_G`（正常）、`PB2=LED_R`（故障）。

---

## 3. 一键有感电机参数辨识快速上手

### 3.1 辨识全流程

调用 `wg_dual_r5_id_start(&g_r5, BSP_WG_R5_AXIS_A, &id_cfg)`（或在 `WG_FOC_Studio` / CLI 向轴 `0x01`/`0x02` 发送 WG-CDNP 端口 `0x11` 标准任务 `WG_RPC_TASK_FULL_MOTOR_ID = 9`，兼容别名 `WG_R5_RPC_TASK_FULL_ID`）后，固件将自动按以下顺序安全推进：

1. **1024 帧静态零偏筛查**（PWM 关断，约 51 ms）：验证三相零点均值、噪声标准差与峰峰值；
2. **定子相电阻 `Rs` 与相电感 `Ls` 辨识**：采用受 `peak_guard` 约束的低能量直流恒流与高频方波激励，完成后自动整定电流环 PI 带宽；
3. **有感传感器自动对齐**：
   - **SPI 磁编 / ABZ**：正反转双向消摩擦扫描，自动识别方向（`+1/-1`）、实测极对数与电角度零点偏移；开启 `auto_adopt_pole_pairs=true` 时，即使初始不知道电机极对数也会**自动采纳实测极对数并复校零偏**；
   - **120° 开关霍尔**：正反转慢速开环扫描，自动学习 6 个有效霍尔态对应的精确电角度中心表；
4. **永磁体磁链 `psi_f`、转矩常数 `Kt` 与 `KV` 辨识**：速度闭环空载恒速稳态积分求解 `psi_f`，推导 `Kt = 1.5 * pp * psi_f` 与估算空载 `KV`（完成后立即高阻态自由滑行停机，杜绝反接制动引起母线再生过压）；
5. **机械转动惯量 `J` 与粘滞阻尼 `B` 辨识**（可选，默认开启）：正弦力矩锁相解调（若为 `HYBRID_LQR` 路径自动触发离线 DARE 求解；若为 `ADRC` 路径自动更新 `b0_ms = Kt / (1000 * J)`）；
6. **256 点齿槽转矩扫描**（可选，默认关闭，按需开启）；
7. **自动持久化至本轴独立 AT32F435 A/B Flash**，同步刷新全部 KPCD / WG-CDNP v2 寄存器，并在 USB-C 串口输出人类可读参数摘要。

### 3.2 极简 C 集成示例（实机 AT32F435 工程）

```c
#include "bsp/wg_dual_r5/wg_dual_r5_app.h"

static wg_dual_r5_app_t g_r5;

int main(void)
{
	wg_dual_r5_app_cfg_t cfg;
	wg_dual_r5_id_cfg_t id_cfg;

	/* 1. 初始化 AT32F435 时钟(144/288MHz)、安全停机 GPIO、TMR1/4、ADC123 与 DWT */
	if (!bsp_wg_r5_hw_platform_init())
		for (;;)
			;

	/* 2. 装配双轴有感配置（示例：轴 A 接 AS5047P SPI 磁编，轴 B 接 1000线 ABZ 正交） */
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.peak_guard_a = 3.0f;            /* 首次联调安全电流守护上限 (A) */
	cfg.require_motor_ntc = false;      /* 裸电机未接绕组 NTC 时设为 false（功率板 NTC 仍强制保护） */
	cfg.sensor[BSP_WG_R5_AXIS_A].mode = BSP_WG_R5_FB_SPI_ENCODER;
	cfg.sensor[BSP_WG_R5_AXIS_A].spi_type = BSP_WG_R5_ENC_AS5047P;
	cfg.sensor[BSP_WG_R5_AXIS_B].mode = BSP_WG_R5_FB_ABZ;
	cfg.sensor[BSP_WG_R5_AXIS_B].cpr = 4000U; /* 1000 PPR * 4 倍频 */
	cfg.comm.mode = BSP_WG_R5_BUS_USB_USART6; /* USB-C 直连 WG_FOC_Studio，也可选 RS485_CDCTL */
	cfg.comm.mac_a = 0x01U;
	cfg.comm.mac_b = 0x02U;

	if (wg_dual_r5_app_init(&g_r5, &cfg) != FOC_OK)
		for (;;)
			;

	/* 3. 等待 1 kHz 中环喂入首拍母线/温度监视数据后，一键启动轴 A 有感参数辨识 */
	wg_dual_r5_id_default_cfg(&id_cfg);
	id_cfg.auto_adopt_pole_pairs = true; /* 不知道极对数时自动发现并复校 */
	id_cfg.save_to_flash = true;         /* 辨识完毕自动写入 AT32F435 A/B Flash */
	(void)wg_dual_r5_id_start(&g_r5, BSP_WG_R5_AXIS_A, &id_cfg);

	for (;;) {
		wg_dual_r5_app_slow_loop(&g_r5);
	}
}
```

### 3.3 中断挂接清单（定义 `-DWG_FOC_USE_AT32F435_HAL` 编译）

| 中断 / 定时入口 | 调用函数 | 说明 |
| :--- | :--- | :--- |
| `ADC1_2_3_IRQHandler` (20 kHz 抢占完成) | `wg_dual_r5_app_fast_isr(&g_r5, 0, &fa);`<br>`wg_dual_r5_app_fast_isr(&g_r5, 1, &fb);` | 从 `ADC1/2/3` Rank1/Rank2 读出 `U/V/W` 原始码并递增每轴 `frame.index` |
| `SysTick_Handler` / `TMR6` (1 kHz) | `bsp_wg_r5_housekeeping(&g_r5.board, ...);`<br>`wg_dual_r5_app_medium_isr(&g_r5);` | 轮询 `PC2/PC3/PA6/PC0/PC1` 后推进外环与时基 |
| `USART6_IRQHandler` (USB-C) | `bsp_wg_r5_comm_usart6_rx_byte(byte);` | 接收上位机 KPCD / WG-CDNP v2 字节流 |
| `EXINT9_5_IRQHandler` (`PC5 CD_INT`) | `bsp_wg_r5_comm_on_cdctl_irq(&g_r5.router);` | RS-485 `CDCTL01A` 异步收帧事件通知 |
| `EXINT9_5` / `EXINT15_10` (ABZ Z 相) | `bsp_wg_r5_abz_on_z_index(&g_r5.board, axis, cnt);` | 可选 Z 相零脉冲机械零点锁存 |
| `CAN2_SE_IRQHandler` | `bsp_wg_r5_on_can2_error_irq(&g_r5.board);` | ES0003 CAN2 异常立即关断双轴并永久锁死 CAN2 |

---

## 4. PC 端编译与闭环参数辨识仿真验收

无需实体开发板即可在 PC 上完整复现 R5 硬件安全联锁、五款 SPI 磁编解码、ES0003 安全 ABZ 展开、双轴 Flash 掉电回退、双 MAC 总线路由以及**全自动有感参数辨识 + 断电重启闭环调速**：

```bash
cmake -S . -B build_r5 -DFOC_USE_FLOAT=ON -DFOC_CTRL_PATH=CASCADE_PID
cmake --build build_r5 -j
ctest --test-dir build_r5 -R test_wg_dual_r5 --output-on-failure -V
```
