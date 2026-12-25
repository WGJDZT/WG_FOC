# CDFOC v4.3.1 + TLE5014 板级支持包（BSP）

本目录为 **CDFOC v4.3.1**（`STM32G431CBUx` + `DRV8323RS` + `6 × BSZ105N04NSG`）与 **TLE5014SP16-E0001** 磁编码器子板提供完整的 `WG_FOC` 硬件适配层，默认面向 **单精度浮点路径（`FOC_USE_FLOAT=1`）+ 电流闭环路径（`FOC_ENABLE_CURRENT_LOOP=1`）**。

---

## 1. 硬件引脚与外设映射（严格核对原理图）

| 模块 | 信号名 | MCU 引脚 | 外设 / 通道 | 关键硬件说明 |
| :--- | :--- | :--- | :--- | :--- |
| **时钟** | `OSC_IN / OUT` | `PF0 / PF1` | HSE `12 MHz` | 外部晶振 `Y1`，PLL 倍频至 `170 MHz` |
| **三相 PWM (3x 模式)** | `DRV_PWM_A` | `PA10` | `TIM1_CH3` | 接 DRV8323RS `INHA`（**注意与通道反序：A=CH3**） |
| | `DRV_PWM_B` | `PA9` | `TIM1_CH2` | 接 DRV8323RS `INHB`（B=CH2） |
| | `DRV_PWM_C` | `PA8` | `TIM1_CH1` | 接 DRV8323RS `INHC`（**C=CH1**）；无 `CHxN` 互补引脚 |
| **DRV8323RS SPI** | `DRV_SCK / SDO / SDI` | `PC10 / PB4 / PB5` | `SPI3` | **Mode 1 (`CPOL=0, CPHA=1`), 16-bit**, ≤ 10 MHz |
| | `DRV_CS / EN / FAULT` | `PC11 / PA15 / PB6` | GPIO | `nSCS` 低有效、`ENABLE` 高有效、`nFAULT` 开漏低有效 |
| **电流采样 (CSA)** | `AMP_A` | `PA0` | `ADC1_IN1` | 20 mΩ 下桥电阻 `R19`，默认 CSA 增益 `10 V/V`（±8.25 A） |
| | `AMP_B` | `PA1` | `ADC2_IN2` | 20 mΩ 下桥电阻 `R15` |
| | `AMP_C` | `PA2` | `ADC1_IN3` | 20 mΩ 下桥电阻 `R18` |
| **母线电压 & 温度** | `VSEN` | `PC4` | `ADC2_IN5` | `75 K (R28) / 4.7 K (R29)` 分压，分压比 `16.9574`（满量程 55.96 V） |
| | `NTC` | `PA3` | `ADC1_IN4` | `J6` 电机温度口，`10 K (R22)` 上拉至 `+3.3V`，10K B=3950 换算 |
| **TLE5014 磁编码器** | `SEN_CS` | `PA4` | GPIO Output | 低有效软件片选（串 10 Ω） |
| | `SEN_SCK` | `PA5` | `SPI1_SCK` | **Mode 1 (`CPOL=0, CPHA=1`), 16-bit**, ≤ 8 MHz |
| | `SEN_SDO / SDI` | `PA6 / PA7` | `SPI1_MISO / MOSI` | `DATA` 直连 `MOSI`、经 `470 Ω (R2)` 隔离接 `MISO`；15 位 `CPR=32768` + CRC-8 |
| **RS-485 / 调试 / LED** | `CDCTL01A` | `PB12~PB15, PC6` | `SPI2` + INT | 板载 CDBUS RS-485 通信接口（可按需对接 `hw.comm`） |
| | `DBG_TX / LED_G / R` | `PB10 / PB0 / PB1` | `USART3_TX` / GPIO | 串口日志与状态指示灯 |

---

## 2. STM32CubeMX 关键配置清单

1. **RCC**：HSE 12 MHz → PLL `SYSCLK = 170 MHz`。无需手动写寄存器——`bsp_cdfoc_v4_time_hal()` / `bsp_cdfoc_v4_init_hw()` 会自动幂等置位 `CoreDebug->DEMCR[TRCENA]` 与 `DWT->CTRL[CYCCNTENA]` 开启微秒周期计数和 `delay_us()`。
2. **TIM1（20 kHz 中心对齐 3x PWM）**：
   - `Counter Mode = Center Aligned Mode 1`，`Prescaler = 0`，`ARR = 4250`（170 MHz / (2 × 20 kHz)）。
   - 仅启用 `CH1 / CH2 / CH3` 为 `PWM Generation CHx`（**不要启用 `CHxN` 互补输出**，下桥驱动与 100 ns 死区由 DRV8323RS 内部硬件生成）。
   - `CH4` 设为 `PWM Generation No Output`（`CCR4 = 4240` 靠近谷底/下桥导通中点），`TRGO2 = OC4REF` 触发 ADC1/ADC2 注入组。
3. **ADC1 / ADC2（双 ADC 注入采样）**：
   - `External Trigger = TIM1 Trigger Out Event 2`，12-bit 右对齐。
   - `ADC1` 注入序列：`Rank1 = IN1 (PA0, AMP_A)`、`Rank2 = IN3 (PA2, AMP_C)`、`Rank3 = IN4 (PA3, NTC)`，开启 `ADC1_2_IRQn` 中断。
   - `ADC2` 注入序列：`Rank1 = IN2 (PA1, AMP_B)`、`Rank2 = IN5 (PC4, VSEN)`。
4. **SPI3（DRV8323RS）**：Full-Duplex Master，16-bit MSB-first，**CPOL=Low, CPHA=2 Edge (Mode 1)**，波特率约 5.3 MHz（≤ 10 MHz），软件 NSS (`PC11`)；`PB6 (DRV_FAULT)` 建议配为下降沿 EXTI（微秒级无 SPI 阻塞硬件封波）。驱动内部采用直操寄存器有限周期超时轮询，彻底规避高优先级 ADC 中断内的 `HAL_GetTick()` 死锁；并支持寄存器 `0x06` `CSA_CAL_A/B/C` 内部短接零偏校准（使能 PWM 前自动防呆解除）。
5. **SPI1（TLE5014SP16-E0001）**：**Half-Duplex Master (1-line BIDIMODE)**，16-bit MSB-first，**CPOL=Low, CPHA=2 Edge (Mode 1)**，波特率约 5.3 MHz（≤ 8 MHz），软件 NSS (`PA4`)。支持两种读取模式：
   - **默认 ISR 安全寄存器直采**：零 `HAL_GetTick()` 依赖；
   - **DMA 零等待提前采样缓存模式**（调用 `bsp_cdfoc_v4_tle5014_set_dma_mode(true)` 或定义 `CDFOC_TLE5014_USE_DMA=1`）：在 `TIM1_CH4` 提前调用 `bsp_cdfoc_v4_tle5014_dma_start()`，DMA 完成回调调用 `bsp_cdfoc_v4_tle5014_on_dma_cplt()`，快环读取磁编耗时趋近 `0 µs`。
6. **SPI2（CDCTL01A CDBUS RS-485）**：Full-Duplex Master，8-bit MSB-first，**CPOL=Low, CPHA=1 Edge (Mode 0)**，波特率约 10.6 MHz，软件 NSS (`PB12`)；内置 4 帧发送环形队列与突发接收搬运；`PC6 (CD_INT)` 配置为下降沿外部中断。调用 `bsp_cdfoc_v4_bind_kpcd_hooks(&g_app)` 后，上位机写 KPCD `MAC` / `BAUD_RATE` 寄存器会在写应答 ACK 完整移出 RS-485 后实时生效至 `CDCTL01A` 硬件滤波器与波特率分频，写 `DO_REBOOT` 会立即关断 TIM1 PWM 并执行 `NVIC_SystemReset()`。
7. **USART3（PB10 `DBG_TX` 专用波形/诊断口）**：单向 TX，推荐 `1 Mbps ~ 2 Mbps`，自动绑定至 `hw.scope_comm` 供 VOFA+ 与 `foc_app_dump_blackbox()` 使用，与 RS-485 CDBUS (`hw.comm`) 完全物理隔离。
8. **内部 Flash 掉电存储（A/B 双页乒乓，参数表 v4）**：自动使用 STM32G431CB 末两页 `Page 62 (0x0801F000)` 与 `Page 63 (0x0801F800)` 实现 64 位双字乒乓写入，单页 2032 B 载荷轻松容纳完整参数表 v4（含 256 点齿槽表 + 64 点编码器 INL 表，总计 ~436 B；链接脚本 `.ld` 须保留末 4 KB 不放代码）。
9. **TIM6**：1 kHz 定时更新中断（挂载 `cdfoc_v4_example_medium_isr()`）。

---

## 3. 开箱即用完整参考工程（[cdfoc_v4_app_example.h](cdfoc_v4_app_example.h) / [cdfoc_v4_app_example.c](cdfoc_v4_app_example.c)）

编译宏：
```text
WG_FOC_USE_STM32G4_HAL=1
FOC_USE_FLOAT=1
FOC_ENABLE_CURRENT_LOOP=1
FOC_CTRL_PATH=1   # 1=CASCADE_PID, 2=HYBRID_LQR, 3=ADRC
```

将 `bsp/cdfoc_v4/*.c`（含 `cdfoc_v4_app_example.c`）加入 CubeMX 工程，只需在对应回调中挂接 6 个入口即可直接运行：
```c
#include "bsp/cdfoc_v4/cdfoc_v4_app_example.h"

/* 1. main() 外设初始化完成后调用一次，并在 while(1) 中循环调度慢环 */
void app_main_entry(void)
{
	if (cdfoc_v4_example_init() != FOC_OK)
		Error_Handler();

	while (1)
		cdfoc_v4_example_slow_loop();
}

/* 2. 20 kHz 快环电流/SVPWM 中断 */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	if (hadc == &hadc1)
		cdfoc_v4_example_fast_isr();
}

/* 3. 1 kHz 中环速度/位置/轨迹/保护中断 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim == &htim6)
		cdfoc_v4_example_medium_isr();
}

/* 4. PB6 (DRV_FAULT) 与 PC6 (CD_INT) 下降沿外部中断 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	if (GPIO_Pin == DRV_FAULT_Pin)
		cdfoc_v4_example_on_drv_fault_irq();
	else if (GPIO_Pin == CD_INT_Pin)
		cdfoc_v4_example_on_cdbus_irq();
}
```

---

## 4. 首次上电安全 Bring-up 检查项

1. **限流电源供电**：首次上电将直流电源设为 `24 V / 0.5 A` 限流；确认 `cdfoc_v4_example_init()` 返回 `FOC_OK`、绿灯常亮且 `bsp_cdfoc_v4_poll_drv_fault()` 无 `nFAULT` 锁存。
2. **验证母线与温度**：读取 `get_vbus()` 核对与万用表实测一致（误差 < 0.3 V），读取 `get_temp_motor()` 核对室温约 25 °C。
3. **验证 TLE5014**：手转电机轴一圈，确认 `read_raw_count()` 在 `0 ~ 32767` 连续单调变化且 `valid == true`（CRC-8 零丢包）。
4. **全自动六步自校准并落盘**：依次执行 `cdfoc_v4_example_start_csa_offset_calib()`（启用 DRV8323RS 内部短接 CSA 精准测零偏并自动解除）→ `foc_app_start_motor_calib()`（自动同步冷态 `rs_nominal` 基准温度）→ `foc_app_start_encoder_calib()` → `foc_app_start_flux_calib()`（自动辨识永磁磁链 $\psi_f$ 与 $K_t$）→ 按需执行 `foc_app_start_anticog_calib()` / `foc_app_start_inertia_calib()`（LQR/ADRC 自动整定）→ `foc_app_save_params()` 将电机参数、增益及 256 点齿槽/64 点 INL 查表一并写入 A/B 乒乓 Flash。若电流环发散，将 `CDFOC_CSA_INVERT` 在 `1` 与 `0` 之间切换一次即可确认 CSA 采样极性。
