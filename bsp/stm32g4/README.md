# STM32G4 参考 BSP 移植说明

本目录提供针对 **STM32G431 / STM32G474（Cortex-M4F @ 170 MHz）** 的 `WG_FOC` 参考移植实现，展示中心对齐 PWM、三电阻注入采样重构、SPI 磁编码器 / 开关霍尔硬件捕获与 PRIMASK 临界区的完整对接方式。

## 1. 外设配置清单（STM32CubeMX）

| 外设 | 推荐配置 | 作用 |
| :--- | :--- | :--- |
| **TIM1** | 中心对齐模式 1，`ARR = 4250`（20 kHz），开启 CH1/2/3 互补输出与硬件死区 + BKIN，CH4 设于谷底（CCR4 ≈ 4240）输出 TRGO2 | 三相 SVPWM 输出与硬件过流瞬时刹停 |
| **ADC1 / ADC2** | 12 位，双 ADC 注入同步模式，外部触发源 `TIM1_TRGO2`，开启 ADC1 注入转换完成中断（最高优先级） | PWM 谷底无噪声采样三相下桥电阻电流与母线电压 |
| **SPI1** | 16-bit 全双工主模式（CPOL=0, CPHA=1，≤10 MHz） | 读取 14 位绝对式磁编码器（AS5047P / MT6701） |
| **TIM3**（可选） | Hall Sensor Interface，1 MHz 计数时钟（1 µs/tick） | 硬件捕获霍尔换相边沿间隔并回填 `bsp_stm32g4_on_hall_capture_us()` |
| **TIM6** | 1 kHz 周期更新中断（优先级低于 ADC 注入中断） | 驱动中环外环控制与状态机 |
| **USART2 + DMA** | 1 Mbps，DMA 循环接收 + 空闲中断 | 承载 KPCD Rev4.4 协议与 VOFA+ 实时波形 |

## 2. 最小接入骨架

```c
#include "app/motor_app.h"
#include "bsp_stm32g4_cfg.h"

static foc_app_t g_app;

void motor_system_init(foc_comm_if_t comm, foc_nv_storage_t nv)
{
	foc_app_hw_t hw = {
	    .hal_pwm = bsp_stm32g4_pwm_hal(),
	    .hal_adc = bsp_stm32g4_adc_hal(),
	    .hal_encoder = bsp_stm32g4_encoder_hal(),
	    .hal_time = bsp_stm32g4_time_hal(),
	    .comm = comm,
	    .nv_storage = nv,
	    .elec_sensor_type = FOC_ELEC_SENSOR_ENCODER,
	    .fast_loop_hz = STM32G4_PWM_FREQ_HZ,
	    .medium_loop_hz = 1000.0f,
	};

	(void)foc_app_init(&g_app, &hw);
}

/* 20 kHz ADC 注入完成中断（最高优先级） */
void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
	if (hadc == &hadc1)
		foc_app_fast_isr(&g_app);
}

/* 1 kHz TIM6 定时器更新中断 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if (htim == &htim6)
		foc_app_medium_isr(&g_app);
}

/* 主循环 / 低优先级 RTOS 任务 */
void motor_system_poll(void)
{
	foc_app_slow_loop(&g_app);
}
```

## 3. 编译对接

在真实 STM32G4 工程中将 `bsp_stm32g4_foc.c` 加入编译，并定义宏 `-DWG_FOC_USE_STM32G4_HAL` 即可启用 CubeMX HAL 外设调用；无 CubeMX 环境时可不定义该宏进行语法与接口静态校验。
