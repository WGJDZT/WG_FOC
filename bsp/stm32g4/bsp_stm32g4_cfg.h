/*
 * bsp_stm32g4_cfg.h - STM32G4 (如 STM32G431 / G474) FOC 驱动板参考移植头文件
 *
 * 典型硬件映射：
 *  - TIM1 CH1/CH2/CH3 (+ 互补通道 CH1N/CH2N/CH3N)：20 kHz 中心对齐 PWM + 硬件死区 + BKIN 刹停
 *  - TIM1 CH4 (TRGO2)：PWM 谷底触发 ADC1/ADC2 注入采样（三电阻下桥臂电流重构）
 *  - SPI1：14 位磁编码器（AS5047P / MT6701）；或 TIM3 Hall Interface：微秒级开关霍尔捕获
 *  - TIM6：1 kHz 中环定时中断；DWT->CYCCNT：微秒时间戳；PRIMASK：临界区保护
 */

#ifndef WG_FOC_BSP_STM32G4_CFG_H
#define WG_FOC_BSP_STM32G4_CFG_H

#include "hal/hal_adc.h"
#include "hal/hal_encoder.h"
#include "hal/hal_pwm.h"
#include "hal/hal_time.h"

#ifdef __cplusplus
extern "C" {
#endif

/* STM32G431/G474 主频 170 MHz 下的功率级与采样参数 */
#define STM32G4_SYSCLK_HZ (170000000UL)
#define STM32G4_PWM_FREQ_HZ (20000.0f)
#define STM32G4_PWM_ARR (4250U)		 /* 中心对齐：170 MHz / (2 * 20 kHz) = 4250 */
#define STM32G4_ADC_VREF_V (3.3f)	 /* ADC 参考电压 (V) */
#define STM32G4_ADC_FULL_SCALE (4096.0f) /* 12 位 ADC 满量程 */
#define STM32G4_SHUNT_OHM (0.005f)	 /* 下桥采样电阻 (Ohm) */
#define STM32G4_OPAMP_GAIN (16.0f)	 /* STM32G4 内置 OPAMP PGA 16x 增益 */
#define STM32G4_VBUS_DIV_RATIO (16.0f)	 /* 母线电压分压比 (R_top + R_bot) / R_bot */
#define STM32G4_ENCODER_CPR (16384U)	 /* 14 位磁编码器分辨率 */

/* 获取 STM32G4 参考 BSP 绑定的各外设 HAL 句柄 */
foc_hal_pwm_t bsp_stm32g4_pwm_hal(void);
foc_hal_adc_t bsp_stm32g4_adc_hal(void);
foc_hal_encoder_t bsp_stm32g4_encoder_hal(void);
foc_hal_time_t bsp_stm32g4_time_hal(void);

/* 供 CubeMX 生成的 TIM3 Hall 捕获中断回填最近一次换相边沿间隔 (us) */
void bsp_stm32g4_on_hall_capture_us(uint32_t period_us);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_STM32G4_CFG_H */
