/*
 * bsp_board_cfg.h - 单板硬件参数配置模板（移植新驱动板时按实际电路修改）
 */

#ifndef WG_FOC_BSP_BOARD_CFG_H
#define WG_FOC_BSP_BOARD_CFG_H

#include "hal/hal_adc.h"
#include "hal/hal_encoder.h"
#include "hal/hal_pwm.h"
#include "hal/hal_time.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 功率级与采样硬件参数 */
#define BSP_PWM_FREQ_HZ (20000.0f)	  /* PWM 载波频率 (Hz) */
#define BSP_ADC_RESOLUTION (4096.0f)	  /* ADC 满量程计数值（12 位） */
#define BSP_ADC_VREF_V (3.3f)		  /* ADC 参考电压 (V) */
#define BSP_SHUNT_RESISTANCE_OHM (0.005f) /* 采样电阻阻值 (Ohm) */
#define BSP_CURRENT_AMP_GAIN (20.0f)	  /* 电流采样运放增益 */
#define BSP_VBUS_DIVIDER_RATIO (11.0f)	  /* 母线分压比 (R_top + R_bot) / R_bot */
#define BSP_ENCODER_CPR (16384U)	  /* 编码器单圈分辨率（14 位磁编） */

/* 获取绑定到本驱动板的 HAL 句柄 */
foc_hal_pwm_t bsp_pwm_get_hal(void);
foc_hal_adc_t bsp_adc_get_hal(void);
foc_hal_encoder_t bsp_encoder_get_hal(void);
foc_hal_time_t bsp_time_get_hal(void);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_BOARD_CFG_H */
