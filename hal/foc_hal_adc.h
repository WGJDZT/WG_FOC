/*
 * foc_hal_adc.h - 相电流、母线电压与温度采样硬件抽象接口
 */

#ifndef WG_FOC_HAL_ADC_H
#define WG_FOC_HAL_ADC_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_err_t (*init)(void *ctx);
	/* 读取三相电流通道原始 ADC 计数值（供零偏校准使用） */
	foc_err_t (*read_currents_raw)(void *ctx, int32_t *raw_a, int32_t *raw_b, int32_t *raw_c);
	/* 写入校准后的零电流偏移量 */
	void (*set_current_offsets)(void *ctx, foc_real_t off_a, foc_real_t off_b,
				    foc_real_t off_c);
	/* 按当前 SVPWM 扇区重构并读取三相相电流 (A) */
	foc_err_t (*get_phase_currents)(void *ctx, uint8_t svm_sector, foc_abc_t *i_abc);
	/* 读取直流母线电压 (V) */
	foc_real_t (*get_vbus)(void *ctx);
	/* 读取功率管温度 (deg C) */
	foc_real_t (*get_temp_mos)(void *ctx);
	/* 读取电机绕组温度 (deg C) */
	foc_real_t (*get_temp_motor)(void *ctx);
} foc_hal_adc_ops_t;

typedef struct {
	void *ctx;
	const foc_hal_adc_ops_t *ops;
} foc_hal_adc_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HAL_ADC_H */
