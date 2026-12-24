/*
 * foc_calib_offset.h - ADC 电流采样通道零点偏移自动校准
 */

#ifndef WG_FOC_CALIB_OFFSET_H
#define WG_FOC_CALIB_OFFSET_H

#include "foc_hal_adc.h"
#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	uint32_t sample_count; /* 平均采样次数（如 1000 次） */
	int32_t min_valid_raw; /* 零电流原始 ADC 计数值合理下限 */
	int32_t max_valid_raw; /* 零电流原始 ADC 计数值合理上限 */
} foc_calib_offset_cfg_t;

typedef struct {
	foc_calib_offset_cfg_t cfg;
	int64_t sum_a;
	int64_t sum_b;
	int64_t sum_c;
	uint32_t count;
	float offset_a; /* 三相零电流原始 ADC 计数值均值（使用 float 防止定点溢出） */
	float offset_b;
	float offset_c;
	bool running;
	bool done;
	bool passed;
} foc_calib_offset_t;

void foc_calib_offset_default_cfg(foc_calib_offset_cfg_t *cfg);
void foc_calib_offset_start(foc_calib_offset_t *cal, const foc_calib_offset_cfg_t *cfg);

/* 在 PWM 封锁状态下于快环逐次采样，校准结束返回 true（结果见 cal->passed） */
bool foc_calib_offset_step(foc_calib_offset_t *cal, const foc_hal_adc_t *hal_adc);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CALIB_OFFSET_H */
