/*
 * calib_offset.c - ADC 零电流偏移校准实现
 */

#include "calibration/calib_offset.h"
#include <string.h>

/**
 * foc_calib_offset_default_cfg() - 初始化 ADC 零电流偏移校准的默认配置参数
 * @cfg: 偏移校准配置结构体指针（NULL 时直接返回）
 */
void foc_calib_offset_default_cfg(foc_calib_offset_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->sample_count = 1000U;
	cfg->min_valid_raw = 1000;
	cfg->max_valid_raw = 3096;
}

/**
 * foc_calib_offset_start() - 启动三相 ADC 零电流偏移采集校准流程
 * @cal: 偏移校准状态结构体指针（NULL 时直接返回）
 * @cfg: 偏移校准配置结构体指针（NULL 时自动加载默认配置）
 */
void foc_calib_offset_start(foc_calib_offset_t *cal, const foc_calib_offset_cfg_t *cfg)
{
	if (cal == NULL)
		return;
	memset(cal, 0, sizeof(*cal));
	if (cfg != NULL)
		cal->cfg = *cfg;
	else
		foc_calib_offset_default_cfg(&cal->cfg);
	if (cal->cfg.sample_count == 0U)
		cal->cfg.sample_count = 1000U;
	cal->running = true;
}

/**
 * foc_calib_offset_step() - 执行单步三相电流 ADC 原始码采样并在采满后写入零偏
 * @cal: 偏移校准状态结构体指针
 * @hal_adc: ADC 硬件抽象层句柄指针，用于读取原始码并回写零偏均值
 *
 * Return: 采样完成或硬件读取异常终止时返回 true，仍在采集中或未运行时返回 false
 */
bool foc_calib_offset_step(foc_calib_offset_t *cal, const foc_hal_adc_t *hal_adc)
{
	int32_t ra = 0, rb = 0, rc = 0;

	if (cal == NULL || !cal->running)
		return false;

	if (hal_adc != NULL && hal_adc->ops != NULL && hal_adc->ops->read_currents_raw != NULL) {
		if (hal_adc->ops->read_currents_raw(hal_adc->ctx, &ra, &rb, &rc) != FOC_OK) {
			cal->running = false;
			cal->done = true;
			cal->passed = false;
			return true;
		}
	}

	cal->sum_a += ra;
	cal->sum_b += rb;
	cal->sum_c += rc;
	cal->count++;

	if (cal->count >= cal->cfg.sample_count) {
		int32_t avg_a = (int32_t)(cal->sum_a / (int64_t)cal->count);
		int32_t avg_b = (int32_t)(cal->sum_b / (int64_t)cal->count);
		int32_t avg_c = (int32_t)(cal->sum_c / (int64_t)cal->count);
		bool ok = (avg_a >= cal->cfg.min_valid_raw && avg_a <= cal->cfg.max_valid_raw) &&
			  (avg_b >= cal->cfg.min_valid_raw && avg_b <= cal->cfg.max_valid_raw) &&
			  (avg_c >= cal->cfg.min_valid_raw && avg_c <= cal->cfg.max_valid_raw);

		cal->offset_a = (float)cal->sum_a / (float)cal->count;
		cal->offset_b = (float)cal->sum_b / (float)cal->count;
		cal->offset_c = (float)cal->sum_c / (float)cal->count;

		if (ok && hal_adc != NULL && hal_adc->ops != NULL &&
		    hal_adc->ops->set_current_offsets != NULL) {
			hal_adc->ops->set_current_offsets(hal_adc->ctx, cal->offset_a,
							  cal->offset_b, cal->offset_c);
		}

		cal->running = false;
		cal->done = true;
		cal->passed = ok;
		return true;
	}

	return false;
}
