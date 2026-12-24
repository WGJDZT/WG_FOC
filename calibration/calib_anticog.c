/*
 * calib_anticog.c - 正反转均值消摩擦的齿槽转矩自动标定实现
 */

#include "calibration/calib_anticog.h"
#include <math.h>
#include <string.h>
#include "core/math_util.h"

/**
 * foc_calib_anticog_default_cfg() - 初始化齿槽转矩标定的默认配置参数
 * @cfg: 齿槽转矩标定配置结构体指针（NULL 时直接返回）
 */
void foc_calib_anticog_default_cfg(foc_calib_anticog_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->hold_time_s = FOC_R(0.02);
	cfg->settle_ratio = FOC_R(0.5);
	cfg->max_iq_limit = FOC_R(5.0);
}

/**
 * foc_calib_anticog_start() - 启动正反转齿槽转矩自动标定流程
 * @cal: 齿槽转矩标定状态结构体指针（NULL 时直接返回）
 * @cfg: 标定配置结构体指针（NULL 时自动加载默认配置）
 */
void foc_calib_anticog_start(foc_calib_anticog_t *cal, const foc_calib_anticog_cfg_t *cfg)
{
	if (cal == NULL)
		return;
	memset(cal, 0, sizeof(*cal));
	if (cfg != NULL)
		cal->cfg = *cfg;
	else
		foc_calib_anticog_default_cfg(&cal->cfg);
	cal->stage = FOC_ACAL_SWEEP_FWD;
}

/**
 * finalize_anticog_table() - 对正反转均值去直流分量并归一化生成齿槽补偿查找表
 * @cal: 齿槽转矩标定状态结构体指针，输出写入 out_max_iq 与 int8_t [-127, +127] 的 out_lut
 */
static void finalize_anticog_table(foc_calib_anticog_t *cal)
{
	float merged[FOC_ANTICOG_LUT_SIZE];
	float mean_dc = 0.0f;
	float peak = 0.0f;
	size_t i;

	for (i = 0U; i < FOC_ANTICOG_LUT_SIZE; i++) {
		merged[i] = 0.5f * (cal->fwd_iq[i] + cal->rev_iq[i]);
		mean_dc += merged[i];
	}
	mean_dc /= (float)FOC_ANTICOG_LUT_SIZE;

	for (i = 0U; i < FOC_ANTICOG_LUT_SIZE; i++) {
		float v = merged[i] - mean_dc;

		merged[i] = v;
		if (fabsf(v) > peak)
			peak = fabsf(v);
	}

	if (peak < 1e-4f || peak > FOC_TO_FLOAT(cal->cfg.max_iq_limit)) {
		cal->stage = FOC_ACAL_FAILED;
		return;
	}

	cal->out_max_iq = FOC_FROM_FLOAT(peak);
	for (i = 0U; i < FOC_ANTICOG_LUT_SIZE; i++) {
		float scaled = (merged[i] / peak) * 127.0f;

		if (scaled > 127.0f)
			scaled = 127.0f;
		if (scaled < -127.0f)
			scaled = -127.0f;
		cal->out_lut[i] = (int8_t)lrintf(scaled);
	}
	cal->stage = FOC_ACAL_DONE;
}

/**
 * foc_calib_anticog_step() - 执行单步齿槽转矩正反转位置扫描与稳态电流采样
 * @cal: 齿槽转矩标定状态结构体指针
 * @iq_fbk: 当前 q 轴反馈电流（单位：A）
 * @target_pos_out: 输出当前步进槽位的目标机械位置指令指针
 * @dt: 控制步长（单位：s，需大于 0）
 *
 * Return: 标定结束（成功或失败）时返回 true，仍在进行中或参数无效时返回 false
 */
bool foc_calib_anticog_step(foc_calib_anticog_t *cal, foc_real_t iq_fbk, foc_pos_t *target_pos_out,
			    foc_real_t dt)
{
	foc_real_t settle_t;
	float slot_ang_f;

	if (cal == NULL || target_pos_out == NULL || dt <= FOC_ZERO)
		return false;
	if (cal->stage != FOC_ACAL_SWEEP_FWD && cal->stage != FOC_ACAL_SWEEP_REV)
		return true;

	slot_ang_f = (float)cal->slot_idx * 6.2831853f / (float)FOC_ANTICOG_LUT_SIZE;
	*target_pos_out = foc_pos_make(0, FOC_FROM_FLOAT(slot_ang_f));

	cal->slot_timer_s += dt;
	settle_t = foc_mul(cal->cfg.hold_time_s, cal->cfg.settle_ratio);
	if (cal->slot_timer_s >= settle_t) {
		cal->slot_iq_sum += FOC_TO_FLOAT(iq_fbk);
		cal->slot_samples++;
	}

	if (cal->slot_timer_s < cal->cfg.hold_time_s)
		return false;

	/* 完成当前槽位采集，写入对应方向缓冲 */
	{
		float avg =
		    (cal->slot_samples > 0U) ? (cal->slot_iq_sum / (float)cal->slot_samples) : 0.0f;

		if (cal->stage == FOC_ACAL_SWEEP_FWD)
			cal->fwd_iq[cal->slot_idx] = avg;
		else
			cal->rev_iq[cal->slot_idx] = avg;
	}

	cal->slot_timer_s = FOC_ZERO;
	cal->slot_iq_sum = 0.0f;
	cal->slot_samples = 0U;

	if (cal->stage == FOC_ACAL_SWEEP_FWD) {
		if (cal->slot_idx + 1U < FOC_ANTICOG_LUT_SIZE) {
			cal->slot_idx++;
			return false;
		}
		/* 正向扫描完成，反向扫回抵消摩擦 */
		cal->stage = FOC_ACAL_SWEEP_REV;
		return false;
	}

	if (cal->slot_idx > 0U) {
		cal->slot_idx--;
		return false;
	}

	finalize_anticog_table(cal);
	return true;
}
