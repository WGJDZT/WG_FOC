/*
 * calib_inertia.c - 基于正交锁相正弦激励的机械转动惯量 J 与粘滞阻尼 B 辨识实现
 */

#include "calibration/calib_inertia.h"
#include <math.h>
#include <string.h>

#define ICAL_TWO_PI_F (6.28318530717958647692f)

/**
 * foc_calib_inertia_default_cfg() - 初始化转动惯量与粘滞阻尼辨识的默认配置参数
 * @cfg: 惯量辨识配置结构体指针（NULL 时直接返回）
 * @kt: 电机转矩常数（单位：N·m/A，不大于 1e-6 时回退为默认值 0.105）
 */
void foc_calib_inertia_default_cfg(foc_calib_inertia_cfg_t *cfg, float kt)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->kt = (kt > 1e-6f) ? kt : 0.105f;
	cfg->iq_amp = FOC_R(1.5);
	cfg->exc_freq_hz = 3.0f;
	cfg->warmup_cycles = 2U;
	cfg->measure_cycles = 6U;
}

/**
 * foc_calib_inertia_start() - 启动正弦激励机械转动惯量与阻尼辨识流程
 * @cal: 惯量辨识状态结构体指针（NULL 时直接返回）
 * @cfg: 辨识配置结构体指针（NULL 时使用默认配置）
 */
void foc_calib_inertia_start(foc_calib_inertia_t *cal, const foc_calib_inertia_cfg_t *cfg)
{
	if (cal == NULL)
		return;
	memset(cal, 0, sizeof(*cal));
	if (cfg != NULL)
		cal->cfg = *cfg;
	else
		foc_calib_inertia_default_cfg(&cal->cfg, 0.105f);

	if (cal->cfg.kt <= 1e-6f || cal->cfg.iq_amp <= FOC_ZERO || cal->cfg.exc_freq_hz <= 0.1f ||
	    cal->cfg.measure_cycles == 0U) {
		cal->stage = FOC_ICAL_FAILED;
		return;
	}
	cal->stage = (cal->cfg.warmup_cycles > 0U) ? FOC_ICAL_WARMUP : FOC_ICAL_MEASURE;
}

/**
 * foc_calib_inertia_step() - 执行单步正弦电流激励与正交锁相解调以辨识 J 和 B
 * @cal: 惯量辨识状态结构体指针
 * @mech_speed: 当前机械角速度反馈（单位：rad/s）
 * @iq_cmd_out: 输出的 q 轴正弦激励电流指令指针（单位：A）
 * @dt: 控制步长（单位：s，需大于 0）
 *
 * Return: 辨识结束（成功或失败）时返回 true，仍在进行中或参数无效时返回 false
 */
bool foc_calib_inertia_step(foc_calib_inertia_t *cal, foc_real_t mech_speed, foc_real_t *iq_cmd_out,
			    foc_real_t dt)
{
	float dt_f, w_exc, s, c, spd_f;
	float warmup_rad, measure_rad;

	if (cal == NULL || iq_cmd_out == NULL || dt <= FOC_ZERO)
		return false;

	*iq_cmd_out = FOC_ZERO;
	if (cal->stage != FOC_ICAL_WARMUP && cal->stage != FOC_ICAL_MEASURE)
		return true;

	dt_f = FOC_TO_FLOAT(dt);
	w_exc = ICAL_TWO_PI_F * cal->cfg.exc_freq_hz;
	s = sinf(cal->phase_rad);
	c = cosf(cal->phase_rad);
	spd_f = FOC_TO_FLOAT(mech_speed);

	*iq_cmd_out = FOC_FROM_FLOAT(FOC_TO_FLOAT(cal->cfg.iq_amp) * s);

	if (cal->stage == FOC_ICAL_WARMUP) {
		warmup_rad = ICAL_TWO_PI_F * (float)cal->cfg.warmup_cycles;
		cal->phase_rad += w_exc * dt_f;
		if (cal->phase_rad >= warmup_rad) {
			cal->phase_rad -= warmup_rad;
			cal->sin_acc = 0.0f;
			cal->cos_acc = 0.0f;
			cal->measure_time_s = 0.0f;
			cal->stage = FOC_ICAL_MEASURE;
		}
		return false;
	}

	/* 整周期正交锁相解调：A = (2/T) * int(w * sin), C = (2/T) * int(w * cos) */
	cal->sin_acc += spd_f * s * dt_f;
	cal->cos_acc += spd_f * c * dt_f;
	cal->measure_time_s += dt_f;
	cal->phase_rad += w_exc * dt_f;

	measure_rad = ICAL_TWO_PI_F * (float)cal->cfg.measure_cycles;
	if (cal->phase_rad >= measure_rad) {
		*iq_cmd_out = FOC_ZERO;
		if (cal->measure_time_s > 1e-3f) {
			float scale = 2.0f / cal->measure_time_s;
			float a_coef = cal->sin_acc * scale;
			float c_coef = cal->cos_acc * scale;
			float denom = a_coef * a_coef + c_coef * c_coef;
			float tau_amp = cal->cfg.kt * FOC_TO_FLOAT(cal->cfg.iq_amp);

			if (denom > 1e-6f) {
				float j_est = (-tau_amp * c_coef) / (w_exc * denom);
				float b_est = (tau_amp * a_coef) / denom;

				if (j_est > 1e-8f && j_est < 10.0f) {
					cal->inertia_j = j_est;
					cal->damping_b = (b_est > 0.0f) ? b_est : 0.0f;
					cal->stage = FOC_ICAL_DONE;
					return true;
				}
			}
		}
		cal->stage = FOC_ICAL_FAILED;
		return true;
	}

	return false;
}
