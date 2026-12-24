/*
 * calib_encoder.c - 有感编码器方向检测与电角度零偏校准实现
 */

#include "calibration/calib_encoder.h"
#include <math.h>
#include <string.h>
#include "core/math_util.h"

void foc_calib_encoder_default_cfg(foc_calib_encoder_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->pole_pairs = 7U;
	cfg->align_voltage = FOC_R(2.0);
	cfg->align_time_s = FOC_R(0.4);
	cfg->sweep_speed = FOC_R(6.2831853);
	cfg->sweep_angle = FOC_TWO_PI;
}

void foc_calib_encoder_start(foc_calib_encoder_t *cal, const foc_calib_encoder_cfg_t *cfg)
{
	if (cal == NULL)
		return;
	memset(cal, 0, sizeof(*cal));
	if (cfg != NULL)
		cal->cfg = *cfg;
	else
		foc_calib_encoder_default_cfg(&cal->cfg);
	cal->stage = FOC_ECAL_ALIGN_HOLD;
	cal->detected_dir = 1;
}

/* 使用圆平均（sin/cos 累加）消除 0/2pi 跳变引起的零偏求均误差 */
static void accumulate_offset_sample(foc_calib_encoder_t *cal, foc_real_t raw_mech_angle)
{
	float mech = FOC_TO_FLOAT(raw_mech_angle);
	float elec_raw, cmd, diff;

	if (cal->detected_dir < 0)
		mech = -mech;
	elec_raw = mech * (float)cal->cfg.pole_pairs;
	cmd = FOC_TO_FLOAT(cal->cmd_elec_angle);
	diff = elec_raw - cmd;
	cal->offset_sin_sum += sinf(diff);
	cal->offset_cos_sum += cosf(diff);
	cal->offset_samples++;
}

bool foc_calib_encoder_step(foc_calib_encoder_t *cal, foc_real_t raw_mech_angle, foc_ab_t *u_ab_out,
			    foc_real_t dt)
{
	foc_real_t s, c;

	if (cal == NULL || u_ab_out == NULL || dt <= FOC_ZERO)
		return false;

	foc_sin_cos(cal->cmd_elec_angle, &s, &c);
	u_ab_out->alpha = foc_mul(cal->cfg.align_voltage, c);
	u_ab_out->beta = foc_mul(cal->cfg.align_voltage, s);

	switch (cal->stage) {
	case FOC_ECAL_ALIGN_HOLD:
		cal->timer_s += dt;
		if (cal->timer_s >= cal->cfg.align_time_s) {
			cal->start_mech_angle = raw_mech_angle;
			cal->cmd_elec_angle = FOC_ZERO;
			cal->stage = FOC_ECAL_SWEEP_FWD;
		}
		return false;

	case FOC_ECAL_SWEEP_FWD:
		cal->cmd_elec_angle += foc_mul(cal->cfg.sweep_speed, dt);
		if (cal->cmd_elec_angle >= cal->cfg.sweep_angle) {
			foc_real_t delta;

			cal->cmd_elec_angle = cal->cfg.sweep_angle;
			cal->fwd_mech_end = raw_mech_angle;
			delta = foc_wrap_pi(cal->fwd_mech_end - cal->start_mech_angle);
			if (foc_abs(delta) < FOC_R(0.05)) {
				cal->stage = FOC_ECAL_FAILED;
				return true;
			}
			cal->detected_dir = (delta >= FOC_ZERO) ? 1 : -1;
			cal->offset_sin_sum = 0.0f;
			cal->offset_cos_sum = 0.0f;
			cal->offset_samples = 0U;
			cal->stage = FOC_ECAL_SWEEP_REV;
		}
		return false;

	case FOC_ECAL_SWEEP_REV:
		accumulate_offset_sample(cal, raw_mech_angle);
		cal->cmd_elec_angle -= foc_mul(cal->cfg.sweep_speed, dt);
		if (cal->cmd_elec_angle <= FOC_ZERO) {
			cal->cmd_elec_angle = FOC_ZERO;
			if (cal->offset_samples > 0U) {
				float mean_off = atan2f(cal->offset_sin_sum, cal->offset_cos_sum);

				cal->detected_elec_offset = foc_wrap_2pi(FOC_FROM_FLOAT(mean_off));
				cal->stage = FOC_ECAL_DONE;
			} else {
				cal->stage = FOC_ECAL_FAILED;
			}
			return true;
		}
		return false;

	default:
		u_ab_out->alpha = FOC_ZERO;
		u_ab_out->beta = FOC_ZERO;
		return true;
	}
}
