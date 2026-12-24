/*
 * calib_encoder.c - 有感编码器/线性霍尔方向检测、极对数核对与双向消摩擦零偏校准实现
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

/* 正向扫描阶段同步累加 dir=+1/-1 两组圆平均样本，待方向确定后直接选用 */
static void accumulate_fwd_sample(foc_calib_encoder_t *cal, foc_real_t raw_mech_angle)
{
	float mech = FOC_TO_FLOAT(raw_mech_angle);
	float elec_pos = mech * (float)cal->cfg.pole_pairs;
	float cmd = FOC_TO_FLOAT(cal->cmd_elec_angle);
	float d_pos = elec_pos - cmd;
	float d_neg = -elec_pos - cmd;

	cal->fwd_sin_pos += sinf(d_pos);
	cal->fwd_cos_pos += cosf(d_pos);
	cal->fwd_sin_neg += sinf(d_neg);
	cal->fwd_cos_neg += cosf(d_neg);
	cal->fwd_samples++;
}

/* 反向扫描阶段按已判定方向累加圆平均样本 */
static void accumulate_rev_sample(foc_calib_encoder_t *cal, foc_real_t raw_mech_angle)
{
	float mech = FOC_TO_FLOAT(raw_mech_angle);
	float elec_raw, cmd, diff;

	if (cal->detected_dir < 0)
		mech = -mech;
	elec_raw = mech * (float)cal->cfg.pole_pairs;
	cmd = FOC_TO_FLOAT(cal->cmd_elec_angle);
	diff = elec_raw - cmd;
	cal->rev_sin_sum += sinf(diff);
	cal->rev_cos_sum += cosf(diff);
	cal->rev_samples++;
}

static float wrap_pi_f(float x)
{
	const float two_pi = 6.28318530717958647692f;
	const float pi = 3.14159265358979323846f;

	while (x > pi)
		x -= two_pi;
	while (x < -pi)
		x += two_pi;
	return x;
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
			cal->prev_raw_mech = raw_mech_angle;
			cal->mech_accum_fwd = 0.0f;
			cal->cmd_elec_angle = FOC_ZERO;
			cal->stage = FOC_ECAL_SWEEP_FWD;
		}
		return false;

	case FOC_ECAL_SWEEP_FWD: {
		foc_real_t step_d = foc_wrap_pi(raw_mech_angle - cal->prev_raw_mech);

		cal->prev_raw_mech = raw_mech_angle;
		cal->mech_accum_fwd += FOC_TO_FLOAT(step_d);
		accumulate_fwd_sample(cal, raw_mech_angle);

		cal->cmd_elec_angle += foc_mul(cal->cfg.sweep_speed, dt);
		if (cal->cmd_elec_angle >= cal->cfg.sweep_angle) {
			float abs_mech = fabsf(cal->mech_accum_fwd);

			cal->cmd_elec_angle = cal->cfg.sweep_angle;
			if (abs_mech < 0.05f) {
				cal->stage = FOC_ECAL_FAILED;
				return true;
			}
			cal->detected_dir = (cal->mech_accum_fwd >= 0.0f) ? 1 : -1;
			{
				float pp_est = FOC_TO_FLOAT(cal->cfg.sweep_angle) / abs_mech;
				int pp_i = (int)lrintf(pp_est);

				cal->detected_pole_pairs =
				    (pp_i >= 1 && pp_i <= 64) ? (uint8_t)pp_i : 0U;
				cal->pole_pairs_matched =
				    (cal->detected_pole_pairs == cal->cfg.pole_pairs);
			}
			cal->rev_sin_sum = 0.0f;
			cal->rev_cos_sum = 0.0f;
			cal->rev_samples = 0U;
			cal->stage = FOC_ECAL_SWEEP_REV;
		}
		return false;
	}

	case FOC_ECAL_SWEEP_REV:
		accumulate_rev_sample(cal, raw_mech_angle);
		cal->cmd_elec_angle -= foc_mul(cal->cfg.sweep_speed, dt);
		if (cal->cmd_elec_angle <= FOC_ZERO) {
			cal->cmd_elec_angle = FOC_ZERO;
			if (cal->rev_samples > 0U && cal->fwd_samples > 0U) {
				/* 正反转双向圆平均取中点，抵消静摩擦与磁滞引起的 2~5 度系统偏差 */
				float mean_fwd = (cal->detected_dir > 0)
						     ? atan2f(cal->fwd_sin_pos, cal->fwd_cos_pos)
						     : atan2f(cal->fwd_sin_neg, cal->fwd_cos_neg);
				float mean_rev = atan2f(cal->rev_sin_sum, cal->rev_cos_sum);
				float mean_off = mean_fwd + 0.5f * wrap_pi_f(mean_rev - mean_fwd);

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
