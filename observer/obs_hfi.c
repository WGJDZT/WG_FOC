/*
 * obs_hfi.c - 高频注入（HFI）无感观测器预留实现（FOC_ENABLE_HFI=1 时编译）
 */

#include "observer/obs_hfi.h"
#include <string.h>

#if FOC_ENABLE_HFI

static foc_err_t hfi_ops_init(void *ctx)
{
	foc_obs_hfi_t *h = (foc_obs_hfi_t *)ctx;

	if (h == NULL)
		return FOC_ERR_INVALID_ARG;
	h->polarity = 1;
	h->prev_i_ab.alpha = FOC_ZERO;
	h->prev_i_ab.beta = FOC_ZERO;
	h->valid = false;
	return FOC_OK;
}

static void hfi_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_obs_hfi_t *h = (foc_obs_hfi_t *)ctx;

	if (h == NULL)
		return;
	foc_pll_reset(&h->pll, init_elec_angle, FOC_ZERO);
	h->valid = false;
}

static void hfi_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_obs_hfi_t *h = (foc_obs_hfi_t *)ctx;
	foc_real_t di_a, di_b, s, c, di_q, err;

	if (h == NULL || in == NULL || dt <= FOC_ZERO)
		return;

	/* 提取高频差分响应电流并解调 q 轴误差驱动 PLL */
	di_a = in->i_ab.alpha - h->prev_i_ab.alpha;
	di_b = in->i_ab.beta - h->prev_i_ab.beta;
	h->prev_i_ab = in->i_ab;

	foc_sin_cos(h->pll.angle, &s, &c);
	di_q = -foc_mul(di_a, s) + foc_mul(di_b, c);
	err = (h->polarity > 0) ? di_q : -di_q;
	/* 按基准幅值归一化并限幅，消除不同电机电感与注入电压引起的 PLL 增益漂移 */
	err = foc_sat(err, (h->cfg.err_norm > FOC_R(0.01)) ? h->cfg.err_norm : FOC_R(0.5));
	foc_pll_step_angle(&h->pll, h->pll.angle + err, dt);

	h->polarity = (int8_t)(-h->polarity);
	h->valid = true;
}

static foc_real_t hfi_ops_get_elec_angle(const void *ctx)
{
	const foc_obs_hfi_t *h = (const foc_obs_hfi_t *)ctx;

	return (h != NULL) ? h->pll.angle : FOC_ZERO;
}

static foc_real_t hfi_ops_get_elec_speed(const void *ctx)
{
	const foc_obs_hfi_t *h = (const foc_obs_hfi_t *)ctx;

	return (h != NULL) ? h->pll.speed : FOC_ZERO;
}

static bool hfi_ops_is_valid(const void *ctx)
{
	const foc_obs_hfi_t *h = (const foc_obs_hfi_t *)ctx;

	return (h != NULL) ? h->valid : false;
}

static const foc_sensor_ops_t k_hfi_ops = {.init = hfi_ops_init,
					   .reset = hfi_ops_reset,
					   .update_fast = hfi_ops_update_fast,
					   .update_medium = NULL,
					   .get_elec_angle = hfi_ops_get_elec_angle,
					   .get_elec_speed = hfi_ops_get_elec_speed,
					   .get_mech_angle = NULL,
					   .get_mech_turns = NULL,
					   .is_valid = hfi_ops_is_valid};

void foc_obs_hfi_default_cfg(foc_obs_hfi_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->v_inj = FOC_R(2.0);
	cfg->pll_bw_hz = FOC_R(30.0);
	cfg->err_norm = FOC_R(0.5);
}

foc_err_t foc_obs_hfi_init(foc_obs_hfi_t *hfi, const foc_obs_hfi_cfg_t *cfg)
{
	if (hfi == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(hfi, 0, sizeof(*hfi));
	hfi->cfg = *cfg;
	foc_pll_init(&hfi->pll, cfg->pll_bw_hz, FOC_R(0.7071), FOC_R(200.0));
	return hfi_ops_init(hfi);
}

foc_real_t foc_obs_hfi_get_inj_vd(const foc_obs_hfi_t *hfi)
{
	if (hfi == NULL)
		return FOC_ZERO;
	return (hfi->polarity > 0) ? hfi->cfg.v_inj : -hfi->cfg.v_inj;
}

void foc_obs_hfi_nsid_start(foc_obs_hfi_t *hfi, foc_real_t pulse_v, uint16_t pulse_ticks)
{
	if (hfi == NULL)
		return;
	hfi->nsid_stage = 1U;
	hfi->nsid_ticks = 0U;
	hfi->nsid_pulse_ticks = (pulse_ticks > 0U) ? pulse_ticks : 10U;
	hfi->nsid_pulse_v = (pulse_v > FOC_ZERO) ? pulse_v : FOC_R(4.0);
	hfi->nsid_peak_pos = FOC_ZERO;
	hfi->nsid_peak_neg = FOC_ZERO;
	hfi->nsid_flipped = false;
}

bool foc_obs_hfi_nsid_step(foc_obs_hfi_t *hfi, foc_real_t id_meas, foc_real_t *vd_out)
{
	foc_real_t abs_id;

	if (hfi == NULL || vd_out == NULL)
		return true;
	*vd_out = FOC_ZERO;
	if (hfi->nsid_stage == 0U || hfi->nsid_stage >= 4U)
		return true;

	abs_id = foc_abs(id_meas);
	hfi->nsid_ticks++;

	if (hfi->nsid_stage == 1U) {
		*vd_out = hfi->nsid_pulse_v;
		if (abs_id > hfi->nsid_peak_pos)
			hfi->nsid_peak_pos = abs_id;
		if (hfi->nsid_ticks >= hfi->nsid_pulse_ticks) {
			hfi->nsid_stage = 2U;
			hfi->nsid_ticks = 0U;
		}
		return false;
	}

	if (hfi->nsid_stage == 2U) {
		*vd_out = FOC_ZERO;
		if (hfi->nsid_ticks >= hfi->nsid_pulse_ticks) {
			hfi->nsid_stage = 3U;
			hfi->nsid_ticks = 0U;
		}
		return false;
	}

	/* 阶段 3：施加负向 d 轴饱和脉冲，利用磁路饱和差异判别 N/S 极性 */
	*vd_out = -hfi->nsid_pulse_v;
	if (abs_id > hfi->nsid_peak_neg)
		hfi->nsid_peak_neg = abs_id;
	if (hfi->nsid_ticks >= hfi->nsid_pulse_ticks) {
		*vd_out = FOC_ZERO;
		if (hfi->nsid_peak_neg > hfi->nsid_peak_pos) {
			hfi->pll.angle = foc_wrap_2pi(hfi->pll.angle + FOC_PI);
			hfi->nsid_flipped = true;
		}
		hfi->nsid_stage = 4U;
		return true;
	}
	return false;
}

foc_sensor_if_t foc_obs_hfi_as_sensor(foc_obs_hfi_t *hfi)
{
	foc_sensor_if_t iface = {.ctx = hfi, .ops = &k_hfi_ops};

	return iface;
}

#else
typedef int foc_obs_hfi_disabled_t;
#endif /* FOC_ENABLE_HFI */
