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

foc_sensor_if_t foc_obs_hfi_as_sensor(foc_obs_hfi_t *hfi)
{
	foc_sensor_if_t iface = {.ctx = hfi, .ops = &k_hfi_ops};

	return iface;
}

#else
typedef int foc_obs_hfi_disabled_t;
#endif /* FOC_ENABLE_HFI */
