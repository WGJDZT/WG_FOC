/*
 * obs_flux.c - 无感非线性磁链观测器实现（FOC_ENABLE_FLUX_OBS=1 时编译）
 */

#include "observer/obs_flux.h"
#include <string.h>

#if FOC_ENABLE_FLUX_OBS

static foc_err_t flux_ops_init(void *ctx)
{
	foc_obs_flux_t *f = (foc_obs_flux_t *)ctx;

	if (f == NULL)
		return FOC_ERR_INVALID_ARG;
	f->x_flux.alpha = f->cfg.flux_linkage;
	f->x_flux.beta = FOC_ZERO;
	f->valid = false;
	return FOC_OK;
}

static void flux_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_obs_flux_t *f = (foc_obs_flux_t *)ctx;
	foc_real_t s, c;

	if (f == NULL)
		return;
	foc_sin_cos(init_elec_angle, &s, &c);
	f->x_flux.alpha = foc_mul(f->cfg.flux_linkage, c);
	f->x_flux.beta = foc_mul(f->cfg.flux_linkage, s);
	foc_pll_reset(&f->pll, init_elec_angle, FOC_ZERO);
	f->valid = false;
}

static void flux_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_obs_flux_t *f = (foc_obs_flux_t *)ctx;
	foc_real_t psi_a, psi_b, psi_sq, ref_sq, err_sq, corr;
	foc_real_t dx_a, dx_b, inv_psi;

	if (f == NULL || in == NULL || dt <= FOC_ZERO || f->cfg.flux_linkage <= FOC_R(0.0001))
		return;

	/* 转子永磁磁链估计：psi_r = x_flux - Ls * i */
	psi_a = f->x_flux.alpha - foc_mul(f->cfg.ls, in->i_ab.alpha);
	psi_b = f->x_flux.beta - foc_mul(f->cfg.ls, in->i_ab.beta);

	/* 磁链幅值平方误差反馈，抑制纯积分漂移 */
	psi_sq = foc_mul(psi_a, psi_a) + foc_mul(psi_b, psi_b);
	ref_sq = foc_mul(f->cfg.flux_linkage, f->cfg.flux_linkage);
	err_sq = ref_sq - psi_sq;
	corr = foc_mul(f->cfg.gain_gamma, err_sq);

	dx_a = in->u_ab.alpha - foc_mul(f->cfg.rs, in->i_ab.alpha) + foc_mul(corr, psi_a);
	dx_b = in->u_ab.beta - foc_mul(f->cfg.rs, in->i_ab.beta) + foc_mul(corr, psi_b);

	f->x_flux.alpha += foc_mul(dx_a, dt);
	f->x_flux.beta += foc_mul(dx_b, dt);

	psi_a = f->x_flux.alpha - foc_mul(f->cfg.ls, in->i_ab.alpha);
	psi_b = f->x_flux.beta - foc_mul(f->cfg.ls, in->i_ab.beta);

	inv_psi = foc_div(FOC_ONE, f->cfg.flux_linkage);
	foc_pll_step_sincos(&f->pll, foc_mul(psi_b, inv_psi), foc_mul(psi_a, inv_psi), dt);
	f->valid = true;
}

static foc_real_t flux_ops_get_elec_angle(const void *ctx)
{
	const foc_obs_flux_t *f = (const foc_obs_flux_t *)ctx;

	return (f != NULL) ? f->pll.angle : FOC_ZERO;
}

static foc_real_t flux_ops_get_elec_speed(const void *ctx)
{
	const foc_obs_flux_t *f = (const foc_obs_flux_t *)ctx;

	return (f != NULL) ? f->pll.speed : FOC_ZERO;
}

static bool flux_ops_is_valid(const void *ctx)
{
	const foc_obs_flux_t *f = (const foc_obs_flux_t *)ctx;

	return (f != NULL) ? f->valid : false;
}

static const foc_sensor_ops_t k_flux_ops = {.init = flux_ops_init,
					    .reset = flux_ops_reset,
					    .update_fast = flux_ops_update_fast,
					    .update_medium = NULL,
					    .get_elec_angle = flux_ops_get_elec_angle,
					    .get_elec_speed = flux_ops_get_elec_speed,
					    .get_mech_angle = NULL,
					    .get_mech_turns = NULL,
					    .is_valid = flux_ops_is_valid};

void foc_obs_flux_default_cfg(foc_obs_flux_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->rs = FOC_R(0.2);
	cfg->ls = FOC_R(0.0002);
	cfg->flux_linkage = FOC_R(0.01);
	cfg->gain_gamma = FOC_R(1000.0);
	cfg->pll_bw_hz = FOC_R(50.0);
}

foc_err_t foc_obs_flux_init(foc_obs_flux_t *obs, const foc_obs_flux_cfg_t *cfg)
{
	if (obs == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(obs, 0, sizeof(*obs));
	obs->cfg = *cfg;
	foc_pll_init(&obs->pll, cfg->pll_bw_hz, FOC_R(0.7071), FOC_R(1800.0));
	return flux_ops_init(obs);
}

foc_sensor_if_t foc_obs_flux_as_sensor(foc_obs_flux_t *obs)
{
	foc_sensor_if_t iface = {.ctx = obs, .ops = &k_flux_ops};

	return iface;
}

#else
typedef int foc_obs_flux_disabled_t;
#endif /* FOC_ENABLE_FLUX_OBS */
