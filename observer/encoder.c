/*
 * encoder.c - 编码器角度解算、多圈计数与 PLL 测速实现（快环零浮点）
 */

#include "observer/encoder.h"
#include <string.h>

#if FOC_ENABLE_ENCODER

static foc_err_t enc_ops_init(void *ctx)
{
	foc_encoder_t *enc = (foc_encoder_t *)ctx;

	if (enc == NULL)
		return FOC_ERR_INVALID_ARG;
	if (enc->cfg.hal.ops != NULL && enc->cfg.hal.ops->init != NULL) {
		foc_err_t err = enc->cfg.hal.ops->init(enc->cfg.hal.ctx);

		if (err != FOC_OK)
			return err;
	}
	if (enc->cfg.hal.ops != NULL && enc->cfg.hal.ops->get_cpr != NULL)
		enc->cpr = enc->cfg.hal.ops->get_cpr(enc->cfg.hal.ctx);
	if (enc->cpr == 0U)
		enc->cpr = 16384U;
	enc->initialized = false;
	enc->valid = true;
	return FOC_OK;
}

static void enc_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_encoder_t *enc = (foc_encoder_t *)ctx;

	(void)init_elec_angle;
	if (enc == NULL)
		return;
	enc->turns = 0;
	foc_pll_reset(&enc->speed_pll, enc->mech_angle, FOC_ZERO);
	enc->elec_speed = FOC_ZERO;
}

static void enc_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_encoder_t *enc = (foc_encoder_t *)ctx;
	uint32_t raw = 0U;
	bool ok = false;
	foc_real_t raw_ratio, mech, pp;

	(void)in;
	if (enc == NULL || dt <= FOC_ZERO)
		return;

	if (enc->cfg.hal.ops != NULL && enc->cfg.hal.ops->read_raw_count != NULL) {
		foc_err_t err = enc->cfg.hal.ops->read_raw_count(enc->cfg.hal.ctx, &raw, &ok);

		if (err != FOC_OK)
			ok = false;
	}
	enc->valid = ok;
	if (!ok)
		return;

	raw %= enc->cpr;

	/* 计算归一化角度比值（定点模式下使用纯整数移位除法，快环零浮点） */
#if FOC_USE_FLOAT
	raw_ratio = (foc_real_t)raw / (foc_real_t)enc->cpr;
#else
	raw_ratio = (foc_real_t)((((uint64_t)raw) << FOC_FIXED_Q) / (uint64_t)enc->cpr);
#endif
	mech = foc_mul(raw_ratio, FOC_TWO_PI);
	if (enc->cfg.direction < 0)
		mech = foc_wrap_2pi(-mech);

	if (!enc->initialized) {
		enc->last_raw = raw;
		enc->mech_angle = mech;
		enc->turns = 0;
		foc_pll_reset(&enc->speed_pll, mech, FOC_ZERO);
		enc->initialized = true;
	} else {
		/* 跨 0/2pi 边界检测，更新多圈机械圈数 */
		foc_real_t diff = mech - enc->mech_angle;

		if (diff > FOC_PI)
			enc->turns--;
		else if (diff < -FOC_PI)
			enc->turns++;
		enc->last_raw = raw;
		enc->mech_angle = mech;
		foc_pll_step_angle(&enc->speed_pll, mech, dt);
	}

	pp = (enc->cfg.pole_pairs > 0U) ? FOC_FROM_INT(enc->cfg.pole_pairs) : FOC_ONE;
	enc->elec_angle = foc_wrap_2pi(foc_mul(enc->mech_angle, pp) - enc->cfg.elec_offset);
	enc->elec_speed = foc_mul(enc->speed_pll.speed, pp);
}

static foc_real_t enc_ops_get_elec_angle(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->elec_angle : FOC_ZERO;
}

static foc_real_t enc_ops_get_elec_speed(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->elec_speed : FOC_ZERO;
}

static foc_real_t enc_ops_get_mech_angle(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->mech_angle : FOC_ZERO;
}

static int32_t enc_ops_get_mech_turns(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->turns : 0;
}

static bool enc_ops_is_valid(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->valid : false;
}

static const foc_sensor_ops_t k_encoder_ops = {.init = enc_ops_init,
					       .reset = enc_ops_reset,
					       .update_fast = enc_ops_update_fast,
					       .update_medium = NULL,
					       .get_elec_angle = enc_ops_get_elec_angle,
					       .get_elec_speed = enc_ops_get_elec_speed,
					       .get_mech_angle = enc_ops_get_mech_angle,
					       .get_mech_turns = enc_ops_get_mech_turns,
					       .is_valid = enc_ops_is_valid};

void foc_encoder_default_cfg(foc_encoder_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->pole_pairs = 7U;
	cfg->direction = 1;
	cfg->elec_offset = FOC_ZERO;
	cfg->pll_bw_hz = FOC_R(80.0);
	cfg->max_elec_speed = FOC_R(1500.0);
}

foc_err_t foc_encoder_init(foc_encoder_t *enc, const foc_encoder_cfg_t *cfg)
{
	foc_real_t pp, max_mech_spd;

	if (enc == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(enc, 0, sizeof(*enc));
	enc->cfg = *cfg;
	if (enc->cfg.direction == 0)
		enc->cfg.direction = 1;
	pp = (enc->cfg.pole_pairs > 0U) ? FOC_FROM_INT(enc->cfg.pole_pairs) : FOC_ONE;
	max_mech_spd = foc_div(enc->cfg.max_elec_speed, pp);
	foc_pll_init(&enc->speed_pll, enc->cfg.pll_bw_hz, FOC_R(0.7071), max_mech_spd);
	return enc_ops_init(enc);
}

void foc_encoder_set_calibration(foc_encoder_t *enc, int8_t direction, foc_real_t elec_offset)
{
	if (enc == NULL)
		return;
	enc->cfg.direction = (direction < 0) ? -1 : 1;
	enc->cfg.elec_offset = foc_wrap_2pi(elec_offset);
}

foc_sensor_if_t foc_encoder_as_sensor(foc_encoder_t *enc)
{
	foc_sensor_if_t iface = {.ctx = enc, .ops = &k_encoder_ops};

	return iface;
}

#endif /* FOC_ENABLE_ENCODER */
