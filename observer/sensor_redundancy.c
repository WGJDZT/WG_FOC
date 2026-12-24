/*
 * sensor_redundancy.c - 双模传感器热备容错聚合器实现（快环零浮点）
 */

#include "observer/sensor_redundancy.h"
#include <string.h>
#include "core/math_util.h"

static bool sensor_is_valid(const foc_sensor_if_t *s)
{
	if (s == NULL || s->ops == NULL)
		return false;
	if (s->ops->is_valid != NULL)
		return s->ops->is_valid(s->ctx);
	return true;
}

static foc_err_t red_ops_init(void *ctx)
{
	foc_sensor_red_t *r = (foc_sensor_red_t *)ctx;
	foc_err_t err = FOC_OK;

	if (r == NULL)
		return FOC_ERR_INVALID_ARG;
	if (r->cfg.primary.ops != NULL && r->cfg.primary.ops->init != NULL) {
		err = r->cfg.primary.ops->init(r->cfg.primary.ctx);
		if (err != FOC_OK)
			return err;
	}
	if (r->cfg.backup.ops != NULL && r->cfg.backup.ops->init != NULL)
		(void)r->cfg.backup.ops->init(r->cfg.backup.ctx);

	r->active_src = FOC_SENSOR_SRC_PRIMARY;
	r->blend_alpha = FOC_ZERO;
	r->fail_cnt = 0U;
	r->recover_cnt = 0U;
	r->fallback_latched = false;
	r->valid = true;
	return FOC_OK;
}

static void red_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_sensor_red_t *r = (foc_sensor_red_t *)ctx;

	if (r == NULL)
		return;
	if (r->cfg.primary.ops != NULL && r->cfg.primary.ops->reset != NULL)
		r->cfg.primary.ops->reset(r->cfg.primary.ctx, init_elec_angle);
	if (r->cfg.backup.ops != NULL && r->cfg.backup.ops->reset != NULL)
		r->cfg.backup.ops->reset(r->cfg.backup.ctx, init_elec_angle);
	r->active_src = FOC_SENSOR_SRC_PRIMARY;
	r->blend_alpha = FOC_ZERO;
	r->fail_cnt = 0U;
	r->recover_cnt = 0U;
	r->elec_angle = foc_wrap_2pi(init_elec_angle);
	r->elec_speed = FOC_ZERO;
}

static void red_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_sensor_red_t *r = (foc_sensor_red_t *)ctx;
	bool p_ok, b_ok;
	foc_real_t p_ang = FOC_ZERO, p_spd = FOC_ZERO;
	foc_real_t b_ang = FOC_ZERO, b_spd = FOC_ZERO;
	foc_real_t step_alpha;

	if (r == NULL || dt <= FOC_ZERO)
		return;

	/* 热备同步推进主/备两个传感器或观测器 */
	if (r->cfg.primary.ops != NULL && r->cfg.primary.ops->update_fast != NULL)
		r->cfg.primary.ops->update_fast(r->cfg.primary.ctx, in, dt);
	if (r->cfg.backup.ops != NULL && r->cfg.backup.ops->update_fast != NULL)
		r->cfg.backup.ops->update_fast(r->cfg.backup.ctx, in, dt);

	p_ok = sensor_is_valid(&r->cfg.primary);
	b_ok = sensor_is_valid(&r->cfg.backup);

	if (r->cfg.primary.ops != NULL) {
		if (r->cfg.primary.ops->get_elec_angle != NULL)
			p_ang = r->cfg.primary.ops->get_elec_angle(r->cfg.primary.ctx);
		if (r->cfg.primary.ops->get_elec_speed != NULL)
			p_spd = r->cfg.primary.ops->get_elec_speed(r->cfg.primary.ctx);
		if (r->cfg.primary.ops->get_mech_angle != NULL)
			r->mech_angle = r->cfg.primary.ops->get_mech_angle(r->cfg.primary.ctx);
		if (r->cfg.primary.ops->get_mech_turns != NULL)
			r->mech_turns = r->cfg.primary.ops->get_mech_turns(r->cfg.primary.ctx);
	}
	if (r->cfg.backup.ops != NULL) {
		if (r->cfg.backup.ops->get_elec_angle != NULL)
			b_ang = r->cfg.backup.ops->get_elec_angle(r->cfg.backup.ctx);
		if (r->cfg.backup.ops->get_elec_speed != NULL)
			b_spd = r->cfg.backup.ops->get_elec_speed(r->cfg.backup.ctx);
	}

	/* 主/备切换状态机（带防抖） */
	if (r->active_src == FOC_SENSOR_SRC_PRIMARY) {
		if (!p_ok) {
			if (r->fail_cnt < 0xFFFFU)
				r->fail_cnt++;
			if (r->fail_cnt >= r->cfg.fail_debounce && b_ok) {
				r->active_src = FOC_SENSOR_SRC_BACKUP;
				r->fallback_latched = true;
				r->recover_cnt = 0U;
			}
		} else {
			r->fail_cnt = 0U;
		}
	} else {
		if (r->cfg.auto_recover && p_ok) {
			if (r->recover_cnt < 0xFFFFU)
				r->recover_cnt++;
			if (r->recover_cnt >= r->cfg.recover_debounce) {
				r->active_src = FOC_SENSOR_SRC_PRIMARY;
				r->fail_cnt = 0U;
			}
		} else {
			r->recover_cnt = 0U;
		}
	}

	r->valid = (r->active_src == FOC_SENSOR_SRC_PRIMARY) ? p_ok : b_ok;

	/* 平滑混合系数更新，消除切换瞬间相位阶跃 */
	step_alpha =
	    (r->cfg.blend_time_s > FOC_R(0.0001)) ? foc_div(dt, r->cfg.blend_time_s) : FOC_ONE;
	if (r->active_src == FOC_SENSOR_SRC_BACKUP) {
		if (!p_ok)
			r->blend_alpha = FOC_ONE; /* 主源已不可信，立即全权切备 */
		else
			r->blend_alpha = foc_clamp(r->blend_alpha + step_alpha, FOC_ZERO, FOC_ONE);
	} else {
		if (!b_ok)
			r->blend_alpha = FOC_ZERO;
		else
			r->blend_alpha = foc_clamp(r->blend_alpha - step_alpha, FOC_ZERO, FOC_ONE);
	}

	if (r->blend_alpha <= FOC_ZERO) {
		r->elec_angle = p_ang;
		r->elec_speed = p_spd;
	} else if (r->blend_alpha >= FOC_ONE) {
		r->elec_angle = b_ang;
		r->elec_speed = b_spd;
	} else {
		foc_real_t d_ang = foc_wrap_pi(b_ang - p_ang);

		r->elec_angle = foc_wrap_2pi(p_ang + foc_mul(r->blend_alpha, d_ang));
		r->elec_speed = p_spd + foc_mul(r->blend_alpha, b_spd - p_spd);
	}
}

static void red_ops_update_medium(void *ctx, foc_real_t dt)
{
	foc_sensor_red_t *r = (foc_sensor_red_t *)ctx;

	if (r == NULL)
		return;
	if (r->cfg.primary.ops != NULL && r->cfg.primary.ops->update_medium != NULL)
		r->cfg.primary.ops->update_medium(r->cfg.primary.ctx, dt);
	if (r->cfg.backup.ops != NULL && r->cfg.backup.ops->update_medium != NULL)
		r->cfg.backup.ops->update_medium(r->cfg.backup.ctx, dt);
}

static foc_real_t red_ops_get_elec_angle(const void *ctx)
{
	const foc_sensor_red_t *r = (const foc_sensor_red_t *)ctx;

	return (r != NULL) ? r->elec_angle : FOC_ZERO;
}

static foc_real_t red_ops_get_elec_speed(const void *ctx)
{
	const foc_sensor_red_t *r = (const foc_sensor_red_t *)ctx;

	return (r != NULL) ? r->elec_speed : FOC_ZERO;
}

static foc_real_t red_ops_get_mech_angle(const void *ctx)
{
	const foc_sensor_red_t *r = (const foc_sensor_red_t *)ctx;

	return (r != NULL) ? r->mech_angle : FOC_ZERO;
}

static int32_t red_ops_get_mech_turns(const void *ctx)
{
	const foc_sensor_red_t *r = (const foc_sensor_red_t *)ctx;

	return (r != NULL) ? r->mech_turns : 0;
}

static bool red_ops_is_valid(const void *ctx)
{
	const foc_sensor_red_t *r = (const foc_sensor_red_t *)ctx;

	return (r != NULL) ? r->valid : false;
}

static const foc_sensor_ops_t k_red_ops = {
    .init = red_ops_init,
    .reset = red_ops_reset,
    .update_fast = red_ops_update_fast,
    .update_medium = red_ops_update_medium,
    .get_elec_angle = red_ops_get_elec_angle,
    .get_elec_speed = red_ops_get_elec_speed,
    .get_mech_angle = red_ops_get_mech_angle,
    .get_mech_turns = red_ops_get_mech_turns,
    .is_valid = red_ops_is_valid,
};

void foc_sensor_red_default_cfg(foc_sensor_red_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->fail_debounce = 5U;
	cfg->recover_debounce = 20U;
	cfg->blend_time_s = FOC_R(0.01);
	cfg->auto_recover = false;
}

foc_err_t foc_sensor_red_init(foc_sensor_red_t *red, const foc_sensor_red_cfg_t *cfg)
{
	if (red == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(red, 0, sizeof(*red));
	red->cfg = *cfg;
	if (red->cfg.fail_debounce == 0U)
		red->cfg.fail_debounce = 1U;
	if (red->cfg.recover_debounce == 0U)
		red->cfg.recover_debounce = 1U;
	return red_ops_init(red);
}

void foc_sensor_red_clear_fallback(foc_sensor_red_t *red)
{
	if (red == NULL)
		return;
	red->fallback_latched = false;
}

foc_sensor_if_t foc_sensor_red_as_sensor(foc_sensor_red_t *red)
{
	foc_sensor_if_t iface = {.ctx = red, .ops = &k_red_ops};

	return iface;
}
