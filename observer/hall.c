/*
 * hall.c - 三路霍尔扇区解码与扇区内线性插值估角实现
 */

#include "observer/hall.h"
#include <string.h>

#if FOC_ENABLE_HALL

static foc_err_t hall_ops_init(void *ctx)
{
	foc_hall_t *h = (foc_hall_t *)ctx;

	if (h == NULL)
		return FOC_ERR_INVALID_ARG;
	h->last_state = 0U;
	h->sector_angle = FOC_ZERO;
	h->interp_offset = FOC_ZERO;
	h->elec_angle = FOC_ZERO;
	h->elec_speed = FOC_ZERO;
	h->time_since_edge_s = FOC_ZERO;
	h->valid = true;
	return FOC_OK;
}

static void hall_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_hall_t *h = (foc_hall_t *)ctx;

	if (h == NULL)
		return;
	h->elec_angle = foc_wrap_2pi(init_elec_angle);
	h->elec_speed = FOC_ZERO;
	h->interp_offset = FOC_ZERO;
	h->time_since_edge_s = FOC_ZERO;
	foc_lpf_reset(&h->speed_lpf, FOC_ZERO);
}

static void hall_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_hall_t *h = (foc_hall_t *)ctx;
	uint8_t state = 0U;
	foc_real_t new_sector_angle;

	(void)in;
	if (h == NULL || dt <= FOC_ZERO)
		return;

	if (h->cfg.hal.ops != NULL && h->cfg.hal.ops->read_hall_state != NULL)
		state = h->cfg.hal.ops->read_hall_state(h->cfg.hal.ctx) & 0x07U;

	/* 状态 0b000 或 0b111 为非法霍尔组合（断线或短路） */
	if (state == 0U || state == 7U) {
		h->valid = false;
		return;
	}
	h->valid = true;
	h->time_since_edge_s += dt;

	new_sector_angle = h->cfg.sector_table[state];
	if (h->cfg.direction < 0)
		new_sector_angle = foc_wrap_2pi(-new_sector_angle);

	if (h->last_state == 0U) {
		h->last_state = state;
		h->sector_angle = new_sector_angle;
		h->interp_offset = FOC_ZERO;
		h->time_since_edge_s = FOC_ZERO;
	} else if (state != h->last_state) {
		foc_real_t d_angle = foc_wrap_pi(new_sector_angle - h->sector_angle);

		if (h->time_since_edge_s > FOC_R(0.00005)) {
			foc_real_t raw_spd = foc_div(d_angle, h->time_since_edge_s);

			h->elec_speed = foc_lpf_step(&h->speed_lpf, raw_spd);
		}
		h->last_state = state;
		h->sector_angle = new_sector_angle;
		/* 从新扇区前沿（距中心 -30 度）开始线性插值 */
		h->interp_offset = -foc_mul(foc_sign(d_angle), FOC_R(0.52359878));
		h->time_since_edge_s = FOC_ZERO;
	} else {
		/* 超过 0.25 s 无换相边沿则判定静止，速度归零 */
		if (h->time_since_edge_s > FOC_R(0.25)) {
			h->elec_speed = FOC_ZERO;
			h->interp_offset = FOC_ZERO;
		} else {
			h->interp_offset += foc_mul(h->elec_speed, dt);
			h->interp_offset =
			    foc_clamp(h->interp_offset, FOC_R(-0.52359878), FOC_R(0.52359878));
		}
	}

	h->elec_angle = foc_wrap_2pi(h->sector_angle + h->interp_offset - h->cfg.elec_offset);
}

static foc_real_t hall_ops_get_elec_angle(const void *ctx)
{
	const foc_hall_t *h = (const foc_hall_t *)ctx;

	return (h != NULL) ? h->elec_angle : FOC_ZERO;
}

static foc_real_t hall_ops_get_elec_speed(const void *ctx)
{
	const foc_hall_t *h = (const foc_hall_t *)ctx;

	return (h != NULL) ? h->elec_speed : FOC_ZERO;
}

static bool hall_ops_is_valid(const void *ctx)
{
	const foc_hall_t *h = (const foc_hall_t *)ctx;

	return (h != NULL) ? h->valid : false;
}

static const foc_sensor_ops_t k_hall_ops = {.init = hall_ops_init,
					    .reset = hall_ops_reset,
					    .update_fast = hall_ops_update_fast,
					    .update_medium = NULL,
					    .get_elec_angle = hall_ops_get_elec_angle,
					    .get_elec_speed = hall_ops_get_elec_speed,
					    .get_mech_angle = NULL,
					    .get_mech_turns = NULL,
					    .is_valid = hall_ops_is_valid};

void foc_hall_default_cfg(foc_hall_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->pole_pairs = 7U;
	cfg->direction = 1;
	cfg->elec_offset = FOC_ZERO;
	/* 标准 120 度霍尔相序：5 -> 1 -> 3 -> 2 -> 6 -> 4 */
	cfg->sector_table[5] = FOC_R(0.52359878); /* 30 度 */
	cfg->sector_table[1] = FOC_R(1.57079633); /* 90 度 */
	cfg->sector_table[3] = FOC_R(2.61799388); /* 150 度 */
	cfg->sector_table[2] = FOC_R(3.66519143); /* 210 度 */
	cfg->sector_table[6] = FOC_R(4.71238898); /* 270 度 */
	cfg->sector_table[4] = FOC_R(5.75958653); /* 330 度 */
}

foc_err_t foc_hall_init(foc_hall_t *hall, const foc_hall_cfg_t *cfg)
{
	if (hall == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(hall, 0, sizeof(*hall));
	hall->cfg = *cfg;
	foc_lpf_init(&hall->speed_lpf, FOC_R(30.0), FOC_R(0.001));
	return hall_ops_init(hall);
}

foc_sensor_if_t foc_hall_as_sensor(foc_hall_t *hall)
{
	foc_sensor_if_t iface = {.ctx = hall, .ops = &k_hall_ops};

	return iface;
}

#endif /* FOC_ENABLE_HALL */
