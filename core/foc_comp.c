/*
 * foc_comp.c - 死区补偿、静摩擦/粘滞摩擦补偿与齿槽转矩查表插值补偿实现
 *              全路径支持单精度浮点 (FOC_USE_FLOAT=1) 与 IQ 定点 (FOC_USE_FLOAT=0)
 */

#include "foc_comp.h"
#include <string.h>
#include "foc_math.h"

static uint16_t comp_crc16(const uint8_t *data, size_t len)
{
	uint16_t crc = 0xFFFFU;
	size_t i;

	for (i = 0U; i < len; i++) {
		uint8_t b;

		crc ^= (uint16_t)data[i];
		for (b = 0U; b < 8U; b++) {
			if ((crc & 1U) != 0U)
				crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
			else
				crc = (uint16_t)(crc >> 1U);
		}
	}
	return crc;
}

void foc_comp_init(foc_comp_t *comp)
{
	if (comp == NULL)
		return;
	memset(comp, 0, sizeof(*comp));

	comp->deadtime.enabled = false;
	comp->deadtime.comp_duty = FOC_ZERO;
	comp->deadtime.current_th = FOC_R(0.2);

	comp->friction.enabled = false;
	comp->friction.i_static = FOC_ZERO;
	comp->friction.i_coulomb = FOC_ZERO;
	comp->friction.k_viscous = FOC_ZERO;
	comp->friction.speed_th = FOC_R(0.5);
	comp->friction.iq_cmd_th = FOC_R(0.05);

	comp->anticog.enabled = false;
	comp->anticog.max_iq = FOC_ZERO;
	comp->anticog.ratio_vq = 0U;
	comp->anticog.table_crc =
	    comp_crc16((const uint8_t *)comp->anticog.lut, sizeof(comp->anticog.lut));
}

void foc_comp_set_deadtime(foc_comp_t *comp, foc_svpwm_cfg_t *svpwm_cfg, bool enable,
			   float deadtime_ns, float pwm_freq_hz, foc_real_t current_th)
{
	float duty_frac = 0.0f;

	if (comp == NULL)
		return;
	if (deadtime_ns > 0.0f && pwm_freq_hz > 0.0f)
		duty_frac = deadtime_ns * 1e-9f * pwm_freq_hz;
	if (duty_frac > 0.1f)
		duty_frac = 0.1f;

	comp->deadtime.enabled = enable;
	comp->deadtime.comp_duty = FOC_FROM_FLOAT(duty_frac);
	comp->deadtime.current_th = (current_th > FOC_R(0.001)) ? current_th : FOC_R(0.2);

	if (svpwm_cfg != NULL) {
		svpwm_cfg->enable_deadtime_comp = enable;
		svpwm_cfg->deadtime_comp = comp->deadtime.comp_duty;
		svpwm_cfg->deadtime_i_th = comp->deadtime.current_th;
	}
}

void foc_comp_set_friction(foc_comp_t *comp, bool enable, foc_real_t i_static, foc_real_t i_coulomb,
			   foc_real_t k_viscous, foc_real_t speed_th)
{
	if (comp == NULL)
		return;
	comp->friction.enabled = enable;
	comp->friction.i_static = (i_static > FOC_ZERO) ? i_static : FOC_ZERO;
	comp->friction.i_coulomb = (i_coulomb > FOC_ZERO) ? i_coulomb : FOC_ZERO;
	comp->friction.k_viscous = (k_viscous > FOC_ZERO) ? k_viscous : FOC_ZERO;
	comp->friction.speed_th = (speed_th > FOC_R(0.01)) ? speed_th : FOC_R(0.5);
}

foc_real_t foc_comp_calc_friction_iq(const foc_comp_friction_t *fric, foc_real_t mech_speed,
				     foc_real_t iq_cmd_hint)
{
	foc_real_t abs_spd, vis_term, dir_smooth, coulomb_term, static_term;

	if (fric == NULL || !fric->enabled)
		return FOC_ZERO;

	abs_spd = foc_abs(mech_speed);
	vis_term = foc_mul(fric->k_viscous, mech_speed);

	if (abs_spd >= fric->speed_th) {
		/* 运动状态：库仑动摩擦 + 粘滞摩擦 */
		coulomb_term = foc_mul(fric->i_coulomb, foc_sign(mech_speed));
		return coulomb_term + vis_term;
	}

	/*
	 * 静止/极低速区（Stribeck 过渡）：
	 * 1) 已有明显速度分量时按速度方向平滑过渡；
	 * 2) 几乎静止时按控制指令 iq_cmd_hint 方向施加静摩擦突破前馈，消除启动死区。
	 */
	dir_smooth = foc_sat(mech_speed, fric->speed_th);
	if (abs_spd < foc_mul(fric->speed_th, FOC_R(0.2)) &&
	    foc_abs(iq_cmd_hint) > fric->iq_cmd_th) {
		foc_real_t hint_dir = foc_sat(iq_cmd_hint, fric->iq_cmd_th);

		static_term = foc_mul(fric->i_static, hint_dir);
		return static_term + vis_term;
	}

	/* 在 [0, speed_th] 区间内从静摩擦平滑衰减过渡至库仑动摩擦 */
	{
		foc_real_t blend = foc_div(abs_spd, fric->speed_th);
		foc_real_t i_eff =
		    fric->i_static + foc_mul(blend, fric->i_coulomb - fric->i_static);

		return foc_mul(i_eff, dir_smooth) + vis_term;
	}
}

void foc_comp_anticog_set_table(foc_comp_anticog_t *ac, const int8_t *table, size_t len,
				foc_real_t max_iq)
{
	size_t n;

	if (ac == NULL)
		return;
	memset(ac->lut, 0, sizeof(ac->lut));
	if (table != NULL && len > 0U) {
		n = (len < FOC_ANTICOG_LUT_SIZE) ? len : FOC_ANTICOG_LUT_SIZE;
		memcpy(ac->lut, table, n);
	}
	ac->max_iq = (max_iq > FOC_ZERO) ? max_iq : FOC_ZERO;
	ac->table_crc = comp_crc16((const uint8_t *)ac->lut, sizeof(ac->lut));
}

foc_real_t foc_comp_calc_anticog_iq(const foc_comp_anticog_t *ac, foc_real_t mech_angle)
{
	foc_real_t ang, scaled, frac, v0, v1, interp, norm;
	uint32_t idx0, idx1;

	if (ac == NULL || !ac->enabled || ac->max_iq <= FOC_ZERO)
		return FOC_ZERO;

	ang = foc_wrap_2pi(mech_angle);
	scaled = foc_mul(ang, FOC_R((double)FOC_ANTICOG_LUT_SIZE / 6.28318530717958647692));
	idx0 = (uint32_t)FOC_TO_INT(scaled);
	frac = scaled - FOC_FROM_INT((int32_t)idx0);
	idx0 &= (FOC_ANTICOG_LUT_SIZE - 1U);
	idx1 = (idx0 + 1U) & (FOC_ANTICOG_LUT_SIZE - 1U);

	/* 单圈线性插值并按 max_iq / 127 缩放为物理电流 (A) */
	v0 = FOC_FROM_INT((int32_t)ac->lut[idx0]);
	v1 = FOC_FROM_INT((int32_t)ac->lut[idx1]);
	interp = v0 + foc_mul(frac, v1 - v0);
	norm = foc_mul(interp, FOC_R(1.0 / 127.0));
	return foc_mul(norm, ac->max_iq);
}

foc_real_t foc_comp_calc_total_iq_ff(const foc_comp_t *comp, foc_real_t mech_angle,
				     foc_real_t mech_speed, foc_real_t iq_cmd_hint)
{
	foc_real_t ff = FOC_ZERO;

	if (comp == NULL)
		return FOC_ZERO;
	ff += foc_comp_calc_friction_iq(&comp->friction, mech_speed, iq_cmd_hint);
	ff += foc_comp_calc_anticog_iq(&comp->anticog, mech_angle);
	return ff;
}
