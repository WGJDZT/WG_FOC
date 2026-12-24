/*
 * comp.c - 死区补偿、静/动摩擦补偿与齿槽转矩查表插值补偿实现
 *              全路径支持单精度浮点 (FOC_USE_FLOAT=1) 与 IQ 定点 (FOC_USE_FLOAT=0)
 */

#include "core/comp.h"
#include <string.h>
#include "core/math_util.h"

/**
 * foc_comp_init() - 初始化补偿器模块为默认关闭状态并计算初始齿槽表 CRC
 * @comp: 待初始化的综合补偿器实例指针
 */
void foc_comp_init(foc_comp_t *comp)
{
	if (comp == NULL)
		return;
	memset(comp, 0, sizeof(*comp));

	comp->deadtime.enabled = false;
	comp->deadtime.use_ref_current = false;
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
	    foc_crc16_modbus((const uint8_t *)comp->anticog.lut, sizeof(comp->anticog.lut));
}

/**
 * foc_comp_set_deadtime() - 配置死区补偿参数并同步写入 SVPWM 配置
 * @comp: 综合补偿器实例指针
 * @svpwm_cfg: 可选待同步的 SVPWM 配置指针（可为 NULL）
 * @enable: 是否启用死区补偿
 * @deadtime_ns: 硬件死区时间 (ns)，大于 0 时换算为补偿占空比且上限 0.1
 * @pwm_freq_hz: PWM 载波频率 (Hz)
 * @current_th: 电流过零平滑过渡阈值 (A)，小于等于 0.001 时默认 0.2 A
 */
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

/**
 * foc_comp_set_deadtime_ref_mode() - 设置死区补偿所用的相电流方向来源
 * @comp: 综合补偿器实例指针
 * @use_ref_current: true 表示使用参考电流方向，false 表示使用实测相电流方向
 */
void foc_comp_set_deadtime_ref_mode(foc_comp_t *comp, bool use_ref_current)
{
	if (comp == NULL)
		return;
	comp->deadtime.use_ref_current = use_ref_current;
}

/**
 * foc_comp_set_friction() - 配置静摩擦、库仑动摩擦与粘滞摩擦前馈参数
 * @comp: 综合补偿器实例指针
 * @enable: 是否启用摩擦补偿
 * @i_static: 静摩擦突破补偿电流 (A)，非负
 * @i_coulomb: 库仑动摩擦补偿电流 (A)，非负
 * @k_viscous: 粘滞摩擦系数 (A/(rad/s))，非负
 * @speed_th: 静/动摩擦平滑过渡速度阈值 (rad/s)，小于等于 0.01 时默认 0.5 rad/s
 */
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

/**
 * foc_comp_calc_friction_iq() - 基于 Stribeck 模型计算当前机械转速下的摩擦补偿 q 轴电流
 * @fric: 摩擦补偿参数指针
 * @mech_speed: 当前机械角速度 (rad/s)
 * @iq_cmd_hint: 外环期望 q 轴电流提示值 (A)，用于在近零速时判定意图运动方向
 *
 * Return: 摩擦前馈补偿电流 (A)；未启用或参数无效时返回 0
 */
foc_real_t foc_comp_calc_friction_iq(const foc_comp_friction_t *fric, foc_real_t mech_speed,
				     foc_real_t iq_cmd_hint)
{
	foc_real_t abs_spd, vis_term, dir_smooth;

	if (fric == NULL || !fric->enabled)
		return FOC_ZERO;

	abs_spd = foc_abs(mech_speed);
	vis_term = foc_mul(fric->k_viscous, mech_speed);

	if (abs_spd >= fric->speed_th)
		return foc_mul(fric->i_coulomb, foc_sign(mech_speed)) + vis_term;

	/*
	 * 静止/极低速区（Stribeck 平滑过渡）：
	 * 1) 几乎静止且存在意图运动力矩时，按指令方向施加静摩擦突破前馈；
	 * 2) 进入低速区后在 [0, speed_th] 内平滑衰减至库仑动摩擦。
	 */
	dir_smooth = foc_sat(mech_speed, fric->speed_th);
	if (abs_spd < foc_mul(fric->speed_th, FOC_R(0.2)) &&
	    foc_abs(iq_cmd_hint) > fric->iq_cmd_th) {
		foc_real_t hint_dir = foc_sat(iq_cmd_hint, fric->iq_cmd_th);

		return foc_mul(fric->i_static, hint_dir) + vis_term;
	}

	{
		foc_real_t blend = foc_div(abs_spd, fric->speed_th);
		foc_real_t i_eff =
		    fric->i_static + foc_mul(blend, fric->i_coulomb - fric->i_static);

		return foc_mul(i_eff, dir_smooth) + vis_term;
	}
}

/**
 * foc_comp_anticog_set_table() - 加载齿槽转矩补偿查找表并更新 Modbus CRC16 校验值
 * @ac: 齿槽补偿实例指针
 * @table: 归一化有符号查找表指针，单点范围 [-127, 127]（可为 NULL 以清零）
 * @len: 输入查找表元素个数，超出 FOC_ANTICOG_LUT_SIZE 部分将被截断
 * @max_iq: 满量程 127 对应的最大补偿电流幅值 (A)，非负
 */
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
	ac->table_crc = foc_crc16_modbus((const uint8_t *)ac->lut, sizeof(ac->lut));
}

/**
 * foc_comp_calc_anticog_iq() - 按单圈机械角度查表线性插值计算齿槽转矩补偿 q 轴电流
 * @ac: 齿槽补偿实例指针
 * @mech_angle: 当前机械角度 (rad)，函数内部自动归一化至 [0, 2*pi)
 *
 * Return: 齿槽转矩前馈补偿电流 (A)；未启用或幅值为 0 时返回 0
 */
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

/**
 * foc_comp_calc_total_iq_ff() - 汇总计算摩擦补偿与齿槽转矩补偿的总 q 轴前馈电流
 * @comp: 综合补偿器实例指针
 * @mech_angle: 当前机械角度 (rad)
 * @mech_speed: 当前机械角速度 (rad/s)
 * @iq_cmd_hint: 外环期望 q 轴电流提示值 (A)
 *
 * Return: 总 q 轴前馈补偿电流 (A)
 */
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
