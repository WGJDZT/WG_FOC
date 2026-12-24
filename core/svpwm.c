/*
 * svpwm.c - 7 段/5 段 SVPWM 调制与死区补偿实现（兼容浮点与定点）
 */

#include "core/svpwm.h"
#include "core/math_util.h"

/**
 * foc_svpwm_default_cfg() - 填充 SVPWM 调制器的默认安全配置参数
 * @cfg: 待初始化的 SVPWM 配置结构体指针
 */
void foc_svpwm_default_cfg(foc_svpwm_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->mode = (FOC_SVPWM_DEFAULT_MODE == 1) ? FOC_SVPWM_5SEG : FOC_SVPWM_7SEG;
	cfg->max_mod_index = FOC_INV_SQRT3;
	cfg->enable_overmodulation = false;
	cfg->duty_min = FOC_R(0.02);
	cfg->duty_max = FOC_R(0.98);
	cfg->enable_deadtime_comp = false;
	cfg->deadtime_comp = FOC_ZERO;
	cfg->deadtime_i_th = FOC_R(0.2);
}

/**
 * foc_svpwm_calc() - 根据静止电压矢量与母线电压计算三相 SVPWM 占空比与扇区
 * @cfg: SVPWM 配置指针（传 NULL 时使用默认配置）
 * @u_ab: 目标静止坐标系 alpha/beta 电压矢量指针 (V)
 * @v_bus: 当前直流母线电压 (V)，需大于 0.001 V
 * @duty: 输出三相 PWM 占空比结构体指针，范围 [duty_min, duty_max]
 * @sector: 可选输出当前 60 度扇区号指针，范围 [1, 6]（可为 NULL）
 *
 * Return: FOC_OK 表示计算成功，FOC_ERR_INVALID_ARG 表示参数无效
 */
foc_err_t foc_svpwm_calc(const foc_svpwm_cfg_t *cfg, const foc_ab_t *u_ab, foc_real_t v_bus,
			 foc_pwm_duty_t *duty, uint8_t *sector)
{
	static const uint8_t k_sector_map[8] = {1U, 2U, 6U, 1U, 4U, 3U, 5U, 1U};
	foc_svpwm_cfg_t def_cfg;
	foc_real_t ua, ub, mod_lim, v_limit, inv_vbus;
	foc_real_t va, vb, vc, v_max, v_min, v_span, v_zero;
	uint8_t sec_a, sec_b, sec_c, n;

	if (u_ab == NULL || duty == NULL || v_bus <= FOC_R(0.001))
		return FOC_ERR_INVALID_ARG;

	if (cfg == NULL) {
		foc_svpwm_default_cfg(&def_cfg);
		cfg = &def_cfg;
	}

	ua = u_ab->alpha;
	ub = u_ab->beta;

	/* 圆形电压矢量限幅：过调制开启时放宽至六边形顶点半径 2/3，随后执行等相角六边形边界投影 */
	mod_lim = cfg->enable_overmodulation ? FOC_TWO_BY_3 : cfg->max_mod_index;
	v_limit = foc_mul(v_bus, mod_lim);
	(void)foc_vec_limit(&ua, &ub, v_limit);

	/* 归一化反 Clarke 变换，配合零序分量注入等价于标准 SVPWM */
	inv_vbus = foc_div(FOC_ONE, v_bus);
	va = foc_mul(ua, inv_vbus);
	vb = foc_mul(-foc_mul(FOC_HALF, ua) + foc_mul(FOC_SQRT3_BY_2, ub), inv_vbus);
	vc = foc_mul(-foc_mul(FOC_HALF, ua) - foc_mul(FOC_SQRT3_BY_2, ub), inv_vbus);

	/* 判定 60 度扇区 [1..6]（供三电阻电流重构剔除最大占空比相） */
	sec_a = (ub > FOC_ZERO) ? 1U : 0U;
	sec_b = ((foc_mul(FOC_SQRT3, ua) - ub) > FOC_ZERO) ? 1U : 0U;
	sec_c = ((-foc_mul(FOC_SQRT3, ua) - ub) > FOC_ZERO) ? 1U : 0U;
	n = (uint8_t)(sec_a + 2U * sec_b + 4U * sec_c);
	if (sector != NULL)
		*sector = k_sector_map[n & 7U];

	v_max = va;
	if (vb > v_max)
		v_max = vb;
	if (vc > v_max)
		v_max = vc;

	v_min = va;
	if (vb < v_min)
		v_min = vb;
	if (vc < v_min)
		v_min = vc;

	/* 等相角径向六边形边界压缩：当线电压极差 > 1.0 时按比例缩放三相，保持相角零畸变 */
	v_span = v_max - v_min;
	if (cfg->enable_overmodulation && v_span > FOC_ONE) {
		foc_real_t scale = foc_div(FOC_ONE, v_span);

		va = foc_mul(va, scale);
		vb = foc_mul(vb, scale);
		vc = foc_mul(vc, scale);
		v_max = foc_mul(v_max, scale);
		v_min = foc_mul(v_min, scale);
	}

	if (cfg->mode == FOC_SVPWM_5SEG) {
		/* 5 段式：最低相钳位到 0，每周期减少一相开关动作 */
		v_zero = -v_min;
		duty->ta = va + v_zero;
		duty->tb = vb + v_zero;
		duty->tc = vc + v_zero;
	} else {
		/* 7 段式：对称马鞍波居中调制 */
		v_zero = -foc_mul(FOC_HALF, v_max + v_min);
		duty->ta = FOC_HALF + va + v_zero;
		duty->tb = FOC_HALF + vb + v_zero;
		duty->tc = FOC_HALF + vc + v_zero;
	}

	duty->ta = foc_clamp(duty->ta, cfg->duty_min, cfg->duty_max);
	duty->tb = foc_clamp(duty->tb, cfg->duty_min, cfg->duty_max);
	duty->tc = foc_clamp(duty->tc, cfg->duty_min, cfg->duty_max);

	return FOC_OK;
}

/**
 * foc_svpwm_deadtime_comp() - 按三相电流方向对 PWM 占空比施加平滑死区补偿
 * @cfg: SVPWM 配置指针（提供死区补偿占空比、过零平滑阈值及占空比上下限）
 * @i_abc: 三相电流指针 (A)，用于判定各相电流极性与平滑过渡
 * @duty: 输入/输出三相 PWM 占空比指针，补偿后钳位在 [duty_min, duty_max]
 */
void foc_svpwm_deadtime_comp(const foc_svpwm_cfg_t *cfg, const foc_abc_t *i_abc,
			     foc_pwm_duty_t *duty)
{
	foc_real_t th;

	if (cfg == NULL || i_abc == NULL || duty == NULL)
		return;
	if (!cfg->enable_deadtime_comp || cfg->deadtime_comp <= FOC_ZERO)
		return;

	th = (cfg->deadtime_i_th > FOC_R(0.001)) ? cfg->deadtime_i_th : FOC_R(0.1);
	duty->ta = foc_clamp(duty->ta + foc_mul(cfg->deadtime_comp, foc_sat(i_abc->a, th)),
			     cfg->duty_min, cfg->duty_max);
	duty->tb = foc_clamp(duty->tb + foc_mul(cfg->deadtime_comp, foc_sat(i_abc->b, th)),
			     cfg->duty_min, cfg->duty_max);
	duty->tc = foc_clamp(duty->tc + foc_mul(cfg->deadtime_comp, foc_sat(i_abc->c, th)),
			     cfg->duty_min, cfg->duty_max);
}
