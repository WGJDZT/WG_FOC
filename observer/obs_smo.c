/*
 * obs_smo.c - 无感滑模观测器（SMO）实现（FOC_ENABLE_SMO=1 时编译）
 */

#include "observer/obs_smo.h"
#include <string.h>

#if FOC_ENABLE_SMO

/**
 * smo_ops_init() - 滑模观测器接口初始化回调，清零估算电流与反电动势状态
 * @ctx: 观测器上下文指针（指向 foc_obs_smo_t）
 *
 * Return: 成功返回 FOC_OK；上下文为空返回 FOC_ERR_INVALID_ARG
 */
static foc_err_t smo_ops_init(void *ctx)
{
	foc_obs_smo_t *s = (foc_obs_smo_t *)ctx;

	if (s == NULL)
		return FOC_ERR_INVALID_ARG;
	s->i_est.alpha = FOC_ZERO;
	s->i_est.beta = FOC_ZERO;
	s->e_est.alpha = FOC_ZERO;
	s->e_est.beta = FOC_ZERO;
	s->valid = false;
	return FOC_OK;
}

/**
 * smo_ops_reset() - 滑模观测器接口重置回调，复位估算电流、低通滤波器与 PLL 状态
 * @ctx: 观测器上下文指针（指向 foc_obs_smo_t）
 * @init_elec_angle: 初始电角度（rad）
 */
static void smo_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_obs_smo_t *s = (foc_obs_smo_t *)ctx;

	if (s == NULL)
		return;
	s->i_est.alpha = FOC_ZERO;
	s->i_est.beta = FOC_ZERO;
	foc_lpf_reset(&s->e_alpha_lpf, FOC_ZERO);
	foc_lpf_reset(&s->e_beta_lpf, FOC_ZERO);
	foc_pll_reset(&s->pll, init_elec_angle, FOC_ZERO);
	s->valid = false;
}

/**
 * smo_ops_update_fast() - 滑模观测器快环更新回调，递推估算电流、反电动势并驱动 PLL 锁相
 * @ctx: 观测器上下文指针（指向 foc_obs_smo_t）
 * @in: 观测器输入量指针（含 alpha/beta 轴相电压与相电流）
 * @dt: 快环采样周期（s，须大于 0）
 */
static void smo_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_obs_smo_t *s = (foc_obs_smo_t *)ctx;
	foc_real_t err_a, err_b, z_a, z_b, dt_over_l, mag;
	foc_real_t wc_dt, alpha;

	if (s == NULL || in == NULL || dt <= FOC_ZERO || s->cfg.ls <= FOC_R(0.000001))
		return;

	err_a = s->i_est.alpha - in->i_ab.alpha;
	err_b = s->i_est.beta - in->i_ab.beta;

	/* 使用饱和函数替代硬开关以削弱滑模抖振 */
	z_a = foc_mul(s->cfg.k_slide, foc_sat(err_a, s->cfg.sat_width));
	z_b = foc_mul(s->cfg.k_slide, foc_sat(err_b, s->cfg.sat_width));

	dt_over_l = foc_div(dt, s->cfg.ls);
	s->i_est.alpha +=
	    foc_mul(dt_over_l, in->u_ab.alpha - foc_mul(s->cfg.rs, s->i_est.alpha) - z_a);
	s->i_est.beta +=
	    foc_mul(dt_over_l, in->u_ab.beta - foc_mul(s->cfg.rs, s->i_est.beta) - z_b);

	/* 按实际快环周期 dt 自适应更新反电势低通系数，脱离固定 20 kHz 假设 */
	wc_dt = foc_mul(FOC_TWO_PI, foc_mul(s->cfg.bemf_lpf_hz, dt));
	alpha = foc_div(wc_dt, FOC_ONE + wc_dt);
	s->e_alpha_lpf.alpha = alpha;
	s->e_beta_lpf.alpha = alpha;
	s->e_est.alpha = foc_lpf_step(&s->e_alpha_lpf, z_a);
	s->e_est.beta = foc_lpf_step(&s->e_beta_lpf, z_b);

	/* 反电动势矢量关系：e_alpha = -we*psi_f*sin(theta), e_beta = we*psi_f*cos(theta) */
	mag = foc_hypot(s->e_est.alpha, s->e_est.beta);
	if (mag > FOC_R(0.05)) {
		foc_real_t sin_m = -foc_div(s->e_est.alpha, mag);
		foc_real_t cos_m = foc_div(s->e_est.beta, mag);

		if (s->pll.speed < FOC_ZERO) {
			sin_m = -sin_m;
			cos_m = -cos_m;
		}
		foc_pll_step_sincos(&s->pll, sin_m, cos_m, dt);
		s->valid = (foc_abs(s->pll.speed) >= s->cfg.min_lock_speed);
	} else {
		s->valid = false;
	}
}

/**
 * smo_ops_get_elec_angle() - 获取滑模观测器经低通相位滞后补偿后的估算电角度
 * @ctx: 观测器上下文指针（指向 foc_obs_smo_t）
 *
 * Return: 补偿后的电角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t smo_ops_get_elec_angle(const void *ctx)
{
	const foc_obs_smo_t *s = (const foc_obs_smo_t *)ctx;
	foc_real_t wc_scaled, we_scaled, lag;

	if (s == NULL)
		return FOC_ZERO;
	if (s->cfg.bemf_lpf_hz <= FOC_ZERO)
		return s->pll.angle;

	/*
	 * 一阶低通滤波相位滞后解析补偿：delta_theta = atan2(we, 2*pi*fc)
	 * 将 we 与 wc 同乘 1e-2 缩放，避免高 fc (如 400 Hz -> 2513 rad/s) 在 IQ20 下溢出。
	 */
	wc_scaled = foc_mul(FOC_R(0.01), foc_mul(FOC_TWO_PI, s->cfg.bemf_lpf_hz));
	we_scaled = foc_mul(FOC_R(0.01), s->pll.speed);
	lag = foc_atan2(we_scaled, wc_scaled);
	return foc_wrap_2pi(s->pll.angle + lag);
}

/**
 * smo_ops_get_elec_speed() - 获取滑模观测器 PLL 输出的估算电角速度
 * @ctx: 观测器上下文指针（指向 foc_obs_smo_t）
 *
 * Return: 估算电角速度（rad/s）；上下文为空返回 0
 */
static foc_real_t smo_ops_get_elec_speed(const void *ctx)
{
	const foc_obs_smo_t *s = (const foc_obs_smo_t *)ctx;

	return (s != NULL) ? s->pll.speed : FOC_ZERO;
}

/**
 * smo_ops_is_valid() - 查询滑模观测器当前是否处于有效锁定状态
 * @ctx: 观测器上下文指针（指向 foc_obs_smo_t）
 *
 * Return: 有效锁定返回 true；上下文为空或未锁定返回 false
 */
static bool smo_ops_is_valid(const void *ctx)
{
	const foc_obs_smo_t *s = (const foc_obs_smo_t *)ctx;

	return (s != NULL) ? s->valid : false;
}

static const foc_sensor_ops_t k_smo_ops = {.init = smo_ops_init,
					   .reset = smo_ops_reset,
					   .update_fast = smo_ops_update_fast,
					   .update_medium = NULL,
					   .get_elec_angle = smo_ops_get_elec_angle,
					   .get_elec_speed = smo_ops_get_elec_speed,
					   .get_mech_angle = NULL,
					   .get_mech_turns = NULL,
					   .is_valid = smo_ops_is_valid};

/**
 * foc_obs_smo_default_cfg() - 填充无感滑模观测器默认配置参数
 * @cfg: 待填充的配置结构体指针
 */
void foc_obs_smo_default_cfg(foc_obs_smo_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->rs = FOC_R(0.2);
	cfg->ls = FOC_R(0.0002);
	cfg->k_slide = FOC_R(4.0);
	cfg->sat_width = FOC_R(0.5);
	cfg->bemf_lpf_hz = FOC_R(400.0);
	cfg->pll_bw_hz = FOC_R(50.0);
	cfg->min_lock_speed = FOC_R(20.0);
}

/**
 * foc_obs_smo_init() - 初始化无感滑模观测器实例及其内部反电势低通滤波器与 PLL
 * @smo: 滑模观测器实例指针
 * @cfg: 配置参数指针
 *
 * Return: 成功返回 FOC_OK；参数为空返回 FOC_ERR_INVALID_ARG
 */
foc_err_t foc_obs_smo_init(foc_obs_smo_t *smo, const foc_obs_smo_cfg_t *cfg)
{
	if (smo == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(smo, 0, sizeof(*smo));
	smo->cfg = *cfg;
	foc_lpf_init(&smo->e_alpha_lpf, cfg->bemf_lpf_hz, FOC_R(0.00005));
	foc_lpf_init(&smo->e_beta_lpf, cfg->bemf_lpf_hz, FOC_R(0.00005));
	foc_pll_init(&smo->pll, cfg->pll_bw_hz, FOC_R(0.7071), FOC_R(1800.0));
	return smo_ops_init(smo);
}

/**
 * foc_obs_smo_as_sensor() - 将滑模观测器实例封装为统一传感器接口
 * @smo: 滑模观测器实例指针
 *
 * Return: 绑定了滑模观测器操作表的传感器接口结构体
 */
foc_sensor_if_t foc_obs_smo_as_sensor(foc_obs_smo_t *smo)
{
	foc_sensor_if_t iface = {.ctx = smo, .ops = &k_smo_ops};

	return iface;
}

#else
typedef int foc_obs_smo_disabled_t;
#endif /* FOC_ENABLE_SMO */
