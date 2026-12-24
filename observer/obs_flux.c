/*
 * obs_flux.c - 无感非线性磁链观测器实现（FOC_ENABLE_FLUX_OBS=1 时编译）
 */

#include "observer/obs_flux.h"
#include <string.h>

#if FOC_ENABLE_FLUX_OBS

/**
 * flux_ops_init() - 非线性磁链观测器接口初始化回调，设置归一化初始磁链状态
 * @ctx: 观测器上下文指针（指向 foc_obs_flux_t）
 *
 * Return: 成功返回 FOC_OK；上下文为空返回 FOC_ERR_INVALID_ARG
 */
static foc_err_t flux_ops_init(void *ctx)
{
	foc_obs_flux_t *f = (foc_obs_flux_t *)ctx;

	if (f == NULL)
		return FOC_ERR_INVALID_ARG;
	/* 归一化磁链状态：|x_flux| 标称为 1.0，消除小磁链（0.01 Wb）平方在 IQ20 定点下的量化损失 */
	f->x_flux.alpha = FOC_ONE;
	f->x_flux.beta = FOC_ZERO;
	f->valid = false;
	return FOC_OK;
}

/**
 * flux_ops_reset() - 非线性磁链观测器接口重置回调，按初始电角度重置归一化磁链矢量与 PLL
 * @ctx: 观测器上下文指针（指向 foc_obs_flux_t）
 * @init_elec_angle: 初始电角度（rad）
 */
static void flux_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_obs_flux_t *f = (foc_obs_flux_t *)ctx;
	foc_real_t s, c;

	if (f == NULL)
		return;
	foc_sin_cos(init_elec_angle, &s, &c);
	f->x_flux.alpha = c;
	f->x_flux.beta = s;
	foc_pll_reset(&f->pll, init_elec_angle, FOC_ZERO);
	f->valid = false;
}

/**
 * flux_ops_update_fast() - 非线性磁链观测器快环更新回调，递推归一化定子磁链并驱动 PLL
 * 跟踪转子电角度
 * @ctx: 观测器上下文指针（指向 foc_obs_flux_t）
 * @in: 观测器输入量指针（含 alpha/beta 轴相电压与相电流）
 * @dt: 快环采样周期（s，须大于 0）
 */
static void flux_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_obs_flux_t *f = (foc_obs_flux_t *)ctx;
	foc_real_t inv_psi, ls_norm, gamma_norm;
	foc_real_t psi_a, psi_b, psi_sq, err_sq, corr;
	foc_real_t ea, eb, dx_a, dx_b;

	if (f == NULL || in == NULL || dt <= FOC_ZERO || f->cfg.flux_linkage <= FOC_R(0.0001))
		return;

	/*
	 * 归一化磁链观测器（标称转子磁链模长 = 1.0）：
	 *  psi_norm = x_norm - (Ls / psi_f) * i_ab
	 *  d(x_norm)/dt = (u_ab - Rs * i_ab) / psi_f + gamma_norm * (1 - |psi_norm|^2) * psi_norm
	 * 直接使用归一化增益 gain_gamma (1/s) 彻底避免小磁链 psi_f^2 在 IQ20 下下溢。
	 */
	inv_psi = foc_div(FOC_ONE, f->cfg.flux_linkage);
	ls_norm = foc_div(f->cfg.ls, f->cfg.flux_linkage);
	gamma_norm = foc_clamp(f->cfg.gain_gamma, FOC_R(10.0), FOC_R(1000.0));

	psi_a = f->x_flux.alpha - foc_mul(ls_norm, in->i_ab.alpha);
	psi_b = f->x_flux.beta - foc_mul(ls_norm, in->i_ab.beta);

	psi_sq = foc_mul(psi_a, psi_a) + foc_mul(psi_b, psi_b);
	err_sq = foc_clamp(FOC_ONE - psi_sq, FOC_R(-2.0), FOC_R(2.0));
	corr = foc_mul(gamma_norm, err_sq);

	ea = in->u_ab.alpha - foc_mul(f->cfg.rs, in->i_ab.alpha);
	eb = in->u_ab.beta - foc_mul(f->cfg.rs, in->i_ab.beta);
	dx_a = foc_mul(ea, inv_psi) + foc_mul(corr, psi_a);
	dx_b = foc_mul(eb, inv_psi) + foc_mul(corr, psi_b);

	f->x_flux.alpha = foc_clamp(f->x_flux.alpha + foc_mul(dx_a, dt), FOC_R(-4.0), FOC_R(4.0));
	f->x_flux.beta = foc_clamp(f->x_flux.beta + foc_mul(dx_b, dt), FOC_R(-4.0), FOC_R(4.0));

	psi_a = f->x_flux.alpha - foc_mul(ls_norm, in->i_ab.alpha);
	psi_b = f->x_flux.beta - foc_mul(ls_norm, in->i_ab.beta);

	foc_pll_step_sincos(&f->pll, psi_b, psi_a, dt);
	psi_sq = foc_mul(psi_a, psi_a) + foc_mul(psi_b, psi_b);
	f->valid = (psi_sq >= FOC_R(0.25) && psi_sq <= FOC_R(2.5));
}

/**
 * flux_ops_get_elec_angle() - 获取非线性磁链观测器 PLL 输出的估算电角度
 * @ctx: 观测器上下文指针（指向 foc_obs_flux_t）
 *
 * Return: 估算电角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t flux_ops_get_elec_angle(const void *ctx)
{
	const foc_obs_flux_t *f = (const foc_obs_flux_t *)ctx;

	return (f != NULL) ? f->pll.angle : FOC_ZERO;
}

/**
 * flux_ops_get_elec_speed() - 获取非线性磁链观测器 PLL 输出的估算电角速度
 * @ctx: 观测器上下文指针（指向 foc_obs_flux_t）
 *
 * Return: 估算电角速度（rad/s）；上下文为空返回 0
 */
static foc_real_t flux_ops_get_elec_speed(const void *ctx)
{
	const foc_obs_flux_t *f = (const foc_obs_flux_t *)ctx;

	return (f != NULL) ? f->pll.speed : FOC_ZERO;
}

/**
 * flux_ops_is_valid() - 查询非线性磁链观测器当前磁链幅值与输出是否有效
 * @ctx: 观测器上下文指针（指向 foc_obs_flux_t）
 *
 * Return: 磁链幅值处于健康区间返回 true；上下文为空或异常返回 false
 */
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

/**
 * foc_obs_flux_default_cfg() - 填充无感非线性磁链观测器默认配置参数
 * @cfg: 待填充的配置结构体指针
 */
void foc_obs_flux_default_cfg(foc_obs_flux_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->rs = FOC_R(0.2);
	cfg->ls = FOC_R(0.0002);
	cfg->flux_linkage = FOC_R(0.01);
	cfg->gain_gamma = FOC_R(200.0);
	cfg->pll_bw_hz = FOC_R(50.0);
}

/**
 * foc_obs_flux_init() - 初始化无感非线性磁链观测器实例及其内部锁相环
 * @obs: 磁链观测器实例指针
 * @cfg: 配置参数指针
 *
 * Return: 成功返回 FOC_OK；参数为空返回 FOC_ERR_INVALID_ARG
 */
foc_err_t foc_obs_flux_init(foc_obs_flux_t *obs, const foc_obs_flux_cfg_t *cfg)
{
	if (obs == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(obs, 0, sizeof(*obs));
	obs->cfg = *cfg;
	foc_pll_init(&obs->pll, cfg->pll_bw_hz, FOC_R(0.7071), FOC_R(1800.0));
	return flux_ops_init(obs);
}

/**
 * foc_obs_flux_as_sensor() - 将非线性磁链观测器实例封装为统一传感器接口
 * @obs: 磁链观测器实例指针
 *
 * Return: 绑定了磁链观测器操作表的传感器接口结构体
 */
foc_sensor_if_t foc_obs_flux_as_sensor(foc_obs_flux_t *obs)
{
	foc_sensor_if_t iface = {.ctx = obs, .ops = &k_flux_ops};

	return iface;
}

#else
typedef int foc_obs_flux_disabled_t;
#endif /* FOC_ENABLE_FLUX_OBS */
