/*
 * harmonic_pr.c - 自适应频率准比例谐振（Quasi-PR / SOGI）谐波电流抑制器实现（快环零浮点）
 */

#include "control/harmonic_pr.h"
#include <string.h>
#include "core/math_util.h"

#if FOC_ENABLE_HARMONIC_PR

/* 离散化稳定性上限：保证 w0 * dt <= 0.45，避免超高速离散混叠发散 */
#define HPR_MAX_W0_DT FOC_R(0.45)

/**
 * foc_harmonic_pr_init() - 初始化自适应频率准比例谐振（Quasi-PR）谐波电流抑制器
 * @pr: 准谐振控制器实例指针
 * @harmonic_order: 目标抑制电角度谐波次数（0 时默认 6 次）
 * @kr: 谐振峰增益 Kr（单位：V/A）
 * @wc_rad_s: 阻尼截止角频率 wc（单位：rad/s，<= 0 时默认 30 rad/s）
 * @out_limit: 谐波补偿输出电压幅值限幅（单位：V，<= 0 时默认 2.0 V）
 */
void foc_harmonic_pr_init(foc_harmonic_pr_t *pr, uint8_t harmonic_order, foc_real_t kr,
			  foc_real_t wc_rad_s, foc_real_t out_limit)
{
	if (pr == NULL)
		return;
	memset(pr, 0, sizeof(*pr));
	pr->enabled = false;
	pr->harmonic_order = (harmonic_order > 0U) ? harmonic_order : 6U;
	pr->kr = (kr > FOC_ZERO) ? kr : FOC_R(1.0);
	pr->wc_rad_s = (wc_rad_s > FOC_ZERO) ? wc_rad_s : FOC_R(30.0);
	pr->min_we = FOC_R(5.0);
	pr->out_limit = (out_limit > FOC_ZERO) ? out_limit : FOC_R(2.0);
}

/**
 * foc_harmonic_pr_reset() - 清零准谐振控制器的内部同相与正交积分状态
 * @pr: 准谐振控制器实例指针
 */
void foc_harmonic_pr_reset(foc_harmonic_pr_t *pr)
{
	if (pr == NULL)
		return;
	pr->x1 = FOC_ZERO;
	pr->x2 = FOC_ZERO;
}

/**
 * foc_harmonic_pr_step() - 按当前电角速度实时跟踪谐波频率并执行单步 SOGI 准谐振计算
 * @pr: 准谐振控制器实例指针
 * @err: 当前轴电流误差 i_ref - i_fbk（单位：A）
 * @elec_speed: 当前电角速度 we（单位：rad/s）
 * @dt: 快环采样周期（单位：s，需大于 0）
 *
 * Return: 叠加至对应轴电压指令的谐波抑制补偿电压（单位：V）
 */
foc_real_t foc_harmonic_pr_step(foc_harmonic_pr_t *pr, foc_real_t err, foc_real_t elec_speed,
				foc_real_t dt)
{
	foc_real_t abs_we, w0, w0_dt, two_wc_dt, drive, dx1, dx2;

	if (pr == NULL || !pr->enabled || dt <= FOC_ZERO)
		return FOC_ZERO;

	abs_we = foc_abs(elec_speed);
	if (abs_we < pr->min_we) {
		pr->x1 = FOC_ZERO;
		pr->x2 = FOC_ZERO;
		return FOC_ZERO;
	}

	/* 计算谐振角频率步长 w0 * dt 并钳位在离散稳定边界内 */
	w0 = foc_mul(FOC_FROM_INT((int32_t)pr->harmonic_order), abs_we);
	w0_dt = foc_mul(w0, dt);
	if (w0_dt > HPR_MAX_W0_DT) {
		pr->x1 = FOC_ZERO;
		pr->x2 = FOC_ZERO;
		return FOC_ZERO;
	}

	two_wc_dt = foc_mul(FOC_R(2.0), foc_mul(pr->wc_rad_s, dt));
	if (two_wc_dt > FOC_R(0.5))
		two_wc_dt = FOC_R(0.5);

	/*
	 * SOGI 半隐式欧拉更新（先更新 x1 再用新 x1 更新 x2，能量守恒无幅值发散）：
	 *   x1[k+1] = x1[k] + 2*wc*dt*(Kr*e - x1[k]) - (w0*dt)*x2[k]
	 *   x2[k+1] = x2[k] + (w0*dt)*x1[k+1]
	 */
	drive = foc_mul(pr->kr, err) - pr->x1;
	dx1 = foc_mul(two_wc_dt, drive) - foc_mul(w0_dt, pr->x2);
	pr->x1 = foc_clamp(pr->x1 + dx1, -pr->out_limit, pr->out_limit);

	dx2 = foc_mul(w0_dt, pr->x1);
	pr->x2 = foc_clamp(pr->x2 + dx2, -pr->out_limit, pr->out_limit);
	return pr->x1;
}

#else
typedef int foc_harmonic_pr_disabled_t;
#endif /* FOC_ENABLE_HARMONIC_PR */
