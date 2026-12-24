/*
 * adrc.c - 一阶线性自抗扰速度控制器（LADRC）实现（兼容浮点与 IQ20 定点，零浮点热路径）
 */

#include "control/adrc.h"
#include <string.h>
#include "core/math_util.h"

/* 离散 LESO 稳定性上限：限制 wo * dt <= 0.25 */
#define ADRC_MAX_LAMBDA FOC_R(0.25)

/**
 * foc_adrc_speed_init() - 初始化一阶线性自抗扰速度控制器（LADRC）参数与状态
 * @adrc: LADRC 速度控制器实例指针
 * @wc_hz: 控制器带宽（单位：Hz，<= 0 时使用默认值 20.0 Hz）
 * @wo_hz: 线性扩张状态观测器带宽（单位：Hz，<= 0 时使用默认值 35.0 Hz）
 * @b0_ms: 缩放控制增益 b0 * 1e-3（单位：rad/(s*ms*A)，<= 0.01 时使用默认值 1.0）
 * @out_min: 输出 q 轴电流下限（单位：A）
 * @out_max: 输出 q 轴电流上限（单位：A）
 */
void foc_adrc_speed_init(foc_adrc_speed_t *adrc, foc_real_t wc_hz, foc_real_t wo_hz,
			 foc_real_t b0_ms, foc_real_t out_min, foc_real_t out_max)
{
	if (adrc == NULL)
		return;
	memset(adrc, 0, sizeof(*adrc));
	adrc->wc_hz = (wc_hz > FOC_ZERO) ? wc_hz : FOC_R(20.0);
	adrc->wo_hz = (wo_hz > FOC_ZERO) ? wo_hz : FOC_R(35.0);
	adrc->b0_ms = (b0_ms > FOC_R(0.01)) ? b0_ms : FOC_R(1.0);
	adrc->out_min = out_min;
	adrc->out_max = out_max;
}

/**
 * foc_adrc_speed_reset() - 按当前转速无冲击复位 LADRC 观测器与输出状态
 * @adrc: LADRC 速度控制器实例指针
 * @init_speed: 复位时刻的初始机械角速度（单位：rad/s）
 */
void foc_adrc_speed_reset(foc_adrc_speed_t *adrc, foc_real_t init_speed)
{
	if (adrc == NULL)
		return;
	adrc->z1 = init_speed;
	adrc->z2_ms = FOC_ZERO;
	adrc->last_out = FOC_ZERO;
}

/**
 * foc_adrc_speed_set_params() - 在线更新 LADRC 控制器带宽、观测器带宽与控制增益
 * @adrc: LADRC 速度控制器实例指针
 * @wc_hz: 控制器带宽（单位：Hz，> 0 时更新）
 * @wo_hz: 扩张状态观测器带宽（单位：Hz，> 0 时更新）
 * @b0_ms: 缩放控制增益 b0 * 1e-3（单位：rad/(s*ms*A)，> 0.01 时更新）
 */
void foc_adrc_speed_set_params(foc_adrc_speed_t *adrc, foc_real_t wc_hz, foc_real_t wo_hz,
			       foc_real_t b0_ms)
{
	if (adrc == NULL)
		return;
	if (wc_hz > FOC_ZERO)
		adrc->wc_hz = wc_hz;
	if (wo_hz > FOC_ZERO)
		adrc->wo_hz = wo_hz;
	if (b0_ms > FOC_R(0.01))
		adrc->b0_ms = b0_ms;
}

/**
 * foc_adrc_speed_set_limits() - 更新 LADRC 输出电流上下限并同步钳位历史输出
 * @adrc: LADRC 速度控制器实例指针
 * @out_min: 输出电流下限（单位：A，需小于 out_max）
 * @out_max: 输出电流上限（单位：A）
 */
void foc_adrc_speed_set_limits(foc_adrc_speed_t *adrc, foc_real_t out_min, foc_real_t out_max)
{
	if (adrc == NULL || out_min >= out_max)
		return;
	adrc->out_min = out_min;
	adrc->out_max = out_max;
	adrc->last_out = foc_clamp(adrc->last_out, out_min, out_max);
}

/**
 * foc_adrc_speed_step() - 执行单步一阶 LADRC 速度闭环与二阶 LESO 扰动观测补偿
 * @adrc: LADRC 速度控制器实例指针
 * @vel_ref: 目标机械角速度参考值（单位：rad/s）
 * @vel_fbk: 实际机械角速度反馈值（单位：rad/s）
 * @dt: 中环控制采样周期（单位：s，需 > 0）
 *
 * Return: 经 [out_min, out_max] 限幅后的目标 q 轴电流指令（单位：A）；参数无效时返回 0
 */
foc_real_t foc_adrc_speed_step(foc_adrc_speed_t *adrc, foc_real_t vel_ref, foc_real_t vel_fbk,
			       foc_real_t dt)
{
	foc_real_t wo, lam, e, lam_e, dt_ms, wo_ms, wc_ms;
	foc_real_t z2_lim, u0_ms, u_cmd;

	if (adrc == NULL || dt <= FOC_ZERO || adrc->b0_ms <= FOC_R(0.01))
		return FOC_ZERO;

	/* 1. 二阶线性扩张状态观测器（LESO）更新：beta1 = 2*wo, beta2 = wo^2 */
	wo = foc_mul(FOC_TWO_PI, adrc->wo_hz);
	lam = foc_mul(wo, dt);
	if (lam > ADRC_MAX_LAMBDA) {
		lam = ADRC_MAX_LAMBDA;
		wo = foc_div(lam, dt);
	}
	e = adrc->z1 - vel_fbk;
	lam_e = foc_mul(lam, e);
	dt_ms = foc_mul(FOC_R(1000.0), dt);
	wo_ms = foc_mul(FOC_R(0.001), wo);

	adrc->z1 += foc_mul(adrc->z2_ms + foc_mul(adrc->b0_ms, adrc->last_out), dt_ms) -
		    foc_mul(FOC_R(2.0), lam_e);

	/* 扰动估计限幅在最大等效电流加速度内，防止饱和积分发散 */
	z2_lim = foc_mul(adrc->b0_ms, foc_abs(adrc->out_max) > foc_abs(adrc->out_min)
					  ? foc_abs(adrc->out_max)
					  : foc_abs(adrc->out_min));
	/* dz2 = -wo^2 * e * dt => dz2_ms = -(wo * 0.001) * (wo * dt * e) = -wo_ms * lam_e */
	adrc->z2_ms = foc_clamp(adrc->z2_ms - foc_mul(wo_ms, lam_e), -z2_lim, z2_lim);

	/* 2. 比例反馈 + 总扰动主动前馈抵消 */
	wc_ms = foc_mul(FOC_R(0.001), foc_mul(FOC_TWO_PI, adrc->wc_hz));
	u0_ms = foc_mul(wc_ms, vel_ref - adrc->z1);
	u_cmd = foc_div(u0_ms - adrc->z2_ms, adrc->b0_ms);
	adrc->last_out = foc_clamp(u_cmd, adrc->out_min, adrc->out_max);
	return adrc->last_out;
}
