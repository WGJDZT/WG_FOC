/*
 * pid.c - 离散 PID 控制器实现（支持条件积分钳位与回算抗饱和）
 */

#include "control/pid.h"
#include "core/math_util.h"

/**
 * foc_pid_init() - 初始化离散 PID 控制器参数与内部状态
 * @pid: PID 控制器实例指针
 * @kp: 比例增益
 * @ki: 积分增益
 * @kd: 微分增益
 * @out_min: 输出下限
 * @out_max: 输出上限
 */
void foc_pid_init(foc_pid_t *pid, foc_real_t kp, foc_real_t ki, foc_real_t kd, foc_real_t out_min,
		  foc_real_t out_max)
{
	if (pid == NULL)
		return;
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
	pid->kb = FOC_ZERO;
	pid->out_min = out_min;
	pid->out_max = out_max;
	pid->d_lpf_alpha = FOC_R(0.2);
	foc_pid_reset(pid);
}

/**
 * foc_pid_set_gains() - 在线更新 PID 比例、积分、微分增益
 * @pid: PID 控制器实例指针
 * @kp: 新的比例增益
 * @ki: 新的积分增益
 * @kd: 新的微分增益
 */
void foc_pid_set_gains(foc_pid_t *pid, foc_real_t kp, foc_real_t ki, foc_real_t kd)
{
	if (pid == NULL)
		return;
	pid->kp = kp;
	pid->ki = ki;
	pid->kd = kd;
}

/**
 * foc_pid_set_limits() - 更新 PID 输出上下限并同步钳位积分状态
 * @pid: PID 控制器实例指针
 * @out_min: 输出下限
 * @out_max: 输出上限
 */
void foc_pid_set_limits(foc_pid_t *pid, foc_real_t out_min, foc_real_t out_max)
{
	if (pid == NULL)
		return;
	pid->out_min = out_min;
	pid->out_max = out_max;
	pid->integral = foc_clamp(pid->integral, out_min, out_max);
}

/**
 * foc_pid_reset() - 清零 PID 控制器内部积分、微分滤波与历史输出状态
 * @pid: PID 控制器实例指针
 */
void foc_pid_reset(foc_pid_t *pid)
{
	if (pid == NULL)
		return;
	pid->integral = FOC_ZERO;
	pid->prev_err = FOC_ZERO;
	pid->d_filt = FOC_ZERO;
	pid->last_out = FOC_ZERO;
	pid->initialized = false;
}

/**
 * foc_pid_step() - 执行单步离散 PID 控制计算（含微分滤波、前馈叠加与抗饱和）
 * @pid: PID 控制器实例指针
 * @ref: 目标参考值
 * @fbk: 实际反馈值
 * @ff: 前馈叠加项
 * @dt: 控制采样周期（单位：s，需 > 0）
 *
 * Return: 经 [out_min, out_max] 限幅后的控制器输出值；参数无效时返回 0
 */
foc_real_t foc_pid_step(foc_pid_t *pid, foc_real_t ref, foc_real_t fbk, foc_real_t ff,
			foc_real_t dt)
{
	foc_real_t err, p_term, d_term, i_next, unsat, sat;

	if (pid == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;

	err = ref - fbk;
	p_term = foc_mul(pid->kp, err);

	/* 带一阶低通滤波的微分项 */
	d_term = FOC_ZERO;
	if (pid->kd != FOC_ZERO) {
		if (!pid->initialized) {
			pid->prev_err = err;
			pid->d_filt = FOC_ZERO;
		} else {
			foc_real_t raw_d = foc_div(err - pid->prev_err, dt);

			pid->d_filt += foc_mul(pid->d_lpf_alpha, raw_d - pid->d_filt);
			d_term = foc_mul(pid->kd, pid->d_filt);
		}
	}
	pid->prev_err = err;
	pid->initialized = true;

	i_next = pid->integral + foc_mul(pid->ki, foc_mul(err, dt));
	unsat = p_term + i_next + d_term + ff;
	sat = foc_clamp(unsat, pid->out_min, pid->out_max);

	/* 抗积分饱和：支持回算或条件积分钳位 */
	if (pid->kb > FOC_ZERO) {
		pid->integral = i_next + foc_mul(pid->kb, foc_mul(sat - unsat, dt));
		pid->integral = foc_clamp(pid->integral, pid->out_min, pid->out_max);
	} else {
		bool pushing_high = (unsat > pid->out_max) && (err > FOC_ZERO);
		bool pushing_low = (unsat < pid->out_min) && (err < FOC_ZERO);

		if (!pushing_high && !pushing_low)
			pid->integral = foc_clamp(i_next, pid->out_min, pid->out_max);
	}

	pid->last_out = sat;
	return sat;
}
