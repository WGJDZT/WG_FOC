/*
 * current_loop.c - d/q 轴电流环实现（极零点自整定、解耦前馈与电压圆限幅）
 */

#include "control/current_loop.h"
#include "core/math_util.h"

void foc_current_loop_init(foc_current_loop_t *loop)
{
	if (loop == NULL)
		return;
	foc_pid_init(&loop->pid_id, FOC_R(0.5), FOC_R(50.0), FOC_ZERO, FOC_R(-12.0), FOC_R(12.0));
	foc_pid_init(&loop->pid_iq, FOC_R(0.5), FOC_R(50.0), FOC_ZERO, FOC_R(-12.0), FOC_R(12.0));
	loop->enable_decoupling = (FOC_ENABLE_DECOUPLING != 0);
	loop->v_mod_limit = FOC_INV_SQRT3;
	loop->v_abs_limit = FOC_ZERO;
}

void foc_current_loop_reset(foc_current_loop_t *loop)
{
	if (loop == NULL)
		return;
	foc_pid_reset(&loop->pid_id);
	foc_pid_reset(&loop->pid_iq);
}

void foc_current_loop_auto_tune(foc_current_loop_t *loop, const foc_motor_param_t *param,
				foc_real_t bandwidth_hz)
{
	float wc;
	foc_real_t kp_d, ki_d, kp_q, ki_q;

	if (loop == NULL || param == NULL || bandwidth_hz <= FOC_ZERO)
		return;

	/* 初始化阶段采用浮点计算，避免高带宽 wc 在定点下中间溢出 */
	wc = 6.2831853f * FOC_TO_FLOAT(bandwidth_hz);
	kp_d = FOC_FROM_FLOAT(FOC_TO_FLOAT(param->ld) * wc);
	ki_d = FOC_FROM_FLOAT(FOC_TO_FLOAT(param->rs) * wc);
	kp_q = FOC_FROM_FLOAT(FOC_TO_FLOAT(param->lq) * wc);
	ki_q = FOC_FROM_FLOAT(FOC_TO_FLOAT(param->rs) * wc);

	foc_pid_set_gains(&loop->pid_id, kp_d, ki_d, FOC_ZERO);
	foc_pid_set_gains(&loop->pid_iq, kp_q, ki_q, FOC_ZERO);
}

void foc_current_loop_step(foc_current_loop_t *loop, const foc_motor_param_t *param,
			   const foc_dq_t *i_dq_ref, const foc_dq_t *i_dq_fbk,
			   foc_real_t elec_speed, foc_real_t v_bus, foc_real_t dt,
			   foc_dq_t *u_dq_out)
{
	foc_real_t v_lim, vq_lim, abs_ud, ud_ff, uq_ff, ud, uq;

	if (loop == NULL || i_dq_ref == NULL || i_dq_fbk == NULL || u_dq_out == NULL)
		return;

	v_lim = foc_mul(v_bus, loop->v_mod_limit);
	if (loop->v_abs_limit > FOC_ZERO && loop->v_abs_limit < v_lim)
		v_lim = loop->v_abs_limit;
	if (v_lim < FOC_ZERO)
		v_lim = FOC_ZERO;

	ud_ff = FOC_ZERO;
	uq_ff = FOC_ZERO;
	if (loop->enable_decoupling && param != NULL) {
		ud_ff = -foc_mul(elec_speed, foc_mul(param->lq, i_dq_fbk->q));
		uq_ff = foc_mul(elec_speed, foc_mul(param->ld, i_dq_fbk->d) + param->flux_linkage);
	}

	/*
	 * d 轴优先动态电压圆限幅：
	 *  1) 先在 [-v_lim, v_lim] 内计算 ud，确保去磁/励磁优先权；
	 *  2) 按 vq_lim = sqrt((v_lim - |ud|) * (v_lim + |ud|)) 实时收窄 q 轴限幅，
	 *     使 pid_iq 内部抗积分饱和精确感知电压圆边界，消除高速跨轴退饱和滞后。
	 */
	foc_pid_set_limits(&loop->pid_id, -v_lim, v_lim);
	ud = foc_pid_step(&loop->pid_id, i_dq_ref->d, i_dq_fbk->d, ud_ff, dt);

	abs_ud = foc_abs(ud);
	vq_lim = (abs_ud < v_lim) ? foc_sqrt_mul(v_lim - abs_ud, v_lim + abs_ud) : FOC_ZERO;
	foc_pid_set_limits(&loop->pid_iq, -vq_lim, vq_lim);
	uq = foc_pid_step(&loop->pid_iq, i_dq_ref->q, i_dq_fbk->q, uq_ff, dt);

	/* 兜底圆形矢量限幅，消除定点平方根 1 LSB 舍入误差 */
	(void)foc_vec_limit(&ud, &uq, v_lim);

	u_dq_out->d = ud;
	u_dq_out->q = uq;
}
