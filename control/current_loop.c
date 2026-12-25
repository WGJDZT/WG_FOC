/*
 * current_loop.c - d/q 轴电流环实现（极零点自整定、解耦前馈与电压圆限幅）
 */

#include "control/current_loop.h"
#include "core/math_util.h"

/**
 * foc_current_loop_init() - 初始化 d/q 轴电流环控制器与默认限幅/弱磁参数
 * @loop: 电流环实例指针
 */
void foc_current_loop_init(foc_current_loop_t *loop)
{
	if (loop == NULL)
		return;
	foc_pid_init(&loop->pid_id, FOC_R(0.5), FOC_R(50.0), FOC_ZERO, FOC_R(-12.0), FOC_R(12.0));
	foc_pid_init(&loop->pid_iq, FOC_R(0.5), FOC_R(50.0), FOC_ZERO, FOC_R(-12.0), FOC_R(12.0));
	loop->enable_decoupling = (FOC_ENABLE_DECOUPLING != 0);
	loop->v_mod_limit = FOC_INV_SQRT3;
	loop->v_abs_limit = FOC_ZERO;
#if FOC_ENABLE_FIELD_WEAKENING
	loop->fw_enabled = false;
	loop->fw_ki = FOC_R(20.0);
	loop->fw_v_ratio = FOC_R(0.95);
	loop->fw_id_min = FOC_R(-5.0);
	loop->fw_id_out = FOC_ZERO;
#endif
}

/**
 * foc_current_loop_reset() - 复位 d/q 轴电流环 PI 积分与弱磁输出状态
 * @loop: 电流环实例指针
 */
void foc_current_loop_reset(foc_current_loop_t *loop)
{
	if (loop == NULL)
		return;
	foc_pid_reset(&loop->pid_id);
	foc_pid_reset(&loop->pid_iq);
#if FOC_ENABLE_FIELD_WEAKENING
	loop->fw_id_out = FOC_ZERO;
#endif
}

/**
 * foc_current_loop_preload_bemf() - 飞车切环时按当前电角速度预加载电流环积分器以匹配反电动势
 * @loop: 电流环实例指针
 * @param: 电机电气参数指针（读取永磁磁链 flux_linkage）
 * @elec_speed: 当前捕获的实时电角速度（单位：rad/s）
 */
void foc_current_loop_preload_bemf(foc_current_loop_t *loop, const foc_motor_param_t *param,
				   foc_real_t elec_speed)
{
	if (loop == NULL)
		return;
	foc_pid_reset(&loop->pid_id);
	foc_pid_reset(&loop->pid_iq);
#if FOC_ENABLE_FIELD_WEAKENING
	loop->fw_id_out = FOC_ZERO;
#endif
	/*
	 * 若未启用反电动势前馈解耦，则将 q 轴积分器预置为 we * psi_f 以在切环首拍精准抵消反电势；
	 * 若已启用解耦前馈，foc_current_loop_step 会自动叠加 we *
	 * psi_f，积分器清零即可实现零冲击切入。
	 */
	if (param != NULL && !loop->enable_decoupling) {
		foc_real_t bemf = foc_mul(elec_speed, param->flux_linkage);

		loop->pid_iq.integral = foc_clamp(bemf, loop->pid_iq.out_min, loop->pid_iq.out_max);
	}
}

#if FOC_ENABLE_FIELD_WEAKENING
/**
 * foc_current_loop_set_field_weakening() - 配置电压裕度弱磁外环参数
 * @loop: 电流环实例指针
 * @enable: 是否启用弱磁控制（关闭时清零当前弱磁电流输出）
 * @ki: 弱磁积分增益（单位：A/(V*s)，> 0 时更新）
 * @v_ratio: 触发弱磁的电压圆比例阈值（有效范围：(0.5, 1.0]）
 * @id_min: 最大负向去磁电流下限（单位：A，须 <= 0，大于 0 时钳位为 0）
 */
void foc_current_loop_set_field_weakening(foc_current_loop_t *loop, bool enable, foc_real_t ki,
					  foc_real_t v_ratio, foc_real_t id_min)
{
	if (loop == NULL)
		return;
	loop->fw_enabled = enable;
	if (ki > FOC_ZERO)
		loop->fw_ki = ki;
	if (v_ratio > FOC_R(0.5) && v_ratio <= FOC_ONE)
		loop->fw_v_ratio = v_ratio;
	loop->fw_id_min = (id_min < FOC_ZERO) ? id_min : FOC_ZERO;
	if (!enable)
		loop->fw_id_out = FOC_ZERO;
	else
		loop->fw_id_out = foc_clamp(loop->fw_id_out, loop->fw_id_min, FOC_ZERO);
}
#endif

/**
 * foc_current_loop_auto_tune() - 按极零点对消法自动整定 d/q 轴电流环 PI 增益
 * @loop: 电流环实例指针
 * @param: 电机电气参数指针（提供定子电阻 rs 与 d/q 轴电感 ld、lq）
 * @bandwidth_hz: 目标闭环带宽（单位：Hz，需 > 0）
 */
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

/**
 * foc_current_loop_step() - 执行单步快环 d/q 轴电流闭环控制（含解耦前馈、电压圆限幅与弱磁）
 * @loop: 电流环实例指针
 * @param: 电机参数指针（用于交叉耦合与反电动势前馈，可为 NULL）
 * @i_dq_ref: 目标 d/q 轴电流参考值指针（单位：A）
 * @i_dq_fbk: 实际 d/q 轴电流反馈值指针（单位：A）
 * @elec_speed: 当前电角速度（单位：rad/s）
 * @v_bus: 当前母线电压（单位：V）
 * @dt: 快环控制采样周期（单位：s，需 > 0）
 * @u_dq_out: 输出的 d/q 轴电压矢量指令指针（单位：V）
 */
void foc_current_loop_step(foc_current_loop_t *loop, const foc_motor_param_t *param,
			   const foc_dq_t *i_dq_ref, const foc_dq_t *i_dq_fbk,
			   foc_real_t elec_speed, foc_real_t v_bus, foc_real_t dt,
			   foc_dq_t *u_dq_out)
{
	foc_real_t v_lim, vq_lim, abs_ud, ud_ff, uq_ff, ud, uq;
	foc_real_t id_ref_eff, iq_ref_eff;

	if (loop == NULL || i_dq_ref == NULL || i_dq_fbk == NULL || u_dq_out == NULL)
		return;

	v_lim = foc_mul(v_bus, loop->v_mod_limit);
	if (loop->v_abs_limit > FOC_ZERO && loop->v_abs_limit < v_lim)
		v_lim = loop->v_abs_limit;
	if (v_lim < FOC_ZERO)
		v_lim = FOC_ZERO;

	id_ref_eff = i_dq_ref->d;
	iq_ref_eff = i_dq_ref->q;
#if FOC_ENABLE_FIELD_WEAKENING
	if (loop->fw_enabled) {
		id_ref_eff += loop->fw_id_out;
		/*
		 * 弱磁 d 轴优先电流圆限幅：
		 * 叠加负向去磁电流 fw_id_out 后，按 iq_lim = sqrt((i_max - |id|) * (i_max + |id|))
		 * 实时压缩 q 轴电流指令，确保 sqrt(id^2 + iq^2) <= param->i_max，杜绝高速带载过流。
		 */
		if (param != NULL && param->i_max > FOC_ZERO) {
			foc_real_t i_max = param->i_max;
			foc_real_t abs_id, iq_lim;

			id_ref_eff = foc_clamp(id_ref_eff, -i_max, i_max);
			abs_id = foc_abs(id_ref_eff);
			iq_lim = (abs_id < i_max) ? foc_sqrt_mul(i_max - abs_id, i_max + abs_id)
						  : FOC_ZERO;
			iq_ref_eff = foc_clamp(iq_ref_eff, -iq_lim, iq_lim);
		}
	}
#endif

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
	ud = foc_pid_step(&loop->pid_id, id_ref_eff, i_dq_fbk->d, ud_ff, dt);

	abs_ud = foc_abs(ud);
	vq_lim = (abs_ud < v_lim) ? foc_sqrt_mul(v_lim - abs_ud, v_lim + abs_ud) : FOC_ZERO;
	foc_pid_set_limits(&loop->pid_iq, -vq_lim, vq_lim);
	uq = foc_pid_step(&loop->pid_iq, iq_ref_eff, i_dq_fbk->q, uq_ff, dt);

	/* 兜底圆形矢量限幅，消除定点平方根 1 LSB 舍入误差 */
	(void)foc_vec_limit(&ud, &uq, v_lim);

#if FOC_ENABLE_FIELD_WEAKENING
	/* 电压裕度弱磁外环：矢量幅值逼近电压圆阈值时自动注入负向 id 去磁，回落时平滑归零 */
	if (loop->fw_enabled && dt > FOC_ZERO) {
		foc_real_t v_mag = foc_hypot(ud, uq);
		foc_real_t v_th = foc_mul(v_lim, loop->fw_v_ratio);
		foc_real_t v_err = v_th - v_mag;
		foc_real_t id_min_eff = loop->fw_id_min;

		if (param != NULL && param->i_max > FOC_ZERO && id_min_eff < -param->i_max)
			id_min_eff = -param->i_max;
		loop->fw_id_out =
		    foc_clamp(loop->fw_id_out + foc_mul(loop->fw_ki, foc_mul(v_err, dt)),
			      id_min_eff, FOC_ZERO);
	}
#endif

	u_dq_out->d = ud;
	u_dq_out->q = uq;
}
