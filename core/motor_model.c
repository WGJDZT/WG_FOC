/*
 * motor_model.c - PMSM 稳态电磁电压模型实现（兼容浮点与 IQ20 定点，快环全链路零浮点）
 */

#include "core/motor_model.h"
#include "core/math_util.h"

/**
 * foc_motor_model_vbus_limit() - 计算当前母线电压与电机参数共同约束下的最大相电压幅值
 * @param: 电机参数指针（可为 NULL；其 v_max > 0 时参与取小约束）
 * @v_bus: 当前直流母线电压 (V)
 *
 * Return: 线性调制区最大可用相电压矢量幅值 (V)
 */
foc_real_t foc_motor_model_vbus_limit(const foc_motor_param_t *param, foc_real_t v_bus)
{
	foc_real_t v_lim = (v_bus > FOC_ZERO) ? foc_mul(v_bus, FOC_INV_SQRT3) : FOC_ZERO;

	if (param != NULL && param->v_max > FOC_ZERO && (v_lim <= FOC_ZERO || param->v_max < v_lim))
		v_lim = param->v_max;
	return v_lim;
}

/**
 * foc_motor_model_calc_vdq() - 由 PMSM 稳态电磁电压方程计算目标 d/q 轴前馈电压并限幅
 * @param: 电机电磁参数指针（Rs、Ld、Lq、磁链及电压上限）
 * @i_dq_ref: 目标 d/q 轴电流参考值指针 (A)
 * @elec_speed: 当前电角速度 (rad/s)
 * @v_bus: 当前直流母线电压 (V)
 * @u_dq_out: 输出限幅后的 d/q 轴电压矢量指针 (V)
 */
void foc_motor_model_calc_vdq(const foc_motor_param_t *param, const foc_dq_t *i_dq_ref,
			      foc_real_t elec_speed, foc_real_t v_bus, foc_dq_t *u_dq_out)
{
	foc_real_t ud, uq, bemf, v_lim;

	if (u_dq_out == NULL)
		return;
	if (param == NULL || i_dq_ref == NULL) {
		u_dq_out->d = FOC_ZERO;
		u_dq_out->q = FOC_ZERO;
		return;
	}

	/*
	 * PMSM 稳态 d/q 轴电压方程：
	 *   Ud = Rs * Id_ref - we * Lq * Iq_ref
	 *   Uq = Rs * Iq_ref + we * Ld * Id_ref + we * psi_f
	 * 自动沿用经过温度在线补偿后的 param->rs，兼顾低速铜损与高速反电势/感抗压降。
	 */
	bemf = foc_mul(elec_speed, param->flux_linkage);
	ud = foc_mul(param->rs, i_dq_ref->d) - foc_mul(foc_mul(elec_speed, param->lq), i_dq_ref->q);
	uq = foc_mul(param->rs, i_dq_ref->q) +
	     foc_mul(foc_mul(elec_speed, param->ld), i_dq_ref->d) + bemf;

	v_lim = foc_motor_model_vbus_limit(param, v_bus);
	if (v_lim > FOC_ZERO)
		foc_vec_limit(&ud, &uq, v_lim);

	u_dq_out->d = ud;
	u_dq_out->q = uq;
}

/**
 * foc_motor_model_limit_vdq() - 基于反电势偏移与稳态阻抗包络对 d/q 轴电压执行防过流与母线限幅
 * @param: 电机电磁参数指针
 * @i_max_eff: 当前允许的有效最大相电流幅值 (A)，含热降额系数
 * @elec_speed: 当前电角速度 (rad/s)
 * @v_bus: 当前直流母线电压 (V)
 * @u_dq_io: 输入/输出待限幅的 d/q 轴电压矢量指针 (V)
 */
void foc_motor_model_limit_vdq(const foc_motor_param_t *param, foc_real_t i_max_eff,
			       foc_real_t elec_speed, foc_real_t v_bus, foc_dq_t *u_dq_io)
{
	foc_real_t ud, uq, v_lim;

	if (u_dq_io == NULL)
		return;
	ud = u_dq_io->d;
	uq = u_dq_io->q;

	if (param != NULL) {
		/*
		 * 安全电压包络限幅（以反电动势矢量 (0, we * psi_f) 为圆心）：
		 * 1. 计算 d/q 轴稳态阻抗模长 Zd = hypot(Rs, we * Ld)、Zq = hypot(Rs, we * Lq)；
		 * 2. 令相对反电势的净压降为 (du_d, du_q) = (Ud, Uq - E_q)，对应等效稳态电流分量
		 *    i_d_eq = du_d / Zd、i_q_eq = du_q / Zq；
		 * 3. 若等效合电流 hypot(i_d_eq, i_q_eq) > i_max_eff，则等比例缩回安全包络边界，
		 *    实现堵转低速按 I_max * Rs 防烧管、高速随反电动势 E_q 平移窗口不误限速。
		 */
		if (i_max_eff > FOC_ZERO && param->rs > FOC_R(0.001)) {
			foc_real_t eq = foc_mul(elec_speed, param->flux_linkage);
			foc_real_t du_d = ud;
			foc_real_t du_q = uq - eq;
			foc_real_t zd = foc_hypot(param->rs, foc_mul(elec_speed, param->ld));
			foc_real_t zq = foc_hypot(param->rs, foc_mul(elec_speed, param->lq));
			foc_real_t id_eq = foc_div(du_d, zd);
			foc_real_t iq_eq = foc_div(du_q, zq);
			foc_real_t i_mag = foc_hypot(id_eq, iq_eq);

			if (i_mag > i_max_eff) {
				foc_real_t scale = foc_div(i_max_eff, i_mag);

				ud = foc_mul(du_d, scale);
				uq = eq + foc_mul(du_q, scale);
			}
		}

		v_lim = foc_motor_model_vbus_limit(param, v_bus);
		if (v_lim > FOC_ZERO)
			foc_vec_limit(&ud, &uq, v_lim);
	}

	u_dq_io->d = ud;
	u_dq_io->q = uq;
}

/**
 * foc_motor_model_est_idq() - 逆解 PMSM 稳态阻抗方程以估算 d/q 轴相电流
 * @param: 电机电磁参数指针（Rs 需大于 0.001 欧姆）
 * @u_dq: 当前施加的 d/q 轴电压矢量指针 (V)
 * @elec_speed: 当前电角速度 (rad/s)
 * @i_dq_out: 输出估算得到的 d/q 轴电流指针 (A)
 */
void foc_motor_model_est_idq(const foc_motor_param_t *param, const foc_dq_t *u_dq,
			     foc_real_t elec_speed, foc_dq_t *i_dq_out)
{
	foc_real_t rs, xl_d, xl_q, det, du_d, du_q;

	if (i_dq_out == NULL)
		return;
	if (param == NULL || u_dq == NULL || param->rs <= FOC_R(0.001)) {
		i_dq_out->d = FOC_ZERO;
		i_dq_out->q = FOC_ZERO;
		return;
	}

	/*
	 * 求解 2x2 稳态阻抗线性方程：
	 *   [ Rs      -we*Lq ] [ Id ] = [ Ud           ]
	 *   [ we*Ld    Rs    ] [ Iq ]   [ Uq - we*psi_f]
	 * 行列式 det = Rs^2 + (we*Ld)*(we*Lq) 恒为正，无奇异点。
	 */
	rs = param->rs;
	xl_d = foc_mul(elec_speed, param->ld);
	xl_q = foc_mul(elec_speed, param->lq);
	det = foc_mul(rs, rs) + foc_mul(xl_d, xl_q);
	if (det <= FOC_R(0.00001)) {
		i_dq_out->d = FOC_ZERO;
		i_dq_out->q = FOC_ZERO;
		return;
	}

	du_d = u_dq->d;
	du_q = u_dq->q - foc_mul(elec_speed, param->flux_linkage);
	i_dq_out->d = foc_div(foc_mul(rs, du_d) + foc_mul(xl_q, du_q), det);
	i_dq_out->q = foc_div(foc_mul(rs, du_q) - foc_mul(xl_d, du_d), det);
}
