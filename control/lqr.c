/*
 * lqr.c - 独立 LQR / LQI 状态空间控制器与离线 DARE 黎卡提求解器实现
 */

#include "control/lqr.h"
#include <math.h>
#include <string.h>
#include "core/math_util.h"

#define LQR_MAX_DIM (3)
#define LQR_DARE_MAX_ITER (4000)

/* 封装 3x3 双精度矩阵用于离线 DARE 迭代，兼顾跨数量级权重精度与 ISO C99 零告警 */
typedef struct {
	double m[LQR_MAX_DIM][LQR_MAX_DIM];
} lqr_mat3_t;

/**
 * solve_dare_siso() - 双精度迭代求解标量输入（SISO）离散代数黎卡提方程（DARE）
 * @n: 状态维数（支持 1、2、3）
 * @A: 离散状态转移矩阵指针（n x n 有效）
 * @B: 离散输入向量（长度 n）
 * @Q_diag: 状态惩罚对角权重向量（长度 n，元素 >= 0）
 * @R: 控制能量惩罚标量权重（需 > 1e-12）
 * @K_out: 输出的最优状态反馈增益向量（长度 n）
 *
 * 按下式迭代求解直至满足相对收敛判据：
 *   K_k = (R + B^T P_k B)^(-1) * B^T P_k A
 *   P_{k+1} = Q + A^T P_k A - A^T P_k B K_k
 * 仅在初始化/离线调参阶段调用，不进入实时中断。
 *
 * Return: 收敛返回 FOC_OK；参数无效或数值发散返回 FOC_ERR_INVALID_ARG；
 *         未在最大迭代次数内收敛返回 FOC_ERR_TIMEOUT
 */
static foc_err_t solve_dare_siso(int n, const lqr_mat3_t *A, const double B[LQR_MAX_DIM],
				 const double Q_diag[LQR_MAX_DIM], double R,
				 double K_out[LQR_MAX_DIM])
{
	double P[LQR_MAX_DIM][LQR_MAX_DIM];
	double P_next[LQR_MAX_DIM][LQR_MAX_DIM];
	double AT_P[LQR_MAX_DIM][LQR_MAX_DIM];
	double v[LQR_MAX_DIM];
	double g[LQR_MAX_DIM];
	int i, j, k, iter;

	if (n < 1 || n > LQR_MAX_DIM || A == NULL || !isfinite(R) || R <= 1e-12)
		return FOC_ERR_INVALID_ARG;

	memset(P, 0, sizeof(P));
	for (i = 0; i < n; i++)
		P[i][i] = (Q_diag[i] > 0.0) ? Q_diag[i] : 0.0;

	for (iter = 0; iter < LQR_DARE_MAX_ITER; iter++) {
		double s = R;
		double inv_s;
		double max_diff = 0.0;
		double max_p = 0.0;

		/* v = P * B，s = R + B^T * v */
		for (i = 0; i < n; i++) {
			double acc = 0.0;

			for (j = 0; j < n; j++)
				acc += P[i][j] * B[j];
			v[i] = acc;
			s += B[i] * acc;
		}
		if (!isfinite(s) || s <= 1e-12)
			return FOC_ERR_INVALID_ARG;
		inv_s = 1.0 / s;

		/* g = A^T * v，K = g / s */
		for (i = 0; i < n; i++) {
			double acc = 0.0;

			for (j = 0; j < n; j++)
				acc += A->m[j][i] * v[j];
			g[i] = acc;
			K_out[i] = acc * inv_s;
			if (!isfinite(K_out[i]))
				return FOC_ERR_INVALID_ARG;
		}

		/* AT_P = A^T * P */
		for (i = 0; i < n; i++) {
			for (j = 0; j < n; j++) {
				double acc = 0.0;

				for (k = 0; k < n; k++)
					acc += A->m[k][i] * P[k][j];
				AT_P[i][j] = acc;
			}
		}

		/* P_next = Q + (A^T * P) * A - (1 / s) * g * g^T */
		for (i = 0; i < n; i++) {
			for (j = 0; j < n; j++) {
				double acc = (i == j) ? Q_diag[i] : 0.0;
				double diff;

				for (k = 0; k < n; k++)
					acc += AT_P[i][k] * A->m[k][j];
				acc -= inv_s * g[i] * g[j];
				if (!isfinite(acc))
					return FOC_ERR_INVALID_ARG;
				P_next[i][j] = acc;

				diff = fabs(acc - P[i][j]);
				if (diff > max_diff)
					max_diff = diff;
				if (fabs(acc) > max_p)
					max_p = fabs(acc);
			}
		}

		/* 强制对称，防止长期迭代出现数值漂移 */
		for (i = 0; i < n; i++) {
			for (j = i + 1; j < n; j++) {
				double avg = 0.5 * (P_next[i][j] + P_next[j][i]);

				P_next[i][j] = avg;
				P_next[j][i] = avg;
			}
		}
		memcpy(P, P_next, sizeof(P));

		if (max_diff <= 1e-9 * (1.0 + max_p))
			return FOC_OK;
	}

	return FOC_ERR_TIMEOUT;
}

/**
 * compute_zoh_kernels() - 计算一阶机械惯性环节零阶保持（ZOH）离散化积分核
 * @a: 机械阻尼惯量比 B / J（单位：1/s，>= 0）
 * @dt_s: 离散采样周期（单位：s，> 0）
 * @phi: 输出零阶状态衰减核 exp(-a * dt_s) 指针
 * @psi1: 输出一阶积分核指针（单位：s）
 * @psi2: 输出二阶积分核指针（单位：s^2）
 * @psi3: 输出三阶积分核指针（单位：s^3）
 */
static void compute_zoh_kernels(double a, double dt_s, double *phi, double *psi1, double *psi2,
				double *psi3)
{
	double a_dt = a * dt_s;

	if (a_dt > 1e-4) {
		double e = exp(-a_dt);
		double p1 = (1.0 - e) / a;
		double p2 = (dt_s - p1) / a;
		double p3 = (0.5 * dt_s * dt_s - p2) / a;

		*phi = e;
		*psi1 = p1;
		*psi2 = p2;
		*psi3 = p3;
	} else {
		/* 小阻尼解析泰勒展开，避免除以接近 0 的 a 引起精度损失 */
		*phi = 1.0 - a_dt + 0.5 * a_dt * a_dt;
		*psi1 = dt_s * (1.0 - 0.5 * a_dt);
		*psi2 = 0.5 * dt_s * dt_s * (1.0 - a_dt * (1.0 / 3.0));
		*psi3 = (1.0 / 6.0) * dt_s * dt_s * dt_s;
	}
}

/**
 * foc_lqr_pos_init() - 初始化三态位置 LQI 状态反馈控制器参数与默认限制
 * @lqr: 位置 LQI 控制器实例指针
 * @k_pos: 位置误差反馈增益（单位：A/rad）
 * @k_vel: 速度误差反馈增益（单位：A/(rad/s)）
 * @k_int: 位置积分反馈增益（单位：A/(rad*s)）
 * @out_min: 输出 q 轴电流下限（单位：A）
 * @out_max: 输出 q 轴电流上限（单位：A）
 * @speed_max: 位置阶跃进给速度软限幅（单位：rad/s，<= 0 时默认 200.0 rad/s）
 */
void foc_lqr_pos_init(foc_lqr_pos_t *lqr, foc_real_t k_pos, foc_real_t k_vel, foc_real_t k_int,
		      foc_real_t out_min, foc_real_t out_max, foc_real_t speed_max)
{
	if (lqr == NULL)
		return;
	memset(lqr, 0, sizeof(*lqr));
	lqr->k_pos = k_pos;
	lqr->k_vel = k_vel;
	lqr->k_int = k_int;
	lqr->k_acc_ff = FOC_ZERO;
	lqr->out_min = out_min;
	lqr->out_max = out_max;
	lqr->speed_max = (speed_max > FOC_ZERO) ? speed_max : FOC_R(200.0);
	lqr->int_zone = FOC_R(0.5);
}

/**
 * foc_lqr_pos_reset() - 清零位置 LQI 控制器的积分状态与历史输出
 * @lqr: 位置 LQI 控制器实例指针
 */
void foc_lqr_pos_reset(foc_lqr_pos_t *lqr)
{
	if (lqr == NULL)
		return;
	lqr->int_iq = FOC_ZERO;
	lqr->last_out = FOC_ZERO;
}

/**
 * foc_lqr_pos_set_gains() - 在线更新位置 LQI 状态反馈增益与加速度前馈增益
 * @lqr: 位置 LQI 控制器实例指针
 * @k_pos: 位置误差反馈增益（单位：A/rad）
 * @k_vel: 速度误差反馈增益（单位：A/(rad/s)）
 * @k_int: 位置积分反馈增益（单位：A/(rad*s)）
 * @k_acc_ff: 轨迹加速度前馈增益 J/Kt（单位：A/(rad/s^2)）
 */
void foc_lqr_pos_set_gains(foc_lqr_pos_t *lqr, foc_real_t k_pos, foc_real_t k_vel, foc_real_t k_int,
			   foc_real_t k_acc_ff)
{
	if (lqr == NULL)
		return;
	lqr->k_pos = k_pos;
	lqr->k_vel = k_vel;
	lqr->k_int = k_int;
	lqr->k_acc_ff = k_acc_ff;
}

/**
 * foc_lqr_pos_set_limits() - 更新位置 LQI 输出电流上下限并同步钳位积分状态
 * @lqr: 位置 LQI 控制器实例指针
 * @out_min: 输出电流下限（单位：A，需小于 out_max）
 * @out_max: 输出电流上限（单位：A）
 */
void foc_lqr_pos_set_limits(foc_lqr_pos_t *lqr, foc_real_t out_min, foc_real_t out_max)
{
	if (lqr == NULL || out_min >= out_max)
		return;
	lqr->out_min = out_min;
	lqr->out_max = out_max;
	lqr->int_iq = foc_clamp(lqr->int_iq, out_min, out_max);
}

/**
 * foc_lqr_speed_init() - 初始化二态速度 LQI 状态反馈控制器参数与限幅
 * @lqr: 速度 LQI 控制器实例指针
 * @k_vel: 速度误差反馈增益（单位：A/(rad/s)）
 * @k_int: 速度积分反馈增益（单位：A/rad）
 * @out_min: 输出 q 轴电流下限（单位：A）
 * @out_max: 输出 q 轴电流上限（单位：A）
 */
void foc_lqr_speed_init(foc_lqr_speed_t *lqr, foc_real_t k_vel, foc_real_t k_int,
			foc_real_t out_min, foc_real_t out_max)
{
	if (lqr == NULL)
		return;
	memset(lqr, 0, sizeof(*lqr));
	lqr->k_vel = k_vel;
	lqr->k_int = k_int;
	lqr->out_min = out_min;
	lqr->out_max = out_max;
}

/**
 * foc_lqr_speed_reset() - 清零速度 LQI 控制器的积分状态与历史输出
 * @lqr: 速度 LQI 控制器实例指针
 */
void foc_lqr_speed_reset(foc_lqr_speed_t *lqr)
{
	if (lqr == NULL)
		return;
	lqr->int_iq = FOC_ZERO;
	lqr->last_out = FOC_ZERO;
}

/**
 * foc_lqr_speed_set_gains() - 在线更新速度 LQI 状态反馈增益
 * @lqr: 速度 LQI 控制器实例指针
 * @k_vel: 速度误差反馈增益（单位：A/(rad/s)）
 * @k_int: 速度积分反馈增益（单位：A/rad）
 */
void foc_lqr_speed_set_gains(foc_lqr_speed_t *lqr, foc_real_t k_vel, foc_real_t k_int)
{
	if (lqr == NULL)
		return;
	lqr->k_vel = k_vel;
	lqr->k_int = k_int;
}

/**
 * foc_lqr_speed_set_limits() - 更新速度 LQI 输出电流上下限并同步钳位积分状态
 * @lqr: 速度 LQI 控制器实例指针
 * @out_min: 输出电流下限（单位：A，需小于 out_max）
 * @out_max: 输出电流上限（单位：A）
 */
void foc_lqr_speed_set_limits(foc_lqr_speed_t *lqr, foc_real_t out_min, foc_real_t out_max)
{
	if (lqr == NULL || out_min >= out_max)
		return;
	lqr->out_min = out_min;
	lqr->out_max = out_max;
	lqr->int_iq = foc_clamp(lqr->int_iq, out_min, out_max);
}

/**
 * foc_lqr_design_pos_dare() - 基于物理模型与二次型权重离线求解位置环 DARE 最优增益
 * @lqr: 位置 LQI 控制器实例指针
 * @plant: 机械轴物理参数指针（inertia_j > 0、kt > 0、damping_b >= 0）
 * @weights: 位置环 LQI 二次型权重指针（q_pos > 0、r_iq > 0）
 * @dt_s: 位置环离散采样周期（单位：s，需 > 0）
 *
 * Return: 成功返回 FOC_OK；参数无效返回 FOC_ERR_INVALID_ARG；未收敛返回 FOC_ERR_TIMEOUT
 */
foc_err_t foc_lqr_design_pos_dare(foc_lqr_pos_t *lqr, const foc_lqr_plant_t *plant,
				  const foc_lqr_pos_weights_t *weights, float dt_s)
{
	double a, b, dt, phi, psi1, psi2, psi3;
	lqr_mat3_t A;
	double B[LQR_MAX_DIM];
	double Q[LQR_MAX_DIM];
	double K[LQR_MAX_DIM] = {0.0, 0.0, 0.0};
	int dim;
	foc_err_t err;

	if (lqr == NULL || plant == NULL || weights == NULL || dt_s <= 0.0f)
		return FOC_ERR_INVALID_ARG;
	if (plant->inertia_j <= 0.0f || plant->kt <= 0.0f || plant->damping_b < 0.0f)
		return FOC_ERR_INVALID_ARG;
	if (weights->q_pos <= 0.0f || weights->r_iq <= 0.0f)
		return FOC_ERR_INVALID_ARG;

	dt = (double)dt_s;
	a = (double)plant->damping_b / (double)plant->inertia_j;
	b = (double)plant->kt / (double)plant->inertia_j;
	compute_zoh_kernels(a, dt, &phi, &psi1, &psi2, &psi3);

	memset(&A, 0, sizeof(A));
	A.m[0][0] = 1.0;
	A.m[0][1] = psi1;
	A.m[1][1] = phi;
	A.m[2][0] = dt;
	A.m[2][1] = psi2;
	A.m[2][2] = 1.0;

	B[0] = b * psi2;
	B[1] = b * psi1;
	B[2] = b * psi3;

	Q[0] = (double)weights->q_pos;
	Q[1] = (weights->q_vel > 0.0f) ? (double)weights->q_vel : 0.0;
	Q[2] = (weights->q_int > 0.0f) ? (double)weights->q_int : 0.0;

	/* 无积分权重时求解二阶 PD-LQR，确保 (A, Q^(1/2)) 严格可检测 */
	dim = (weights->q_int > 0.0f) ? 3 : 2;
	err = solve_dare_siso(dim, &A, B, Q, (double)weights->r_iq, K);
	if (err != FOC_OK)
		return err;

	lqr->k_pos = FOC_FROM_FLOAT((float)K[0]);
	lqr->k_vel = FOC_FROM_FLOAT((float)K[1]);
	lqr->k_int = (dim == 3) ? FOC_FROM_FLOAT((float)K[2]) : FOC_ZERO;
	lqr->k_acc_ff = FOC_FROM_FLOAT(plant->inertia_j / plant->kt);
	return FOC_OK;
}

/**
 * foc_lqr_design_speed_dare() - 基于物理模型与二次型权重离线求解速度环 DARE 最优增益
 * @lqr: 速度 LQI 控制器实例指针
 * @plant: 机械轴物理参数指针（inertia_j > 0、kt > 0、damping_b >= 0）
 * @weights: 速度环 LQI 二次型权重指针（q_vel > 0、r_iq > 0）
 * @dt_s: 速度环离散采样周期（单位：s，需 > 0）
 *
 * Return: 成功返回 FOC_OK；参数无效返回 FOC_ERR_INVALID_ARG；未收敛返回 FOC_ERR_TIMEOUT
 */
foc_err_t foc_lqr_design_speed_dare(foc_lqr_speed_t *lqr, const foc_lqr_plant_t *plant,
				    const foc_lqr_speed_weights_t *weights, float dt_s)
{
	double a, b, dt, phi, psi1, psi2, psi3;
	lqr_mat3_t A;
	double B[LQR_MAX_DIM];
	double Q[LQR_MAX_DIM];
	double K[LQR_MAX_DIM] = {0.0, 0.0, 0.0};
	int dim;
	foc_err_t err;

	if (lqr == NULL || plant == NULL || weights == NULL || dt_s <= 0.0f)
		return FOC_ERR_INVALID_ARG;
	if (plant->inertia_j <= 0.0f || plant->kt <= 0.0f || plant->damping_b < 0.0f)
		return FOC_ERR_INVALID_ARG;
	if (weights->q_vel <= 0.0f || weights->r_iq <= 0.0f)
		return FOC_ERR_INVALID_ARG;

	dt = (double)dt_s;
	a = (double)plant->damping_b / (double)plant->inertia_j;
	b = (double)plant->kt / (double)plant->inertia_j;
	compute_zoh_kernels(a, dt, &phi, &psi1, &psi2, &psi3);

	memset(&A, 0, sizeof(A));
	A.m[0][0] = phi;
	A.m[1][0] = psi1;
	A.m[1][1] = 1.0;

	B[0] = b * psi1;
	B[1] = b * psi2;

	Q[0] = (double)weights->q_vel;
	Q[1] = (weights->q_int > 0.0f) ? (double)weights->q_int : 0.0;

	dim = (weights->q_int > 0.0f) ? 2 : 1;
	err = solve_dare_siso(dim, &A, B, Q, (double)weights->r_iq, K);
	if (err != FOC_OK)
		return err;

	lqr->k_vel = FOC_FROM_FLOAT((float)K[0]);
	lqr->k_int = (dim == 2) ? FOC_FROM_FLOAT((float)K[1]) : FOC_ZERO;
	return FOC_OK;
}

/**
 * foc_lqr_pos_step() - 执行单步三态位置 LQI 全状态反馈与前馈控制计算
 * @lqr: 位置 LQI 控制器实例指针
 * @pos_err: 有界位置误差（参考值减反馈值，单位：rad）
 * @vel_ref: 目标机械角速度参考值（单位：rad/s）
 * @vel_fbk: 实际机械角速度反馈值（单位：rad/s）
 * @acc_ref: 轨迹目标角加速度前馈参考（单位：rad/s^2）
 * @iq_ff: 附加前馈 q 轴电流（单位：A）
 * @dt: 中环控制采样周期（单位：s，需 > 0）
 *
 * Return: 经 [out_min, out_max] 限幅后的目标 q 轴电流指令 Iq_ref（单位：A）；参数无效时返回 0
 */
foc_real_t foc_lqr_pos_step(foc_lqr_pos_t *lqr, foc_real_t pos_err, foc_real_t vel_ref,
			    foc_real_t vel_fbk, foc_real_t acc_ref, foc_real_t iq_ff, foc_real_t dt)
{
	foc_real_t p_term, v_term, acc_term, i_next, unsat, sat;
	bool in_int_zone, pushing_high, pushing_low;

	if (lqr == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;

	p_term = foc_mul(lqr->k_pos, pos_err);
	/* 大位置阶跃时将位置项限制在 k_vel * speed_max 内，使趋近速度天然不超过 speed_max */
	if (lqr->speed_max > FOC_ZERO && lqr->k_vel > FOC_ZERO) {
		foc_real_t max_p = foc_mul(lqr->k_vel, lqr->speed_max);

		p_term = foc_clamp(p_term, -max_p, max_p);
	}

	v_term = foc_mul(lqr->k_vel, vel_ref - vel_fbk);
	acc_term = (lqr->k_acc_ff != FOC_ZERO) ? foc_mul(lqr->k_acc_ff, acc_ref) : FOC_ZERO;

	/* 积分分离：仅在进入目标捕获窗内才累积积分状态，消除大角度阶跃超调并保持稳态抗扰 */
	in_int_zone = (lqr->int_zone <= FOC_ZERO) || (foc_abs(pos_err) <= lqr->int_zone);
	i_next =
	    in_int_zone ? (lqr->int_iq + foc_mul(lqr->k_int, foc_mul(pos_err, dt))) : lqr->int_iq;

	unsat = p_term + v_term + i_next + acc_term + iq_ff;
	sat = foc_clamp(unsat, lqr->out_min, lqr->out_max);

	/* 条件抗积分饱和：饱和且误差继续同向推进时冻结积分状态 */
	pushing_high = (unsat > lqr->out_max) && (pos_err > FOC_ZERO);
	pushing_low = (unsat < lqr->out_min) && (pos_err < FOC_ZERO);
	if (in_int_zone && !pushing_high && !pushing_low)
		lqr->int_iq = foc_clamp(i_next, lqr->out_min, lqr->out_max);

	lqr->last_out = sat;
	return sat;
}

/**
 * foc_lqr_speed_step() - 执行单步二态速度 LQI 状态反馈控制计算（含条件抗积分饱和）
 * @lqr: 速度 LQI 控制器实例指针
 * @vel_ref: 目标机械角速度参考值（单位：rad/s）
 * @vel_fbk: 实际机械角速度反馈值（单位：rad/s）
 * @iq_ff: 附加前馈 q 轴电流（单位：A）
 * @dt: 中环控制采样周期（单位：s，需 > 0）
 *
 * Return: 经 [out_min, out_max] 限幅后的目标 q 轴电流指令 Iq_ref（单位：A）；参数无效时返回 0
 */
foc_real_t foc_lqr_speed_step(foc_lqr_speed_t *lqr, foc_real_t vel_ref, foc_real_t vel_fbk,
			      foc_real_t iq_ff, foc_real_t dt)
{
	foc_real_t err, v_term, i_next, unsat, sat;
	bool pushing_high, pushing_low;

	if (lqr == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;

	err = vel_ref - vel_fbk;
	v_term = foc_mul(lqr->k_vel, err);
	i_next = lqr->int_iq + foc_mul(lqr->k_int, foc_mul(err, dt));

	unsat = v_term + i_next + iq_ff;
	sat = foc_clamp(unsat, lqr->out_min, lqr->out_max);

	pushing_high = (unsat > lqr->out_max) && (err > FOC_ZERO);
	pushing_low = (unsat < lqr->out_min) && (err < FOC_ZERO);
	if (!pushing_high && !pushing_low)
		lqr->int_iq = foc_clamp(i_next, lqr->out_min, lqr->out_max);

	lqr->last_out = sat;
	return sat;
}
