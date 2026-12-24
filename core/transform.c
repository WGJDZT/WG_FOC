/*
 * transform.c - 等幅值 Clarke、Park 与反变换实现（兼容浮点与定点）
 */

#include "core/transform.h"

/**
 * foc_clarke_3ph() - 执行三相至两相静止坐标系的等幅值 Clarke 变换
 * @i_abc: 输入三相电流指针 (A)
 * @i_ab: 输出两相静止 alpha/beta 电流指针 (A)
 */
void foc_clarke_3ph(const foc_abc_t *i_abc, foc_ab_t *i_ab)
{
	if (i_abc == NULL || i_ab == NULL)
		return;
	i_ab->alpha = foc_mul(FOC_TWO_BY_3, i_abc->a - foc_mul(FOC_HALF, i_abc->b + i_abc->c));
	i_ab->beta = foc_mul(FOC_INV_SQRT3, i_abc->b - i_abc->c);
}

/**
 * foc_clarke_2ph() - 基于 ia+ib+ic=0 假设执行双相采集等幅值 Clarke 变换
 * @ia: A 相电流采样值 (A)
 * @ib: B 相电流采样值 (A)
 * @i_ab: 输出两相静止 alpha/beta 电流指针 (A)
 */
void foc_clarke_2ph(foc_real_t ia, foc_real_t ib, foc_ab_t *i_ab)
{
	if (i_ab == NULL)
		return;
	i_ab->alpha = ia;
	i_ab->beta = foc_mul(FOC_INV_SQRT3, ia + ib + ib);
}

/**
 * foc_inv_clarke() - 执行两相静止坐标系至三相坐标系的等幅值反 Clarke 变换
 * @u_ab: 输入两相静止 alpha/beta 电压指针 (V)
 * @u_abc: 输出三相相电压指针 (V)
 */
void foc_inv_clarke(const foc_ab_t *u_ab, foc_abc_t *u_abc)
{
	foc_real_t half_alpha;
	foc_real_t k_beta;

	if (u_ab == NULL || u_abc == NULL)
		return;
	half_alpha = foc_mul(FOC_HALF, u_ab->alpha);
	k_beta = foc_mul(FOC_SQRT3_BY_2, u_ab->beta);
	u_abc->a = u_ab->alpha;
	u_abc->b = -half_alpha + k_beta;
	u_abc->c = -half_alpha - k_beta;
}

/**
 * foc_park() - 执行两相静止坐标系至两相旋转坐标系的 Park 变换
 * @ab: 输入静止 alpha/beta 矢量指针
 * @sin_t: 当前电角度正弦值 sin(theta)，范围 [-1, 1]
 * @cos_t: 当前电角度余弦值 cos(theta)，范围 [-1, 1]
 * @dq: 输出旋转 d/q 矢量指针
 */
void foc_park(const foc_ab_t *ab, foc_real_t sin_t, foc_real_t cos_t, foc_dq_t *dq)
{
	if (ab == NULL || dq == NULL)
		return;
	dq->d = foc_mul(ab->alpha, cos_t) + foc_mul(ab->beta, sin_t);
	dq->q = -foc_mul(ab->alpha, sin_t) + foc_mul(ab->beta, cos_t);
}

/**
 * foc_inv_park() - 执行两相旋转坐标系至两相静止坐标系的反 Park 变换
 * @dq: 输入旋转 d/q 矢量指针
 * @sin_t: 当前电角度正弦值 sin(theta)，范围 [-1, 1]
 * @cos_t: 当前电角度余弦值 cos(theta)，范围 [-1, 1]
 * @ab: 输出静止 alpha/beta 矢量指针
 */
void foc_inv_park(const foc_dq_t *dq, foc_real_t sin_t, foc_real_t cos_t, foc_ab_t *ab)
{
	if (dq == NULL || ab == NULL)
		return;
	ab->alpha = foc_mul(dq->d, cos_t) - foc_mul(dq->q, sin_t);
	ab->beta = foc_mul(dq->d, sin_t) + foc_mul(dq->q, cos_t);
}
