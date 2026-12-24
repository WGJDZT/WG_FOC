/*
 * foc_transform.c - 等幅值 Clarke、Park 与反变换实现（兼容浮点与定点）
 */

#include "foc_transform.h"

void foc_clarke_3ph(const foc_abc_t *i_abc, foc_ab_t *i_ab)
{
	if (i_abc == NULL || i_ab == NULL)
		return;
	i_ab->alpha = foc_mul(FOC_TWO_BY_3, i_abc->a - foc_mul(FOC_HALF, i_abc->b + i_abc->c));
	i_ab->beta = foc_mul(FOC_INV_SQRT3, i_abc->b - i_abc->c);
}

void foc_clarke_2ph(foc_real_t ia, foc_real_t ib, foc_ab_t *i_ab)
{
	if (i_ab == NULL)
		return;
	i_ab->alpha = ia;
	i_ab->beta = foc_mul(FOC_INV_SQRT3, ia + ib + ib);
}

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

void foc_park(const foc_ab_t *ab, foc_real_t sin_t, foc_real_t cos_t, foc_dq_t *dq)
{
	if (ab == NULL || dq == NULL)
		return;
	dq->d = foc_mul(ab->alpha, cos_t) + foc_mul(ab->beta, sin_t);
	dq->q = -foc_mul(ab->alpha, sin_t) + foc_mul(ab->beta, cos_t);
}

void foc_inv_park(const foc_dq_t *dq, foc_real_t sin_t, foc_real_t cos_t, foc_ab_t *ab)
{
	if (dq == NULL || ab == NULL)
		return;
	ab->alpha = foc_mul(dq->d, cos_t) - foc_mul(dq->q, sin_t);
	ab->beta = foc_mul(dq->d, sin_t) + foc_mul(dq->q, cos_t);
}
