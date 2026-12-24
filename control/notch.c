/*
 * notch.c - 机械谐振抑制二阶陷波滤波器实现（双精度离线设计 + 运行期零浮点 DF-II 转置递推）
 */

#include "control/notch.h"
#include <math.h>
#include <string.h>

#define NOTCH_TWO_PI (6.28318530717958647692)

void foc_notch_init(foc_notch_t *n)
{
	if (n == NULL)
		return;
	memset(n, 0, sizeof(*n));
	n->b0 = FOC_ONE;
}

foc_err_t foc_notch_config(foc_notch_t *n, bool enable, float center_hz, float q_factor,
			   float sample_hz)
{
	double w0, sn, cs, alpha, inv_a0;
	double b0, b1, b2, a1, a2;

	if (n == NULL)
		return FOC_ERR_INVALID_ARG;
	if (!enable) {
		foc_notch_init(n);
		return FOC_OK;
	}
	if (sample_hz <= 0.0f || center_hz <= 0.0f || center_hz >= 0.45f * sample_hz ||
	    q_factor <= 0.1f)
		return FOC_ERR_INVALID_ARG;

	/* 标准双线性变换二阶陷波器：H(z) = (1 - 2*cos(w0)*z^-1 + z^-2) / ((1+a) - 2*cos(w0)*z^-1 +
	 * (1-a)*z^-2) */
	w0 = NOTCH_TWO_PI * (double)center_hz / (double)sample_hz;
	sn = sin(w0);
	cs = cos(w0);
	alpha = sn / (2.0 * (double)q_factor);
	inv_a0 = 1.0 / (1.0 + alpha);

	b0 = inv_a0;
	b1 = (-2.0 * cs) * inv_a0;
	b2 = inv_a0;
	a1 = b1;
	a2 = (1.0 - alpha) * inv_a0;

	n->b0 = FOC_FROM_FLOAT((float)b0);
	n->b1 = FOC_FROM_FLOAT((float)b1);
	n->b2 = FOC_FROM_FLOAT((float)b2);
	n->a1 = FOC_FROM_FLOAT((float)a1);
	n->a2 = FOC_FROM_FLOAT((float)a2);
	n->z1 = FOC_ZERO;
	n->z2 = FOC_ZERO;
	n->enabled = true;
	return FOC_OK;
}

void foc_notch_reset(foc_notch_t *n, foc_real_t init_val)
{
	if (n == NULL)
		return;
	if (!n->enabled) {
		n->z1 = FOC_ZERO;
		n->z2 = FOC_ZERO;
		return;
	}
	/* 按稳态直流增益为 1 反推转置直接 II 型平衡初值，消除复位瞬间阶跃 */
	n->z2 = foc_mul(n->b2 - n->a2, init_val);
	n->z1 = foc_mul(n->b1 - n->a1, init_val) + n->z2;
}

foc_real_t foc_notch_step(foc_notch_t *n, foc_real_t x)
{
	foc_real_t y;

	if (n == NULL || !n->enabled)
		return x;

	y = foc_mul(n->b0, x) + n->z1;
	n->z1 = foc_mul(n->b1, x) - foc_mul(n->a1, y) + n->z2;
	n->z2 = foc_mul(n->b2, x) - foc_mul(n->a2, y);
	return y;
}
