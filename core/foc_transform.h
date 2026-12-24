/*
 * foc_transform.h - 等幅值 Clarke、Park 与反变换接口
 */

#ifndef WG_FOC_TRANSFORM_H
#define WG_FOC_TRANSFORM_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 三相完整 Clarke 变换 */
void foc_clarke_3ph(const foc_abc_t *i_abc, foc_ab_t *i_ab);

/* 两相平衡 Clarke 变换（假设 ia + ib + ic = 0） */
void foc_clarke_2ph(foc_real_t ia, foc_real_t ib, foc_ab_t *i_ab);

/* 反 Clarke 变换 (alpha/beta -> a/b/c) */
void foc_inv_clarke(const foc_ab_t *u_ab, foc_abc_t *u_abc);

/* Park 变换：静止坐标系 (alpha, beta) -> 旋转坐标系 (d, q) */
void foc_park(const foc_ab_t *ab, foc_real_t sin_t, foc_real_t cos_t, foc_dq_t *dq);

/* 反 Park 变换：旋转坐标系 (d, q) -> 静止坐标系 (alpha, beta) */
void foc_inv_park(const foc_dq_t *dq, foc_real_t sin_t, foc_real_t cos_t, foc_ab_t *ab);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_TRANSFORM_H */
