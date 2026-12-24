/*
 * hal_encoder.h - 磁编码器 / 正交编码器与霍尔外设硬件抽象接口
 */

#ifndef WG_FOC_HAL_ENCODER_H
#define WG_FOC_HAL_ENCODER_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_err_t (*init)(void *ctx);
	/* 读取编码器原始计数值，范围 [0, cpr - 1] */
	foc_err_t (*read_raw_count)(void *ctx, uint32_t *raw_count, bool *valid);
	/* 获取单圈机械分辨率（如 14 位磁编为 16384） */
	uint32_t (*get_cpr)(const void *ctx);
	/* 读取 3 位开关霍尔电平状态（bit0=H1, bit1=H2, bit2=H3） */
	uint8_t (*read_hall_state)(void *ctx);
	/* 可选：读取硬件定时器捕获的最近一次霍尔换相边沿间隔 (us)，返回 0 时自动回退到 dt 累加 */
	uint32_t (*read_hall_period_us)(void *ctx);
	/* 读取三路线性霍尔 ADC 原始计数值（两路 90 度方案时 hc 可填 0） */
	foc_err_t (*read_linear_hall)(void *ctx, uint16_t *ha, uint16_t *hb, uint16_t *hc);
} foc_hal_encoder_ops_t;

typedef struct {
	void *ctx;
	const foc_hal_encoder_ops_t *ops;
} foc_hal_encoder_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HAL_ENCODER_H */
