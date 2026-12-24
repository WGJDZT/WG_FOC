/*
 * foc_hal_encoder.h - 磁编码器 / 正交编码器与霍尔外设硬件抽象接口
 */

#ifndef WG_FOC_HAL_ENCODER_H
#define WG_FOC_HAL_ENCODER_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_err_t (*init)(void *ctx);
	/* 读取编码器原始计数值，范围 [0, cpr - 1] */
	foc_err_t (*read_raw_count)(void *ctx, uint32_t *raw_count, bool *valid);
	/* 获取单圈机械分辨率（如 14 位磁编为 16384） */
	uint32_t (*get_cpr)(const void *ctx);
	/* 读取 3 位霍尔电平状态（bit0=H1, bit1=H2, bit2=H3） */
	uint8_t (*read_hall_state)(void *ctx);
} foc_hal_encoder_ops_t;

typedef struct {
	void *ctx;
	const foc_hal_encoder_ops_t *ops;
} foc_hal_encoder_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HAL_ENCODER_H */
