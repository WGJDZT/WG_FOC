/*
 * foc_hal_time.h - 微秒级时间戳、延时与中断临界区硬件抽象接口
 */

#ifndef WG_FOC_HAL_TIME_H
#define WG_FOC_HAL_TIME_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	uint32_t (*get_us)(void *ctx);
	void (*delay_us)(void *ctx, uint32_t us);
	uint32_t (*enter_critical)(void *ctx);
	void (*exit_critical)(void *ctx, uint32_t primask);
} foc_hal_time_ops_t;

typedef struct {
	void *ctx;
	const foc_hal_time_ops_t *ops;
} foc_hal_time_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HAL_TIME_H */
