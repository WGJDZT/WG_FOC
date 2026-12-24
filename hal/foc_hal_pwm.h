/*
 * foc_hal_pwm.h - 三相互补 PWM 硬件抽象接口
 */

#ifndef WG_FOC_HAL_PWM_H
#define WG_FOC_HAL_PWM_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_err_t (*init)(void *ctx);
	void (*enable_output)(void *ctx, bool enable);
	void (*set_duty)(void *ctx, const foc_pwm_duty_t *duty);
	void (*set_brake)(void *ctx);
	float (*get_pwm_freq)(const void *ctx);
} foc_hal_pwm_ops_t;

typedef struct {
	void *ctx;
	const foc_hal_pwm_ops_t *ops;
} foc_hal_pwm_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HAL_PWM_H */
