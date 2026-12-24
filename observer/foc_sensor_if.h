/*
 * foc_sensor_if.h - 转子位置传感器与无感观测器统一抽象接口
 */

#ifndef WG_FOC_SENSOR_IF_H
#define WG_FOC_SENSOR_IF_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 快环传递给观测器/传感器的观测量 */
typedef struct {
	foc_ab_t u_ab;	  /* 上一周期施加的 alpha/beta 轴电压 (V) */
	foc_ab_t i_ab;	  /* 当前采样的 alpha/beta 轴电流 (A) */
	foc_real_t v_bus; /* 直流母线电压 (V) */
} foc_obs_input_t;

typedef struct {
	foc_err_t (*init)(void *ctx);
	void (*reset)(void *ctx, foc_real_t init_elec_angle);
	void (*update_fast)(void *ctx, const foc_obs_input_t *in, foc_real_t dt);
	void (*update_medium)(void *ctx, foc_real_t dt);
	foc_real_t (*get_elec_angle)(const void *ctx);
	foc_real_t (*get_elec_speed)(const void *ctx);
	foc_real_t (*get_mech_angle)(const void *ctx);
	int32_t (*get_mech_turns)(const void *ctx);
	bool (*is_valid)(const void *ctx);
} foc_sensor_ops_t;

typedef struct {
	void *ctx;
	const foc_sensor_ops_t *ops;
} foc_sensor_if_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SENSOR_IF_H */
