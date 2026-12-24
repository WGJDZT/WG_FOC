/*
 * foc_app.h - 顶层应用编排入口，整合控制器、磁编/线性霍尔电角度源、校准与 KPCD 协议
 */

#ifndef WG_FOC_APP_H
#define WG_FOC_APP_H

#include "foc_calib_encoder.h"
#include "foc_calib_motor.h"
#include "foc_calib_offset.h"
#include "foc_controller.h"
#include "foc_encoder.h"
#include "foc_linear_hall.h"
#include "foc_param_store.h"
#include "foc_protocol.h"
#include "foc_scope.h"

#ifdef __cplusplus
extern "C" {
#endif

/* FOC 电角度传感器类型选择 */
typedef enum {
	FOC_ELEC_SENSOR_ENCODER = 0,	/* 磁编码器 / 正交编码器 */
	FOC_ELEC_SENSOR_LINEAR_HALL = 1 /* 线性霍尔（三路 120 度或两路 90 度） */
} foc_elec_sensor_type_t;

typedef struct {
	foc_motor_t motor;
	foc_elec_sensor_type_t elec_sensor_type;
	foc_encoder_t encoder;
	foc_linear_hall_t linear_hall;
	foc_calib_offset_t cal_offset;
	foc_calib_motor_t cal_motor;
	foc_calib_encoder_t cal_encoder;
	foc_protocol_t proto;
	foc_scope_t scope;
	foc_nv_params_t params;
	foc_real_t fast_dt;
	foc_real_t medium_dt;
} foc_app_t;

typedef struct {
	foc_hal_pwm_t hal_pwm;
	foc_hal_adc_t hal_adc;
	foc_hal_encoder_t hal_encoder;
	foc_comm_if_t comm;
	foc_elec_sensor_type_t elec_sensor_type; /* 电角度来源：磁编或线性霍尔 */
	foc_lhall_mode_t lhall_mode; /* 线性霍尔布局：3 路 120 度 / 2 路 90 度 */
	float fast_loop_hz;	     /* 快环频率 (Hz)，默认 20000 */
	float medium_loop_hz;	     /* 中环频率 (Hz)，默认 1000 */
} foc_app_hw_t;

foc_err_t foc_app_init(foc_app_t *app, const foc_app_hw_t *hw);

/* 触发三类自校准流程 */
foc_err_t foc_app_start_offset_calib(foc_app_t *app);
foc_err_t foc_app_start_encoder_calib(foc_app_t *app);
foc_err_t foc_app_start_motor_calib(foc_app_t *app);

/* 快环中断入口（挂载至 ADC 注入/PWM 中断，如 20 kHz） */
void foc_app_fast_isr(foc_app_t *app);

/* 中环定时入口（挂载至 1 kHz ~ 4 kHz 定时器中断） */
void foc_app_medium_isr(foc_app_t *app);

/* 慢环主循环入口（在 main while(1) 中调用） */
void foc_app_slow_loop(foc_app_t *app);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_APP_H */
