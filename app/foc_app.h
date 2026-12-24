/*
 * foc_app.h - 顶层应用编排入口，整合控制器、编码器、校准、KPCD 协议与波形上报
 */

#ifndef WG_FOC_APP_H
#define WG_FOC_APP_H

#include "foc_calib_encoder.h"
#include "foc_calib_motor.h"
#include "foc_calib_offset.h"
#include "foc_controller.h"
#include "foc_encoder.h"
#include "foc_param_store.h"
#include "foc_protocol.h"
#include "foc_scope.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_motor_t motor;
	foc_encoder_t encoder;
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
	float fast_loop_hz;   /* 快环频率 (Hz)，默认 20000 */
	float medium_loop_hz; /* 中环频率 (Hz)，默认 1000 */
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
