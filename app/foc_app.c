/*
 * foc_app.c - 顶层应用编排实现（兼容磁编码器与线性霍尔两种电角度来源）
 */

#include "foc_app.h"
#include <string.h>

static void app_calib_fast_hook(void *calib_ctx, foc_state_t state, const foc_telemetry_t *tel,
				foc_ab_t *u_ab_override, bool *use_override, foc_real_t dt)
{
	foc_app_t *app = (foc_app_t *)calib_ctx;

	if (app == NULL || tel == NULL || u_ab_override == NULL || use_override == NULL)
		return;

	*use_override = false;

	if (state == FOC_STATE_CALIB_OFFSET) {
		if (foc_calib_offset_step(&app->cal_offset, &app->motor.hal_adc)) {
			if (app->cal_offset.passed) {
				app->params.adc_offset_a = FOC_TO_FLOAT(app->cal_offset.offset_a);
				app->params.adc_offset_b = FOC_TO_FLOAT(app->cal_offset.offset_b);
				app->params.adc_offset_c = FOC_TO_FLOAT(app->cal_offset.offset_c);
			} else {
				foc_fault_raise(&app->motor.fault, FOC_FAULT_ADC_OFFSET);
			}
			foc_fsm_notify_calib_result(&app->motor.fsm, app->cal_offset.passed);
		}
	} else if (state == FOC_STATE_CALIB_MOTOR) {
		*use_override = true;
		if (foc_calib_motor_step(&app->cal_motor, &tel->i_ab, u_ab_override, dt)) {
			bool ok = (app->cal_motor.stage == FOC_MCAL_DONE);

			if (ok) {
				app->motor.param.rs = app->cal_motor.rs_est;
				app->motor.param.ld = app->cal_motor.ls_est;
				app->motor.param.lq = app->cal_motor.ls_est;
				app->params.rs = FOC_TO_FLOAT(app->cal_motor.rs_est);
				app->params.ld = FOC_TO_FLOAT(app->cal_motor.ls_est);
				app->params.lq = FOC_TO_FLOAT(app->cal_motor.ls_est);
				foc_current_loop_auto_tune(&app->motor.current_loop,
							   &app->motor.param,
							   FOC_FROM_FLOAT(app->params.curr_bw_hz));
			} else {
				foc_fault_raise(&app->motor.fault, FOC_FAULT_CALIB_FAILED);
			}
			foc_fsm_notify_calib_result(&app->motor.fsm, ok);
		}
	} else if (state == FOC_STATE_CALIB_ENCODER) {
		foc_real_t raw_ang = (app->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL)
					 ? app->linear_hall.hall_angle
					 : tel->mech_angle;

		*use_override = true;
		if (foc_calib_encoder_step(&app->cal_encoder, raw_ang, u_ab_override, dt)) {
			bool ok = (app->cal_encoder.stage == FOC_ECAL_DONE);

			if (ok) {
				if (app->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL) {
					foc_linear_hall_set_calibration(
					    &app->linear_hall, app->cal_encoder.detected_dir,
					    app->cal_encoder.detected_elec_offset);
				} else {
					foc_encoder_set_calibration(
					    &app->encoder, app->cal_encoder.detected_dir,
					    app->cal_encoder.detected_elec_offset);
				}
				app->params.encoder_dir = app->cal_encoder.detected_dir;
				app->params.elec_offset =
				    FOC_TO_FLOAT(app->cal_encoder.detected_elec_offset);
			} else {
				foc_fault_raise(&app->motor.fault, FOC_FAULT_CALIB_FAILED);
			}
			foc_fsm_notify_calib_result(&app->motor.fsm, ok);
		}
	}
}

foc_err_t foc_app_init(foc_app_t *app, const foc_app_hw_t *hw)
{
	float fast_hz, med_hz;
	foc_controller_cfg_t ctrl_cfg;
	foc_err_t err;

	if (app == NULL || hw == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(app, 0, sizeof(*app));
	foc_param_set_defaults(&app->params);

	app->elec_sensor_type = hw->elec_sensor_type;
	fast_hz = (hw->fast_loop_hz > 0.0f) ? hw->fast_loop_hz : 20000.0f;
	med_hz = (hw->medium_loop_hz > 0.0f) ? hw->medium_loop_hz : 1000.0f;
	app->fast_dt = FOC_FROM_FLOAT(1.0f / fast_hz);
	app->medium_dt = FOC_FROM_FLOAT(1.0f / med_hz);

	foc_controller_default_cfg(&ctrl_cfg);
	ctrl_cfg.motor_param.pole_pairs = app->params.pole_pairs;
	ctrl_cfg.motor_param.rs = FOC_FROM_FLOAT(app->params.rs);
	ctrl_cfg.motor_param.ld = FOC_FROM_FLOAT(app->params.ld);
	ctrl_cfg.motor_param.lq = FOC_FROM_FLOAT(app->params.lq);
	ctrl_cfg.motor_param.flux_linkage = FOC_FROM_FLOAT(app->params.flux_linkage);
	ctrl_cfg.hal_pwm = hw->hal_pwm;
	ctrl_cfg.hal_adc = hw->hal_adc;

	/* 按配置选择磁编码器或线性霍尔作为 FOC 电角度源 */
	if (hw->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL) {
		foc_linear_hall_cfg_t lh_cfg;

		foc_linear_hall_default_cfg(&lh_cfg);
		lh_cfg.hal = hw->hal_encoder;
		lh_cfg.mode = hw->lhall_mode;
		lh_cfg.pole_pairs = app->params.pole_pairs;
		lh_cfg.direction = app->params.encoder_dir;
		lh_cfg.elec_offset = FOC_FROM_FLOAT(app->params.elec_offset);
		err = foc_linear_hall_init(&app->linear_hall, &lh_cfg);
		if (err != FOC_OK)
			return err;
		ctrl_cfg.sensor = foc_linear_hall_as_sensor(&app->linear_hall);
	} else {
		foc_encoder_cfg_t enc_cfg;

		foc_encoder_default_cfg(&enc_cfg);
		enc_cfg.hal = hw->hal_encoder;
		enc_cfg.pole_pairs = app->params.pole_pairs;
		enc_cfg.direction = app->params.encoder_dir;
		enc_cfg.elec_offset = FOC_FROM_FLOAT(app->params.elec_offset);
		err = foc_encoder_init(&app->encoder, &enc_cfg);
		if (err != FOC_OK)
			return err;
		ctrl_cfg.sensor = foc_encoder_as_sensor(&app->encoder);
	}

	err = foc_controller_init(&app->motor, &ctrl_cfg);
	if (err != FOC_OK)
		return err;
	foc_controller_set_calib_hook(&app->motor, app_calib_fast_hook, app);

	foc_protocol_init(&app->proto, hw->comm, &app->motor);
	if (hw->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL)
		foc_protocol_set_linear_hall(&app->proto, &app->linear_hall);
#if FOC_ENABLE_SCOPE
	foc_scope_init(&app->scope, hw->comm, 20U);
#endif
	return FOC_OK;
}

foc_err_t foc_app_start_offset_calib(foc_app_t *app)
{
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_offset_start(&app->cal_offset, NULL);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_OFFSET);
}

foc_err_t foc_app_start_encoder_calib(foc_app_t *app)
{
	foc_calib_encoder_cfg_t cfg;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_encoder_default_cfg(&cfg);
	/* 线性霍尔直接输出电周期磁角度，校准时等效极对数为 1 */
	cfg.pole_pairs = (app->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL)
			     ? 1U
			     : app->motor.param.pole_pairs;
	foc_calib_encoder_start(&app->cal_encoder, &cfg);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_ENCODER);
}

foc_err_t foc_app_start_motor_calib(foc_app_t *app)
{
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_motor_start(&app->cal_motor, NULL);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_MOTOR);
}

void foc_app_fast_isr(foc_app_t *app)
{
	if (app == NULL)
		return;
	foc_controller_fast_tick(&app->motor, app->fast_dt);

#if FOC_ENABLE_SCOPE
	{
		foc_real_t ch[4] = {app->motor.tel.i_dq.d, app->motor.tel.i_dq.q,
				    app->motor.tel.elec_angle, app->motor.tel.mech_speed};

		foc_scope_capture(&app->scope, ch, 4U);
	}
#endif
}

void foc_app_medium_isr(foc_app_t *app)
{
	uint32_t elapsed_ms;

	if (app == NULL)
		return;
	foc_controller_medium_tick(&app->motor, app->medium_dt);
	elapsed_ms = (uint32_t)(FOC_TO_FLOAT(app->medium_dt) * 1000.0f + 0.5f);
	if (elapsed_ms == 0U)
		elapsed_ms = 1U;
	foc_protocol_tick_ms(&app->proto, elapsed_ms);
}

void foc_app_slow_loop(foc_app_t *app)
{
	if (app == NULL)
		return;
	foc_protocol_poll(&app->proto);
#if FOC_ENABLE_SCOPE
	foc_scope_flush(&app->scope);
#endif
}
