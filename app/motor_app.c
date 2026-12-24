/*
 * motor_app.c - 顶层应用编排实现（装配双电角度源、四类自校准、掉电存储与 KPCD 协议）
 */

#include "app/motor_app.h"
#include <string.h>

/* ==================== 快/中环校准回调钩子 ==================== */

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
				app->params.adc_offset_a = app->cal_offset.offset_a;
				app->params.adc_offset_b = app->cal_offset.offset_b;
				app->params.adc_offset_c = app->cal_offset.offset_c;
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
				foc_ctrl_path_auto_tune_current(
				    &app->motor.ctrl, &app->motor.param,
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

static void app_calib_medium_hook(void *calib_ctx, foc_state_t state, const foc_telemetry_t *tel,
				  foc_pos_t *pos_override, bool *use_pos_override, foc_real_t dt)
{
	foc_app_t *app = (foc_app_t *)calib_ctx;

	if (app == NULL || tel == NULL || pos_override == NULL || use_pos_override == NULL)
		return;
	*use_pos_override = false;

	if (state != FOC_STATE_CALIB_ANTICOG)
		return;

	*use_pos_override = true;
	if (foc_calib_anticog_step(&app->cal_anticog, tel->i_dq.q, pos_override, dt)) {
		bool ok = (app->cal_anticog.stage == FOC_ACAL_DONE);

		if (ok) {
			foc_comp_anticog_set_table(
			    &app->motor.comp.anticog, app->cal_anticog.out_lut,
			    sizeof(app->cal_anticog.out_lut), app->cal_anticog.out_max_iq);
			app->motor.comp.anticog.enabled = true;
			app->proto.regmap.mem[KPCD_REG_ANTICOG_EN] = 1U;
			kpcd_wr_u16(&app->proto.regmap.mem[KPCD_REG_ANTICOG_CRC],
				    app->motor.comp.anticog.table_crc);
		} else {
			foc_fault_raise(&app->motor.fault, FOC_FAULT_CALIB_FAILED);
		}
		foc_fsm_notify_calib_result(&app->motor.fsm, ok);
	}
}

/* ==================== KPCD 默认系统回调衔接 ==================== */

static void app_on_kpcd_save_conf(void *ctx)
{
	(void)foc_app_save_params((foc_app_t *)ctx);
}

static void app_on_kpcd_encoder_cali(void *ctx)
{
	(void)foc_app_start_encoder_calib((foc_app_t *)ctx);
}

/* ==================== 初始化与任务调度入口 ==================== */

foc_err_t foc_app_init(foc_app_t *app, const foc_app_hw_t *hw)
{
	float fast_hz, med_hz;
	foc_controller_cfg_t ctrl_cfg;
	kpcd_hooks_t kpcd_hooks;
	uint8_t conf_from = 0U;
	foc_err_t err;

	if (app == NULL || hw == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(app, 0, sizeof(*app));
	foc_param_set_defaults(&app->params);

	app->nv_storage = hw->nv_storage;
	if (app->nv_storage.ops != NULL && app->nv_storage.ops->read != NULL) {
		foc_err_t lerr = foc_param_load(&app->nv_storage, &app->params);

		if (lerr == FOC_OK) {
			conf_from = 1U;
		} else {
			foc_param_set_defaults(&app->params);
			conf_from = (lerr == FOC_ERR_CRC) ? 0xFFU : 0U;
		}
	}

	app->elec_sensor_type = hw->elec_sensor_type;
	fast_hz = (hw->fast_loop_hz > 0.0f) ? hw->fast_loop_hz : 20000.0f;
	med_hz = (hw->medium_loop_hz > 0.0f) ? hw->medium_loop_hz : 1000.0f;
	app->fast_dt = FOC_FROM_FLOAT(1.0f / fast_hz);
	app->medium_dt = FOC_FROM_FLOAT(1.0f / med_hz);
	app->medium_us = (uint32_t)(1000000.0f / med_hz + 0.5f);
	if (app->medium_us == 0U)
		app->medium_us = 1U;

	foc_controller_default_cfg(&ctrl_cfg);
	ctrl_cfg.motor_param.pole_pairs = app->params.pole_pairs;
	ctrl_cfg.motor_param.rs = FOC_FROM_FLOAT(app->params.rs);
	ctrl_cfg.motor_param.ld = FOC_FROM_FLOAT(app->params.ld);
	ctrl_cfg.motor_param.lq = FOC_FROM_FLOAT(app->params.lq);
	ctrl_cfg.motor_param.flux_linkage = FOC_FROM_FLOAT(app->params.flux_linkage);
	ctrl_cfg.hal_pwm = hw->hal_pwm;
	ctrl_cfg.hal_adc = hw->hal_adc;
	ctrl_cfg.hal_time = hw->hal_time;

	/* 按配置选择磁编码器或线性霍尔作为 FOC 电角度源 */
	if (hw->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL) {
		foc_linear_hall_cfg_t lh_cfg;

		foc_linear_hall_default_cfg(&lh_cfg);
		lh_cfg.hal = hw->hal_encoder;
		lh_cfg.mode = hw->lhall_mode;
		lh_cfg.pole_pairs = app->params.pole_pairs;
		lh_cfg.direction = app->params.encoder_dir;
		lh_cfg.elec_offset = FOC_FROM_FLOAT(app->params.elec_offset);
		/* 默认启用 1.5 拍数字控制延迟超前补偿（与磁编一致） */
		lh_cfg.phase_lead_s = FOC_FROM_FLOAT(1.5f / fast_hz);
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
		/* 默认启用 1.5 拍数字控制延迟超前补偿（0.5 拍采样 + 1.0 拍 PWM 影子寄存器更新） */
		enc_cfg.phase_lead_s = FOC_FROM_FLOAT(1.5f / fast_hz);
		err = foc_encoder_init(&app->encoder, &enc_cfg);
		if (err != FOC_OK)
			return err;
		ctrl_cfg.sensor = foc_encoder_as_sensor(&app->encoder);
	}

	err = foc_controller_init(&app->motor, &ctrl_cfg);
	if (err != FOC_OK)
		return err;

	/* 将掉电参数表中的环路增益、补偿参数与 ADC 零偏还原到控制器及 ADC 驱动 */
	if (app->params.curr_bw_hz > 0.0f) {
		foc_ctrl_path_auto_tune_current(&app->motor.ctrl, &app->motor.param,
						FOC_FROM_FLOAT(app->params.curr_bw_hz));
	}
	if (conf_from == 1U) {
		if (app->params.ctrl_path_id == (uint8_t)FOC_CTRL_PATH) {
			foc_ctrl_path_set_speed_gains(&app->motor.ctrl,
						      FOC_FROM_FLOAT(app->params.speed_kp),
						      FOC_FROM_FLOAT(app->params.speed_ki));
			foc_ctrl_path_set_pos_gains(&app->motor.ctrl,
						    FOC_FROM_FLOAT(app->params.pos_kp),
						    FOC_FROM_FLOAT(app->params.pos_ki));
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
			app->motor.ctrl.pos_lqr.k_vel = FOC_FROM_FLOAT(app->params.lqr_pos_k_vel);
			app->motor.ctrl.pos_lqr.k_acc_ff =
			    FOC_FROM_FLOAT(app->params.lqr_pos_k_acc_ff);
			app->motor.ctrl.pos_lqr.int_zone =
			    FOC_FROM_FLOAT(app->params.lqr_pos_int_zone);
#endif
		}
#if FOC_ENABLE_COMP
		if (app->params.fric_i_static > 0.0f || app->params.fric_i_coulomb > 0.0f ||
		    app->params.fric_k_viscous > 0.0f) {
			foc_comp_set_friction(&app->motor.comp, true,
					      FOC_FROM_FLOAT(app->params.fric_i_static),
					      FOC_FROM_FLOAT(app->params.fric_i_coulomb),
					      FOC_FROM_FLOAT(app->params.fric_k_viscous),
					      app->motor.comp.friction.speed_th);
		}
#endif
		if (app->motor.hal_adc.ops != NULL &&
		    app->motor.hal_adc.ops->set_current_offsets != NULL) {
			app->motor.hal_adc.ops->set_current_offsets(
			    app->motor.hal_adc.ctx, app->params.adc_offset_a,
			    app->params.adc_offset_b, app->params.adc_offset_c);
		}
	}
	if (conf_from != 1U || app->params.ctrl_path_id != (uint8_t)FOC_CTRL_PATH) {
		/* 未加载到同路径有效配置时，保留当前控制路径自身的最优默认增益并回填参数镜像 */
		foc_real_t skp = FOC_ZERO, ski = FOC_ZERO, pkp = FOC_ZERO, pki = FOC_ZERO;

		foc_ctrl_path_get_speed_gains(&app->motor.ctrl, &skp, &ski);
		foc_ctrl_path_get_pos_gains(&app->motor.ctrl, &pkp, &pki);
		app->params.ctrl_path_id = (uint8_t)FOC_CTRL_PATH;
		app->params.speed_kp = FOC_TO_FLOAT(skp);
		app->params.speed_ki = FOC_TO_FLOAT(ski);
		app->params.pos_kp = FOC_TO_FLOAT(pkp);
		app->params.pos_ki = FOC_TO_FLOAT(pki);
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		app->params.lqr_pos_k_vel = FOC_TO_FLOAT(app->motor.ctrl.pos_lqr.k_vel);
		app->params.lqr_pos_k_acc_ff = FOC_TO_FLOAT(app->motor.ctrl.pos_lqr.k_acc_ff);
		app->params.lqr_pos_int_zone = FOC_TO_FLOAT(app->motor.ctrl.pos_lqr.int_zone);
#endif
	}

	foc_controller_set_calib_hook(&app->motor, app_calib_fast_hook, app);
	foc_controller_set_calib_medium_hook(&app->motor, app_calib_medium_hook, app);

	/* 装配 KPCD Rev4.4 协议并默认绑定保存/校准回调与传感器句柄 */
	foc_protocol_init(&app->proto, hw->comm, &app->motor);
	kpcd_regmap_sync_config_from_motor(&app->proto.regmap);
	app->proto.regmap.mem[KPCD_REG_CONF_FROM] = conf_from;
	if (hw->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL)
		foc_protocol_set_linear_hall(&app->proto, &app->linear_hall);
	else
		foc_protocol_set_encoder(&app->proto, &app->encoder);

	memset(&kpcd_hooks, 0, sizeof(kpcd_hooks));
	kpcd_hooks.ctx = app;
	kpcd_hooks.on_save_conf = app_on_kpcd_save_conf;
	kpcd_hooks.on_encoder_cali = app_on_kpcd_encoder_cali;
	foc_protocol_set_hooks(&app->proto, &kpcd_hooks);

#if FOC_ENABLE_SCOPE
	foc_scope_init(&app->scope, hw->comm, 20U);
#endif
	return FOC_OK;
}

foc_err_t foc_app_save_params(foc_app_t *app)
{
	foc_real_t skp = FOC_ZERO, ski = FOC_ZERO, pkp = FOC_ZERO, pki = FOC_ZERO;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	app->params.ctrl_path_id = (uint8_t)FOC_CTRL_PATH;
	app->params.pole_pairs = app->motor.param.pole_pairs;
	app->params.rs = FOC_TO_FLOAT(app->motor.param.rs);
	app->params.ld = FOC_TO_FLOAT(app->motor.param.ld);
	app->params.lq = FOC_TO_FLOAT(app->motor.param.lq);
	app->params.flux_linkage = FOC_TO_FLOAT(app->motor.param.flux_linkage);
	if (app->elec_sensor_type == FOC_ELEC_SENSOR_LINEAR_HALL) {
		app->params.encoder_dir = app->linear_hall.cfg.direction;
		app->params.elec_offset = FOC_TO_FLOAT(app->linear_hall.cfg.elec_offset);
	} else {
		app->params.encoder_dir = app->encoder.cfg.direction;
		app->params.elec_offset = FOC_TO_FLOAT(app->encoder.cfg.elec_offset);
	}
	foc_ctrl_path_get_speed_gains(&app->motor.ctrl, &skp, &ski);
	foc_ctrl_path_get_pos_gains(&app->motor.ctrl, &pkp, &pki);
	app->params.speed_kp = FOC_TO_FLOAT(skp);
	app->params.speed_ki = FOC_TO_FLOAT(ski);
	app->params.pos_kp = FOC_TO_FLOAT(pkp);
	app->params.pos_ki = FOC_TO_FLOAT(pki);
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
	app->params.lqr_pos_k_vel = FOC_TO_FLOAT(app->motor.ctrl.pos_lqr.k_vel);
	app->params.lqr_pos_k_acc_ff = FOC_TO_FLOAT(app->motor.ctrl.pos_lqr.k_acc_ff);
	app->params.lqr_pos_int_zone = FOC_TO_FLOAT(app->motor.ctrl.pos_lqr.int_zone);
#endif
#if FOC_ENABLE_COMP
	app->params.fric_i_static = FOC_TO_FLOAT(app->motor.comp.friction.i_static);
	app->params.fric_i_coulomb = FOC_TO_FLOAT(app->motor.comp.friction.i_coulomb);
	app->params.fric_k_viscous = FOC_TO_FLOAT(app->motor.comp.friction.k_viscous);
#endif
	return foc_param_save(&app->nv_storage, &app->params);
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

foc_err_t foc_app_start_anticog_calib(foc_app_t *app)
{
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_anticog_start(&app->cal_anticog, NULL);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_ANTICOG);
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
	if (app == NULL)
		return;
	foc_controller_medium_tick(&app->motor, app->medium_dt);

	/* 纯整数微秒累加，零浮点指令且兼容 500 Hz / 1 kHz / 2 kHz / 4 kHz 中环 */
	app->proto_ms_acc_us += app->medium_us;
	if (app->proto_ms_acc_us >= 1000U) {
		uint32_t ms = app->proto_ms_acc_us / 1000U;

		app->proto_ms_acc_us -= ms * 1000U;
		foc_protocol_tick_ms(&app->proto, ms);
	}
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
