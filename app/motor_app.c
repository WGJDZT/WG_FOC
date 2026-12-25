/*
 * motor_app.c - 顶层应用编排实现（装配双电角度源、四类自校准、掉电存储与 KPCD 协议）
 */

#include "app/motor_app.h"
#include <string.h>

/* ==================== 快/中环校准回调钩子 ==================== */

/**
 * app_calib_fast_hook() - 快环校准钩子，分派执行 ADC 零偏、电机参数与编码器校准步进
 * @calib_ctx: 顶层应用实例指针（foc_app_t *）
 * @state: 控制器当前所处的状态机状态
 * @tel: 当前周期电机遥测数据指针
 * @u_ab_override: 输出的 alpha-beta 轴开环覆写电压指令指针（单位：V）
 * @use_override: 输出标志，置 true 表示启用开环电压覆写输出
 * @dt: 快环控制步长（单位：s）
 */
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
				foc_real_t ref_temp = FOC_R(25.0);

				if (app->motor.hal_adc.ops != NULL &&
				    app->motor.hal_adc.ops->get_temp_motor != NULL &&
				    tel->temp_motor > FOC_R(-35.0) &&
				    tel->temp_motor < FOC_R(145.0)) {
					ref_temp = tel->temp_motor;
				}
				foc_controller_set_rs_nominal(&app->motor, app->cal_motor.rs_est,
							      ref_temp);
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

/**
 * app_calib_medium_hook() - 中环校准钩子，推进齿槽转矩扫描并在完成后装填补偿查找表
 * @calib_ctx: 顶层应用实例指针（foc_app_t *）
 * @state: 控制器当前所处的状态机状态
 * @tel: 当前周期电机遥测数据指针
 * @pos_override: 输出的位置覆写指令指针
 * @use_pos_override: 输出标志，置 true 表示由标定流程接管位置目标
 * @dt: 中环控制步长（单位：s）
 */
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

/**
 * app_on_kpcd_save_conf() - KPCD 协议写 save_conf 寄存器的默认回调，触发掉电参数保存
 * @ctx: 顶层应用实例指针（foc_app_t *）
 */
static void app_on_kpcd_save_conf(void *ctx)
{
	(void)foc_app_save_params((foc_app_t *)ctx);
}

/**
 * app_on_kpcd_encoder_cali() - KPCD 协议触发编码器校准命令时的默认回调函数
 * @ctx: 顶层应用实例指针（foc_app_t *）
 */
static void app_on_kpcd_encoder_cali(void *ctx)
{
	(void)foc_app_start_encoder_calib((foc_app_t *)ctx);
}

/* ==================== 初始化与任务调度入口 ==================== */

/**
 * foc_app_init() - 装配并初始化顶层 FOC 应用（加载掉电参数、传感器、控制器、KPCD 协议与示波器）
 * @app: 顶层应用实例结构体指针
 * @hw: 硬件抽象层接口与运行频率配置结构体指针
 *
 * Return: 初始化成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回子模块初始化错误码
 */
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
	{
		foc_comm_if_t scomm = (hw->scope_comm.ops != NULL) ? hw->scope_comm : hw->comm;

		foc_scope_init(&app->scope, scomm, 20U);
	}
#endif
	return FOC_OK;
}

/**
 * foc_app_save_params() - 从控制器采集最新电机、传感器及环路增益参数并持久化至非易失存储
 * @app: 顶层应用实例结构体指针
 *
 * Return: 保存成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回底层存储写入错误码
 */
foc_err_t foc_app_save_params(foc_app_t *app)
{
	foc_real_t skp = FOC_ZERO, ski = FOC_ZERO, pkp = FOC_ZERO, pki = FOC_ZERO;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	app->params.ctrl_path_id = (uint8_t)FOC_CTRL_PATH;
	app->params.pole_pairs = app->motor.param.pole_pairs;
#if FOC_ENABLE_RS_TEMP_COMP
	/* 持久化参考温度下的标称电阻 rs_nominal，避免热机保存后冷机上电电阻系统性偏高 */
	app->params.rs = FOC_TO_FLOAT((app->motor.rs_nominal > FOC_ZERO) ? app->motor.rs_nominal
									 : app->motor.param.rs);
#else
	app->params.rs = FOC_TO_FLOAT(app->motor.param.rs);
#endif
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

/**
 * foc_app_start_offset_calib() - 启动 ADC 零电流偏移校准并请求状态机切入偏移校准态
 * @app: 顶层应用实例结构体指针
 *
 * Return: 状态切换请求成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回状态机错误码
 */
foc_err_t foc_app_start_offset_calib(foc_app_t *app)
{
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_offset_start(&app->cal_offset, NULL);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_OFFSET);
}

/**
 * foc_app_start_encoder_calib() - 启动编码器或线性霍尔零偏/方向校准并请求切入校准态
 * @app: 顶层应用实例结构体指针
 *
 * Return: 状态切换请求成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回状态机错误码
 */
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

/**
 * foc_app_start_motor_calib() - 启动电机相电阻与相电感离线辨识并请求切入电机校准态
 * @app: 顶层应用实例结构体指针
 *
 * Return: 状态切换请求成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回状态机错误码
 */
foc_err_t foc_app_start_motor_calib(foc_app_t *app)
{
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_motor_start(&app->cal_motor, NULL);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_MOTOR);
}

/**
 * foc_app_start_anticog_calib() - 启动正反转齿槽转矩自动标定并请求切入齿槽校准态
 * @app: 顶层应用实例结构体指针
 *
 * Return: 状态切换请求成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回状态机错误码
 */
foc_err_t foc_app_start_anticog_calib(foc_app_t *app)
{
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_calib_anticog_start(&app->cal_anticog, NULL);
	return foc_fsm_request_state(&app->motor.fsm, FOC_STATE_CALIB_ANTICOG);
}

/**
 * foc_app_fast_isr() - 顶层快环中断入口，执行电流环步进并采集示波器通道样本
 * @app: 顶层应用实例结构体指针（NULL 时直接返回）
 */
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

/**
 * foc_app_medium_isr() - 顶层中环中断入口，执行速度/位置环步进并推进协议毫秒时基
 * @app: 顶层应用实例结构体指针（NULL 时直接返回）
 */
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

/**
 * foc_app_slow_loop() - 顶层慢环主循环入口，轮询 KPCD 协议收发并刷新示波器波形发送
 * @app: 顶层应用实例结构体指针（NULL 时直接返回）
 */
void foc_app_slow_loop(foc_app_t *app)
{
	if (app == NULL)
		return;
	foc_protocol_poll(&app->proto);
#if FOC_ENABLE_SCOPE
	foc_scope_flush(&app->scope);
#endif
}
