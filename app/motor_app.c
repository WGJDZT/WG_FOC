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

/* ==================== WG-CDNP v2 异步校准 RPC / 惯量 / 动态示波器回调 ==================== */

/**
 * app_cdnp_rpc_start() - 响应 WG-CDNP 端口 0x11 异步校准与系统任务启动请求
 * @ctx: 顶层应用实例指针（foc_app_t *）
 * @task_id: 任务编号（WG_RPC_TASK_*）
 * @args: 可选扩展参数载荷指针
 * @arg_len: 扩展参数字节数
 *
 * Return: 成功启动返回 FOC_OK，不支持或状态非法返回对应错误码
 */
static foc_err_t app_cdnp_rpc_start(void *ctx, uint8_t task_id, const uint8_t *args, size_t arg_len)
{
	foc_app_t *app = (foc_app_t *)ctx;
	foc_err_t err = FOC_ERR_UNSUPPORTED;

	(void)args;
	(void)arg_len;
	if (app == NULL)
		return FOC_ERR_INVALID_ARG;

	switch (task_id) {
	case WG_RPC_TASK_CALIB_OFFSET:
		err = foc_app_start_offset_calib(app);
		break;
	case WG_RPC_TASK_CALIB_MOTOR:
		err = foc_app_start_motor_calib(app);
		break;
	case WG_RPC_TASK_CALIB_ENC:
		err = foc_app_start_encoder_calib(app);
		break;
	case WG_RPC_TASK_CALIB_FLUX:
		err = foc_app_start_flux_calib(app, NULL);
		break;
	case WG_RPC_TASK_CALIB_COG:
		err = foc_app_start_anticog_calib(app);
		break;
	case WG_RPC_TASK_CALIB_INERTIA:
		err = foc_app_start_inertia_calib(app, NULL);
		break;
	case WG_RPC_TASK_RECALC_LQR:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		app->lqr_design_pending = true;
		err = FOC_OK;
#else
		err = FOC_ERR_UNSUPPORTED;
#endif
		break;
	default:
		err = FOC_ERR_UNSUPPORTED;
		break;
	}
	if (err == FOC_OK)
		app->rpc_active_task = task_id;
	return err;
}

/**
 * app_cdnp_rpc_abort() - 响应端口 0x11 中止命令，安全停机并退出当前校准状态
 * @ctx: 顶层应用实例指针（foc_app_t *）
 */
static void app_cdnp_rpc_abort(void *ctx)
{
	foc_app_t *app = (foc_app_t *)ctx;

	if (app == NULL)
		return;
	app->cal_flux.stage = FOC_FCAL_IDLE;
	app->cal_inertia.stage = FOC_ICAL_IDLE;
	app->rpc_active_task = WG_RPC_TASK_NONE;
	foc_disable(&app->motor);
}

/**
 * app_cdnp_rpc_query() - 查询当前异步校准任务的执行阶段、进度百分比与辨识物理结果
 * @ctx: 顶层应用实例指针（foc_app_t *）
 * @out: 异步状态输出结构体指针
 */
static void app_cdnp_rpc_query(void *ctx, wg_cdnp_rpc_status_t *out)
{
	const foc_app_t *app = (const foc_app_t *)ctx;

	if (app == NULL || out == NULL)
		return;
	memset(out, 0, sizeof(*out));
	out->task_id = app->rpc_active_task;

	switch (app->rpc_active_task) {
	case WG_RPC_TASK_CALIB_OFFSET:
		if (app->motor.fsm.state == FOC_STATE_CALIB_OFFSET) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 50U;
		} else {
			out->state =
			    app->cal_offset.passed ? WG_RPC_STATE_DONE : WG_RPC_STATE_ERROR;
			out->progress_pct = 100U;
			out->result[0] = app->params.adc_offset_a;
			out->result[1] = app->params.adc_offset_b;
			out->result[2] = app->params.adc_offset_c;
		}
		break;
	case WG_RPC_TASK_CALIB_MOTOR:
		if (app->cal_motor.stage == FOC_MCAL_MEASURE_RS) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 30U;
		} else if (app->cal_motor.stage == FOC_MCAL_DISCHARGE) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 55U;
		} else if (app->cal_motor.stage == FOC_MCAL_MEASURE_LS) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 80U;
		} else if (app->cal_motor.stage == FOC_MCAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = FOC_TO_FLOAT(app->cal_motor.rs_est);
			out->result[1] = FOC_TO_FLOAT(app->cal_motor.ls_est);
		} else if (app->cal_motor.stage == FOC_MCAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		}
		break;
	case WG_RPC_TASK_CALIB_ENC:
		if (app->cal_encoder.stage == FOC_ECAL_ALIGN_HOLD) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 20U;
		} else if (app->cal_encoder.stage == FOC_ECAL_SWEEP_FWD) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 55U;
		} else if (app->cal_encoder.stage == FOC_ECAL_SWEEP_REV) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 85U;
		} else if (app->cal_encoder.stage == FOC_ECAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = (float)app->cal_encoder.detected_dir;
			out->result[1] = FOC_TO_FLOAT(app->cal_encoder.detected_elec_offset);
		} else if (app->cal_encoder.stage == FOC_ECAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		}
		break;
	case WG_RPC_TASK_CALIB_FLUX:
		if (app->cal_flux.stage == FOC_FCAL_SETTLE) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 35U;
		} else if (app->cal_flux.stage == FOC_FCAL_MEASURE) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 75U;
		} else if (app->cal_flux.stage == FOC_FCAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = FOC_TO_FLOAT(app->cal_flux.flux_est);
			out->result[1] = 1.5f * (float)app->motor.param.pole_pairs * out->result[0];
		} else if (app->cal_flux.stage == FOC_FCAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		}
		break;
	case WG_RPC_TASK_CALIB_COG:
		if (app->cal_anticog.stage == FOC_ACAL_SWEEP_FWD) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 40U;
		} else if (app->cal_anticog.stage == FOC_ACAL_SWEEP_REV) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 80U;
		} else if (app->cal_anticog.stage == FOC_ACAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = FOC_TO_FLOAT(app->cal_anticog.out_max_iq);
		} else if (app->cal_anticog.stage == FOC_ACAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		}
		break;
	case WG_RPC_TASK_CALIB_INERTIA:
		if (app->cal_inertia.stage == FOC_ICAL_WARMUP) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 30U;
		} else if (app->cal_inertia.stage == FOC_ICAL_MEASURE) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 70U;
		} else if (app->cal_inertia.stage == FOC_ICAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = app->inertia_j_est;
			out->result[1] = app->damping_b_est;
		} else if (app->cal_inertia.stage == FOC_ICAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		}
		break;
	case WG_RPC_TASK_RECALC_LQR:
		out->state = app->lqr_design_pending ? WG_RPC_STATE_RUNNING : WG_RPC_STATE_DONE;
		out->progress_pct = app->lqr_design_pending ? 50U : 100U;
		break;
	default:
		out->state = WG_RPC_STATE_IDLE;
		break;
	}
}

/**
 * app_cdnp_read_inertia() - 读取当前应用层持有的机械转动惯量 J 与粘滞阻尼 B
 * @ctx: 顶层应用实例指针（foc_app_t *）
 * @j_out: 转动惯量 J 输出指针
 * @b_out: 粘滞阻尼 B 输出指针
 */
static void app_cdnp_read_inertia(void *ctx, float *j_out, float *b_out)
{
	const foc_app_t *app = (const foc_app_t *)ctx;

	if (app == NULL)
		return;
	if (j_out != NULL && app->inertia_j_est > 0.0f)
		*j_out = app->inertia_j_est;
	if (b_out != NULL && app->damping_b_est >= 0.0f)
		*b_out = app->damping_b_est;
}

/**
 * app_cdnp_write_inertia() - 更新应用层持有的机械转动惯量 J 与粘滞阻尼 B
 * @ctx: 顶层应用实例指针（foc_app_t *）
 * @j_val: 新转动惯量 J (kg*m^2)
 * @b_val: 新粘滞阻尼 B (N*m*s/rad)
 */
static void app_cdnp_write_inertia(void *ctx, float j_val, float b_val)
{
	foc_app_t *app = (foc_app_t *)ctx;

	if (app == NULL)
		return;
	if (j_val > 0.0f)
		app->inertia_j_est = j_val;
	if (b_val >= 0.0f)
		app->damping_b_est = b_val;
}

/**
 * app_cdnp_on_scope_cfg() - 动态同步高速示波器降采样分频系数（通道由快环直接读取 scope_ch_sel）
 * @ctx: 顶层应用实例指针（foc_app_t *）
 * @ch_sel: 4 通道信号 ID 打包字
 * @decimation: 波形降采样分频比
 */
static void app_cdnp_on_scope_cfg(void *ctx, uint32_t ch_sel, uint16_t decimation)
{
	foc_app_t *app = (foc_app_t *)ctx;

	(void)ch_sel;
	if (app == NULL)
		return;
#if FOC_ENABLE_SCOPE
	app->scope.decimation = (decimation > 0U) ? decimation : 1U;
#else
	(void)decimation;
#endif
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

	/* 将标称相电阻与参考温度同步到温度补偿基准 */
	foc_controller_set_rs_nominal(&app->motor, FOC_FROM_FLOAT(app->params.rs),
				      FOC_FROM_FLOAT(app->params.rs_temp_ref));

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
#elif FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
			if (app->params.adrc_b0_ms > 0.01f) {
				foc_path_adrc_set_speed_params(
				    &app->motor.ctrl, FOC_FROM_FLOAT(app->params.speed_kp),
				    FOC_FROM_FLOAT(app->params.speed_ki),
				    FOC_FROM_FLOAT(app->params.adrc_b0_ms));
			}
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
#if FOC_ENABLE_NV_LUTS
		if (app->params.anticog_max_iq > 0.0f) {
			foc_comp_anticog_set_table(&app->motor.comp.anticog,
						   app->params.anticog_lut,
						   sizeof(app->params.anticog_lut),
						   FOC_FROM_FLOAT(app->params.anticog_max_iq));
			app->motor.comp.anticog.enabled = (app->params.anticog_enabled != 0U);
		}
#endif
#endif
#if FOC_ENABLE_NV_LUTS && FOC_ENABLE_ENC_INL
		if (hw->elec_sensor_type == FOC_ELEC_SENSOR_ENCODER &&
		    app->params.enc_inl_max_err > 0.0f) {
			foc_encoder_set_inl_table(&app->encoder, app->params.enc_inl_lut,
						  sizeof(app->params.enc_inl_lut),
						  FOC_FROM_FLOAT(app->params.enc_inl_max_err),
						  app->params.enc_inl_enabled != 0U);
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
#elif FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
		app->params.adrc_b0_ms = FOC_TO_FLOAT(app->motor.ctrl.speed_adrc.b0_ms);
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

	/* 装配 WG-CDNP v2 协议扩展元数据与异步校准/惯量/动态波形钩子 */
	foc_protocol_set_loop_meta(&app->proto, (uint32_t)(fast_hz + 0.5f),
				   (uint32_t)(med_hz + 0.5f), (uint8_t)hw->elec_sensor_type,
				   0x0431U);
	app->proto.cdnp.curr_bw_hz =
	    (app->params.curr_bw_hz > 0.0f) ? app->params.curr_bw_hz : 600.0f;
	{
		wg_cdnp_hooks_t cdnp_hooks;

		memset(&cdnp_hooks, 0, sizeof(cdnp_hooks));
		cdnp_hooks.ctx = app;
		cdnp_hooks.rpc_start = app_cdnp_rpc_start;
		cdnp_hooks.rpc_abort = app_cdnp_rpc_abort;
		cdnp_hooks.rpc_query = app_cdnp_rpc_query;
		cdnp_hooks.on_scope_cfg = app_cdnp_on_scope_cfg;
		cdnp_hooks.read_inertia = app_cdnp_read_inertia;
		cdnp_hooks.write_inertia = app_cdnp_write_inertia;
		foc_protocol_set_cdnp_hooks(&app->proto, &cdnp_hooks);
	}

	app->diag_comm = hw->scope_comm;
#if FOC_ENABLE_SCOPE
	{
		foc_comm_if_t scomm = (hw->scope_comm.ops != NULL) ? hw->scope_comm : hw->comm;

		foc_scope_init(&app->scope, scomm, 20U);
	}
#endif
	return FOC_OK;
}

/**
 * foc_app_save_params() - 从控制器采集最新电机、传感器、环路增益与补偿查找表并持久化至非易失存储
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
	/* 持久化参考温度下的标称电阻 rs_nominal 与基准温度，避免热机保存后冷机上电偏高 */
	app->params.rs = FOC_TO_FLOAT((app->motor.rs_nominal > FOC_ZERO) ? app->motor.rs_nominal
									 : app->motor.param.rs);
	app->params.rs_temp_ref = FOC_TO_FLOAT(app->motor.rs_temp_ref);
#else
	app->params.rs = FOC_TO_FLOAT(app->motor.param.rs);
	app->params.rs_temp_ref = 25.0f;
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
#elif FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
	app->params.adrc_b0_ms = FOC_TO_FLOAT(app->motor.ctrl.speed_adrc.b0_ms);
#endif
#if FOC_ENABLE_COMP
	app->params.fric_i_static = FOC_TO_FLOAT(app->motor.comp.friction.i_static);
	app->params.fric_i_coulomb = FOC_TO_FLOAT(app->motor.comp.friction.i_coulomb);
	app->params.fric_k_viscous = FOC_TO_FLOAT(app->motor.comp.friction.k_viscous);
#endif
#if FOC_ENABLE_NV_LUTS
#if FOC_ENABLE_COMP
	app->params.anticog_enabled = app->motor.comp.anticog.enabled ? 1U : 0U;
	app->params.anticog_max_iq = FOC_TO_FLOAT(app->motor.comp.anticog.max_iq);
	memcpy(app->params.anticog_lut, app->motor.comp.anticog.lut,
	       sizeof(app->params.anticog_lut));
#else
	app->params.anticog_enabled = 0U;
	app->params.anticog_max_iq = 0.0f;
	memset(app->params.anticog_lut, 0, sizeof(app->params.anticog_lut));
#endif
#if FOC_ENABLE_ENC_INL
	if (app->elec_sensor_type == FOC_ELEC_SENSOR_ENCODER) {
		app->params.enc_inl_enabled = app->encoder.inl_enabled ? 1U : 0U;
		app->params.enc_inl_max_err = FOC_TO_FLOAT(app->encoder.inl_max_err);
		memcpy(app->params.enc_inl_lut, app->encoder.inl_lut,
		       sizeof(app->params.enc_inl_lut));
	}
#else
	app->params.enc_inl_enabled = 0U;
	app->params.enc_inl_max_err = 0.0f;
	memset(app->params.enc_inl_lut, 0, sizeof(app->params.enc_inl_lut));
#endif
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
 * foc_app_start_flux_calib() - 在速度闭环下启动永磁体磁链 psi_f 恒速稳态辨识
 * @app: 顶层应用实例结构体指针
 * @cfg: 磁链辨识配置指针（为 NULL 时依据当前电机参数自动生成默认配置）
 *
 * 辨识在中环自动推进：切入速度模式旋转至目标恒速并积分求解 psi_f，完成后自动写入
 * motor.param.flux_linkage 与 params.flux_linkage 并平滑减速至 0。
 *
 * Return: 启动成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG
 */
foc_err_t foc_app_start_flux_calib(foc_app_t *app, const foc_calib_flux_cfg_t *cfg)
{
	foc_calib_flux_cfg_t local_cfg;
	foc_err_t err;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	if (cfg != NULL)
		local_cfg = *cfg;
	else
		foc_calib_flux_default_cfg(&local_cfg, &app->motor.param);

	foc_calib_flux_start(&app->cal_flux, &local_cfg);
	(void)foc_set_mode(&app->motor, FOC_MODE_SPEED);
	foc_set_target_speed(&app->motor, local_cfg.target_mech_speed);
	err = foc_enable(&app->motor);
	return err;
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
 * foc_app_start_inertia_calib() - 在力矩闭环下启动正弦激励转动惯量 J 与阻尼 B 辨识
 * @app: 顶层应用实例结构体指针
 * @cfg: 惯量辨识配置指针（为 NULL 时按当前极对数与磁链推导 Kt 填充默认配置）
 *
 * 辨识完成后自动清零激励力矩，并依据当前编译控制路径执行自整定：
 *  - HYBRID_LQR：置位 lqr_design_pending，在慢环离线求解双精度 DARE 刷新位置/速度 LQI 增益；
 *  - ADRC      ：自动更新 b0_ms = Kt / (1000 * J) 以匹配实测惯量。
 *
 * Return: 启动成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG
 */
foc_err_t foc_app_start_inertia_calib(foc_app_t *app, const foc_calib_inertia_cfg_t *cfg)
{
	foc_calib_inertia_cfg_t local_cfg;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	if (cfg != NULL) {
		local_cfg = *cfg;
	} else {
		float kt = 1.5f * (float)app->motor.param.pole_pairs *
			   FOC_TO_FLOAT(app->motor.param.flux_linkage);

		foc_calib_inertia_default_cfg(&local_cfg, kt);
	}

	foc_calib_inertia_start(&app->cal_inertia, &local_cfg);
	app->lqr_design_pending = false;
	(void)foc_set_mode(&app->motor, FOC_MODE_TORQUE_IQ);
	foc_set_target_idq(&app->motor, FOC_ZERO, FOC_ZERO);
	return foc_enable(&app->motor);
}

/* ==================== 零 stdio 轻量化故障黑匣子文本导出 ==================== */

#if FOC_ENABLE_BLACKBOX
/**
 * bb_append_str() - 向行缓冲追加定长 ASCII 字符串（不依赖 printf/snprintf，省 Flash）
 * @dst: 行缓冲起始指针
 * @pos: 当前写入游标指针
 * @cap: 缓冲区总容量
 * @s: 以 '\0' 结尾的字符串
 */
static void bb_append_str(char *dst, size_t *pos, size_t cap, const char *s)
{
	while (*s != '\0' && *pos + 1U < cap)
		dst[(*pos)++] = *s++;
	dst[*pos] = '\0';
}

/**
 * bb_append_u32() - 向行缓冲追加无符号十进制整数
 * @dst: 行缓冲起始指针
 * @pos: 当前写入游标指针
 * @cap: 缓冲区总容量
 * @val: 待格式化无符号整数
 */
static void bb_append_u32(char *dst, size_t *pos, size_t cap, uint32_t val)
{
	char tmp[12];
	size_t n = 0U;

	do {
		tmp[n++] = (char)('0' + (val % 10U));
		val /= 10U;
	} while (val != 0U && n < sizeof(tmp));

	while (n > 0U && *pos + 1U < cap)
		dst[(*pos)++] = tmp[--n];
	dst[*pos] = '\0';
}

/**
 * bb_append_hex32() - 向行缓冲追加 0x 前缀十六进制故障位图
 * @dst: 行缓冲起始指针
 * @pos: 当前写入游标指针
 * @cap: 缓冲区总容量
 * @val: 待格式化 32 位掩码
 */
static void bb_append_hex32(char *dst, size_t *pos, size_t cap, uint32_t val)
{
	static const char k_hex[] = "0123456789ABCDEF";
	int shift;

	bb_append_str(dst, pos, cap, "0x");
	for (shift = 28; shift >= 0; shift -= 4) {
		if (*pos + 1U < cap)
			dst[(*pos)++] = k_hex[(val >> shift) & 0x0FUL];
	}
	dst[*pos] = '\0';
}

/**
 * bb_append_centi() - 将 foc_real_t 格式化为保留两位小数的十进制文本（零 stdio 开销）
 * @dst: 行缓冲起始指针
 * @pos: 当前写入游标指针
 * @cap: 缓冲区总容量
 * @val: 待格式化物理量
 */
static void bb_append_centi(char *dst, size_t *pos, size_t cap, foc_real_t val)
{
	float f = FOC_TO_FLOAT(val);
	int32_t scaled;
	uint32_t abs_s;

	if (f < -100000.0f)
		f = -100000.0f;
	if (f > 100000.0f)
		f = 100000.0f;
	scaled = (int32_t)(f * 100.0f + ((f >= 0.0f) ? 0.5f : -0.5f));
	if (scaled < 0) {
		bb_append_str(dst, pos, cap, "-");
		abs_s = (uint32_t)(-scaled);
	} else {
		abs_s = (uint32_t)scaled;
	}
	bb_append_u32(dst, pos, cap, abs_s / 100U);
	bb_append_str(dst, pos, cap, ".");
	if ((abs_s % 100U) < 10U)
		bb_append_str(dst, pos, cap, "0");
	bb_append_u32(dst, pos, cap, abs_s % 100U);
}

/**
 * bb_emit_line() - 通过独立诊断串口 diag_comm（若挂载）或 KPCD 端口 0x09 发送一行诊断文本
 * @app: 顶层应用实例指针
 * @line: 以 '\0' 结尾的文本行
 */
static void bb_emit_line(foc_app_t *app, const char *line)
{
	if (app->diag_comm.ops != NULL && app->diag_comm.ops->send != NULL) {
		(void)app->diag_comm.ops->send(app->diag_comm.ctx, (const uint8_t *)line,
					       strlen(line));
	} else {
		kpcd_send_debug_print(&app->proto, line);
	}
}
#endif /* FOC_ENABLE_BLACKBOX */

/**
 * foc_app_dump_blackbox() - 按时间正序导出故障黑匣子全部有效录波帧（CSV 文本行）
 * @app: 顶层应用实例结构体指针
 * @rearm: 导出完成后是否自动调用 foc_controller_rearm_blackbox() 重装待命
 *
 * 优先走独立诊断口 diag_comm（如 CDFOC v4.3.1 的 PB10 DBG_TX），未挂载时回退至
 * KPCD 端口 0x09 调试打印通道，全程零 printf 依赖以节省嵌入式 Flash。
 *
 * Return: 成功导出的有效帧数量（未启用黑匣子或无数据时返回 0）
 */
size_t foc_app_dump_blackbox(foc_app_t *app, bool rearm)
{
#if FOC_ENABLE_BLACKBOX
	foc_blackbox_frame_t f;
	uint16_t idx;
	size_t dumped = 0U;

	if (app == NULL)
		return 0U;

	for (idx = 0U; idx < (uint16_t)FOC_BLACKBOX_DEPTH; idx++) {
		char line[128];
		size_t pos = 0U;

		if (!foc_controller_read_blackbox(&app->motor, idx, &f))
			break;
		if (dumped == 0U)
			bb_emit_line(app, "BB,idx,id,iq,ud,uq,vbus,elec_ang,spd,fault\r\n");

		bb_append_str(line, &pos, sizeof(line), "BB,");
		bb_append_u32(line, &pos, sizeof(line), idx);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.id);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.iq);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.ud);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.uq);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.v_bus);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.elec_angle);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_centi(line, &pos, sizeof(line), f.mech_speed);
		bb_append_str(line, &pos, sizeof(line), ",");
		bb_append_hex32(line, &pos, sizeof(line), f.fault_flags);
		bb_append_str(line, &pos, sizeof(line), "\r\n");

		bb_emit_line(app, line);
		dumped++;
	}

	if (rearm && dumped > 0U)
		foc_controller_rearm_blackbox(&app->motor);
	return dumped;
#else
	(void)app;
	(void)rearm;
	return 0U;
#endif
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
		uint32_t sel = app->proto.cdnp.scope_ch_sel;
		foc_real_t ch[4] = {
		    wg_cdnp_sample_signal(&app->motor, (uint8_t)(sel & 0xFFU)),
		    wg_cdnp_sample_signal(&app->motor, (uint8_t)((sel >> 8U) & 0xFFU)),
		    wg_cdnp_sample_signal(&app->motor, (uint8_t)((sel >> 16U) & 0xFFU)),
		    wg_cdnp_sample_signal(&app->motor, (uint8_t)((sel >> 24U) & 0xFFU)),
		};

		foc_scope_capture(&app->scope, ch, 4U);
	}
#endif
}

/**
 * foc_app_medium_isr() - 顶层中环中断入口，执行外环控制、磁链/惯量在线辨识与协议毫秒时基推进
 * @app: 顶层应用实例结构体指针（NULL 时直接返回）
 */
void foc_app_medium_isr(foc_app_t *app)
{
	if (app == NULL)
		return;

	/* 推进运行态永磁磁链 psi_f 辨识（速度闭环恒速稳态采样） */
	if (app->cal_flux.stage == FOC_FCAL_SETTLE || app->cal_flux.stage == FOC_FCAL_MEASURE) {
		if (foc_calib_flux_step(&app->cal_flux, &app->motor.tel.u_dq, &app->motor.tel.i_dq,
					app->motor.tel.elec_speed, app->medium_dt)) {
			if (app->cal_flux.stage == FOC_FCAL_DONE) {
				app->motor.param.flux_linkage = app->cal_flux.flux_est;
				app->params.flux_linkage = FOC_TO_FLOAT(app->cal_flux.flux_est);
			}
			foc_set_target_speed(&app->motor, FOC_ZERO);
		}
	}

	/* 推进运行态正弦激励转动惯量 J / 阻尼 B 辨识（力矩闭环） */
	if (app->cal_inertia.stage == FOC_ICAL_WARMUP ||
	    app->cal_inertia.stage == FOC_ICAL_MEASURE) {
		foc_real_t iq_cmd = FOC_ZERO;

		if (foc_calib_inertia_step(&app->cal_inertia, app->motor.tel.mech_speed, &iq_cmd,
					   app->medium_dt)) {
			foc_set_target_idq(&app->motor, FOC_ZERO, FOC_ZERO);
			if (app->cal_inertia.stage == FOC_ICAL_DONE) {
				app->inertia_j_est = app->cal_inertia.inertia_j;
				app->damping_b_est = app->cal_inertia.damping_b;
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
				/* DARE 含双精度矩阵迭代，推迟至慢环安全执行，绝不阻塞中环中断 */
				app->lqr_design_pending = true;
#elif FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
				if (app->inertia_j_est > 1e-7f) {
					float b0_ms = app->cal_inertia.cfg.kt /
						      (1000.0f * app->inertia_j_est);

					if (b0_ms > 0.02f && b0_ms < 500.0f) {
						foc_path_adrc_set_speed_params(
						    &app->motor.ctrl,
						    app->motor.ctrl.speed_adrc.wc_hz,
						    app->motor.ctrl.speed_adrc.wo_hz,
						    FOC_FROM_FLOAT(b0_ms));
						app->params.adrc_b0_ms = b0_ms;
					}
				}
#endif
			}
		} else {
			foc_set_target_idq(&app->motor, FOC_ZERO, iq_cmd);
		}
	}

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
 * foc_app_slow_loop() - 顶层慢环主循环入口，轮询 KPCD 协议、离线 LQR DARE 自整定与示波器发送
 * @app: 顶层应用实例结构体指针（NULL 时直接返回）
 */
void foc_app_slow_loop(foc_app_t *app)
{
	if (app == NULL)
		return;

#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
	if (app->lqr_design_pending && app->inertia_j_est > 1e-7f) {
		foc_lqr_plant_t plant;
		foc_lqr_pos_weights_t pw = {80.0f, 1.0f, 40.0f, 1.0f};
		foc_lqr_speed_weights_t sw = {10.0f, 200.0f, 1.0f};
		float dt_med = FOC_TO_FLOAT(app->medium_dt);

		app->lqr_design_pending = false;
		plant.inertia_j = app->inertia_j_est;
		plant.damping_b = (app->damping_b_est > 0.0f) ? app->damping_b_est : 0.0f;
		plant.kt = 1.5f * (float)app->motor.param.pole_pairs *
			   FOC_TO_FLOAT(app->motor.param.flux_linkage);
		(void)foc_path_lqr_design_pos(&app->motor.ctrl, &plant, &pw, dt_med);
		(void)foc_path_lqr_design_speed(&app->motor.ctrl, &plant, &sw, dt_med);
	}
#endif

	foc_protocol_poll(&app->proto);
#if FOC_ENABLE_SCOPE
	foc_scope_flush(&app->scope);
#endif
}
