/*
 * test_sensorless_calib.c - 无感启动切环闭环仿真 + 离线自校准端到端物理仿真测试
 *
 * 覆盖：
 *  1. 非线性磁链观测器（obs_flux）：ALIGN -> OPENLOOP_START -> RUNNING 自动切环 + 突加负载；
 *  2. 滑模观测器（obs_smo + 动态 LPF 相位补偿）：ALIGN -> OPENLOOP_START -> RUNNING 自动切环；
 *  3. 离线电气参数辨识（calib_motor）：RK4 物理模型辨识相电阻 Rs 与相电感 Ls；
 *  4. 编码器自动对齐（calib_encoder）：方向、极对数校验与零偏检测；
 *  5. 机械惯量辨识（calib_inertia）：正弦激励锁相解调辨识转动惯量 J 与阻尼 B。
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "calibration/calib_encoder.h"
#include "calibration/calib_inertia.h"
#include "calibration/calib_motor.h"
#include "core/controller.h"
#include "core/transform.h"
#include "observer/encoder.h"
#include "observer/obs_flux.h"
#include "observer/obs_smo.h"
#include "tests/sim_pmsm.h"

static int g_failures = 0;

/**
 * check_near() - 校验浮点测量值是否在期望值允许误差范围内，超差时累加失败计数
 * @actual: 实际观测值
 * @expected: 期望参考值
 * @tol: 允许绝对误差容限（须 >= 0）
 * @msg: 断言失败时打印的测试项描述字符串
 */
static void check_near(float actual, float expected, float tol, const char *msg)
{
	if (fabsf(actual - expected) > tol) {
		fprintf(stderr, "FAIL: %s (actual=%.5f, expected=%.5f, tol=%.5f)\n", msg,
			(double)actual, (double)expected, (double)tol);
		g_failures++;
	}
}

/**
 * wrap_angle_err() - 计算两弧度角的最小有符号角差并归一化至 [-pi, pi)
 * @a: 被减角度（单位：rad）
 * @b: 参考角度（单位：rad）
 *
 * Return: 归一化后的最小有符号角度误差（单位：rad，范围 [-pi, pi)）
 */
static float wrap_angle_err(float a, float b)
{
	float d = fmodf(a - b + 3.14159265f, 6.2831853f);

	if (d < 0.0f)
		d += 6.2831853f;
	return d - 3.14159265f;
}

/* ==================== 仿真 HAL 回调 ==================== */

/**
 * sim_pwm_init() - 仿真 PWM 外设初始化回调桩
 * @ctx: sim_pmsm_t 仿真模型上下文指针（未使用）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t sim_pwm_init(void *ctx)
{
	(void)ctx;
	return FOC_OK;
}

/**
 * sim_pwm_enable() - 控制仿真电机模型的 PWM 桥臂输出使能状态
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 * @en: true 表示使能逆变桥输出，false 表示关断输出
 */
static void sim_pwm_enable(void *ctx, bool en)
{
	((sim_pmsm_t *)ctx)->pwm_enabled = en;
}

/**
 * sim_pwm_set_duty() - 将三相归一化占空比写入仿真电机模型
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 * @duty: 三相归一化占空比结构体指针（范围 [0, 1]）
 */
static void sim_pwm_set_duty(void *ctx, const foc_pwm_duty_t *duty)
{
	((sim_pmsm_t *)ctx)->duty = *duty;
}

/**
 * sim_pwm_get_freq() - 返回仿真环境的 PWM 载波开关频率
 * @ctx: sim_pmsm_t 仿真模型上下文指针（未使用）
 *
 * Return: 固定返回 20000.0f（单位：Hz）
 */
static float sim_pwm_get_freq(const void *ctx)
{
	(void)ctx;
	return 20000.0f;
}

/**
 * sim_adc_init() - 仿真 ADC 外设初始化回调桩
 * @ctx: sim_pmsm_t 仿真模型上下文指针（未使用）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t sim_adc_init(void *ctx)
{
	(void)ctx;
	return FOC_OK;
}

/**
 * sim_adc_get_currents() - 从 PMSM 仿真模型读取理想三相定子相电流
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 * @sector: 当前 SVPWM 扇区编号（仿真无需三电阻重构，未使用）
 * @i_abc: 输出三相定子电流结构体指针（单位：A）
 *
 * Return: FOC_OK 表示读取成功
 */
static foc_err_t sim_adc_get_currents(void *ctx, uint8_t sector, foc_abc_t *i_abc)
{
	(void)sector;
	sim_pmsm_get_phase_currents((const sim_pmsm_t *)ctx, i_abc);
	return FOC_OK;
}

/**
 * sim_adc_get_vbus() - 读取 PMSM 仿真模型配置的直流母线电压
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 *
 * Return: 直流母线电压（单位：V）
 */
static foc_real_t sim_adc_get_vbus(void *ctx)
{
	return FOC_FROM_FLOAT((float)((const sim_pmsm_t *)ctx)->cfg.v_bus);
}

/**
 * sim_adc_get_temp() - 返回仿真环境恒定常温（35 °C）供功率管与电机温度监测使用
 * @ctx: sim_pmsm_t 仿真模型上下文指针（未使用）
 *
 * Return: 恒定温度值 35.0（单位：°C）
 */
static foc_real_t sim_adc_get_temp(void *ctx)
{
	(void)ctx;
	return FOC_R(35.0);
}

static const foc_hal_pwm_ops_t k_sim_pwm_ops = {.init = sim_pwm_init,
						.enable_output = sim_pwm_enable,
						.set_duty = sim_pwm_set_duty,
						.set_brake = NULL,
						.get_pwm_freq = sim_pwm_get_freq};

static const foc_hal_adc_ops_t k_sim_adc_ops = {.init = sim_adc_init,
						.read_currents_raw = NULL,
						.set_current_offsets = NULL,
						.get_phase_currents = sim_adc_get_currents,
						.get_vbus = sim_adc_get_vbus,
						.get_temp_mos = sim_adc_get_temp,
						.get_temp_motor = sim_adc_get_temp};

/**
 * run_ctrl_ms() - 以 20 kHz 快环 + 1 kHz 中环推进控制器与 PMSM 物理模型仿真
 * @m: FOC 电机控制器实例指针
 * @sim: PMSM 仿真模型实例指针
 * @ms_count: 仿真推进时长（单位：ms）
 */
static void run_ctrl_ms(foc_motor_t *m, sim_pmsm_t *sim, int ms_count)
{
	const foc_real_t dt_fast = FOC_FROM_FLOAT(1.0f / 20000.0f);
	const foc_real_t dt_med = FOC_FROM_FLOAT(1.0f / 1000.0f);
	int ms, k;

	for (ms = 0; ms < ms_count; ms++) {
		foc_controller_medium_tick(m, dt_med);
		for (k = 0; k < 20; k++) {
			foc_controller_fast_tick(m, dt_fast);
			sim_pmsm_step(sim, 1.0 / 20000.0);
		}
	}
}

/* ==================== 1. 无感启动切环闭环测试 ==================== */

/**
 * test_sensorless_startup() - 验证无感预定位、开环加速、自动切环闭环及带载抗扰精度
 * @use_smo: true 表示采用滑模观测器（obs_smo），false 表示采用非线性磁链观测器（obs_flux）
 */
static void test_sensorless_startup(bool use_smo)
{
	const char *tag = use_smo ? "无感 SMO" : "无感磁链观测器";
	sim_pmsm_t sim;
	foc_obs_flux_t flux;
	foc_obs_smo_t smo;
	foc_motor_t motor;
	foc_controller_cfg_t cfg;
	float target_mech = use_smo ? 40.0f : 30.0f;
	float true_elec, est_elec, ang_err;

	sim_pmsm_init(&sim, NULL);
	sim.mech_angle = 0.25; /* 故意给一个非零初始角度，测试 ALIGN 吸合与无感锁定 */

	foc_controller_default_cfg(&cfg);
	cfg.motor_param.pole_pairs = sim.cfg.pole_pairs;
	cfg.motor_param.rs = FOC_FROM_FLOAT((float)sim.cfg.rs);
	cfg.motor_param.ld = FOC_FROM_FLOAT((float)sim.cfg.ld);
	cfg.motor_param.lq = FOC_FROM_FLOAT((float)sim.cfg.lq);
	cfg.motor_param.flux_linkage = FOC_FROM_FLOAT((float)sim.cfg.flux_linkage);
	cfg.motor_param.i_max = FOC_R(15.0);
	cfg.hal_pwm.ctx = &sim;
	cfg.hal_pwm.ops = &k_sim_pwm_ops;
	cfg.hal_adc.ctx = &sim;
	cfg.hal_adc.ops = &k_sim_adc_ops;

	/* 开启无感启动流程：ALIGN -> OPENLOOP_START -> RUNNING */
	cfg.fsm_cfg.use_sensorless_startup = true;
	cfg.fsm_cfg.align_voltage = FOC_R(1.2);
	cfg.fsm_cfg.align_time_s = FOC_R(0.15);
	cfg.fsm_cfg.openloop_iq = FOC_R(2.0);
	cfg.fsm_cfg.openloop_accel_elec = FOC_R(400.0);
	cfg.fsm_cfg.handover_elec_speed = FOC_R(140.0);

	if (use_smo) {
		foc_obs_smo_cfg_t scfg;

		foc_obs_smo_default_cfg(&scfg);
		scfg.rs = cfg.motor_param.rs;
		scfg.ls = cfg.motor_param.ld;
		scfg.k_slide = FOC_R(3.5);
		scfg.sat_width = FOC_R(0.3);
		scfg.bemf_lpf_hz = FOC_R(350.0);
		scfg.pll_bw_hz = FOC_R(80.0);
		scfg.min_lock_speed = FOC_R(60.0);
		foc_obs_smo_init(&smo, &scfg);
		cfg.sensor = foc_obs_smo_as_sensor(&smo);
	} else {
		foc_obs_flux_cfg_t fcfg;

		foc_obs_flux_default_cfg(&fcfg);
		fcfg.rs = cfg.motor_param.rs;
		fcfg.ls = cfg.motor_param.ld;
		fcfg.flux_linkage = cfg.motor_param.flux_linkage;
		fcfg.gain_gamma = FOC_R(250.0);
		fcfg.pll_bw_hz = FOC_R(80.0);
		foc_obs_flux_init(&flux, &fcfg);
		cfg.sensor = foc_obs_flux_as_sensor(&flux);
	}

	foc_controller_init(&motor, &cfg);
	foc_ctrl_path_auto_tune_current(&motor.ctrl, &motor.param, FOC_R(400.0));
	foc_set_mode(&motor, FOC_MODE_SPEED);
	foc_set_target_speed(&motor, FOC_FROM_FLOAT(target_mech));
	foc_enable(&motor);

	/* 1. 预定位 + 开环加速 + 自动切入无感闭环（总共 1000 ms） */
	run_ctrl_ms(&motor, &sim, 1000);
	if (motor.fsm.state != FOC_STATE_RUNNING) {
		fprintf(stderr, "FAIL: %s 未能自动切入 RUNNING 闭环 (state=%d)\n", tag,
			(int)motor.fsm.state);
		g_failures++;
		return;
	}
	check_near((float)sim.mech_speed, target_mech, 2.0f, tag);

	/* 2. 突加外部负载转矩 0.02 N*m，运行 400 ms 验证抗扰稳态 */
	sim.load_torque = 0.02;
	run_ctrl_ms(&motor, &sim, 400);
	check_near((float)sim.mech_speed, target_mech, 2.5f, tag);

	true_elec = (float)fmod(sim.mech_angle * (double)sim.cfg.pole_pairs, 6.283185307179586);
	if (true_elec < 0.0f)
		true_elec += 6.2831853f;
	est_elec = FOC_TO_FLOAT(motor.tel.elec_angle);
	ang_err = fabsf(wrap_angle_err(est_elec, true_elec));
	if (ang_err > (use_smo ? 0.30f : 0.20f)) {
		fprintf(stderr, "FAIL: %s 电角度估算误差过大 (err=%.4f rad)\n", tag,
			(double)ang_err);
		g_failures++;
	}
}

/* ==================== 2. 离线 Rs/Ls 辨识端到端测试 ==================== */

/**
 * test_calib_motor_e2e() - 基于 RK4 物理模型端到端测试离线相电阻 Rs 与相电感 Ls 辨识精度
 */
static void test_calib_motor_e2e(void)
{
	sim_pmsm_t sim;
	foc_svpwm_cfg_t svpwm_cfg;
	foc_calib_motor_t cal;
	foc_calib_motor_cfg_t ccfg;
	const foc_real_t dt = FOC_FROM_FLOAT(1.0f / 20000.0f);
	int step;
	bool finished = false;

	sim_pmsm_init(&sim, NULL);
	sim.pwm_enabled = true;
	foc_svpwm_default_cfg(&svpwm_cfg);
	foc_calib_motor_default_cfg(&ccfg);
	ccfg.test_current = FOC_R(2.5);
	ccfg.ls_test_v = FOC_R(2.0);
	foc_calib_motor_start(&cal, &ccfg);

	for (step = 0; step < 30000; step++) {
		foc_abc_t i_abc;
		foc_ab_t i_ab, u_ab;
		foc_pwm_duty_t duty;
		uint8_t sec;

		sim_pmsm_get_phase_currents(&sim, &i_abc);
		foc_clarke_3ph(&i_abc, &i_ab);
		if (foc_calib_motor_step(&cal, &i_ab, &u_ab, dt)) {
			finished = true;
			break;
		}
		(void)foc_svpwm_calc(&svpwm_cfg, &u_ab, FOC_FROM_FLOAT((float)sim.cfg.v_bus), &duty,
				     &sec);
		sim.duty = duty;
		sim_pmsm_step(&sim, 1.0 / 20000.0);
	}

	if (!finished || cal.stage != FOC_MCAL_DONE) {
		fprintf(stderr, "FAIL: calib_motor 未正常完成 (stage=%d)\n", (int)cal.stage);
		g_failures++;
		return;
	}
	check_near(FOC_TO_FLOAT(cal.rs_est), (float)sim.cfg.rs, (float)sim.cfg.rs * 0.08f,
		   "calib_motor Rs 辨识精度");
	check_near(FOC_TO_FLOAT(cal.ls_est), (float)sim.cfg.ld, (float)sim.cfg.ld * 0.20f,
		   "calib_motor Ls 辨识精度");
}

/* ==================== 3. 编码器方向与零偏对齐测试 ==================== */

/**
 * test_calib_encoder_e2e() - 端到端测试编码器安装方向检测、极对数校验与电角度零偏对齐精度
 */
static void test_calib_encoder_e2e(void)
{
	sim_pmsm_t sim;
	foc_svpwm_cfg_t svpwm_cfg;
	foc_calib_encoder_t cal;
	foc_calib_encoder_cfg_t ccfg;
	const foc_real_t dt = FOC_FROM_FLOAT(1.0f / 20000.0f);
	int step;
	bool finished = false;

	sim_pmsm_init(&sim, NULL);
	sim.mech_angle = 0.05;
	sim.pwm_enabled = true;
	foc_svpwm_default_cfg(&svpwm_cfg);
	foc_calib_encoder_default_cfg(&ccfg);
	ccfg.pole_pairs = sim.cfg.pole_pairs;
	ccfg.align_voltage = FOC_R(1.5);
	ccfg.align_time_s = FOC_R(0.15);
	ccfg.sweep_speed = FOC_R(12.0);
	foc_calib_encoder_start(&cal, &ccfg);

	for (step = 0; step < 50000; step++) {
		uint32_t raw = sim_pmsm_get_encoder_count(&sim);
		float mech_f = (float)raw * 6.2831853f / (float)sim.cfg.encoder_cpr;
		foc_ab_t u_ab;
		foc_pwm_duty_t duty;
		uint8_t sec;

		if (foc_calib_encoder_step(&cal, FOC_FROM_FLOAT(mech_f), &u_ab, dt)) {
			finished = true;
			break;
		}
		(void)foc_svpwm_calc(&svpwm_cfg, &u_ab, FOC_FROM_FLOAT((float)sim.cfg.v_bus), &duty,
				     &sec);
		sim.duty = duty;
		sim_pmsm_step(&sim, 1.0 / 20000.0);
	}

	if (!finished || cal.stage != FOC_ECAL_DONE) {
		fprintf(stderr, "FAIL: calib_encoder 未正常完成 (stage=%d)\n", (int)cal.stage);
		g_failures++;
		return;
	}
	if (cal.detected_dir != 1 || !cal.pole_pairs_matched) {
		fprintf(stderr, "FAIL: calib_encoder 方向/极对数错误 (dir=%d, pp=%u)\n",
			(int)cal.detected_dir, (unsigned)cal.detected_pole_pairs);
		g_failures++;
	}
	check_near(wrap_angle_err(FOC_TO_FLOAT(cal.detected_elec_offset), 0.0f), 0.0f, 0.15f,
		   "calib_encoder 零偏对齐精度");
}

/* ==================== 4. 正弦激励转动惯量 J 辨识测试 ==================== */

/**
 * test_calib_inertia_e2e() - 端到端测试正弦力矩激励与锁相解调辨识转动惯量 J 的精度
 */
static void test_calib_inertia_e2e(void)
{
	sim_pmsm_t sim;
	foc_calib_inertia_t cal;
	foc_calib_inertia_cfg_t ccfg;
	const float dt_med_f = 1.0f / 1000.0f;
	const foc_real_t dt_med = FOC_FROM_FLOAT(dt_med_f);
	float kt;
	int ms, k;
	bool finished = false;

	sim_pmsm_init(&sim, NULL);
	kt = 1.5f * (float)sim.cfg.pole_pairs * (float)sim.cfg.flux_linkage;
	foc_calib_inertia_default_cfg(&ccfg, kt);
	ccfg.iq_amp = FOC_R(1.5);
	ccfg.exc_freq_hz = 4.0f;
	ccfg.warmup_cycles = 2U;
	ccfg.measure_cycles = 6U;
	foc_calib_inertia_start(&cal, &ccfg);

	for (ms = 0; ms < 4000; ms++) {
		foc_real_t iq_cmd = FOC_ZERO;

		if (foc_calib_inertia_step(&cal, FOC_FROM_FLOAT((float)sim.mech_speed), &iq_cmd,
					   dt_med)) {
			finished = true;
			break;
		}
		/* 理想高带宽电流环下机械方程步进（验证锁相解调精度） */
		for (k = 0; k < 20; k++) {
			double te = (double)kt * (double)FOC_TO_FLOAT(iq_cmd);
			double accel =
			    (te - sim.cfg.friction_b * sim.mech_speed) / sim.cfg.inertia_j;

			sim.mech_speed += accel * (1.0 / 20000.0);
			sim.mech_angle += sim.mech_speed * (1.0 / 20000.0);
		}
	}

	if (!finished || cal.stage != FOC_ICAL_DONE) {
		fprintf(stderr, "FAIL: calib_inertia 未正常完成 (stage=%d)\n", (int)cal.stage);
		g_failures++;
		return;
	}
	check_near(cal.inertia_j, (float)sim.cfg.inertia_j, (float)sim.cfg.inertia_j * 0.10f,
		   "calib_inertia 转动惯量 J 辨识精度");
}

/* ==================== 5. 无电流采样电压型 FOC 闭环仿真测试 ==================== */

/**
 * vmodel_enc_init() - 电压型 FOC 测试专用编码器初始化回调桩
 * @ctx: sim_pmsm_t 仿真模型上下文指针（未使用）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t vmodel_enc_init(void *ctx)
{
	(void)ctx;
	return FOC_OK;
}

/**
 * vmodel_enc_read() - 电压型 FOC 测试专用编码器原始计数读取回调
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 * @raw: 输出单圈编码器计数值指针（范围 0 ~ CPR-1）
 * @valid: 输出有效标志指针（恒置为 true）
 *
 * Return: FOC_OK 表示读取成功
 */
static foc_err_t vmodel_enc_read(void *ctx, uint32_t *raw, bool *valid)
{
	*raw = sim_pmsm_get_encoder_count((const sim_pmsm_t *)ctx);
	*valid = true;
	return FOC_OK;
}

/**
 * vmodel_enc_cpr() - 电压型 FOC 测试专用编码器 CPR 查询回调
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 *
 * Return: 每圈计数脉冲数（单位：counts/rev）
 */
static uint32_t vmodel_enc_cpr(const void *ctx)
{
	return ((const sim_pmsm_t *)ctx)->cfg.encoder_cpr;
}

/**
 * test_voltage_model_closedloop() - 验证无电流采样硬件下电压型 FOC 速度抗扰与 S 型位置规划跟踪
 */
static void test_voltage_model_closedloop(void)
{
	/* 模拟无电流采样电阻硬件：get_phase_currents 置 NULL，全靠电机稳态模型前馈驱动 */
	static const foc_hal_adc_ops_t k_no_curr_adc_ops = {.init = sim_adc_init,
							    .get_phase_currents = NULL,
							    .get_vbus = sim_adc_get_vbus,
							    .get_temp_mos = sim_adc_get_temp,
							    .get_temp_motor = sim_adc_get_temp};
	static const foc_hal_encoder_ops_t k_enc_ops = {
	    .init = vmodel_enc_init, .read_raw_count = vmodel_enc_read, .get_cpr = vmodel_enc_cpr};
	sim_pmsm_t sim;
	foc_encoder_t enc;
	foc_encoder_cfg_t ecfg;
	foc_motor_t motor;
	foc_controller_cfg_t cfg;

	sim_pmsm_init(&sim, NULL);
	foc_encoder_default_cfg(&ecfg);
	ecfg.hal.ctx = &sim;
	ecfg.hal.ops = &k_enc_ops;
	ecfg.pole_pairs = sim.cfg.pole_pairs;
	foc_encoder_init(&enc, &ecfg);

	foc_controller_default_cfg(&cfg);
	cfg.motor_param.pole_pairs = sim.cfg.pole_pairs;
	cfg.motor_param.rs = FOC_FROM_FLOAT((float)sim.cfg.rs);
	cfg.motor_param.ld = FOC_FROM_FLOAT((float)sim.cfg.ld);
	cfg.motor_param.lq = FOC_FROM_FLOAT((float)sim.cfg.lq);
	cfg.motor_param.flux_linkage = FOC_FROM_FLOAT((float)sim.cfg.flux_linkage);
	cfg.motor_param.i_max = FOC_R(15.0);
	cfg.hal_pwm.ctx = &sim;
	cfg.hal_pwm.ops = &k_sim_pwm_ops;
	cfg.hal_adc.ctx = &sim;
	cfg.hal_adc.ops = &k_no_curr_adc_ops;
	cfg.sensor = foc_encoder_as_sensor(&enc);
	foc_controller_init(&motor, &cfg);
	foc_controller_set_voltage_model(&motor, true);

	/* 1. 速度闭环 35 rad/s + 突加 0.03 N*m 负载 */
	foc_set_mode(&motor, FOC_MODE_SPEED);
	foc_set_target_speed(&motor, FOC_R(35.0));
	foc_enable(&motor);
	run_ctrl_ms(&motor, &sim, 400);
	check_near((float)sim.mech_speed, 35.0f, 1.5f, "无电流环电压模型空载速度跟踪");

	sim.load_torque = 0.03;
	run_ctrl_ms(&motor, &sim, 400);
	check_near((float)sim.mech_speed, 35.0f, 2.0f, "无电流环电压模型带载抗扰");
	if (FOC_TO_FLOAT(motor.tel.i_dq.q) <= 0.1f) {
		fprintf(stderr, "FAIL: 无电流采样模式下稳态模型估算 Iq 异常 (iq=%.4f)\n",
			(double)FOC_TO_FLOAT(motor.tel.i_dq.q));
		g_failures++;
	}

	/* 2. S 型位置规划闭环跟踪 */
	sim.load_torque = 0.0;
	foc_set_mode(&motor, FOC_MODE_POSITION);
	foc_traj_init(&motor.ctrl.traj, FOC_R(25.0), FOC_R(80.0), FOC_R(80.0));
	motor.ctrl.traj.enabled = true;
	foc_traj_set_jerk(&motor.ctrl.traj, 600.0f);
	{
		float cur_pos = (float)sim.mech_angle;
		float tgt_pos = cur_pos + 6.0f;

		foc_set_target_pos(&motor, FOC_FROM_FLOAT(tgt_pos));
		run_ctrl_ms(&motor, &sim, 900);
		check_near((float)sim.mech_angle, tgt_pos, 0.15f, "无电流环电压模型 S 型位置跟踪");
	}
}

/**
 * main() - 无感切环、离线参数/编码器/惯量自校准与电压型 FOC 端到端测试入口
 *
 * Return: 全部测试用例通过返回 EXIT_SUCCESS，存在失败返回 EXIT_FAILURE
 */
/**
 * test_flying_start_catch_spin() - 验证高速自由滑行（50 rad/s）状态下飞车捕捉直接无冲击切入闭环
 */
static void test_flying_start_catch_spin(void)
{
#if FOC_ENABLE_FLYING_START
	static const foc_hal_encoder_ops_t k_enc_ops = {
	    .init = vmodel_enc_init, .read_raw_count = vmodel_enc_read, .get_cpr = vmodel_enc_cpr};
	sim_pmsm_t sim;
	foc_encoder_t enc;
	foc_encoder_cfg_t ecfg;
	foc_motor_t motor;
	foc_controller_cfg_t cfg;
	float peak_iq = 0.0f;
	int ms, k;

	sim_pmsm_init(&sim, NULL);
	/* 模拟电机已在 50 rad/s 高速自由滑行（PWM 关闭），此时下发使能指令 */
	sim.mech_speed = 50.0;
	foc_encoder_default_cfg(&ecfg);
	ecfg.hal.ctx = &sim;
	ecfg.hal.ops = &k_enc_ops;
	ecfg.pole_pairs = sim.cfg.pole_pairs;
	foc_encoder_init(&enc, &ecfg);

	foc_controller_default_cfg(&cfg);
	cfg.motor_param.pole_pairs = sim.cfg.pole_pairs;
	cfg.motor_param.rs = FOC_FROM_FLOAT((float)sim.cfg.rs);
	cfg.motor_param.ld = FOC_FROM_FLOAT((float)sim.cfg.ld);
	cfg.motor_param.lq = FOC_FROM_FLOAT((float)sim.cfg.lq);
	cfg.motor_param.flux_linkage = FOC_FROM_FLOAT((float)sim.cfg.flux_linkage);
	cfg.motor_param.i_max = FOC_R(15.0);
	cfg.hal_pwm.ctx = &sim;
	cfg.hal_pwm.ops = &k_sim_pwm_ops;
	cfg.hal_adc.ctx = &sim;
	cfg.hal_adc.ops = &k_sim_adc_ops;
	cfg.sensor = foc_encoder_as_sensor(&enc);
	cfg.fsm_cfg.use_sensorless_startup = true;
	cfg.fsm_cfg.enable_flying_start = true;
	cfg.fsm_cfg.flying_start_time_s = FOC_R(0.02);
	cfg.fsm_cfg.flying_start_min_elec_speed = FOC_R(40.0);

	foc_controller_init(&motor, &cfg);
	foc_ctrl_path_auto_tune_current(&motor.ctrl, &motor.param, FOC_R(400.0));
	foc_set_mode(&motor, FOC_MODE_SPEED);
	foc_set_target_speed(&motor, FOC_R(50.0));
	foc_enable(&motor);

	/* 推进 250 ms：应经历 20 ms FLYING_START 后跳过 ALIGN/OPENLOOP 直切 RUNNING，且无过流冲击
	 */
	for (ms = 0; ms < 250; ms++) {
		foc_controller_medium_tick(&motor, FOC_FROM_FLOAT(1.0f / 1000.0f));
		for (k = 0; k < 20; k++) {
			foc_controller_fast_tick(&motor, FOC_FROM_FLOAT(1.0f / 20000.0f));
			sim_pmsm_step(&sim, 1.0 / 20000.0);
			if (fabsf((float)sim.iq) > peak_iq)
				peak_iq = fabsf((float)sim.iq);
		}
	}

	if (motor.fsm.state != FOC_STATE_RUNNING) {
		fprintf(stderr, "FAIL: 飞车捕捉未能切入 RUNNING (state=%d)\n",
			(int)motor.fsm.state);
		g_failures++;
	}
	check_near((float)sim.mech_speed, 50.0f, 1.5f, "飞车启动稳态转速跟踪");
	if (peak_iq > 8.0f) {
		fprintf(stderr, "FAIL: 飞车切环冲击电流过大 (peak_iq=%.2f A)\n", (double)peak_iq);
		g_failures++;
	}
#endif
}

/* ==================== 7. 永磁体磁链 psi_f 恒速稳态辨识仿真测试 ==================== */

/**
 * test_calib_flux_e2e() - 在 RK4 PMSM 闭环恒速运行下端到端验证永磁磁链 psi_f 与 Kt 自动辨识精度
 */
static void test_calib_flux_e2e(void)
{
	static const foc_hal_encoder_ops_t k_enc_ops = {
	    .init = vmodel_enc_init, .read_raw_count = vmodel_enc_read, .get_cpr = vmodel_enc_cpr};
	sim_pmsm_t sim;
	foc_motor_t motor;
	foc_controller_cfg_t cfg;
	foc_encoder_t enc;
	foc_encoder_cfg_t ecfg;
	foc_calib_flux_t fcal;
	foc_calib_flux_cfg_t fcfg;
	const foc_real_t dt_fast = FOC_FROM_FLOAT(1.0f / 20000.0f);
	const foc_real_t dt_med = FOC_FROM_FLOAT(1.0f / 1000.0f);
	int ms, k;
	bool done = false;

	sim_pmsm_init(&sim, NULL);
	foc_encoder_default_cfg(&ecfg);
	ecfg.hal.ctx = &sim;
	ecfg.hal.ops = &k_enc_ops;
	ecfg.pole_pairs = sim.cfg.pole_pairs;
	ecfg.direction = 1;
	ecfg.elec_offset = FOC_ZERO;
	(void)foc_encoder_init(&enc, &ecfg);

	foc_controller_default_cfg(&cfg);
	cfg.motor_param.pole_pairs = sim.cfg.pole_pairs;
	cfg.motor_param.rs = FOC_FROM_FLOAT((float)sim.cfg.rs);
	cfg.motor_param.ld = FOC_FROM_FLOAT((float)sim.cfg.ld);
	cfg.motor_param.lq = FOC_FROM_FLOAT((float)sim.cfg.lq);
	/* 故意填入偏差 50% 的初始磁链，检验自动辨识纠偏能力 */
	cfg.motor_param.flux_linkage = FOC_FROM_FLOAT((float)sim.cfg.flux_linkage * 0.5f);
	cfg.motor_param.i_max = FOC_R(15.0);
	cfg.motor_param.speed_max = FOC_R(150.0);
	cfg.hal_pwm.ctx = &sim;
	cfg.hal_pwm.ops = &k_sim_pwm_ops;
	cfg.hal_adc.ctx = &sim;
	cfg.hal_adc.ops = &k_sim_adc_ops;
	cfg.sensor = foc_encoder_as_sensor(&enc);
	(void)foc_controller_init(&motor, &cfg);
	foc_ctrl_path_auto_tune_current(&motor.ctrl, &motor.param, FOC_R(500.0));

	foc_calib_flux_default_cfg(&fcfg, &motor.param);
	fcfg.target_mech_speed = FOC_R(40.0);
	fcfg.settle_time_s = FOC_R(0.3);
	fcfg.measure_time_s = FOC_R(0.4);
	foc_calib_flux_start(&fcal, &fcfg);

	(void)foc_set_mode(&motor, FOC_MODE_SPEED);
	foc_set_target_speed(&motor, fcfg.target_mech_speed);
	(void)foc_enable(&motor);

	for (ms = 0; ms < 1000; ms++) {
		foc_controller_medium_tick(&motor, dt_med);
		for (k = 0; k < 20; k++) {
			foc_controller_fast_tick(&motor, dt_fast);
			sim_pmsm_step(&sim, 1.0 / 20000.0);
		}
		if (foc_calib_flux_step(&fcal, &motor.tel.u_dq, &motor.tel.i_dq,
					motor.tel.elec_speed, dt_med)) {
			done = true;
			break;
		}
	}

	if (!done || fcal.stage != FOC_FCAL_DONE) {
		fprintf(stderr, "FAIL: calib_flux 未正常完成 (stage=%d)\n", (int)fcal.stage);
		g_failures++;
		return;
	}
	check_near(FOC_TO_FLOAT(fcal.flux_est), (float)sim.cfg.flux_linkage,
		   (float)sim.cfg.flux_linkage * 0.06f, "calib_flux 永磁磁链 psi_f 辨识精度");
	check_near(fcal.kt_est, 1.5f * (float)sim.cfg.pole_pairs * (float)sim.cfg.flux_linkage,
		   0.01f, "calib_flux 推导转矩常数 Kt 精度");
}

/**
 * main() - 无感切环、离线自校准、无电流环电压模型与飞车启动物理仿真测试入口
 *
 * Return: 全部通过返回 EXIT_SUCCESS，存在失败返回 EXIT_FAILURE
 */
int main(void)
{
	test_sensorless_startup(false);
	test_sensorless_startup(true);
	test_calib_motor_e2e();
	test_calib_encoder_e2e();
	test_calib_inertia_e2e();
	test_voltage_model_closedloop();
	test_flying_start_catch_spin();
	test_calib_flux_e2e();

	if (g_failures == 0) {
		printf("PASS: test_sensorless_calib [FOC_USE_FLOAT=%d, PATH=%d]\n", FOC_USE_FLOAT,
		       FOC_CTRL_PATH);
		return EXIT_SUCCESS;
	}
	fprintf(stderr, "FAILED: test_sensorless_calib (%d failures)\n", g_failures);
	return EXIT_FAILURE;
}
