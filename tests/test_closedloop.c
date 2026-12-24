/*
 * test_closedloop.c - 有感 FOC 完整三环闭环仿真验证（基于 RK4 PMSM 模型）
 *                         覆盖磁编码器与线性霍尔（3 路 120 度 / 2 路 90 度）两种电角度源
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "app/motor_app.h"
#include "tests/sim_pmsm.h"

static int g_failures = 0;
static bool g_sim_lhall_2ch = false;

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
		fprintf(stderr, "FAIL: %s (actual=%.4f, expected=%.4f, tol=%.4f)\n", msg,
			(double)actual, (double)expected, (double)tol);
		g_failures++;
	}
}

/* 对接 sim_pmsm_t 的仿真 HAL 回调 */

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

/**
 * sim_enc_init() - 仿真位置传感器初始化回调桩
 * @ctx: sim_pmsm_t 仿真模型上下文指针（未使用）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t sim_enc_init(void *ctx)
{
	(void)ctx;
	return FOC_OK;
}

/**
 * sim_enc_read_raw() - 从 PMSM 仿真模型读取单圈编码器原始计数值
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 * @raw: 输出单圈编码器原始计数值指针（范围 0 ~ CPR-1）
 * @valid: 输出有效标志指针（恒置为 true）
 *
 * Return: FOC_OK 表示读取成功
 */
static foc_err_t sim_enc_read_raw(void *ctx, uint32_t *raw, bool *valid)
{
	*raw = sim_pmsm_get_encoder_count((const sim_pmsm_t *)ctx);
	*valid = true;
	return FOC_OK;
}

/**
 * sim_enc_get_cpr() - 获取仿真电机配置的编码器每圈计数分辨率（CPR）
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 *
 * Return: 每圈计数脉冲数（单位：counts/rev）
 */
static uint32_t sim_enc_get_cpr(const void *ctx)
{
	return ((const sim_pmsm_t *)ctx)->cfg.encoder_cpr;
}

/**
 * sim_enc_read_lhall() - 从 PMSM 仿真模型读取当前电角度对应的线性霍尔 ADC 采样值
 * @ctx: sim_pmsm_t 仿真模型上下文指针
 * @ha: 输出 A 路线性霍尔 ADC 原始值指针
 * @hb: 输出 B 路线性霍尔 ADC 原始值指针
 * @hc: 输出 C 路线性霍尔 ADC 原始值指针
 *
 * Return: FOC_OK 表示读取成功
 */
static foc_err_t sim_enc_read_lhall(void *ctx, uint16_t *ha, uint16_t *hb, uint16_t *hc)
{
	sim_pmsm_get_linear_hall((const sim_pmsm_t *)ctx, g_sim_lhall_2ch, ha, hb, hc);
	return FOC_OK;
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

static const foc_hal_encoder_ops_t k_sim_enc_ops = {.init = sim_enc_init,
						    .read_raw_count = sim_enc_read_raw,
						    .get_cpr = sim_enc_get_cpr,
						    .read_hall_state = NULL,
						    .read_linear_hall = sim_enc_read_lhall};

/**
 * run_sim_ms() - 以 20 kHz 快环 + 1 kHz 中环推进 FOC 应用与 PMSM 物理模型仿真
 * @app: FOC 顶层应用实例指针
 * @sim: PMSM 仿真模型实例指针
 * @duration_ms: 仿真推进时长（单位：ms）
 */
static void run_sim_ms(foc_app_t *app, sim_pmsm_t *sim, int duration_ms)
{
	const double fast_dt = 1.0 / 20000.0;
	int ms, k;

	for (ms = 0; ms < duration_ms; ms++) {
		foc_app_medium_isr(app);
		for (k = 0; k < 20; k++) {
			foc_app_fast_isr(app);
			sim_pmsm_step(sim, fast_dt);
		}
	}
}

/**
 * run_closedloop_suite() - 运行单组电角度源的完整力矩、速度抗扰与多圈位置闭环仿真测试
 * @sensor_type: 电角度传感器类型（磁编码器或线性霍尔）
 * @lhall_mode: 线性霍尔通道拓扑模式（3 路 120° 或 2 路 90°）
 * @tag: 当前测试套组的日志标识字符串
 */
static void run_closedloop_suite(foc_elec_sensor_type_t sensor_type, foc_lhall_mode_t lhall_mode,
				 const char *tag)
{
	sim_pmsm_t sim;
	sim_pmsm_cfg_t sim_cfg;
	foc_app_t app;
	foc_app_hw_t hw;
	foc_real_t cur_pos, target_pos;

	g_sim_lhall_2ch = (lhall_mode == FOC_LHALL_2CH_90DEG);

	sim_pmsm_default_cfg(&sim_cfg);
	sim_pmsm_init(&sim, &sim_cfg);

	memset(&hw, 0, sizeof(hw));
	hw.hal_pwm.ctx = &sim;
	hw.hal_pwm.ops = &k_sim_pwm_ops;
	hw.hal_adc.ctx = &sim;
	hw.hal_adc.ops = &k_sim_adc_ops;
	hw.hal_encoder.ctx = &sim;
	hw.hal_encoder.ops = &k_sim_enc_ops;
	hw.comm.ctx = NULL;
	hw.comm.ops = NULL;
	hw.elec_sensor_type = sensor_type;
	hw.lhall_mode = lhall_mode;
	hw.fast_loop_hz = 20000.0f;
	hw.medium_loop_hz = 1000.0f;

	if (foc_app_init(&app, &hw) != FOC_OK) {
		fprintf(stderr, "FAIL [%s]: foc_app_init 初始化失败\n", tag);
		g_failures++;
		return;
	}

	app.motor.param.pole_pairs = sim_cfg.pole_pairs;
	app.motor.param.rs = FOC_FROM_FLOAT((float)sim_cfg.rs);
	app.motor.param.ld = FOC_FROM_FLOAT((float)sim_cfg.ld);
	app.motor.param.lq = FOC_FROM_FLOAT((float)sim_cfg.lq);
	app.motor.param.flux_linkage = FOC_FROM_FLOAT((float)sim_cfg.flux_linkage);
	foc_ctrl_path_auto_tune_current(&app.motor.ctrl, &app.motor.param, FOC_R(400.0));

	/* 1. 力矩（电流环 Iq）闭环验证 */
	(void)foc_set_mode(&app.motor, FOC_MODE_TORQUE_IQ);
	foc_set_target_iq(&app.motor, FOC_R(2.5));
	(void)foc_enable(&app.motor);
	sim.load_torque = 0.05;
	run_sim_ms(&app, &sim, 50);

	check_near((float)sim.id, 0.0f, 0.25f, tag);
	check_near((float)sim.iq, 2.5f, 0.25f, tag);

	/* 2. 速度闭环与负载阶跃抗扰动验证 */
	(void)foc_set_mode(&app.motor, FOC_MODE_SPEED);
	foc_set_target_speed(&app.motor, FOC_R(40.0));
	sim.load_torque = 0.05;
	run_sim_ms(&app, &sim, 400);
	check_near((float)sim.mech_speed, 40.0f, 1.5f, tag);

	sim.load_torque = 0.15;
	run_sim_ms(&app, &sim, 400);
	check_near((float)sim.mech_speed, 40.0f, 2.0f, tag);

	/* 3. 多圈位置闭环验证（正向转动一整圈） */
	sim.load_torque = 0.0;
	(void)foc_set_mode(&app.motor, FOC_MODE_POSITION);
	cur_pos =
	    foc_mul(FOC_FROM_INT(app.motor.tel.mech_turns), FOC_TWO_PI) + app.motor.tel.mech_angle;
	target_pos = cur_pos + FOC_R(6.2831853);
	foc_set_target_pos(&app.motor, target_pos);
	run_sim_ms(&app, &sim, 800);

	check_near((float)sim.mech_angle, FOC_TO_FLOAT(target_pos), 0.15f, tag);

	if (foc_fault_get_latched(&app.motor.fault) != FOC_FAULT_NONE) {
		fprintf(stderr, "FAIL [%s]: 仿真过程出现意外故障 0x%08lX\n", tag,
			(unsigned long)foc_fault_get_latched(&app.motor.fault));
		g_failures++;
	}
}

/**
 * main() - 有感 FOC 三环闭环仿真测试入口，依次覆盖磁编码器、3 路 120° 与 2 路 90° 线性霍尔
 *
 * Return: 全部闭环用例通过返回 EXIT_SUCCESS，存在失败返回 EXIT_FAILURE
 */
int main(void)
{
	run_closedloop_suite(FOC_ELEC_SENSOR_ENCODER, FOC_LHALL_3CH_120DEG, "磁编码器闭环");
	run_closedloop_suite(FOC_ELEC_SENSOR_LINEAR_HALL, FOC_LHALL_3CH_120DEG,
			     "三路120度线性霍尔闭环");
	run_closedloop_suite(FOC_ELEC_SENSOR_LINEAR_HALL, FOC_LHALL_2CH_90DEG,
			     "两路90度线性霍尔闭环");

	if (g_failures == 0) {
		printf("PASS: test_closedloop [FOC_USE_FLOAT=%d] (encoder + 3ch/2ch linear "
		       "hall)\n",
		       FOC_USE_FLOAT);
		return EXIT_SUCCESS;
	}
	fprintf(stderr, "FAILED: test_closedloop (%d failures)\n", g_failures);
	return EXIT_FAILURE;
}
