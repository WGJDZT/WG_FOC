/*
 * test_transform_svpwm.c - 数学库、Clarke/Park 变换、SVPWM 与 PID 单元测试
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "comm/can_mit.h"
#include "comm/scope.h"
#include "control/current_loop.h"
#include "control/harmonic_pr.h"
#include "control/pid.h"
#include "core/comp.h"
#include "core/controller.h"
#include "core/math_util.h"
#include "core/motor_model.h"
#include "core/single_shunt.h"
#include "core/svpwm.h"
#include "core/traj.h"
#include "core/transform.h"
#include "protection/blackbox.h"
#include "protection/monitor.h"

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
		fprintf(stderr, "FAIL: %s (actual=%.6f, expected=%.6f, tol=%.6f)\n", msg,
			(double)actual, (double)expected, (double)tol);
		g_failures++;
	}
}

/**
 * test_trig_and_wrap() - 单元测试快速正余弦查表精度及 2*pi / pi 角度归一化函数
 */
static void test_trig_and_wrap(void)
{
	int i;

	for (i = -720; i <= 720; i += 7) {
		float angle_f = (float)i * 3.14159265f / 180.0f;
		foc_real_t s, c;
		float sf, cf;

		foc_sin_cos(FOC_FROM_FLOAT(angle_f), &s, &c);
		sf = FOC_TO_FLOAT(s);
		cf = FOC_TO_FLOAT(c);
		check_near(sf, sinf(angle_f), 3e-3f, "foc_sin_cos sin 精度");
		check_near(cf, cosf(angle_f), 3e-3f, "foc_sin_cos cos 精度");
		check_near(sf * sf + cf * cf, 1.0f, 4e-3f, "sin^2 + cos^2 == 1");
	}
	check_near(FOC_TO_FLOAT(foc_wrap_2pi(FOC_R(-0.5))), 6.2831853f - 0.5f, 1e-4f,
		   "wrap_2pi 负角归一化");
	check_near(FOC_TO_FLOAT(foc_wrap_pi(FOC_R(3.14159265 + 0.3))), -3.14159265f + 0.3f, 1e-4f,
		   "wrap_pi 溢出归一化");
}

/**
 * test_clarke_park_invertibility() - 单元测试 Clarke/Park 正反变换一致性与可逆精度
 */
static void test_clarke_park_invertibility(void)
{
	int i;

	for (i = 0; i < 360; i += 15) {
		float theta_f = (float)i * 3.14159265f / 180.0f;
		foc_abc_t abc = {.a = FOC_FROM_FLOAT(5.0f * cosf(theta_f)),
				 .b = FOC_FROM_FLOAT(5.0f * cosf(theta_f - 2.0943951f)),
				 .c = FOC_FROM_FLOAT(5.0f * cosf(theta_f + 2.0943951f))};
		foc_ab_t ab3, ab2, ab_back;
		foc_real_t s, c;
		foc_dq_t dq;
		foc_abc_t abc_back;

		foc_clarke_3ph(&abc, &ab3);
		foc_clarke_2ph(abc.a, abc.b, &ab2);
		check_near(FOC_TO_FLOAT(ab3.alpha), FOC_TO_FLOAT(ab2.alpha), 1e-3f,
			   "Clarke 3ph 与 2ph alpha 一致性");
		check_near(FOC_TO_FLOAT(ab3.beta), FOC_TO_FLOAT(ab2.beta), 1e-3f,
			   "Clarke 3ph 与 2ph beta 一致性");

		foc_sin_cos(FOC_FROM_FLOAT(theta_f), &s, &c);
		foc_park(&ab3, s, c, &dq);
		check_near(FOC_TO_FLOAT(dq.d), 5.0f, 3e-2f, "Park d 轴对齐幅值");
		check_near(FOC_TO_FLOAT(dq.q), 0.0f, 3e-2f, "Park q 轴对齐为零");

		foc_inv_park(&dq, s, c, &ab_back);
		check_near(FOC_TO_FLOAT(ab_back.alpha), FOC_TO_FLOAT(ab3.alpha), 3e-2f,
			   "Inv-Park alpha 可逆性");
		check_near(FOC_TO_FLOAT(ab_back.beta), FOC_TO_FLOAT(ab3.beta), 3e-2f,
			   "Inv-Park beta 可逆性");

		foc_inv_clarke(&ab_back, &abc_back);
		check_near(FOC_TO_FLOAT(abc_back.a), FOC_TO_FLOAT(abc.a), 3e-2f, "Inv-Clarke a");
		check_near(FOC_TO_FLOAT(abc_back.b), FOC_TO_FLOAT(abc.b), 3e-2f, "Inv-Clarke b");
		check_near(FOC_TO_FLOAT(abc_back.c), FOC_TO_FLOAT(abc.c), 3e-2f, "Inv-Clarke c");
	}
}

/**
 * test_svpwm_sectors_and_line_voltage() - 单元测试 SVPWM 全 6 扇区遍历与等效相电压还原精度
 */
static void test_svpwm_sectors_and_line_voltage(void)
{
	const float v_bus_f = 24.0f;
	const float v_mag_f = v_bus_f * 0.57735027f * 0.9f;
	foc_svpwm_cfg_t cfg;
	uint8_t seen_mask = 0U;
	int deg;

	foc_svpwm_default_cfg(&cfg);
	cfg.duty_min = FOC_ZERO;
	cfg.duty_max = FOC_ONE;

	for (deg = 5; deg < 360; deg += 10) {
		float rad = (float)deg * 3.14159265f / 180.0f;
		foc_ab_t u_ab = {.alpha = FOC_FROM_FLOAT(v_mag_f * cosf(rad)),
				 .beta = FOC_FROM_FLOAT(v_mag_f * sinf(rad))};
		foc_pwm_duty_t duty;
		uint8_t sector = 0U;
		foc_err_t err =
		    foc_svpwm_calc(&cfg, &u_ab, FOC_FROM_FLOAT(v_bus_f), &duty, &sector);
		float da, db, dc, v_avg;
		foc_abc_t v_phase;
		foc_ab_t v_ab_out;

		if (err != FOC_OK || sector < 1U || sector > 6U) {
			fprintf(stderr, "FAIL: SVPWM 返回错误或非法扇区 (deg=%d)\n", deg);
			g_failures++;
			continue;
		}
		seen_mask |= (uint8_t)(1U << sector);

		/* 由三相占空比反算等效相电压并检验 alpha/beta 还原精度 */
		da = FOC_TO_FLOAT(duty.ta);
		db = FOC_TO_FLOAT(duty.tb);
		dc = FOC_TO_FLOAT(duty.tc);
		v_avg = (da + db + dc) * (1.0f / 3.0f) * v_bus_f;
		v_phase.a = FOC_FROM_FLOAT(da * v_bus_f - v_avg);
		v_phase.b = FOC_FROM_FLOAT(db * v_bus_f - v_avg);
		v_phase.c = FOC_FROM_FLOAT(dc * v_bus_f - v_avg);
		foc_clarke_3ph(&v_phase, &v_ab_out);
		check_near(FOC_TO_FLOAT(v_ab_out.alpha), FOC_TO_FLOAT(u_ab.alpha), 5e-3f,
			   "SVPWM 重构 u_alpha");
		check_near(FOC_TO_FLOAT(v_ab_out.beta), FOC_TO_FLOAT(u_ab.beta), 5e-3f,
			   "SVPWM 重构 u_beta");
	}

	if (seen_mask != 0x7EU) {
		fprintf(stderr, "FAIL: 未遍历全部 6 个 SVPWM 扇区 (mask=0x%02X)\n", seen_mask);
		g_failures++;
	}
}

/**
 * test_pid_step_response() - 单元测试一阶惯性对象下 PID 控制器的单位阶跃稳态跟踪精度
 */
static void test_pid_step_response(void)
{
	const float dt = 0.001f;
	foc_pid_t pid;
	float y = 0.0f;
	int i;

	foc_pid_init(&pid, FOC_R(2.0), FOC_R(20.0), FOC_ZERO, FOC_R(-10.0), FOC_R(10.0));
	for (i = 0; i < 2000; i++) {
		foc_real_t u =
		    foc_pid_step(&pid, FOC_ONE, FOC_FROM_FLOAT(y), FOC_ZERO, FOC_FROM_FLOAT(dt));

		y += (FOC_TO_FLOAT(u) - y) * dt * 10.0f;
	}
	check_near(y, 1.0f, 2e-2f, "PID 阶跃稳态跟踪");
}

/**
 * test_compensation_algorithms() - 单元测试死区补偿、静/库仑/粘滞摩擦前馈与齿槽转矩查表插值
 */
static void test_compensation_algorithms(void)
{
	foc_comp_t comp;
	foc_svpwm_cfg_t svpwm_cfg;
	foc_pwm_duty_t duty = {FOC_HALF, FOC_HALF, FOC_HALF};
	foc_abc_t i_abc = {FOC_R(2.0), FOC_R(-2.0), FOC_ZERO};
	int8_t cog_lut[FOC_ANTICOG_LUT_SIZE];
	size_t i;
	foc_real_t iq_f, iq_c;

	foc_comp_init(&comp);
	foc_svpwm_default_cfg(&svpwm_cfg);

	/* 1. 死区补偿：500 ns @ 20 kHz => 占空比补偿 0.01 */
	foc_comp_set_deadtime(&comp, &svpwm_cfg, true, 500.0f, 20000.0f, FOC_R(0.2));
	foc_svpwm_deadtime_comp(&svpwm_cfg, &i_abc, &duty);
	check_near(FOC_TO_FLOAT(duty.ta), 0.51f, 2e-3f, "死区补偿正电流增量");
	check_near(FOC_TO_FLOAT(duty.tb), 0.49f, 2e-3f, "死区补偿负电流减量");
	check_near(FOC_TO_FLOAT(duty.tc), 0.50f, 2e-3f, "死区补偿零电流无跳变");

	/* 2. 静摩擦 + 库仑 + 粘滞摩擦补偿 */
	foc_comp_set_friction(&comp, true, FOC_R(0.6), FOC_R(0.3), FOC_R(0.01), FOC_R(0.5));
	iq_f = foc_comp_calc_friction_iq(&comp.friction, FOC_ZERO, FOC_R(1.0));
	check_near(FOC_TO_FLOAT(iq_f), 0.6f, 2e-2f, "静止意图正向启动静摩擦突破前馈");
	iq_f = foc_comp_calc_friction_iq(&comp.friction, FOC_R(10.0), FOC_ZERO);
	check_near(FOC_TO_FLOAT(iq_f), 0.4f, 2e-2f, "运动状态库仑+粘滞摩擦前馈");

	/* 3. 齿槽转矩查找表与单圈线性插值 */
	for (i = 0U; i < FOC_ANTICOG_LUT_SIZE; i++) {
		float ang = (float)i * 6.2831853f / (float)FOC_ANTICOG_LUT_SIZE;

		cog_lut[i] = (int8_t)lrintf(127.0f * sinf(ang));
	}
	foc_comp_anticog_set_table(&comp.anticog, cog_lut, sizeof(cog_lut), FOC_R(1.0));
	comp.anticog.enabled = true;
	iq_c = foc_comp_calc_anticog_iq(&comp.anticog, FOC_HALF_PI);
	check_near(FOC_TO_FLOAT(iq_c), 1.0f, 3e-2f, "齿槽补偿 pi/2 峰值插值");
	iq_c = foc_comp_calc_anticog_iq(&comp.anticog, FOC_R(4.71238898));
	check_near(FOC_TO_FLOAT(iq_c), -1.0f, 3e-2f, "齿槽补偿 3*pi/2 谷值插值");
}

/**
 * pos_to_rad_d() - 将多圈位置结构体展开为双精度累计机械弧度
 * @p: 多圈位置结构体只读指针（包含整圈数 turns 与单圈角 angle）
 *
 * Return: 展开后的累计机械角度（单位：rad）
 */
static double pos_to_rad_d(const foc_pos_t *p)
{
	return (double)p->turns * 6.28318530717958647692 + (double)FOC_TO_FLOAT(p->angle);
}

/**
 * test_scurve_and_trapezoid_traj() - 单元测试梯形与 S 型加加速度受限轨迹规划的到位精度与超调
 */
static void test_scurve_and_trapezoid_traj(void)
{
	const struct {
		float jerk;
		int32_t turns;
		float ang;
		const char *name;
	} cases[] = {
	    {0.0f, 3, 1.15f, "T型长行程"},	    {500.0f, 3, 1.15f, "S型小Jerk长行程"},
	    {2000.0f, 3, 1.15f, "S型中Jerk长行程"}, {500.0f, 0, 1.0f, "S型短行程三角形减速"},
	    {800.0f, -2, 3.0f, "S型反向运动"},
	};
	size_t c;

	for (c = 0U; c < sizeof(cases) / sizeof(cases[0]); c++) {
		foc_traj_t traj;
		foc_pos_t tgt = foc_pos_make(cases[c].turns, FOC_FROM_FLOAT(cases[c].ang));
		double tgt_rad = pos_to_rad_d(&tgt);
		double max_over = 0.0;
		int i;

		foc_traj_init(&traj, FOC_R(30.0), FOC_R(100.0), FOC_R(100.0));
		traj.enabled = true;
		foc_traj_set_jerk(&traj, cases[c].jerk);

		for (i = 0; i < 3000; i++) {
			double p, over;

			foc_traj_step(&traj, &tgt, FOC_R(0.001));
			p = pos_to_rad_d(&traj.pos);
			over = (tgt_rad >= 0.0) ? (p - tgt_rad) : (tgt_rad - p);
			if (over > max_over)
				max_over = over;
		}
		check_near((float)pos_to_rad_d(&traj.pos), (float)tgt_rad, 2e-3f, cases[c].name);
		check_near(FOC_TO_FLOAT(traj.vel), 0.0f, 2e-3f, cases[c].name);
		if (max_over > ((cases[c].jerk > 0.0f) ? 0.01 : 0.02)) {
			fprintf(stderr, "FAIL: %s 超调超限 (max_over=%.6f)\n", cases[c].name,
				max_over);
			g_failures++;
		}
	}
}

static foc_real_t g_test_motor_temp = FOC_R(25.0);

/**
 * stub_get_motor_temp() - 返回测试可控电机绕组温度的 ADC 回调桩
 * @ctx: ADC 上下文指针（未使用）
 *
 * Return: 当前测试设定的电机温度 g_test_motor_temp（单位：°C）
 */
static foc_real_t stub_get_motor_temp(void *ctx)
{
	(void)ctx;
	return g_test_motor_temp;
}

/**
 * test_thermal_derating_and_rs_temp_comp() - 单元测试温升线性软降额曲线与定子铜阻 Rs 在线温补
 */
static void test_thermal_derating_and_rs_temp_comp(void)
{
	/* 1. 温升软降额线性曲线验证 */
	foc_monitor_t mon;
	foc_monitor_cfg_t mcfg;
	foc_fault_mgr_t fault;
	foc_telemetry_t tel;

	foc_monitor_default_cfg(&mcfg);
	mcfg.temp_mos_max = FOC_R(100.0);
	mcfg.temp_motor_max = FOC_R(120.0);
	mcfg.temp_derate_span = FOC_R(20.0);
	foc_monitor_init(&mon, &mcfg);
	foc_fault_init(&fault);
	memset(&tel, 0, sizeof(tel));
	tel.v_bus = FOC_R(24.0);

	tel.temp_mos = FOC_R(60.0);
	tel.temp_motor = FOC_R(60.0);
	foc_monitor_medium_check(&mon, &fault, &tel, FOC_ZERO, true, true, FOC_R(0.001));
	check_near(FOC_TO_FLOAT(mon.thermal_derate_scale), 1.0f, 1e-3f, "低温满额输出");

	tel.temp_mos = FOC_R(90.0); /* 距离 100°C 上限 10°C = 50% 降额区间 -> scale = 0.6 */
	foc_monitor_medium_check(&mon, &fault, &tel, FOC_ZERO, true, true, FOC_R(0.001));
	check_near(FOC_TO_FLOAT(mon.thermal_derate_scale), 0.6f, 2e-2f, "温升中段线性软降额");

	tel.temp_mos = FOC_R(99.0);
	foc_monitor_medium_check(&mon, &fault, &tel, FOC_ZERO, true, true, FOC_R(0.001));
	check_near(FOC_TO_FLOAT(mon.thermal_derate_scale), 0.24f, 3e-2f,
		   "逼近过温上限软降额至底线");

	/* 2. 定子铜阻 Rs 温度在线补偿验证 */
#if FOC_ENABLE_RS_TEMP_COMP
	{
		static const foc_hal_adc_ops_t adc_ops = {.get_temp_motor = stub_get_motor_temp};
		foc_motor_t motor;
		foc_controller_cfg_t ccfg;

		foc_controller_default_cfg(&ccfg);
		ccfg.motor_param.rs = FOC_R(1.0);
		ccfg.hal_adc.ops = &adc_ops;
		foc_controller_init(&motor, &ccfg);

		g_test_motor_temp = FOC_R(25.0);
		foc_controller_medium_tick(&motor, FOC_R(0.001));
		check_near(FOC_TO_FLOAT(foc_controller_get_rs_effective(&motor)), 1.0f, 1e-3f,
			   "Rs 25°C 参考点");

		g_test_motor_temp = FOC_R(100.0); /* 1 + 0.00393 * 75 = 1.29475 */
		foc_controller_medium_tick(&motor, FOC_R(0.001));
		check_near(FOC_TO_FLOAT(foc_controller_get_rs_effective(&motor)), 1.29475f, 5e-3f,
			   "Rs 100°C 铜阻在线温补");

		g_test_motor_temp = FOC_R(250.0); /* 超出温差上限，安全钳位至 1.65x */
		foc_controller_medium_tick(&motor, FOC_R(0.001));
		check_near(FOC_TO_FLOAT(foc_controller_get_rs_effective(&motor)), 1.6288f, 3e-2f,
			   "Rs 极端温度安全限幅");
	}
#endif
}

typedef struct {
	uint8_t buf[512];
	size_t len;
	uint32_t tx_calls;
} scope_mock_tx_t;

/**
 * scope_mock_write() - 模拟示波器串口发送回调，记录发送字节与调用次数
 * @ctx: scope_mock_tx_t 模拟发送缓冲区上下文指针
 * @data: 待发送字节数组指针
 * @len: 待发送字节长度（单位：byte）
 *
 * Return: 本次接收处理的字节数（固定返回 len）
 */
static size_t scope_mock_write(void *ctx, const uint8_t *data, size_t len)
{
	scope_mock_tx_t *tx = (scope_mock_tx_t *)ctx;

	if (tx->len + len <= sizeof(tx->buf)) {
		memcpy(&tx->buf[tx->len], data, len);
		tx->len += len;
	}
	tx->tx_calls++;
	return len;
}

/**
 * test_scope_spsc_ring() - 单元测试 VOFA+ JustFloat SPSC 环形缓冲满队丢帧计数与批量排空
 */
static void test_scope_spsc_ring(void)
{
	static const foc_comm_ops_t comm_ops = {.send = scope_mock_write};
	scope_mock_tx_t tx;
	foc_comm_if_t comm = {.ops = &comm_ops, .ctx = &tx};
	foc_scope_t scope;
	foc_real_t vals[2];
	uint32_t i;

	memset(&tx, 0, sizeof(tx));
	foc_scope_init(&scope, comm, 1U);

	/* 连续写入 FOC_SCOPE_RING_DEPTH + 2 帧：前 DEPTH 帧入队，后 2 帧计入丢帧 */
	for (i = 0U; i < (uint32_t)FOC_SCOPE_RING_DEPTH + 2U; i++) {
		vals[0] = FOC_FROM_INT((int32_t)i);
		vals[1] = FOC_FROM_INT((int32_t)(i * 10U));
		foc_scope_capture(&scope, vals, 2U);
	}
	if (scope.dropped_frames != 2U) {
		fprintf(stderr, "FAIL: VOFA+ SPSC 满队丢帧计数错误 (got=%u, exp=2)\n",
			scope.dropped_frames);
		g_failures++;
	}

	/* 慢环一次 flush 批量排空全部有效帧（每帧 2*4 + 4 = 12 字节） */
	foc_scope_flush(&scope);
	if (tx.tx_calls != (uint32_t)FOC_SCOPE_RING_DEPTH ||
	    tx.len != (size_t)FOC_SCOPE_RING_DEPTH * 12U) {
		fprintf(stderr, "FAIL: VOFA+ SPSC 批量排空帧数/字节数不符 (calls=%u, len=%zu)\n",
			tx.tx_calls, tx.len);
		g_failures++;
	}
	/* 校验首帧尾标记 00 00 80 7f */
	if (tx.len >= 12U && !(tx.buf[8] == 0x00U && tx.buf[9] == 0x00U && tx.buf[10] == 0x80U &&
			       tx.buf[11] == 0x7FU)) {
		fprintf(stderr, "FAIL: VOFA+ JustFloat 帧尾校验失败\n");
		g_failures++;
	}
}

/**
 * test_motor_model_and_voltage_envelope() - 单元测试电机稳态电压/电流互解可逆性与安全电压包络限幅
 */
static void test_motor_model_and_voltage_envelope(void)
{
	foc_motor_param_t p;
	foc_dq_t i_ref, u_dq, i_est;
	float zq_exp, uq_lim_exp;

	memset(&p, 0, sizeof(p));
	p.rs = FOC_R(0.5);
	p.ld = FOC_R(0.001);
	p.lq = FOC_R(0.001);
	p.flux_linkage = FOC_R(0.01);
	p.i_max = FOC_R(6.0);
	p.v_max = FOC_R(12.0);

	/* 1. 前馈电压解算与稳态电流反解可逆性验证 */
	i_ref.d = FOC_R(-1.0);
	i_ref.q = FOC_R(3.0);
	foc_motor_model_calc_vdq(&p, &i_ref, FOC_R(250.0), FOC_R(24.0), &u_dq);
	foc_motor_model_est_idq(&p, &u_dq, FOC_R(250.0), &i_est);
	check_near(FOC_TO_FLOAT(i_est.d), -1.0f, 3e-2f, "电机模型 Id 前馈/反解闭环一致");
	check_near(FOC_TO_FLOAT(i_est.q), 3.0f, 3e-2f, "电机模型 Iq 前馈/反解闭环一致");

	/* 2. 堵转（we = 0）安全电压包络限幅：Uq 必须被压在 I_max * Rs = 3.0 V */
	u_dq.d = FOC_ZERO;
	u_dq.q = FOC_R(12.0);
	foc_motor_model_limit_vdq(&p, p.i_max, FOC_ZERO, FOC_R(24.0), &u_dq);
	check_near(FOC_TO_FLOAT(u_dq.q), 3.0f, 2e-2f, "堵转安全电压包络防过流限幅");

	/* 3. 高速（we = 200 rad/s）安全电压窗口随反电动势 Eq = 2.0 V 自动平移 */
	u_dq.d = FOC_ZERO;
	u_dq.q = FOC_R(12.0);
	foc_motor_model_limit_vdq(&p, p.i_max, FOC_R(200.0), FOC_R(24.0), &u_dq);
	zq_exp = sqrtf(0.5f * 0.5f + 0.2f * 0.2f);
	uq_lim_exp = 2.0f + 6.0f * zq_exp;
	check_near(FOC_TO_FLOAT(u_dq.q), uq_lim_exp, 3e-2f, "高速反电势平移安全电压包络");
}

/**
 * test_phase_loss_protection() - 验证三相电流零序不平衡与断相去抖保护触发逻辑
 */
static void test_phase_loss_protection(void)
{
	foc_monitor_t mon;
	foc_monitor_cfg_t mcfg;
	foc_fault_mgr_t fault;
	foc_telemetry_t tel;
	int i;

	foc_monitor_default_cfg(&mcfg);
	mcfg.phase_unbal_limit = FOC_R(2.0);
	mcfg.phase_loss_time_s = FOC_R(0.05);
	foc_monitor_init(&mon, &mcfg);
	foc_fault_init(&fault);
	memset(&tel, 0, sizeof(tel));
	tel.v_bus = FOC_R(24.0);
	tel.temp_mos = FOC_R(40.0);
	tel.temp_motor = FOC_R(40.0);

	/* 1. 三相平衡电流不应误报断相 */
	tel.i_abc.a = FOC_R(3.0);
	tel.i_abc.b = FOC_R(-1.5);
	tel.i_abc.c = FOC_R(-1.5);
	for (i = 0; i < 80; i++)
		foc_monitor_medium_check(&mon, &fault, &tel, FOC_ZERO, true, true, FOC_R(0.001));
	if ((foc_fault_get_latched(&fault) & FOC_FAULT_PHASE_LOSS) != 0UL) {
		fprintf(stderr, "FAIL: 平衡电流误触发断相保护\n");
		g_failures++;
	}

	/* 2. 单相断线（零序和 = 3.0 A > 2.0 A）持续 55 ms 应锁存致命断相故障 */
	tel.i_abc.a = FOC_R(3.0);
	tel.i_abc.b = FOC_ZERO;
	tel.i_abc.c = FOC_ZERO;
	for (i = 0; i < 55; i++)
		foc_monitor_medium_check(&mon, &fault, &tel, FOC_ZERO, true, true, FOC_R(0.001));
	if ((foc_fault_get_latched(&fault) & FOC_FAULT_PHASE_LOSS) == 0UL ||
	    !foc_fault_has_fatal(&fault)) {
		fprintf(stderr, "FAIL: 三相不平衡断相故障未触发\n");
		g_failures++;
	}
}

/**
 * test_single_shunt_shift_and_reconstruct() - 验证单电阻非对称移相均值守恒与三相电流重构精度
 */
static void test_single_shunt_shift_and_reconstruct(void)
{
#if FOC_ENABLE_SINGLE_SHUNT
	foc_pwm_duty_t duty_in = {FOC_R(0.51), FOC_R(0.50), FOC_R(0.49)};
	foc_single_shunt_win_t win;
	foc_abc_t i_abc;
	float avg_a, avg_b, avg_c, w1_l, w2_l;

	foc_single_shunt_calc_window(&duty_in, FOC_R(0.06), &win);
	if (!win.shifted || win.idx_max != 0U || win.idx_mid != 1U || win.idx_min != 2U) {
		fprintf(stderr, "FAIL: 单电阻移相标志或相序排序错误\n");
		g_failures++;
	}

	/* 校验左/右半周期平均占空比严格守恒（零基波电压畸变） */
	avg_a = 0.5f * (FOC_TO_FLOAT(win.duty_left.ta) + FOC_TO_FLOAT(win.duty_right.ta));
	avg_b = 0.5f * (FOC_TO_FLOAT(win.duty_left.tb) + FOC_TO_FLOAT(win.duty_right.tb));
	avg_c = 0.5f * (FOC_TO_FLOAT(win.duty_left.tc) + FOC_TO_FLOAT(win.duty_right.tc));
	check_near(avg_a, 0.51f, 1e-3f, "单电阻 A 相平均占空比守恒");
	check_near(avg_b, 0.50f, 1e-3f, "单电阻 B 相平均占空比守恒");
	check_near(avg_c, 0.49f, 1e-3f, "单电阻 C 相平均占空比守恒");

	/* 校验左半周期两有效窗口均已扩宽至 >= 0.06 */
	w1_l = FOC_TO_FLOAT(win.duty_left.ta) - FOC_TO_FLOAT(win.duty_left.tb);
	w2_l = FOC_TO_FLOAT(win.duty_left.tb) - FOC_TO_FLOAT(win.duty_left.tc);
	if (w1_l < 0.059f || w2_l < 0.059f) {
		fprintf(stderr, "FAIL: 单电阻左半周期有效窗口未达标 (w1=%.4f, w2=%.4f)\n",
			(double)w1_l, (double)w2_l);
		g_failures++;
	}

	/* 校验双采样电流重构（+i_a = 4.0 A, -i_c = 2.5 A => i_b = -1.5 A） */
	foc_single_shunt_reconstruct(&win, FOC_R(4.0), FOC_R(2.5), &i_abc);
	check_near(FOC_TO_FLOAT(i_abc.a), 4.0f, 1e-3f, "单电阻重构 Ia");
	check_near(FOC_TO_FLOAT(i_abc.b), -1.5f, 1e-3f, "单电阻重构 Ib");
	check_near(FOC_TO_FLOAT(i_abc.c), -2.5f, 1e-3f, "单电阻重构 Ic");
#endif
}

/**
 * test_can_mit_codec() - 验证机器人关节 CAN 8 字节 MIT 运控协议特殊帧与阻抗指令往返编解码
 */
static void test_can_mit_codec(void)
{
#if FOC_ENABLE_CAN_MIT
	static const uint8_t k_en_frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
	static const uint8_t k_dis_frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
	static const uint8_t k_zero_frame[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
	foc_can_mit_cfg_t cfg;
	foc_can_mit_cmd_t tx_cmd, rx_cmd;
	uint8_t buf[8], fb[8];

	foc_can_mit_default_cfg(&cfg, 0x05U, 0.12f);
	if (foc_can_mit_unpack_cmd(&cfg, k_en_frame, &rx_cmd) != FOC_CAN_MIT_FRAME_ENABLE ||
	    foc_can_mit_unpack_cmd(&cfg, k_dis_frame, &rx_cmd) != FOC_CAN_MIT_FRAME_DISABLE ||
	    foc_can_mit_unpack_cmd(&cfg, k_zero_frame, &rx_cmd) != FOC_CAN_MIT_FRAME_SET_ZERO) {
		fprintf(stderr, "FAIL: CAN MIT 特殊命令帧识别失败\n");
		g_failures++;
	}

	tx_cmd.pos_rad = -3.25f;
	tx_cmd.vel_rad_s = 12.4f;
	tx_cmd.kp_nm_rad = 85.0f;
	tx_cmd.kd_nm_s_rad = 1.25f;
	tx_cmd.torque_ff_nm = -4.5f;
	foc_can_mit_pack_cmd(&cfg, &tx_cmd, buf);
	if (foc_can_mit_unpack_cmd(&cfg, buf, &rx_cmd) != FOC_CAN_MIT_FRAME_CONTROL) {
		fprintf(stderr, "FAIL: CAN MIT 控制帧识别失败\n");
		g_failures++;
	}
	check_near(rx_cmd.pos_rad, tx_cmd.pos_rad, 1e-2f, "CAN MIT pos 编解码");
	check_near(rx_cmd.vel_rad_s, tx_cmd.vel_rad_s, 3e-2f, "CAN MIT vel 编解码");
	check_near(rx_cmd.kp_nm_rad, tx_cmd.kp_nm_rad, 0.3f, "CAN MIT kp 编解码");
	check_near(rx_cmd.kd_nm_s_rad, tx_cmd.kd_nm_s_rad, 1e-2f, "CAN MIT kd 编解码");
	check_near(rx_cmd.torque_ff_nm, tx_cmd.torque_ff_nm, 3e-2f, "CAN MIT torque 编解码");

	foc_can_mit_pack_feedback(&cfg, 1.5f, -2.0f, 3.0f, 52.0f, 0x04U, fb);
	if (fb[0] != 0x05U || fb[6] != 52U || fb[7] != 0x04U) {
		fprintf(stderr, "FAIL: CAN MIT 反馈帧头/温度/故障位编码异常\n");
		g_failures++;
	}
#endif
}

/**
 * test_harmonic_pr_resonance() - 验证 6 次谐波准谐振控制器（Quasi-PR）谐振增益与低速旁路特性
 */
static void test_harmonic_pr_resonance(void)
{
#if FOC_ENABLE_HARMONIC_PR
	foc_harmonic_pr_t pr;
	const float dt_f = 1.0f / 20000.0f;
	const float we = 100.0f; /* 6*we = 600 rad/s */
	float peak_out = 0.0f;
	foc_real_t idle_out;
	int i;

	foc_harmonic_pr_init(&pr, 6U, FOC_R(2.0), FOC_R(30.0), FOC_R(3.0));
	pr.enabled = true;

	/* 1. 低速低于 min_we 自动旁路输出 0 */
	idle_out = foc_harmonic_pr_step(&pr, FOC_R(0.5), FOC_R(1.0), FOC_FROM_FLOAT(dt_f));
	check_near(FOC_TO_FLOAT(idle_out), 0.0f, 1e-4f, "Quasi-PR 低速自动旁路");

	/* 2. 注入 6*we 正弦谐波误差（幅值 0.5 A），稳态谐振输出应逼近 Kr*amp = 1.0 V */
	for (i = 0; i < 2000; i++) {
		float e = 0.5f * sinf(6.0f * we * (float)i * dt_f);
		float u = FOC_TO_FLOAT(foc_harmonic_pr_step(
		    &pr, FOC_FROM_FLOAT(e), FOC_FROM_FLOAT(we), FOC_FROM_FLOAT(dt_f)));

		if (i > 1200 && fabsf(u) > peak_out)
			peak_out = fabsf(u);
	}
	check_near(peak_out, 1.0f, 0.15f, "Quasi-PR 6 次谐波峰增益响应");
#endif
}

/**
 * test_fault_blackbox_freeze() - 验证故障黑匣子循环录波、前 75%+后 25% 触发冻结与时间正序读取
 */
static void test_fault_blackbox_freeze(void)
{
#if FOC_ENABLE_BLACKBOX
	foc_blackbox_t bb;
	foc_telemetry_t tel;
	foc_blackbox_frame_t f_first, f_last;
	int i;

	foc_blackbox_init(&bb, 1U, 16U);
	memset(&tel, 0, sizeof(tel));
	tel.v_bus = FOC_R(24.0);

	/* 写入 100 帧正常波形 */
	for (i = 0; i < 100; i++) {
		tel.i_dq.q = FOC_FROM_INT(i);
		foc_blackbox_record(&bb, &tel, FOC_FAULT_NONE, false);
	}
	/* 第 100 帧触发过流致命故障，随后继续写入 30 帧（应在第 16 帧后自动冻结） */
	for (i = 100; i < 130; i++) {
		tel.i_dq.q = FOC_FROM_INT(i);
		foc_blackbox_record(&bb, &tel, FOC_FAULT_OVER_CURRENT, true);
	}

	if (bb.state != FOC_BB_FROZEN || bb.valid_count != (uint16_t)FOC_BLACKBOX_DEPTH ||
	    bb.trigger_fault != FOC_FAULT_OVER_CURRENT) {
		fprintf(stderr, "FAIL: 黑匣子故障冻结状态异常 (state=%d, cnt=%u)\n", (int)bb.state,
			(unsigned)bb.valid_count);
		g_failures++;
		return;
	}
	if (!foc_blackbox_read(&bb, 0U, &f_first) ||
	    !foc_blackbox_read(&bb, (uint16_t)(FOC_BLACKBOX_DEPTH - 1U), &f_last)) {
		fprintf(stderr, "FAIL: 黑匣子按时间正序读取失败\n");
		g_failures++;
		return;
	}
	/* 最后一帧应为 100 + 16 - 1 = 115，最早一帧应为 115 - 63 = 52（严格保持时间正序与冻结保护）
	 */
	check_near(FOC_TO_FLOAT(f_last.iq), 115.0f, 1e-2f, "黑匣子冻结末帧序号");
	check_near(FOC_TO_FLOAT(f_first.iq), (float)(116 - (int)FOC_BLACKBOX_DEPTH), 1e-2f,
		   "黑匣子冻结首帧序号");
#endif
}

#ifdef WG_FOC_TEST_CDFOC_V4
#include "bsp/cdfoc_v4/bsp_cdfoc_v4_cfg.h"
#include "bsp/cdfoc_v4/cdfoc_v4_app_example.h"
#endif

/**
 * test_bsp_cdfoc_v4() - 单元测试 CDFOC v4.3.1 板级驱动（TLE5014 CRC-8、NTC 曲线与 HAL 绑定）
 */
static void test_bsp_cdfoc_v4(void)
{
#ifdef WG_FOC_TEST_CDFOC_V4
	foc_app_hw_t hw;
	foc_app_t app;
	uint8_t msg[4] = {0x80U, 0x01U, 0x12U, 0x34U};
	uint8_t crc;
	float t25, t_open, t_short;
	foc_real_t vbus;

	/* 1. TLE5014 SAE J1850 CRC-8 校验：正确帧通过，单比特翻转拦截 */
	crc = bsp_cdfoc_v4_tle5014_crc8(msg, sizeof(msg));
	if (!bsp_cdfoc_v4_tle5014_verify_frame(0x8001U, 0x1234U, (uint16_t)crc)) {
		fprintf(stderr, "FAIL: TLE5014 正确帧 CRC-8 校验失败\n");
		g_failures++;
	}
	if (bsp_cdfoc_v4_tle5014_verify_frame(0x8001U, 0x1235U, (uint16_t)crc)) {
		fprintf(stderr, "FAIL: TLE5014 错帧未被 CRC-8 拦截\n");
		g_failures++;
	}

	/* 2. PA3 NTC (10K 上拉 + 10K B=3950)：中点 2048 应接近 25 deg C，开路/短路安全限幅 */
	t25 = bsp_cdfoc_v4_ntc_adc_to_temp_c(2048U);
	t_open = bsp_cdfoc_v4_ntc_adc_to_temp_c(4095U);
	t_short = bsp_cdfoc_v4_ntc_adc_to_temp_c(0U);
	check_near(t25, 25.0f, 0.2f, "CDFOC NTC 25degC 中点换算");
	check_near(t_open, -40.0f, 1e-3f, "CDFOC NTC 开路边界");
	check_near(t_short, 150.0f, 1e-3f, "CDFOC NTC 短路安全过温边界");

	/* 3. 一键硬件绑定与 foc_app_init 初始化（20 kHz / 1 kHz / TLE5014 CPR=32768） */
	if (bsp_cdfoc_v4_init_hw(&hw) != FOC_OK || foc_app_init(&app, &hw) != FOC_OK) {
		fprintf(stderr, "FAIL: CDFOC v4.3.1 BSP foc_app_init 初始化失败\n");
		g_failures++;
		return;
	}
	if (hw.hal_encoder.ops->get_cpr(hw.hal_encoder.ctx) != CDFOC_TLE5014_CPR) {
		fprintf(stderr, "FAIL: TLE5014 CPR 应为 32768\n");
		g_failures++;
	}
	vbus = hw.hal_adc.ops->get_vbus(hw.hal_adc.ctx);
	check_near(FOC_TO_FLOAT(vbus), 24.0f, 0.2f, "CDFOC 母线电压 75K/4.7K 分压换算");

	/* 4. CDCTL01A PLL 频率合成、硬件 CRC 帧桥接与 foc_comm_if_t 自动绑定 */
	{
		uint32_t sysclk = bsp_cdfoc_cdctl_sys_cal(1000000UL);
		bsp_cdfoc_cdctl_pll_t pll = bsp_cdfoc_cdctl_pll_cal(CDFOC_CDCTL_OSC_CLK_HZ, sysclk);
		uint8_t wire_in[6] = {0x00U, 0xFEU, 0x03U, 0x40U, 0x01U, 0x00U};
		uint8_t kpcd_buf[16];
		uint8_t wire_out[16];
		size_t kpcd_len, out_len;

		if (pll.freq < 100000000UL || pll.freq > 150000000UL || pll.freq != sysclk) {
			fprintf(stderr, "FAIL: CDCTL01A 1Mbps PLL 合成频率异常 (%lu vs %lu)\n",
				(unsigned long)pll.freq, (unsigned long)sysclk);
			g_failures++;
		}
		kpcd_len = bsp_cdfoc_cdctl_pack_rx_with_crc(wire_in, sizeof(wire_in), kpcd_buf,
							    sizeof(kpcd_buf));
		out_len =
		    bsp_cdfoc_cdctl_strip_tx_crc(kpcd_buf, kpcd_len, wire_out, sizeof(wire_out));
		if (kpcd_len != 8U || out_len != 6U || memcmp(wire_in, wire_out, 6U) != 0) {
			fprintf(stderr, "FAIL: CDCTL01A 与 KPCD 帧 CRC 桥接往返不一致\n");
			g_failures++;
		}
		if (hw.comm.ops == NULL || hw.comm.ops->send == NULL ||
		    hw.comm.ops->send(hw.comm.ctx, kpcd_buf, kpcd_len) != kpcd_len) {
			fprintf(stderr, "FAIL: CDFOC v4.3.1 CDBUS comm 接口绑定或发送失败\n");
			g_failures++;
		}
		if (hw.scope_comm.ops == NULL || hw.scope_comm.ops == hw.comm.ops) {
			fprintf(stderr,
				"FAIL: CDFOC v4.3.1 独立 DBG_TX scope_comm 未与 CDBUS 隔离\n");
			g_failures++;
		}
		bsp_cdfoc_cdctl_on_exti();
		if (!bsp_cdfoc_cdctl_is_irq_pending()) {
			fprintf(stderr, "FAIL: CDCTL01A EXTI 标志未置位\n");
			g_failures++;
		}
		bsp_cdfoc_cdctl_poll();
		if (bsp_cdfoc_cdctl_is_irq_pending()) {
			fprintf(stderr, "FAIL: CDCTL01A poll 后未清除 EXTI 标志\n");
			g_failures++;
		}
	}

	/* 5. TLE5014 DMA 零等待缓存模式（正确帧刷新角度，错帧标记无效） */
	{
		uint8_t msg2[4] = {0x80U, 0x01U, 0x23U, 0x45U};
		uint8_t crc2 = bsp_cdfoc_v4_tle5014_crc8(msg2, sizeof(msg2));
		uint32_t raw_cnt = 0U;
		bool raw_ok = false;

		bsp_cdfoc_v4_tle5014_set_dma_mode(true);
		bsp_cdfoc_v4_tle5014_feed_dma_words(0x2345U, (uint16_t)crc2);
		(void)hw.hal_encoder.ops->read_raw_count(hw.hal_encoder.ctx, &raw_cnt, &raw_ok);
		if (!raw_ok || raw_cnt != (0x2345U & CDFOC_TLE5014_ANGLE_MASK)) {
			fprintf(stderr, "FAIL: TLE5014 DMA 缓存读取错误 (raw=%lu, ok=%d)\n",
				(unsigned long)raw_cnt, (int)raw_ok);
			g_failures++;
		}
		bsp_cdfoc_v4_tle5014_feed_dma_words(0x2345U, (uint16_t)(crc2 ^ 0xFFU));
		(void)hw.hal_encoder.ops->read_raw_count(hw.hal_encoder.ctx, &raw_cnt, &raw_ok);
		if (raw_ok) {
			fprintf(stderr, "FAIL: TLE5014 DMA 缓存未拦截损坏安全字\n");
			g_failures++;
		}
		bsp_cdfoc_v4_tle5014_set_dma_mode(false);
	}

	/* 6. DRV8323RS PB6 nFAULT EXTI 中断联动、CSA 内部短接校准防呆与 DWT 延时句柄 */
	bsp_cdfoc_v4_on_drv_fault_exti(&app.motor);
	if ((foc_fault_get_latched(&app.motor.fault) & FOC_FAULT_DRV_FAULT) == 0UL) {
		fprintf(stderr, "FAIL: DRV8323RS nFAULT EXTI 未触发 FOC_FAULT_DRV_FAULT\n");
		g_failures++;
	}
	if (hw.hal_time.ops == NULL || hw.hal_time.ops->delay_us == NULL) {
		fprintf(stderr, "FAIL: CDFOC v4.3.1 hal_time 未挂载 DWT delay_us 接口\n");
		g_failures++;
	}
	if (bsp_cdfoc_v4_drv8323_set_csa_cal(true) != FOC_OK ||
	    !bsp_cdfoc_v4_drv8323_is_csa_cal_enabled()) {
		fprintf(stderr, "FAIL: DRV8323RS CSA 内部短接校准开启失败\n");
		g_failures++;
	}
	/* 使能 PWM 输出时必须自动退出 CSA 内部短接，防止带载运行时电流反馈归零 */
	hw.hal_pwm.ops->enable_output(hw.hal_pwm.ctx, true);
	if (bsp_cdfoc_v4_drv8323_is_csa_cal_enabled()) {
		fprintf(stderr, "FAIL: PWM 使能未自动解除 DRV8323RS CSA 内部短接模式\n");
		g_failures++;
	}

	/* 7. STM32G431 内部 Flash A/B 双页乒乓写与掉电写坏自动回退 */
	{
		foc_nv_params_t p1, p2, loaded;
		uint32_t seq = 0UL;

		bsp_cdfoc_v4_flash_sim_reset();
		foc_param_set_defaults(&p1);
		p1.rs = 0.345f;
		if (foc_param_save(&hw.nv_storage, &p1) != FOC_OK ||
		    bsp_cdfoc_v4_flash_active_slot(&seq) != 0U || seq != 1UL) {
			fprintf(stderr, "FAIL: Flash A 槽首次乒乓写入失败\n");
			g_failures++;
		}
		p2 = p1;
		p2.rs = 0.678f;
		if (foc_param_save(&hw.nv_storage, &p2) != FOC_OK ||
		    bsp_cdfoc_v4_flash_active_slot(&seq) != 1U || seq != 2UL) {
			fprintf(stderr, "FAIL: Flash B 槽乒乓切换写入失败\n");
			g_failures++;
		}
		/* 模拟 B 槽写入瞬间断电损坏 -> 必须无缝回退至 A 槽历史有效配置 p1 */
		bsp_cdfoc_v4_flash_sim_corrupt_slot(1U);
		if (foc_param_load(&hw.nv_storage, &loaded) != FOC_OK) {
			fprintf(stderr, "FAIL: Flash B 槽损坏后回退读取 A 槽失败\n");
			g_failures++;
		} else {
			check_near(loaded.rs, 0.345f, 1e-4f, "Flash A/B 乒乓掉电回退旧有效页");
			check_near(loaded.rs_temp_ref, 25.0f, 1e-3f,
				   "参数表 v4 rs_temp_ref 默认值");
			check_near(loaded.adrc_b0_ms, 1.0f, 1e-3f, "参数表 v4 adrc_b0_ms 默认值");
		}

		/* 256 点齿槽表 + 64 点编码器 INL 表完整保存与冷启动自动还原验证 */
#if FOC_ENABLE_NV_LUTS && FOC_ENABLE_COMP && FOC_ENABLE_ENC_INL
		{
			foc_app_t app_boot;
			int8_t ac_lut[FOC_ANTICOG_LUT_SIZE];
			int8_t inl_lut[FOC_ENC_INL_LUT_SIZE];
			size_t i;

			bsp_cdfoc_v4_flash_sim_reset();
			for (i = 0U; i < sizeof(ac_lut); i++)
				ac_lut[i] = (int8_t)((int32_t)(i % 200U) - 100);
			for (i = 0U; i < sizeof(inl_lut); i++)
				inl_lut[i] = (int8_t)((int32_t)(i * 3U % 120U) - 60);

			foc_comp_anticog_set_table(&app.motor.comp.anticog, ac_lut, sizeof(ac_lut),
						   FOC_R(0.45));
			app.motor.comp.anticog.enabled = true;
			foc_encoder_set_inl_table(&app.encoder, inl_lut, sizeof(inl_lut),
						  FOC_R(0.012), true);

			if (foc_app_save_params(&app) != FOC_OK) {
				fprintf(stderr, "FAIL: 保存含齿槽与 INL 查找表参数 v4 失败\n");
				g_failures++;
			} else if (foc_app_init(&app_boot, &hw) != FOC_OK) {
				fprintf(stderr, "FAIL: 冷启动加载含查找表参数 v4 失败\n");
				g_failures++;
			} else {
				if (!app_boot.motor.comp.anticog.enabled ||
				    memcmp(app_boot.motor.comp.anticog.lut, ac_lut,
					   sizeof(ac_lut)) != 0 ||
				    app_boot.proto.regmap.mem[KPCD_REG_ANTICOG_EN] != 1U ||
				    kpcd_rd_u16(&app_boot.proto.regmap.mem[KPCD_REG_ANTICOG_CRC]) !=
					app_boot.motor.comp.anticog.table_crc) {
					fprintf(stderr,
						"FAIL: 冷启动恢复 256 点齿槽表或 KPCD 同步失败\n");
					g_failures++;
				}
				check_near(FOC_TO_FLOAT(app_boot.motor.comp.anticog.max_iq), 0.45f,
					   1e-3f, "冷启动恢复齿槽 max_iq");
				if (!app_boot.encoder.inl_enabled ||
				    memcmp(app_boot.encoder.inl_lut, inl_lut, sizeof(inl_lut)) !=
					0) {
					fprintf(stderr,
						"FAIL: 冷启动恢复 64 点编码器 INL 表失败\n");
					g_failures++;
				}
				check_near(FOC_TO_FLOAT(app_boot.encoder.inl_max_err), 0.012f,
					   1e-4f, "冷启动恢复编码器 INL max_err");
			}
		}
#endif
		bsp_cdfoc_v4_flash_sim_reset();
	}

	/* 8. 故障黑匣子按时间正序 CSV 文本导出与自动重装 */
#if FOC_ENABLE_BLACKBOX
	{
		foc_telemetry_t t;
		size_t dumped;

		memset(&t, 0, sizeof(t));
		t.i_dq.q = FOC_R(3.25);
		t.v_bus = FOC_R(24.0);
		foc_blackbox_record(&app.motor.blackbox, &t, FOC_FAULT_NONE, false);
		foc_blackbox_record(&app.motor.blackbox, &t, FOC_FAULT_DRV_FAULT, true);
		dumped = foc_app_dump_blackbox(&app, true);
		if (dumped < 2U || app.motor.blackbox.state != FOC_BB_ARMED) {
			fprintf(stderr, "FAIL: foc_app_dump_blackbox 导出或重装失败 (dumped=%lu)\n",
				(unsigned long)dumped);
			g_failures++;
		}
	}
#endif
	/* 9. 上板完整参考工程：初始化、带 CSA 短接的零偏自校准与 KPCD 动态 MAC/波特率/软复位钩子 */
	{
		foc_app_t *ex;
		uint32_t baud_l = 0UL, baud_h = 0UL;
		uint8_t rbt_mode = 0U;
		uint8_t req_bus[15] = {0x00, 0xfe, 0x0a, 0x40, 0x05, 0x20, 0x0f, 0x00,
				       0x21, 0x40, 0x42, 0x0f, 0x00, 0x00, 0x00}; /* MAC=0x21, 1M */
		uint8_t req_rbt[11] = {0x00, 0x21, 0x06, 0x40, 0x05, 0x20,
				       0x05, 0x00, 0x01, 0x00, 0x00}; /* DO_REBOOT=1 */
		uint16_t crc_b = kpcd_crc16(req_bus, 13U);
		uint16_t crc_r = kpcd_crc16(req_rbt, 9U);
		uint32_t k;

		req_bus[13] = (uint8_t)(crc_b & 0xFFU);
		req_bus[14] = (uint8_t)(crc_b >> 8U);
		req_rbt[9] = (uint8_t)(crc_r & 0xFFU);
		req_rbt[10] = (uint8_t)(crc_r >> 8U);

		bsp_cdfoc_v4_sim_reboot_reset();
		if (cdfoc_v4_example_init() != FOC_OK) {
			fprintf(stderr, "FAIL: cdfoc_v4_example_init() 初始化失败\n");
			g_failures++;
		}
		ex = cdfoc_v4_example_get_app();
		if (cdfoc_v4_example_start_csa_offset_calib() != FOC_OK ||
		    !bsp_cdfoc_v4_drv8323_is_csa_cal_enabled()) {
			fprintf(stderr, "FAIL: 上板示例 CSA 短接零偏校准启动失败\n");
			g_failures++;
		}
		/* 即使中环尚未切入 CALIB_OFFSET，慢环也绝不得提前关闭 CSA 短接 */
		cdfoc_v4_example_slow_loop();
		if (!bsp_cdfoc_v4_drv8323_is_csa_cal_enabled()) {
			fprintf(stderr, "FAIL: 慢环在中环切入 CALIB_OFFSET 前误关 CSA 短接\n");
			g_failures++;
		}
		/* 1) 中环切入 CALIB_OFFSET -> 2) 推进快环完成零偏采样 -> 3) 中环退回 IDLE -> 4)
		 * 慢环自动解短接 */
		cdfoc_v4_example_medium_isr();
		for (k = 0U; k < 2100U; k++)
			cdfoc_v4_example_fast_isr();
		cdfoc_v4_example_medium_isr();
		cdfoc_v4_example_slow_loop();
		if (bsp_cdfoc_v4_drv8323_is_csa_cal_enabled() ||
		    ex->motor.fsm.state == FOC_STATE_CALIB_OFFSET) {
			fprintf(stderr, "FAIL: 零偏校准完成后慢环未自动退出 CSA 短接模式\n");
			g_failures++;
		}

		/* 经 KPCD 写 MAC=0x21 + BAUD=1000000 -> 自动同步至 CDCTL01A 硬件滤波器与分频 */
		foc_protocol_feed_bytes(&ex->proto, req_bus, sizeof(req_bus));
		bsp_cdfoc_cdctl_get_baud(&baud_l, &baud_h);
		if (bsp_cdfoc_cdctl_get_mac() != 0x21U || baud_l != 1000000UL ||
		    baud_h != 1000000UL) {
			fprintf(stderr,
				"FAIL: KPCD 改参未同步到 CDCTL01A (mac=0x%02x, baud=%lu/%lu)\n",
				(unsigned)bsp_cdfoc_cdctl_get_mac(), (unsigned long)baud_l,
				(unsigned long)baud_h);
			g_failures++;
		}

		/* 经 KPCD 写 DO_REBOOT=1 -> 立即硬件封波、请求 IDLE 并触发板级软复位钩子 */
		(void)foc_enable(&ex->motor);
		cdfoc_v4_example_medium_isr();
		foc_protocol_feed_bytes(&ex->proto, req_rbt, sizeof(req_rbt));
		if (bsp_cdfoc_v4_sim_reboot_count(&rbt_mode) != 1UL || rbt_mode != 1U ||
		    ex->motor.pwm_enabled || ex->motor.fsm.requested_state != FOC_STATE_IDLE) {
			fprintf(stderr, "FAIL: KPCD DO_REBOOT 未安全关波并触发软复位钩子\n");
			g_failures++;
		}
		cdfoc_v4_example_on_cdbus_irq();
		cdfoc_v4_example_on_drv_fault_irq();
		cdfoc_v4_example_slow_loop();
	}
#endif
}

/**
 * test_field_weakening_current_circle() - 单元测试弱磁 d 轴优先电流圆限幅（防止高速带载超 i_max）
 */
static void test_field_weakening_current_circle(void)
{
#if FOC_ENABLE_FIELD_WEAKENING
	foc_current_loop_t loop;
	foc_motor_param_t param;
	foc_dq_t i_ref = {FOC_ZERO, FOC_R(10.0)};
	foc_dq_t i_fbk = {FOC_ZERO, FOC_ZERO};
	foc_dq_t u_out = {FOC_ZERO, FOC_ZERO};

	memset(&param, 0, sizeof(param));
	param.i_max = FOC_R(10.0);

	foc_current_loop_init(&loop);
	loop.enable_decoupling = false;
	foc_pid_set_gains(&loop.pid_id, FOC_ONE, FOC_ZERO, FOC_ZERO);
	foc_pid_set_gains(&loop.pid_iq, FOC_ONE, FOC_ZERO, FOC_ZERO);
	foc_current_loop_set_field_weakening(&loop, true, FOC_R(100.0), FOC_R(0.95), FOC_R(-15.0));

	/* 1) id_fw = -6 A，i_max = 10 A -> iq_ref 必须被压缩至 sqrt(10^2 - 6^2) = 8 A */
	loop.fw_id_out = FOC_R(-6.0);
	foc_current_loop_step(&loop, &param, &i_ref, &i_fbk, FOC_ZERO, FOC_R(100.0), FOC_R(0.0001),
			      &u_out);
	check_near(FOC_TO_FLOAT(u_out.d), -6.0f, 0.05f, "弱磁 d 轴优先电流圆保留 id=-6A");
	check_near(FOC_TO_FLOAT(u_out.q), 8.0f, 0.05f, "弱磁 d 轴优先电流圆压缩 iq<=8A");

	/* 2) 负向发电制动象限 iq_ref = -10 A -> 同样对称压缩至 -8 A */
	i_ref.q = FOC_R(-10.0);
	loop.fw_id_out = FOC_R(-6.0);
	foc_current_loop_step(&loop, &param, &i_ref, &i_fbk, FOC_ZERO, FOC_R(100.0), FOC_R(0.0001),
			      &u_out);
	check_near(FOC_TO_FLOAT(u_out.q), -8.0f, 0.05f, "弱磁发电象限对称压缩 iq>=-8A");

	/* 3) 电压饱和驱动弱磁积分器时，fw_id_out 不得突破 -param.i_max */
	loop.fw_id_out = FOC_R(-9.9);
	i_ref.q = FOC_R(10.0);
	foc_pid_set_gains(&loop.pid_id, FOC_R(5.0), FOC_ZERO, FOC_ZERO);
	foc_pid_set_gains(&loop.pid_iq, FOC_R(5.0), FOC_ZERO, FOC_ZERO);
	foc_current_loop_step(&loop, &param, &i_ref, &i_fbk, FOC_ZERO, FOC_R(12.0), FOC_R(0.1),
			      &u_out);
	if (FOC_TO_FLOAT(loop.fw_id_out) < -10.01f) {
		fprintf(stderr, "FAIL: 弱磁积分器 fw_id_out 突破 -i_max (%.3f)\n",
			(double)FOC_TO_FLOAT(loop.fw_id_out));
		g_failures++;
	}
#endif
}

/**
 * main() - 全框架核心算法、保护、单电阻、MIT 协议、谐波抑制与黑匣子单元测试入口
 *
 * Return: 全部单元测试通过返回 EXIT_SUCCESS，存在失败返回 EXIT_FAILURE
 */
int main(void)
{
	test_trig_and_wrap();
	test_clarke_park_invertibility();
	test_svpwm_sectors_and_line_voltage();
	test_pid_step_response();
	test_compensation_algorithms();
	test_scurve_and_trapezoid_traj();
	test_thermal_derating_and_rs_temp_comp();
	test_scope_spsc_ring();
	test_motor_model_and_voltage_envelope();
	test_phase_loss_protection();
	test_single_shunt_shift_and_reconstruct();
	test_can_mit_codec();
	test_harmonic_pr_resonance();
	test_fault_blackbox_freeze();
	test_field_weakening_current_circle();
	test_bsp_cdfoc_v4();

	if (g_failures == 0) {
		printf("PASS: test_transform_svpwm [FOC_USE_FLOAT=%d]\n", FOC_USE_FLOAT);
		return EXIT_SUCCESS;
	}
	fprintf(stderr, "FAILED: test_transform_svpwm (%d failures)\n", g_failures);
	return EXIT_FAILURE;
}
