/*
 * test_transform_svpwm.c - 数学库、Clarke/Park 变换、SVPWM 与 PID 单元测试
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "control/pid.h"
#include "core/comp.h"
#include "core/math_util.h"
#include "core/svpwm.h"
#include "core/transform.h"

static int g_failures = 0;

static void check_near(float actual, float expected, float tol, const char *msg)
{
	if (fabsf(actual - expected) > tol) {
		fprintf(stderr, "FAIL: %s (actual=%.6f, expected=%.6f, tol=%.6f)\n", msg,
			(double)actual, (double)expected, (double)tol);
		g_failures++;
	}
}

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

int main(void)
{
	test_trig_and_wrap();
	test_clarke_park_invertibility();
	test_svpwm_sectors_and_line_voltage();
	test_pid_step_response();
	test_compensation_algorithms();

	if (g_failures == 0) {
		printf("PASS: test_transform_svpwm [FOC_USE_FLOAT=%d]\n", FOC_USE_FLOAT);
		return EXIT_SUCCESS;
	}
	fprintf(stderr, "FAILED: test_transform_svpwm (%d failures)\n", g_failures);
	return EXIT_FAILURE;
}
