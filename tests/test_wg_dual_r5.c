/*
 * test_wg_dual_r5.c - WG Dual FOC R5 (AT32F435RGT7) 完整板级安全、有感驱动与一键参数辨识闭环测试
 *
 * 覆盖验证项：
 *  1. 功率级安全不变量：W/V/U 占空比映射、34 点板载 NTC 查表、裸电机可选绕组 NTC、
 *     6 通道实测 DC 斜率、2/3 相电流重构、禁用 brake 跳闸与 CAN2 ES0003 错误锁死；
 *  2. 共享 PC9 ARM 单边沿原子授权：双轴同步使能仅发 1 次上升沿脉冲，运行期禁止二次授权；
 *  3. 五款 SPI 磁编解码与容错（AS5047P/MT6816/MT6825/MA730/TLE5014）+ ES0003 安全 ABZ 展开；
 *  4. 双轴独立 4 KB AT32F435 内部 Flash A/B 乒乓存储与掉电写坏自动回退；
 *  5. 单物理口双 MAC (0x01/0x02) + 0xFF 广播共享总线路由与 WG-CDNP v2 能力发现 + 16 MHz CDCTL PLL；
 *  6. 端到端闭环有感电机参数辨识（SPI 磁编反转 + 未知电角度零偏 + 故意猜错极对数 5->7 自动发现）：
 *     1024 帧零偏 -> Rs/Ls -> 编码器方向/极对数/零偏 -> 磁链 psi_f/Kt -> 惯量 J/B -> Flash 保存 ->
 *     模拟重启零手工配置直接闭环调速 40 rad/s；
 *  7. 120° 开关霍尔 6 扇区正反转自动学习 + 磁链辨识闭环验证。
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/wg_dual_r5/wg_dual_r5_app.h"
#include "comm/wg_cdnp_defs.h"
#include "core/math_util.h"
#include "tests/sim_pmsm.h"

static int g_failures = 0;

/**
 * check_true() - 断言布尔条件为真，失败时打印错误并累加失败计数
 * @cond: 断言条件表达式
 * @msg: 断言描述字符串
 */
static void check_true(bool cond, const char *msg)
{
	if (!cond) {
		fprintf(stderr, "FAIL: %s\n", msg);
		g_failures++;
	}
}

/**
 * check_near() - 断言浮点测量值在目标容差范围内
 * @actual: 实测值
 * @expected: 期望值
 * @tol: 允许绝对误差上限
 * @msg: 断言描述字符串
 */
static void check_near(float actual, float expected, float tol, const char *msg)
{
	if (!isfinite(actual) || fabsf(actual - expected) > tol) {
		fprintf(stderr, "FAIL: %s (actual=%.6f, expected=%.6f, tol=%.6f)\n", msg,
			(double)actual, (double)expected, (double)tol);
		g_failures++;
	}
}

/**
 * wrap_angle_err() - 计算两弧度角之间的最小有符号角差 [-pi, pi)
 * @a: 实测角度 (rad)
 * @b: 目标角度 (rad)
 *
 * Return: 折返后的角差 (rad)
 */
static float wrap_angle_err(float a, float b)
{
	float d = fmodf(a - b + 3.14159265f, 6.28318530f);

	if (d < 0.0f)
		d += 6.28318530f;
	return d - 3.14159265f;
}

/* ==================== 1. 硬件安全、PWM、NTC、斜率与重构测试 ==================== */

/**
 * test_r5_safety_pwm_ntc_slopes() - 验证 W/V/U 比较值、34 点 NTC、可选电机 NTC 与 2/3 相重构
 */
static void test_r5_safety_pwm_ntc_slopes(void)
{
	bsp_wg_r5_board_t b;
	bsp_wg_r5_port_t p;
	bsp_wg_r5_slopes_t sl;
	foc_pwm_duty_t d;
	uint16_t cc[3] = {0, 0, 0};
	float tc = 0.0f;
	foc_hal_pwm_t pwm;
	foc_hal_adc_t adc;
	foc_abc_t iabc;
	bsp_wg_r5_frame_t f;
	int32_t ra, rb, rc;
	uint32_t k;

	/* 1. W/V/U 通道顺序与 [0.10, 0.90] 占空比保护 */
	d.ta = FOC_R(0.80); /* U -> cc[2] */
	d.tb = FOC_R(0.50); /* V -> cc[1] */
	d.tc = FOC_R(0.20); /* W -> cc[0] */
	check_true(bsp_wg_r5_pwm_counts(&d, 7200U, cc), "valid duty counts");
	check_true(cc[0] == 1440U && cc[1] == 3600U && cc[2] == 5760U,
		   "W/V/U compare order CH1=W CH2=V CH3=U");
	d.ta = FOC_R(0.95);
	check_true(!bsp_wg_r5_pwm_counts(&d, 7200U, cc), "reject duty > 0.90");
	d.ta = FOC_R(0.05);
	check_true(!bsp_wg_r5_pwm_counts(&d, 7200U, cc), "reject duty < 0.10");

	/* 2. 板载 34 点 NTC 与电机 10k B3950 NTC */
	check_true(bsp_wg_r5_board_ntc_c(2048U, &tc), "board NTC 25C code");
	check_near(tc, 25.0f, 0.2f, "board NTC 25C value");
	check_true(bsp_wg_r5_board_ntc_c(3981U, &tc), "board NTC -40C code");
	check_near(tc, -40.0f, 0.2f, "board NTC -40C value");
	check_true(!bsp_wg_r5_board_ntc_c(4095U, &tc), "board NTC open rejected");
	check_true(!bsp_wg_r5_board_ntc_c(50U, &tc), "board NTC short rejected");
	check_true(bsp_wg_r5_motor_ntc_c(2048U, &tc), "motor NTC 25C code");
	check_near(tc, 25.0f, 0.2f, "motor NTC 25C value");

	/* 3. 初始化、6 通道实测斜率与裸电机可选绕组 NTC */
	bsp_wg_r5_sim_hw_reset();
	p = bsp_wg_r5_default_port();
	check_true(bsp_wg_r5_init(&b, &p, 7200U, 20000.0f, 3.3f), "board init ok");
	sl.bus_ratio = 15.8f;
	sl.mv_per_amp[0][0] = 49.5f;
	sl.mv_per_amp[0][1] = 50.0f;
	sl.mv_per_amp[0][2] = 50.5f;
	sl.mv_per_amp[1][0] = 50.0f;
	sl.mv_per_amp[1][1] = 50.0f;
	sl.mv_per_amp[1][2] = 50.0f;
	check_true(bsp_wg_r5_set_slopes(&b, &sl), "set valid DC slopes once");
	check_true(!bsp_wg_r5_set_slopes(&b, &sl), "second slope write trips board");
	check_true(b.error == BSP_WG_R5_ERR_BAD_BIND, "slope double-write error code");

	/* 裸电机可选绕组 NTC 策略测试 */
	check_true(bsp_wg_r5_init(&b, &p, 7200U, 20000.0f, 3.3f), "reinit board ok");
	bsp_wg_r5_set_policy(&b, false, true);
	/* bus=1897 (~24V), board NTC=2048 (25C), motor NTC=4095 (未接开路) -> 允许回退 25C */
	check_true(bsp_wg_r5_housekeeping(&b, 1897U, 2048U, 2048U, 4095U, 4095U),
		   "bare-motor housekeeping passes without motor NTC");
	check_near(b.bus, 24.0f, 0.3f, "vbus ~ 24V");
	check_near(b.axis[0].winding, 25.0f, 0.1f, "missing motor NTC fallback 25C");
	/* 板载功率区过温 (code=455 -> 80C >= 75C) 必须依然跳闸 */
	check_true(!bsp_wg_r5_housekeeping(&b, 1897U, 455U, 2048U, 4095U, 4095U),
		   "board overtemp still trips even when motor NTC optional");
	check_true(b.error == BSP_WG_R5_ERR_BAD_NTC, "board overtemp error code");

	/* 4. 1024 帧零偏 + 2/3 相重构 + 禁 brake 跳闸 */
	check_true(bsp_wg_r5_init(&b, &p, 7200U, 20000.0f, 3.3f), "reinit for 2/3 shunt");
	bsp_wg_r5_set_policy(&b, false, true);
	check_true(bsp_wg_r5_housekeeping(&b, 1897U, 2048U, 2048U, 2048U, 2048U), "hk ok");
	adc = bsp_wg_r5_adc_hal(&b, BSP_WG_R5_AXIS_A);
	pwm = bsp_wg_r5_pwm_hal(&b, BSP_WG_R5_AXIS_A);
	for (k = 0U; k < BSP_WG_R5_MIN_ZERO_FRAMES; k++) {
		f.index = k + 1U;
		f.u = 2048U;
		f.v = 2050U;
		f.w = 2046U;
		f.valid = BSP_WG_R5_UVW_OK;
		check_true(bsp_wg_r5_push_frame(&b, BSP_WG_R5_AXIS_A, &f), "push zero frame");
		check_true(adc.ops->read_currents_raw(adc.ctx, &ra, &rb, &rc) == FOC_OK,
			   "read zero raw");
	}
	adc.ops->set_current_offsets(adc.ctx, 2048.0f, 2050.0f, 2046.0f);
	check_true(b.axis[0].calibrated && b.error == BSP_WG_R5_OK, "1024-frame zero calib passed");

	/* 2/3 相重构：仅 V/W 有效 (valid=6? 不，bit0=U, bit1=V, bit2=W -> V+W=6) */
	f.index = BSP_WG_R5_MIN_ZERO_FRAMES + 1U;
	f.u = 2048U; /* 忽略 */
	f.v = 2110U; /* +60 cnt -> +0.9668 A */
	f.w = 1986U; /* -60 cnt -> -0.9668 A */
	f.valid = (uint8_t)(BSP_WG_R5_V_OK | BSP_WG_R5_W_OK);
	check_true(bsp_wg_r5_push_frame(&b, BSP_WG_R5_AXIS_A, &f), "push 2-of-3 frame");
	check_true(adc.ops->get_phase_currents(adc.ctx, 1U, &iabc) == FOC_OK,
		   "reconstruct 2-of-3 phase currents");
	check_near(FOC_TO_FLOAT(iabc.a) + FOC_TO_FLOAT(iabc.b) + FOC_TO_FLOAT(iabc.c), 0.0f, 1e-4f,
		   "Kirchhoff ia+ib+ic == 0");
	check_near(FOC_TO_FLOAT(iabc.b), 60.0f * b.axis[0].amp_per_count[1], 1e-3f,
		   "non-inverted +SO -> +current");

	/* 禁用 brake 触发跳闸 */
	pwm.ops->set_brake(pwm.ctx);
	check_true(b.error == BSP_WG_R5_ERR_BRAKE_UNSUPPORTED, "brake trips unsupported error");

	/* CAN2 ES0003 错误锁死 */
	check_true(bsp_wg_r5_init(&b, &p, 7200U, 20000.0f, 3.3f), "reinit for CAN2 lock");
	bsp_wg_r5_on_can2_error_irq(&b);
	check_true(b.can_locked && b.error == BSP_WG_R5_ERR_CAN_LOCKED, "CAN2 ES0003 error lock");
}

/* ==================== 2. 共享 ARM 单边沿双轴同步使能联锁测试 ==================== */

/**
 * test_r5_shared_arm_interlock() - 验证双轴同步武装仅发 1 次 PC9 ARM 脉冲且运行期禁二次授权
 */
static void test_r5_shared_arm_interlock(void)
{
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	bsp_wg_r5_sim_hw_t *hw;
	bsp_wg_r5_frame_t fa, fb;
	uint32_t k;

	bsp_wg_r5_sim_hw_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = false;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "dual app init for ARM test");
	check_true(bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U),
		   "dual hk ok");

	/* 双轴同步完成 1024 帧零偏（同时注入有效编码器反馈） */
	bsp_wg_r5_sim_set_sensor_raw(&app.board, BSP_WG_R5_AXIS_A, 1000U, true);
	bsp_wg_r5_sim_set_sensor_raw(&app.board, BSP_WG_R5_AXIS_B, 2000U, true);
	check_true(wg_dual_r5_app_start_zero_calib(&app, BSP_WG_R5_AXIS_A) == FOC_OK,
		   "start axis A zero");
	check_true(wg_dual_r5_app_start_zero_calib(&app, BSP_WG_R5_AXIS_B) == FOC_OK,
		   "start axis B zero");
	wg_dual_r5_app_medium_isr(&app);

	for (k = 0U; k < BSP_WG_R5_MIN_ZERO_FRAMES; k++) {
		fa.index = k + 1U;
		fa.u = 2048U;
		fa.v = 2048U;
		fa.w = 2048U;
		fa.valid = BSP_WG_R5_UVW_OK;
		fb = fa;
		check_true(wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_A, &fa), "zero fast A");
		check_true(wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_B, &fb), "zero fast B");
		if ((k % 20U) == 19U) {
			(void)bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U);
			wg_dual_r5_app_medium_isr(&app);
		}
	}
	/* 零偏满 1024 帧后推进一次中环使状态机从 CALIB_OFFSET 切回 IDLE */
	(void)bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U);
	wg_dual_r5_app_medium_isr(&app);
	check_true(app.board.axis[0].calibrated && app.board.axis[1].calibrated &&
		       app.axis_app[0].motor.fsm.state == FOC_STATE_IDLE &&
		       app.axis_app[1].motor.fsm.state == FOC_STATE_IDLE,
		   "both axes calibrated and idle");

	hw = bsp_wg_r5_sim_hw_state();
	check_true(hw->arm_pulse_count == 0U, "no ARM pulse during zero calib");

	/* 同步授权双轴并进入闭环，验证共享 PC9 仅产生唯一一次上升沿 */
	(void)foc_set_mode(&app.axis_app[0].motor, FOC_MODE_TORQUE_IQ);
	(void)foc_set_mode(&app.axis_app[1].motor, FOC_MODE_TORQUE_IQ);
	check_true(wg_dual_r5_app_arm_and_enable(&app, BSP_WG_R5_AXIS_MASK_BOTH) == FOC_OK,
		   "dual grant_once + enable");
	wg_dual_r5_app_medium_isr(&app);

	fa.index++;
	fb.index++;
	check_true(wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_A, &fa), "arm fast A (staged)");
	check_true(hw->arm_pulse_count == 0U, "wait for peer axis before pulsing ARM");
	check_true(wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_B, &fb), "arm fast B (fires ARM)");
	check_true(hw->arm_pulse_count == 1U && hw->last_arm_mask == BSP_WG_R5_AXIS_MASK_BOTH,
		   "EXACTLY ONE shared PC9 ARM pulse for both axes");
	check_true(app.board.axis[0].running && app.board.axis[1].running, "both axes running");
	check_true(!bsp_wg_r5_grant_once(&app.board, BSP_WG_R5_AXIS_MASK_A),
		   "reject second grant while running");
}

/* ==================== 3. 五款 SPI 磁编解码与 ES0003 安全 ABZ 测试 ==================== */

/**
 * make_as5047p_word() - 构造带偶校验的 AS5047P 16 位测试字
 * @angle_14b: 14 位原始角度
 * @ef: 错误标志位
 *
 * Return: 16 位 AS5047P 帧字
 */
static uint16_t make_as5047p_word(uint16_t angle_14b, bool ef)
{
	uint16_t w = (uint16_t)((angle_14b & 0x3FFFU) | (ef ? 0x4000U : 0U));
	uint16_t tmp = w;
	uint8_t p = 0U;

	while (tmp != 0U) {
		p ^= (uint8_t)(tmp & 1U);
		tmp >>= 1U;
	}
	if (p != 0U)
		w |= 0x8000U;
	return w;
}

/**
 * test_r5_sensored_decoders() - 验证五款 SPI 磁编解码容错与 ES0003 防错向 ABZ 跨回绕展开
 */
static void test_r5_sensored_decoders(void)
{
	uint32_t raw = 0U;
	uint16_t w;
	uint8_t r03, r04, r05;
	uint8_t crc_buf[5];
	uint16_t saf;
	bsp_wg_r5_sensor_t s;

	/* AS5047P (14-bit) */
	w = make_as5047p_word(12345U, false);
	check_true(bsp_wg_r5_decode_as5047p(w, &raw) && raw == 12345U, "AS5047P valid decode");
	check_true(!bsp_wg_r5_decode_as5047p((uint16_t)(w ^ 0x8000U), &raw),
		   "AS5047P parity error rejected");
	check_true(!bsp_wg_r5_decode_as5047p(make_as5047p_word(12345U, true), &raw),
		   "AS5047P EF error rejected");

	/* MT6816 (14-bit) */
	{
		uint16_t ang = 10000U;
		uint16_t comb = (uint16_t)(ang << 2U);
		uint16_t tmp = comb;
		uint8_t p = 0U;

		while (tmp != 0U) {
			p ^= (uint8_t)(tmp & 1U);
			tmp >>= 1U;
		}
		comb |= p;
		r03 = (uint8_t)(comb >> 8U);
		r04 = (uint8_t)(comb & 0xFFU);
		check_true(bsp_wg_r5_decode_mt6816(r03, r04, &raw) && raw == ang,
			   "MT6816 valid decode");
		check_true(!bsp_wg_r5_decode_mt6816(r03, (uint8_t)(r04 | 0x02U), &raw),
			   "MT6816 NO_MAG rejected");
		check_true(!bsp_wg_r5_decode_mt6816(r03, (uint8_t)(r04 ^ 0x01U), &raw),
			   "MT6816 parity error rejected");
	}

	/* MT6825 (18-bit) */
	{
		uint32_t ang18 = 200123U;
		uint16_t hi16;
		uint16_t tmp;
		uint8_t p1 = 0U;
		uint8_t p2 = 0U;
		uint8_t lo6;

		r03 = (uint8_t)((ang18 >> 10U) & 0xFFU);
		r04 = (uint8_t)(((ang18 >> 4U) & 0x3FU) << 2U);
		hi16 = (uint16_t)(((uint16_t)r03 << 8U) | r04);
		tmp = hi16;
		while (tmp != 0U) {
			p1 ^= (uint8_t)(tmp & 1U);
			tmp >>= 1U;
		}
		r04 |= p1;

		r05 = (uint8_t)((ang18 & 0x0FU) << 4U);
		lo6 = (uint8_t)(r05 >> 2U);
		while (lo6 != 0U) {
			p2 ^= (uint8_t)(lo6 & 1U);
			lo6 >>= 1U;
		}
		r05 |= (uint8_t)(p2 << 2U);
		check_true(bsp_wg_r5_decode_mt6825(r03, r04, r05, &raw) && raw == ang18,
			   "MT6825 18-bit valid decode");
		check_true(!bsp_wg_r5_decode_mt6825(r03, r04, (uint8_t)(r05 | 0x08U), &raw),
			   "MT6825 OV_SPD rejected");
		check_true(!bsp_wg_r5_decode_mt6825(r03, r04, (uint8_t)(r05 ^ 0x04U), &raw),
			   "MT6825 PC2 parity error rejected");
	}

	/* MA730 (14-bit) */
	check_true(bsp_wg_r5_decode_ma730((uint16_t)(9876U << 2U), &raw) && raw == 9876U,
		   "MA730 14-bit decode");

	/* TLE5014 (15-bit + SAE J1850 CRC-8) */
	crc_buf[0] = 0x80U;
	crc_buf[1] = 0x01U;
	crc_buf[2] = (uint8_t)(21000U >> 8U);
	crc_buf[3] = (uint8_t)(21000U & 0xFFU);
	crc_buf[4] = 0xF0U;
	saf = (uint16_t)(0xF000U | bsp_wg_r5_tle5014_crc8(crc_buf, 5U));
	check_true(bsp_wg_r5_decode_tle5014(0x8001U, 21000U, saf, &raw) && raw == 21000U,
		   "TLE5014 valid CRC-8 decode");
	check_true(!bsp_wg_r5_decode_tle5014(0x8001U, 21000U, (uint16_t)(saf ^ 0x01U), &raw),
		   "TLE5014 bad CRC rejected");

	/* ES0003 安全 ABZ 正交编码器跨 16 位翻转正反转展开 */
	memset(&s, 0, sizeof(s));
	s.effective_cpr = 4000U;
	check_true(bsp_wg_r5_abz_update(&s, 65530U) == (65530U % 4000U), "ABZ init mod");
	{
		uint32_t p0 = s.last_raw;
		uint32_t p1 = bsp_wg_r5_abz_update(&s, 10U);	/* +16 步跨 65535->0 溢出 */
		uint32_t p2 = bsp_wg_r5_abz_update(&s, 65530U); /* -16 步反向跨 0->65535 */

		check_true(p1 == ((p0 + 16U) % 4000U), "ABZ forward 16-bit wrap exact");
		check_true(p2 == p0, "ABZ reverse 16-bit wrap exact");
	}
}

/* ==================== 4. 双轴独立 Flash A/B 乒乓存储与掉电回退测试 ==================== */

/**
 * test_r5_dual_axis_flash() - 验证双轴独立 A/B 乒乓写入、隔离性与掉电损坏自动回退
 */
static void test_r5_dual_axis_flash(void)
{
	foc_nv_storage_t st_a = bsp_wg_r5_flash_storage(BSP_WG_R5_AXIS_A);
	foc_nv_storage_t st_b = bsp_wg_r5_flash_storage(BSP_WG_R5_AXIS_B);
	foc_nv_params_t pa, pb, rd;
	uint32_t seq = 0U;
	uint8_t slot;

	bsp_wg_r5_flash_sim_reset();
	foc_param_set_defaults(&pa);
	foc_param_set_defaults(&pb);
	pa.pole_pairs = 7U;
	pa.rs = 0.42f;
	pb.pole_pairs = 11U;
	pb.rs = 1.15f;

	check_true(foc_param_save(&st_a, &pa) == FOC_OK, "Axis A save v1");
	check_true(foc_param_save(&st_b, &pb) == FOC_OK, "Axis B save v1");
	check_true(bsp_wg_r5_flash_active_slot(0U, &seq) == 0U && seq == 1U, "Axis A Slot0 seq=1");

	/* 写入 Axis A v2 切至 Slot1，再模拟 Slot1 掉电写坏 -> 必须无缝回退至 v1 */
	pa.rs = 0.55f;
	check_true(foc_param_save(&st_a, &pa) == FOC_OK, "Axis A save v2");
	slot = bsp_wg_r5_flash_active_slot(0U, &seq);
	check_true(slot == 1U && seq == 2U, "Axis A ping-pong to Slot1 seq=2");

	bsp_wg_r5_flash_sim_corrupt_slot(0U, 1U);
	check_true(foc_param_load(&st_a, &rd) == FOC_OK, "Axis A fallback after slot1 corrupt");
	check_near(rd.rs, 0.42f, 1e-4f, "Axis A recovered v1 Rs=0.42");

	/* 确认 Axis B 独立槽位丝毫未受影响 */
	check_true(foc_param_load(&st_b, &rd) == FOC_OK, "Axis B intact");
	check_true(rd.pole_pairs == 11U, "Axis B pole_pairs=11");
	check_near(rd.rs, 1.15f, 1e-4f, "Axis B Rs=1.15");
}

/* ==================== 5. 双轴共享总线路由器与 WG-CDNP v2 测试 ==================== */

typedef struct {
	uint8_t host_to_dev[1024];
	size_t h2d_len;
	size_t h2d_pos;
	uint8_t dev_to_host[2048];
	size_t d2h_len;
} test_vbus_t;

static size_t vbus_send(void *ctx, const uint8_t *data, size_t len)
{
	test_vbus_t *vb = (test_vbus_t *)ctx;
	size_t space = sizeof(vb->dev_to_host) - vb->d2h_len;
	size_t n = (len < space) ? len : space;

	if (n > 0U) {
		memcpy(&vb->dev_to_host[vb->d2h_len], data, n);
		vb->d2h_len += n;
	}
	return n;
}

static size_t vbus_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	test_vbus_t *vb = (test_vbus_t *)ctx;
	size_t avail = vb->h2d_len - vb->h2d_pos;
	size_t n = (avail < max_len) ? avail : max_len;

	if (n > 0U) {
		memcpy(buf, &vb->host_to_dev[vb->h2d_pos], n);
		vb->h2d_pos += n;
	}
	return n;
}

static const foc_comm_ops_t k_vbus_ops = {.send = vbus_send, .recv = vbus_recv};

static void vbus_push_kpcd_frame(test_vbus_t *vb, uint8_t src, uint8_t dst, uint8_t sport,
				 uint8_t dport, const uint8_t *payload, size_t plen)
{
	uint8_t frame[KPCD_MAX_FRAME_LEN];
	size_t body = 5U + plen;
	uint16_t crc;

	frame[0] = src;
	frame[1] = dst;
	frame[2] = (uint8_t)(plen + 2U);
	frame[3] = sport;
	frame[4] = dport;
	if (payload != NULL && plen > 0U)
		memcpy(&frame[5], payload, plen);
	crc = foc_crc16_modbus(frame, body);
	frame[body] = (uint8_t)(crc & 0xFFU);
	frame[body + 1U] = (uint8_t)(crc >> 8U);
	memcpy(&vb->host_to_dev[vb->h2d_len], frame, body + 2U);
	vb->h2d_len += body + 2U;
}

/**
 * test_r5_dual_mac_router_and_cdctl_pll() - 验证单物理总线双 MAC 分流、广播与 16 MHz CDCTL PLL
 */
static void test_r5_dual_mac_router_and_cdctl_pll(void)
{
	test_vbus_t vb;
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	uint32_t sys_5m;
	bsp_wg_r5_cdctl_pll_t pll;
	size_t pos;
	bool saw_cap_a = false, saw_cap_b = false;
	bool saw_info_a = false, saw_info_b = false;

	/* 1. CDCTL01A 16 MHz 晶振直通与 5 Mbps PLL 求解验证 */
	check_true(bsp_wg_r5_cdctl_sys_cal(115200UL) == BSP_WG_R5_CDCTL_OSC_HZ,
		   "CDCTL 115200 uses direct 16MHz crystal");
	sys_5m = bsp_wg_r5_cdctl_sys_cal(5000000UL);
	pll = bsp_wg_r5_cdctl_pll_cal(BSP_WG_R5_CDCTL_OSC_HZ, sys_5m);
	check_true(pll.freq >= 100000000UL && pll.freq <= 150000000UL,
		   "CDCTL 16MHz PLL within 100..150 MHz");
	check_true((pll.freq % 5000000UL) == 0UL, "CDCTL 16MHz PLL exact 5Mbps divider");

	/* 2. 双 MAC 共享总线路由 + WG-CDNP v2 端口 0x10 能力发现 + 0xFF 广播发现 */
	memset(&vb, 0, sizeof(vb));
	bsp_wg_r5_sim_hw_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = false;
	cfg.comm.mode = BSP_WG_R5_BUS_CUSTOM;
	cfg.comm.custom_phy.ctx = &vb;
	cfg.comm.custom_phy.ops = &k_vbus_ops;
	cfg.comm.mac_a = 0x01U;
	cfg.comm.mac_b = 0x02U;
	cfg.sensor[0].mode = BSP_WG_R5_FB_SPI_ENCODER;
	cfg.sensor[1].mode = BSP_WG_R5_FB_ABZ;
	cfg.sensor[1].cpr = 4000U;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init app with custom router phy");

	/* 依次发送 0x01 CAPABILITY、0x02 CAPABILITY、0xFF 广播 INFO */
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, WG_CDNP_PORT_CAPABILITY, NULL, 0U);
	vbus_push_kpcd_frame(&vb, 0x00U, 0x02U, 0x40U, WG_CDNP_PORT_CAPABILITY, NULL, 0U);
	vbus_push_kpcd_frame(&vb, 0x00U, 0xFFU, 0x40U, KPCD_PORT_INFO, NULL, 0U);
	wg_dual_r5_app_slow_loop(&app);

	/* 解析回包，确认两轴各自独立响应且 hw_rev==0x0500, axis_count==2 与标准传感器枚举 */
	pos = 0U;
	while (pos + 5U <= vb.d2h_len) {
		uint8_t src = vb.dev_to_host[pos];
		uint8_t dlen = vb.dev_to_host[pos + 2U];
		uint8_t sport = vb.dev_to_host[pos + 3U];
		size_t flen = (size_t)dlen + 5U;
		const uint8_t *pl = &vb.dev_to_host[pos + 5U];

		check_true(pos + flen <= vb.d2h_len, "router reply frame intact");
		if (sport == WG_CDNP_PORT_CAPABILITY && dlen == (2U + WG_CDNP_CAPABILITY_LEN)) {
			uint8_t sensor_type = pl[3];
			uint32_t schema_hash = kpcd_rd_u32(&pl[8]);
			uint8_t axes = pl[20];
			uint16_t hw_rev = (uint16_t)pl[26] | (uint16_t)((uint16_t)pl[27] << 8U);

			check_true(hw_rev == WG_HW_REV_WG_DUAL_R5 && axes == 2U,
				   "WG-CDNP capability reports R5 (0x0500) & 2 axes");
			check_true(schema_hash == WG_CDNP_SCHEMA_HASH,
				   "WG-CDNP schema hash matches generated header");
			if (src == 0x01U) {
				check_true(sensor_type == WG_SENSOR_TYPE_SPI_ENCODER,
					   "Axis A CAP reports SPI_ENCODER (0)");
				saw_cap_a = true;
			}
			if (src == 0x02U) {
				check_true(sensor_type == WG_SENSOR_TYPE_ABZ_ENCODER,
					   "Axis B CAP reports ABZ_ENCODER (2, no Hall clash)");
				saw_cap_b = true;
			}
		} else if (sport == KPCD_PORT_INFO) {
			if (src == 0x01U && strstr((const char *)pl, "wg_dual_r5_A") != NULL)
				saw_info_a = true;
			if (src == 0x02U && strstr((const char *)pl, "wg_dual_r5_B") != NULL)
				saw_info_b = true;
		}
		pos += flen;
	}
	check_true(saw_cap_a && saw_cap_b, "both MAC 0x01 and 0x02 answered WG-CDNP CAP");
	check_true(saw_info_a && saw_info_b, "both axes answered 0xFF broadcast INFO");
}

/* ==================== 6. 端到端闭环有感参数辨识 + 重启重载闭环验证 ==================== */

/**
 * sim_step_r5_axis() - 将 sim_pmsm 物理仿真器与 WG Dual R5 20kHz/1kHz 中断闭环耦合推进 1 ms
 * @app: R5 双轴应用实例
 * @axis: 仿真轴索引（0/1）
 * @sim: PMSM 物理模型指针
 * @enc_dir_phys: 物理编码器安装方向 (+1 / -1)
 * @elec_off_phys: 物理零点电角度偏移 (rad)
 * @use_hall: true=注入 120° 开关霍尔电平, false=注入 14 位 SPI 磁编计数
 * @frame_idx: 单调递增采样序号指针
 */
static void sim_step_r5_axis_ms(wg_dual_r5_app_t *app, uint8_t axis, sim_pmsm_t *sim,
				int8_t enc_dir_phys, float elec_off_phys, bool use_hall,
				uint32_t *frame_idx)
{
	const double dt_fast = 1.0 / 20000.0;
	const bsp_wg_r5_sim_hw_t *hw = bsp_wg_r5_sim_hw_state();
	int k;

	/* 每毫秒刷新一次母线与板载 NTC 监视数据（裸电机不接电机 NTC=4095） */
	(void)bsp_wg_r5_housekeeping(&app->board, 1897U, 2048U, 2048U, 4095U, 4095U);

	for (k = 0; k < 20; k++) {
		foc_abc_t i_abc;
		bsp_wg_r5_frame_t f;
		float inv_apc = 1.0f / app->board.axis[axis].amp_per_count[0];
		double mech;
		double cpr = (double)sim->cfg.encoder_cpr;

		/* 从硬件影子 CCR1(W)/CCR2(V)/CCR3(U) 还原真实 PWM 占空比驱动物理电机 */
		sim->pwm_enabled = hw->en_state[axis];
		if (sim->pwm_enabled) {
			sim->duty.ta =
			    FOC_FROM_FLOAT((float)hw->staged_cc[axis][2] / (float)app->board.arr);
			sim->duty.tb =
			    FOC_FROM_FLOAT((float)hw->staged_cc[axis][1] / (float)app->board.arr);
			sim->duty.tc =
			    FOC_FROM_FLOAT((float)hw->staged_cc[axis][0] / (float)app->board.arr);
		} else {
			sim->duty.ta = FOC_HALF;
			sim->duty.tb = FOC_HALF;
			sim->duty.tc = FOC_HALF;
		}
		sim_pmsm_step(sim, dt_fast);

		/* 生成 12 位量化三相电流帧（含 +-1 码微观热噪声，模拟真实 50 mV/A CSA） */
		sim_pmsm_get_phase_currents(sim, &i_abc);
		(*frame_idx)++;
		f.index = *frame_idx;
		{
			int32_t jitter = (int32_t)((*frame_idx) % 3U) - 1;
			int32_t cu =
			    2048 + jitter + (int32_t)lroundf(FOC_TO_FLOAT(i_abc.a) * inv_apc);
			int32_t cv =
			    2048 - jitter + (int32_t)lroundf(FOC_TO_FLOAT(i_abc.b) * inv_apc);
			int32_t cw = 2048 + (int32_t)lroundf(FOC_TO_FLOAT(i_abc.c) * inv_apc);

			f.u = (uint16_t)cu;
			f.v = (uint16_t)cv;
			f.w = (uint16_t)cw;
			f.valid = BSP_WG_R5_UVW_OK;
		}

		/* 生成物理有感反馈（SPI 磁编或 120° 开关霍尔） */
		mech = sim->mech_angle;
		if (!use_hall) {
			/* 物理编码器读数：elec = dir * mech_raw * pp - elec_off => mech_raw = dir *
			 * (mech + elec_off/pp) */
			double raw_mech =
			    (double)enc_dir_phys *
			    (mech + (double)elec_off_phys / (double)sim->cfg.pole_pairs);
			double norm = fmod(raw_mech, 6.28318530717958647692);

			if (norm < 0.0)
				norm += 6.28318530717958647692;
			bsp_wg_r5_sim_set_sensor_raw(
			    &app->board, axis,
			    (uint32_t)(norm * cpr / 6.28318530717958647692) % sim->cfg.encoder_cpr,
			    true);
		} else {
			/* 标准 120° 开关霍尔 6 扇区真值（带安装偏置 elec_off_phys） */
			static const uint8_t k_hall_seq[6] = {5U, 1U, 3U, 2U, 6U, 4U};
			double elec =
			    fmod(mech * (double)sim->cfg.pole_pairs + (double)elec_off_phys,
				 6.28318530717958647692);
			int sec;

			if (elec < 0.0)
				elec += 6.28318530717958647692;
			sec = (int)(elec / (6.28318530717958647692 / 6.0)) % 6;
			bsp_wg_r5_sim_set_hall(&app->board, axis, k_hall_seq[sec], 0U);
		}

		bsp_wg_r5_sim_advance_us(50U);
		(void)wg_dual_r5_app_fast_isr(app, axis, &f);
	}

	wg_dual_r5_app_medium_isr(app);
	wg_dual_r5_app_slow_loop(app);
}

/**
 * test_r5_sensored_spi_full_id_and_reboot() - 端到端一键有感参数辨识 + Flash 重启闭环调速验证
 */
static void test_r5_sensored_spi_full_id_and_reboot(void)
{
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	wg_dual_r5_id_cfg_t id_cfg;
	wg_dual_r5_id_result_t res;
	sim_pmsm_cfg_t scfg;
	sim_pmsm_t sim;
	uint32_t frame_idx = 0U;
	int ms;
	char report[512];

	/* 未知真实物理电机：7 极对、0.50 Ohm、0.45 mH、15 mWb (Kt=0.1575)、J=0.00035、B=0.00025 */
	sim_pmsm_default_cfg(&scfg);
	scfg.pole_pairs = 7U;
	scfg.rs = 0.50;
	scfg.ld = 0.00045;
	scfg.lq = 0.00045;
	scfg.flux_linkage = 0.015;
	scfg.inertia_j = 0.00035;
	scfg.friction_b = 0.00025;
	scfg.v_bus = 24.0;
	scfg.encoder_cpr = 16384U;
	sim_pmsm_init(&sim, &scfg);

	bsp_wg_r5_sim_hw_reset();
	bsp_wg_r5_flash_sim_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.peak_guard_a = 4.0f; /* 测试台电流守护 4 A */
	cfg.init_pole_pairs[0] = 5U; /* 故意填错初始极对数 (5 != 7) 验证自动发现与复校！ */
	cfg.require_motor_ntc = false;
	cfg.rezero_on_disable = true; /* 启用最严格 R5 每次关管强制重测 1024 帧零偏模式 */
	cfg.enable_flash = true;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init R5 app for full SPI ID");

	/* 先喂 2 ms 空闲监视，随后一键启动有感全套参数辨识 */
	for (ms = 0; ms < 2; ms++)
		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_A, &sim, -1, 1.23f, false, &frame_idx);

	wg_dual_r5_id_default_cfg(&id_cfg);
	id_cfg.rs_test_current_a = 1.5f;
	id_cfg.inertia_iq_amp_a = 1.0f;
	id_cfg.auto_adopt_pole_pairs = true;
	id_cfg.run_flux_id = true;
	id_cfg.run_inertia_id = true;
	id_cfg.save_to_flash = true;
	check_true(wg_dual_r5_id_start(&app, BSP_WG_R5_AXIS_A, &id_cfg) == FOC_OK,
		   "start one-click sensored ID");

	for (ms = 0; ms < 14000; ms++) {
		wg_dual_r5_id_stage_t st;

		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_A, &sim, -1, 1.23f, false, &frame_idx);
		st = wg_dual_r5_id_get_stage(&app, NULL);
		if (st == WG_R5_ID_DONE || st == WG_R5_ID_FAILED)
			break;
	}

	check_true(wg_dual_r5_id_get_stage(&app, NULL) == WG_R5_ID_DONE,
		   "one-click SPI sensored ID completed (DONE)");
	check_true(wg_dual_r5_id_get_result(&app, BSP_WG_R5_AXIS_A, &res), "fetch ID result");
	check_true(res.valid && res.saved_to_flash, "ID valid and saved to AT32F435 Flash");
	check_true(res.pole_pairs == 7U && res.detected_pole_pairs == 7U && res.pole_pairs_matched,
		   "auto-discovered true pole_pairs=7 from wrong guess 5");
	check_true(res.sensor_dir == -1, "auto-detected reversed encoder direction -1");
	check_near(wrap_angle_err(res.elec_offset_rad, 1.23f), 0.0f, 0.10f,
		   "elec_offset within 0.10 rad");
	check_near(res.rs_ohm, 0.50f, 0.05f, "Rs within +-10% of 0.50 Ohm");
	check_near(res.ld_h, 0.00045f, 0.00010f, "Ls within +-22% of 0.45 mH");
	check_near(res.flux_linkage_wb, 0.015f, 0.0015f, "psi_f within +-10% of 15 mWb");
	check_near(res.kt_nm_per_a, 0.1575f, 0.016f, "Kt within +-10% of 0.1575 Nm/A");
	check_near(res.inertia_j, 0.00035f, 0.00007f, "Inertia J within +-20% of 0.00035");
	check_near(res.adc_offset[0], 2048.0f, 2.0f, "ADC zero offset U ~ 2048");
	check_true(wg_dual_r5_format_id_report(&res, report, sizeof(report)) > 120U &&
		       strstr(report, "PASS") != NULL,
		   "zero-printf ASCII ID report formatted");

	/* 模拟断电重启：从 Flash 自动恢复全部参数（零手工配置），实测闭环调速 40 rad/s */
	sim_pmsm_init(&sim, &scfg);
	bsp_wg_r5_sim_hw_reset();
	frame_idx = 0U;
	cfg.init_pole_pairs[0] = 2U; /* 故意填错，确认完全以 Flash 持久化参数为准 */
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "cold-boot from saved Flash");
	check_true(app.axis_app[0].motor.param.pole_pairs == 7U, "reloaded pole_pairs=7");
	check_true(app.axis_app[0].encoder.cfg.direction == -1, "reloaded encoder_dir=-1");
	check_true(!app.board.axis[0].calibrated,
		   "Flash reload keeps calibrated=false until live 1024-frame zero check");

	/* 上电快速 1024 帧零偏 -> 武装闭环 -> 速度 40 rad/s 跟踪验证 */
	for (ms = 0; ms < 2; ms++)
		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_A, &sim, -1, 1.23f, false, &frame_idx);
	check_true(wg_dual_r5_app_start_zero_calib(&app, BSP_WG_R5_AXIS_A) == FOC_OK,
		   "boot live zero calib");
	for (ms = 0; ms < 80; ms++) {
		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_A, &sim, -1, 1.23f, false, &frame_idx);
		if (app.board.axis[0].calibrated &&
		    app.axis_app[0].motor.fsm.state == FOC_STATE_IDLE)
			break;
	}
	check_true(app.board.axis[0].calibrated, "boot live zero calib passed");

	(void)foc_set_mode(&app.axis_app[0].motor, FOC_MODE_SPEED);
	foc_set_target_speed(&app.axis_app[0].motor, FOC_R(40.0));
	check_true(wg_dual_r5_app_arm_and_enable(&app, BSP_WG_R5_AXIS_MASK_A) == FOC_OK,
		   "arm axis A after Flash reload");
	for (ms = 0; ms < 2500; ms++)
		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_A, &sim, -1, 1.23f, false, &frame_idx);
	check_near((float)sim.mech_speed, 40.0f, 3.0f,
		   "post-ID Flash-boot speed loop tracks 40 rad/s");
}

/* ==================== 7. 120° 开关霍尔 6 扇区自动学习与磁链辨识测试 ==================== */

/**
 * test_r5_digital_hall_learn_and_id() - 验证轴 B 120° 开关霍尔自动学习 6 扇区表与磁链辨识
 */
static void test_r5_digital_hall_learn_and_id(void)
{
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	wg_dual_r5_id_cfg_t id_cfg;
	wg_dual_r5_id_result_t res;
	sim_pmsm_cfg_t scfg;
	sim_pmsm_t sim;
	uint32_t frame_idx = 0U;
	int ms;

	sim_pmsm_default_cfg(&scfg);
	scfg.pole_pairs = 4U;
	scfg.rs = 0.60;
	scfg.ld = 0.0005;
	scfg.lq = 0.0005;
	scfg.flux_linkage = 0.018;
	scfg.inertia_j = 0.0003;
	scfg.friction_b = 0.0002;
	scfg.v_bus = 24.0;
	sim_pmsm_init(&sim, &scfg);

	bsp_wg_r5_sim_hw_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = false;
	cfg.peak_guard_a = 4.0f;
	cfg.init_pole_pairs[1] = 4U;
	cfg.sensor[1].mode = BSP_WG_R5_FB_DIGITAL_HALL;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init R5 app with Axis B Hall120");
	check_true(app.axis_app[1].proto.cdnp.elec_sensor_type == WG_SENSOR_TYPE_DIGITAL_HALL,
		   "Axis B Hall120 reports canonical DIGITAL_HALL (3)");

	for (ms = 0; ms < 2; ms++)
		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_B, &sim, 1, 0.70f, true, &frame_idx);

	wg_dual_r5_id_default_cfg(&id_cfg);
	id_cfg.rs_test_current_a = 1.5f;
	id_cfg.run_flux_id = true;
	id_cfg.run_inertia_id = false;
	id_cfg.save_to_flash = false;
	id_cfg.print_report = false;
	check_true(wg_dual_r5_id_start(&app, BSP_WG_R5_AXIS_B, &id_cfg) == FOC_OK,
		   "start Axis B Hall120 ID");

	for (ms = 0; ms < 10000; ms++) {
		wg_dual_r5_id_stage_t st;

		sim_step_r5_axis_ms(&app, BSP_WG_R5_AXIS_B, &sim, 1, 0.70f, true, &frame_idx);
		st = wg_dual_r5_id_get_stage(&app, NULL);
		if (st == WG_R5_ID_DONE || st == WG_R5_ID_FAILED)
			break;
	}

	check_true(wg_dual_r5_id_get_stage(&app, NULL) == WG_R5_ID_DONE,
		   "Axis B Hall120 learn + flux ID completed");
	check_true(wg_dual_r5_id_get_result(&app, BSP_WG_R5_AXIS_B, &res) && res.valid,
		   "Axis B Hall120 ID result valid");
	check_near(res.rs_ohm, 0.60f, 0.06f, "Hall axis Rs ~ 0.60 Ohm");
	check_near(res.flux_linkage_wb, 0.018f, 0.0025f, "Hall axis psi_f ~ 18 mWb");
}

/* ==================== 8. 上位机总线 RPC、未零偏安全拦截与 0x14 SYNC 单边沿双轴武装测试
 * ==================== */

/**
 * test_r5_studio_bus_rpc_and_sync_arm() - 验证 Studio 端口 0x11/0x13/0x14 与 R5 联锁桥接
 */
static void test_r5_studio_bus_rpc_and_sync_arm(void)
{
	test_vbus_t vb;
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	const bsp_wg_r5_sim_hw_t *hw = bsp_wg_r5_sim_hw_state();
	bsp_wg_r5_frame_t f0, f1;
	uint8_t pl[12];
	uint32_t k;
	size_t pos;
	bool saw_rpc_ack = false;
	bool saw_diag_ok = false;

	memset(&vb, 0, sizeof(vb));
	bsp_wg_r5_sim_hw_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = false;
	cfg.comm.mode = BSP_WG_R5_BUS_CUSTOM;
	cfg.comm.custom_phy.ctx = &vb;
	cfg.comm.custom_phy.ops = &k_vbus_ops;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init app for Studio bus test");

	/* 1. 喂入母线/温度及 1 拍空闲采样（尚未 1024 帧零偏） */
	check_true(bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U),
		   "housekeeping healthy");
	memset(&f0, 0, sizeof(f0));
	memset(&f1, 0, sizeof(f1));
	f0.index = 1U;
	f0.u = 2048U;
	f0.v = 2048U;
	f0.w = 2048U;
	f0.valid = BSP_WG_R5_UVW_OK;
	f1 = f0;
	bsp_wg_r5_sim_set_sensor_raw(&app.board, 0U, 1000U, true);
	bsp_wg_r5_sim_set_sensor_raw(&app.board, 1U, 2000U, true);
	check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "idle frame A");
	check_true(wg_dual_r5_app_fast_isr(&app, 1U, &f1), "idle frame B");

	/* 2. 未零偏前上位机直接写 KPCD state=2 -> 必须安全回退且不触发板级跳闸 */
	pl[0] = KPCD_REG_CMD_WRITE;
	kpcd_wr_u16(&pl[1], KPCD_REG_STATE);
	pl[3] = KPCD_STATE_SPEED;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_REG, pl, 4U);
	wg_dual_r5_app_slow_loop(&app);
	wg_dual_r5_app_medium_isr(&app);
	check_true(app.board.error == BSP_WG_R5_OK && hw->arm_pulse_count == 0U &&
		       app.axis_app[0].proto.regmap.mem[KPCD_REG_STATE] == KPCD_STATE_IDLE,
		   "uncalibrated KPCD enable cleanly rejected without tripping board");

	/* 3. 通过端口 0x11 发送标准 WG_RPC_TASK_FULL_MOTOR_ID (9) 启动并随后中止 */
	vb.d2h_len = 0U;
	pl[0] = WG_RPC_CMD_START;
	pl[1] = WG_RPC_TASK_FULL_MOTOR_ID;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, WG_CDNP_PORT_RPC, pl, 2U);
	wg_dual_r5_app_slow_loop(&app);
	check_true(app.id.stage == WG_R5_ID_WAIT_ZERO && app.id.axis == BSP_WG_R5_AXIS_A,
		   "port 0x11 FULL_MOTOR_ID (9) started R5 pipeline");
	pos = 0U;
	while (pos + 5U <= vb.d2h_len) {
		uint8_t dlen = vb.dev_to_host[pos + 2U];
		uint8_t sport = vb.dev_to_host[pos + 3U];
		const uint8_t *rpl = &vb.dev_to_host[pos + 5U];

		if (sport == WG_CDNP_PORT_RPC && dlen >= 4U && rpl[0] == 0U &&
		    rpl[1] == WG_RPC_TASK_FULL_MOTOR_ID)
			saw_rpc_ack = true;
		pos += (size_t)dlen + 5U;
	}
	check_true(saw_rpc_ack, "port 0x11 returned OK ack for FULL_MOTOR_ID (9)");

	pl[0] = WG_RPC_CMD_ABORT;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, WG_CDNP_PORT_RPC, pl, 1U);
	wg_dual_r5_app_slow_loop(&app);
	check_true(app.id.stage == WG_R5_ID_FAILED &&
		       app.last_id[0].fail_reason == WG_R5_ID_ERR_ABORTED,
		   "port 0x11 ABORT cleanly stopped FULL_MOTOR_ID");

	/* 4. 完成双轴 1024 帧零偏后，发送双轴 0x14 SYNC ARM_TARGET + 0xFF 广播 EXEC_SYNC */
	check_true(wg_dual_r5_app_start_zero_calib(&app, 0U) == FOC_OK, "start zero A");
	check_true(wg_dual_r5_app_start_zero_calib(&app, 1U) == FOC_OK, "start zero B");
	wg_dual_r5_app_medium_isr(&app);
	for (k = 0U; k < BSP_WG_R5_MIN_ZERO_FRAMES + 4U; k++) {
		if ((k % 20U) == 0U)
			(void)bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U);
		f0.index++;
		f1.index++;
		check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "zero frame A");
		check_true(wg_dual_r5_app_fast_isr(&app, 1U, &f1), "zero frame B");
		if ((k % 20U) == 19U)
			wg_dual_r5_app_medium_isr(&app);
	}
	wg_dual_r5_app_medium_isr(&app);
	check_true(app.board.axis[0].calibrated && app.board.axis[1].calibrated,
		   "both axes calibrated after 1024 frames");

	pl[0] = WG_SYNC_CMD_ARM_TARGET;
	pl[1] = KPCD_STATE_SPEED;
	kpcd_wr_f32(&pl[2], 20.0f);
	kpcd_wr_f32(&pl[6], 0.0f);
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, WG_CDNP_PORT_SYNC, pl, 10U);
	kpcd_wr_f32(&pl[2], -20.0f);
	vbus_push_kpcd_frame(&vb, 0x00U, 0x02U, 0x40U, WG_CDNP_PORT_SYNC, pl, 10U);
	pl[0] = WG_SYNC_CMD_EXEC_SYNC;
	kpcd_wr_u16(&pl[1], 7U);
	vbus_push_kpcd_frame(&vb, 0x00U, 0xFFU, 0x40U, WG_CDNP_PORT_SYNC, pl, 3U);

	wg_dual_r5_app_slow_loop(&app);
	wg_dual_r5_app_medium_isr(&app);
	f0.index++;
	f1.index++;
	check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "first running fast frame A");
	check_true(wg_dual_r5_app_fast_isr(&app, 1U, &f1), "first running fast frame B");
	check_true(app.board.error == BSP_WG_R5_OK && app.board.axis[0].running &&
		       app.board.axis[1].running,
		   "0xFF broadcast SYNC armed & started both axes");
	check_true(hw->arm_pulse_count == 1U && hw->last_arm_mask == BSP_WG_R5_AXIS_MASK_BOTH,
		   "both axes armed via ONE single PC9 ARM rising edge");

	/* 5. 查询 0x13 DIAG 确认上报 R5 reg0=0(OK), reg1=0x0F(calibrated|running|ntc_ok|bus_ok) */
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, WG_CDNP_PORT_DIAG, NULL, 0U);
	wg_dual_r5_app_slow_loop(&app);
	pos = 0U;
	while (pos + 5U <= vb.d2h_len) {
		uint8_t dlen = vb.dev_to_host[pos + 2U];
		uint8_t sport = vb.dev_to_host[pos + 3U];
		const uint8_t *rpl = &vb.dev_to_host[pos + 5U];

		if (sport == WG_CDNP_PORT_DIAG && dlen == (2U + WG_CDNP_DIAG_LEN)) {
			uint16_t reg0 = kpcd_rd_u16(&rpl[12]);
			uint16_t reg1 = kpcd_rd_u16(&rpl[14]);

			if (reg0 == (uint16_t)BSP_WG_R5_OK && reg1 == 0x000FU)
				saw_diag_ok = true;
		}
		pos += (size_t)dlen + 5U;
	}
	check_true(saw_diag_ok, "port 0x13 DIAG reports R5 reg0=0 (OK), reg1=0x0F (all healthy)");
}

/* ==================== 9. CAN2 双轴 MIT 关节协议与 ES0003 永久锁死测试 ==================== */

/**
 * test_r5_can2_mit_and_es0003_lockout() - 验证 CAN2 MIT 使能门禁、阻抗控制、设零位与 ES0003 锁死
 */
static void test_r5_can2_mit_and_es0003_lockout(void)
{
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	bsp_wg_r5_frame_t f0;
	bsp_wg_r5_can_frame_t tx;
	const bsp_wg_r5_sim_hw_t *hw = bsp_wg_r5_sim_hw_state();
	static const uint8_t k_en[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFCU};
	static const uint8_t k_dis[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFDU};
	static const uint8_t k_zero[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFEU};
	uint8_t cmd_buf[8];
	foc_can_mit_cmd_t cmd;
	uint32_t k;

	bsp_wg_r5_sim_hw_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = false;
	cfg.enable_can_mit = true;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init R5 app with CAN2 MIT enabled");
	check_true(app.can.inited, "CAN2 MIT runtime initialized");

	check_true(bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U),
		   "CAN2 test housekeeping OK");
	memset(&f0, 0, sizeof(f0));
	f0.index = 1U;
	f0.u = 2048U;
	f0.v = 2048U;
	f0.w = 2048U;
	f0.valid = BSP_WG_R5_UVW_OK;
	bsp_wg_r5_sim_set_sensor_raw(&app.board, 0U, 2048U, true);
	bsp_wg_r5_sim_set_sensor_raw(&app.board, 1U, 4096U, true);
	check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "CAN2 idle frame A");

	/* 1. 未零偏前收到 MIT ENABLE -> R5 联锁必须拒绝使能且回传故障反馈帧 */
	check_true(bsp_wg_r5_can_push_rx(&app.can, BSP_WG_R5_CAN_DEFAULT_ID_A, k_en, 8U),
		   "push MIT ENABLE before zero calib");
	wg_dual_r5_app_slow_loop(&app);
	check_true(app.can.grant_denies == 1U && hw->arm_pulse_count == 0U &&
		       !app.board.axis[0].running,
		   "CAN2 MIT ENABLE safely denied before 1024-frame zero calib");
	check_true(bsp_wg_r5_can_sim_pop_tx(&app.can, &tx) && tx.data[0] == 0x01U &&
		       tx.data[7] != 0U,
		   "CAN2 MIT denied feedback carries motor_id=1 and non-zero status");

	/* 2. 完成轴 A 1024 帧静态零偏后，发送 MIT ENABLE + SET_ZERO + 阻抗控制帧 */
	check_true(wg_dual_r5_app_start_zero_calib(&app, 0U) == FOC_OK, "start zero A for CAN2");
	wg_dual_r5_app_medium_isr(&app);
	for (k = 0U; k < BSP_WG_R5_MIN_ZERO_FRAMES + 4U; k++) {
		if ((k % 20U) == 0U)
			(void)bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U);
		f0.index++;
		check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "zero frame A for CAN2");
		if ((k % 20U) == 19U)
			wg_dual_r5_app_medium_isr(&app);
	}
	wg_dual_r5_app_medium_isr(&app);
	check_true(app.board.axis[0].calibrated, "Axis A zero calibrated for CAN2");

	check_true(bsp_wg_r5_can_push_rx(&app.can, BSP_WG_R5_CAN_DEFAULT_ID_A, k_en, 8U),
		   "push MIT ENABLE after zero calib");
	wg_dual_r5_app_slow_loop(&app);
	wg_dual_r5_app_medium_isr(&app);
	f0.index++;
	check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "running frame A after CAN2 ENABLE");
	check_true(app.board.axis[0].running && hw->arm_pulse_count == 1U,
		   "CAN2 MIT ENABLE armed Axis A via single PC9 edge");
	check_true(bsp_wg_r5_can_sim_pop_tx(&app.can, &tx) && tx.data[0] == 0x01U &&
		       tx.data[7] == 0U,
		   "CAN2 MIT ENABLE feedback reports healthy status");

	check_true(bsp_wg_r5_can_push_rx(&app.can, BSP_WG_R5_CAN_DEFAULT_ID_A, k_zero, 8U),
		   "push MIT SET_ZERO");
	cmd.pos_rad = 1.5f;
	cmd.vel_rad_s = 0.0f;
	cmd.kp_nm_rad = 20.0f;
	cmd.kd_nm_s_rad = 0.5f;
	cmd.torque_ff_nm = 0.1f;
	foc_can_mit_pack_cmd(&app.can.cfg.mit[0], &cmd, cmd_buf);
	check_true(bsp_wg_r5_can_push_rx(&app.can, BSP_WG_R5_CAN_DEFAULT_ID_A, cmd_buf, 8U),
		   "push MIT impedance control frame");
	wg_dual_r5_app_slow_loop(&app);
	check_true(app.axis_app[0].motor.mode == FOC_MODE_IMPEDANCE,
		   "CAN2 MIT control frame switched Axis A to IMPEDANCE mode");
	check_true(bsp_wg_r5_can_sim_pop_tx(&app.can, &tx) &&
		       bsp_wg_r5_can_sim_pop_tx(&app.can, &tx),
		   "CAN2 MIT emitted feedback frames for SET_ZERO and CONTROL");

	check_true(bsp_wg_r5_can_push_rx(&app.can, BSP_WG_R5_CAN_DEFAULT_ID_A, k_dis, 8U),
		   "push MIT DISABLE");
	wg_dual_r5_app_slow_loop(&app);
	wg_dual_r5_app_medium_isr(&app);
	f0.index++;
	check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "fast ISR executes MIT DISABLE");
	check_true(!app.board.axis[0].running, "CAN2 MIT DISABLE stopped Axis A");
	while (bsp_wg_r5_can_sim_pop_tx(&app.can, &tx))
		;

	/* 3. ES0003 CAN2 错误中断锁死后，后续一切 MIT 帧必须被丢弃且绝不再发包 */
	bsp_wg_r5_on_can2_error_irq(&app.board);
	check_true(app.board.can_locked && app.board.error == BSP_WG_R5_ERR_CAN_LOCKED,
		   "ES0003 error IRQ latched can_locked");
	check_true(bsp_wg_r5_can_push_rx(&app.can, BSP_WG_R5_CAN_DEFAULT_ID_A, k_en, 8U),
		   "queue MIT frame after ES0003 lockout");
	wg_dual_r5_app_slow_loop(&app);
	check_true(!bsp_wg_r5_can_sim_pop_tx(&app.can, &tx) && app.can.rx_drops >= 1U,
		   "locked CAN2 silently drops RX frames and emits zero TX frames");
}

/* ==================== 10. 端口 0x08 IAP 在线烧录与安全分区/运行态保护测试 ==================== */

/**
 * test_r5_port08_iap_and_protection() - 验证 0x08 IAP 擦写读/CRC16、Boot/NV
 * 保护、运行态拦截与软复位
 */
static void test_r5_port08_iap_and_protection(void)
{
	test_vbus_t vb;
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	bsp_wg_r5_slopes_t slopes;
	bsp_wg_r5_frame_t f0;
	uint8_t img[64];
	uint8_t pl[80];
	uint16_t expected_crc;
	uint16_t got_crc = 0U;
	uint8_t status_byte = 0xFFU;
	uint32_t k;
	size_t pos;
	bool saw_read_match = false;
	bool saw_crc_match = false;

	memset(&vb, 0, sizeof(vb));
	bsp_wg_r5_sim_hw_reset();
	bsp_wg_r5_flash_sim_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = true;
	cfg.comm.mode = BSP_WG_R5_BUS_CUSTOM;
	cfg.comm.custom_phy.ctx = &vb;
	cfg.comm.custom_phy.ops = &k_vbus_ops;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init R5 app for 0x08 IAP test");

	/* 验证顶层斜率注入封装接口 */
	for (k = 0U; k < 3U; k++) {
		slopes.mv_per_amp[0][k] = 50.2f;
		slopes.mv_per_amp[1][k] = 49.8f;
	}
	slopes.bus_ratio = 15.72f;
	check_true(wg_dual_r5_app_apply_slopes(&app, &slopes),
		   "wg_dual_r5_app_apply_slopes accepted valid 6ch calibration");

	for (k = 0U; k < sizeof(img); k++)
		img[k] = (uint8_t)(0xA5U ^ (k * 7U));
	expected_crc = kpcd_crc16(img, sizeof(img));

	/* 1. 尝试擦除 Bootloader (0x08000000) 与双轴 NV 参数区 (0x080FC000) -> 必须全部拒绝 */
	pl[0] = KPCD_IAP_CMD_ERASE;
	kpcd_wr_u32(&pl[1], BSP_WG_R5_BOOT_BASE);
	kpcd_wr_u32(&pl[5], 2048UL);
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 9U);
	wg_dual_r5_app_slow_loop(&app);
	check_true(vb.d2h_len >= 6U && vb.dev_to_host[5] == 1U,
		   "0x08 IAP rejects erasing protected BOOT region");

	kpcd_wr_u32(&pl[1], BSP_WG_R5_NV_BASE);
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 9U);
	wg_dual_r5_app_slow_loop(&app);
	check_true(vb.d2h_len >= 6U && vb.dev_to_host[5] == 1U,
		   "0x08 IAP rejects erasing protected 16KB NV_PARAM region");

	/* 2. 在合法 APP 区 (0x08008000) 执行 擦除 -> 写入 -> 回读 -> CRC16 校验 */
	kpcd_wr_u32(&pl[1], BSP_WG_R5_APP_BASE);
	kpcd_wr_u32(&pl[5], 4096UL);
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 9U);
	wg_dual_r5_app_slow_loop(&app);
	check_true(vb.d2h_len >= 6U && vb.dev_to_host[5] == 0U,
		   "0x08 IAP erase in APP region succeeded");

	pl[0] = KPCD_IAP_CMD_WRITE;
	kpcd_wr_u32(&pl[1], BSP_WG_R5_APP_BASE);
	memcpy(&pl[5], img, sizeof(img));
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 5U + sizeof(img));
	wg_dual_r5_app_slow_loop(&app);
	check_true(vb.d2h_len >= 6U && vb.dev_to_host[5] == 0U,
		   "0x08 IAP write 64 bytes into APP region succeeded");

	pl[0] = KPCD_IAP_CMD_READ;
	kpcd_wr_u32(&pl[1], BSP_WG_R5_APP_BASE);
	pl[5] = (uint8_t)sizeof(img);
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 6U);
	wg_dual_r5_app_slow_loop(&app);
	pos = 0U;
	while (pos + 5U <= vb.d2h_len) {
		uint8_t dlen = vb.dev_to_host[pos + 2U];
		uint8_t sport = vb.dev_to_host[pos + 3U];
		const uint8_t *rpl = &vb.dev_to_host[pos + 5U];

		if (sport == KPCD_PORT_IAP && dlen == (uint8_t)(3U + sizeof(img)) && rpl[0] == 0U &&
		    memcmp(&rpl[1], img, sizeof(img)) == 0)
			saw_read_match = true;
		pos += (size_t)dlen + 5U;
	}
	check_true(saw_read_match, "0x08 IAP read-back matches programmed firmware bytes");

	pl[0] = KPCD_IAP_CMD_CAL_CRC;
	kpcd_wr_u32(&pl[1], BSP_WG_R5_APP_BASE);
	kpcd_wr_u32(&pl[5], (uint32_t)sizeof(img));
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 9U);
	wg_dual_r5_app_slow_loop(&app);
	pos = 0U;
	while (pos + 5U <= vb.d2h_len) {
		uint8_t dlen = vb.dev_to_host[pos + 2U];
		uint8_t sport = vb.dev_to_host[pos + 3U];
		const uint8_t *rpl = &vb.dev_to_host[pos + 5U];

		if (sport == KPCD_PORT_IAP && dlen == 5U && rpl[0] == 0U) {
			got_crc = kpcd_rd_u16(&rpl[1]);
			if (got_crc == expected_crc)
				saw_crc_match = true;
		}
		pos += (size_t)dlen + 5U;
	}
	check_true(saw_crc_match, "0x08 IAP streaming CRC16 matches expected digest");

	/* 3. 轴运行期间尝试 0x08 IAP 擦除 -> 必须被安全拒绝；写 DO_REBOOT=1 后自动关管并记录请求 */
	check_true(bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U),
		   "IAP running-guard housekeeping OK");
	memset(&f0, 0, sizeof(f0));
	f0.index = 1U;
	f0.u = 2048U;
	f0.v = 2048U;
	f0.w = 2048U;
	f0.valid = BSP_WG_R5_UVW_OK;
	bsp_wg_r5_sim_set_sensor_raw(&app.board, 0U, 100U, true);
	check_true(wg_dual_r5_app_start_zero_calib(&app, 0U) == FOC_OK, "zero A for IAP guard");
	wg_dual_r5_app_medium_isr(&app);
	for (k = 0U; k < BSP_WG_R5_MIN_ZERO_FRAMES + 4U; k++) {
		if ((k % 20U) == 0U)
			(void)bsp_wg_r5_housekeeping(&app.board, 1897U, 2048U, 2048U, 4095U, 4095U);
		f0.index++;
		check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "zero frame A for IAP guard");
		if ((k % 20U) == 19U)
			wg_dual_r5_app_medium_isr(&app);
	}
	wg_dual_r5_app_medium_isr(&app);
	check_true(wg_dual_r5_app_arm_and_enable(&app, BSP_WG_R5_AXIS_MASK_A) == FOC_OK,
		   "arm Axis A for IAP running-guard test");
	wg_dual_r5_app_medium_isr(&app);
	f0.index++;
	check_true(wg_dual_r5_app_fast_isr(&app, 0U, &f0), "running frame A for IAP guard");
	check_true(app.board.axis[0].running, "Axis A running before IAP erase attempt");

	pl[0] = KPCD_IAP_CMD_ERASE;
	kpcd_wr_u32(&pl[1], BSP_WG_R5_APP_BASE);
	kpcd_wr_u32(&pl[5], 2048UL);
	vb.d2h_len = 0U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_IAP, pl, 9U);
	wg_dual_r5_app_slow_loop(&app);
	if (vb.d2h_len >= 6U)
		status_byte = vb.dev_to_host[5];
	check_true(status_byte == 1U, "0x08 IAP erase blocked while motor axis is running");

	/* 写 DO_REBOOT=1 (进 Bootloader) 须立即关管并记录 last_reboot_req=1 */
	pl[0] = KPCD_REG_CMD_WRITE;
	kpcd_wr_u16(&pl[1], KPCD_REG_DO_REBOOT);
	pl[3] = 1U;
	vbus_push_kpcd_frame(&vb, 0x00U, 0x01U, 0x40U, KPCD_PORT_REG, pl, 4U);
	wg_dual_r5_app_slow_loop(&app);
	wg_dual_r5_app_medium_isr(&app);
	check_true(!app.board.axis[0].running && app.last_reboot_req == 1U,
		   "DO_REBOOT safely inhibited power stage and latched mode=1");
}

/* ==================== 11. PC14/PC7 nFAULT 下降沿短脉冲捕获、恢复与双轴一致性测试
 * ==================== */

/**
 * r5_test_zero_and_arm_both() - 辅助函数：完成双轴 1024 帧零偏筛查并经单次 PC9 脉冲同步启动
 */
static bool r5_test_zero_and_arm_both(wg_dual_r5_app_t *app, bsp_wg_r5_frame_t *fa,
				      bsp_wg_r5_frame_t *fb)
{
	uint32_t k;

	if (!bsp_wg_r5_housekeeping(&app->board, 1897U, 2048U, 2048U, 4095U, 4095U))
		return false;
	if (wg_dual_r5_app_start_zero_calib(app, BSP_WG_R5_AXIS_A) != FOC_OK ||
	    wg_dual_r5_app_start_zero_calib(app, BSP_WG_R5_AXIS_B) != FOC_OK)
		return false;
	wg_dual_r5_app_medium_isr(app);
	for (k = 0U; k < BSP_WG_R5_MIN_ZERO_FRAMES + 4U; k++) {
		if ((k % 20U) == 0U)
			(void)bsp_wg_r5_housekeeping(&app->board, 1897U, 2048U, 2048U, 4095U,
						     4095U);
		fa->index++;
		fb->index++;
		if (!wg_dual_r5_app_fast_isr(app, BSP_WG_R5_AXIS_A, fa) ||
		    !wg_dual_r5_app_fast_isr(app, BSP_WG_R5_AXIS_B, fb))
			return false;
		if ((k % 20U) == 19U)
			wg_dual_r5_app_medium_isr(app);
	}
	wg_dual_r5_app_medium_isr(app);
	if (!app->board.axis[0].calibrated || !app->board.axis[1].calibrated)
		return false;
	if (wg_dual_r5_app_arm_and_enable(app, BSP_WG_R5_AXIS_MASK_BOTH) != FOC_OK)
		return false;
	wg_dual_r5_app_medium_isr(app);
	fa->index++;
	fb->index++;
	return wg_dual_r5_app_fast_isr(app, BSP_WG_R5_AXIS_A, fa) &&
	       wg_dual_r5_app_fast_isr(app, BSP_WG_R5_AXIS_B, fb);
}

/**
 * test_r5_nfault_exint_short_pulse_and_recovery() - 验证 8 us
 * 帧间短脉冲捕获、启停防误触、外设中断兼容与恢复
 */
static void test_r5_nfault_exint_short_pulse_and_recovery(void)
{
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	bsp_wg_r5_frame_t fa;
	bsp_wg_r5_frame_t fb;
	bsp_wg_r5_sim_hw_t *hw = bsp_wg_r5_sim_hw_state();
	uint32_t arm_before;

	bsp_wg_r5_sim_hw_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.enable_flash = false;
	cfg.sensor[BSP_WG_R5_AXIS_A].mode = BSP_WG_R5_FB_ABZ;
	cfg.sensor[BSP_WG_R5_AXIS_A].cpr = 4096U;
	cfg.sensor[BSP_WG_R5_AXIS_B].mode = BSP_WG_R5_FB_ABZ;
	cfg.sensor[BSP_WG_R5_AXIS_B].cpr = 4096U;
	check_true(wg_dual_r5_app_init(&app, &cfg) == FOC_OK, "init R5 app for nFAULT EXINT test");

	memset(&fa, 0, sizeof(fa));
	fa.index = 10U;
	fa.u = 2048U;
	fa.v = 2048U;
	fa.w = 2048U;
	fa.valid = BSP_WG_R5_UVW_OK;
	fb = fa;
	bsp_wg_r5_sim_set_sensor_raw(&app.board, BSP_WG_R5_AXIS_A, 1024U, true);
	bsp_wg_r5_sim_set_sensor_raw(&app.board, BSP_WG_R5_AXIS_B, 2048U, true);

	/* 1. 未使能停机态下 nFAULT 边沿（如上电/EN 拉低）绝不误触发 */
	check_true(!hw->nfault_irq_enabled[0] && !hw->nfault_irq_enabled[1] &&
		       app.board.nfault_irq_enabled_mask == 0U,
		   "nFAULT EXINT masked before arm");
	wg_dual_r5_app_on_nfault_irq(&app, BSP_WG_R5_AXIS_A);
	wg_dual_r5_app_on_nfault_irq(&app, BSP_WG_R5_AXIS_B);
	check_true(app.board.error == BSP_WG_R5_OK && app.board.nfault_latched_mask == 0U,
		   "spurious nFAULT edges while inhibited cause zero false triggers");

	/* 2. 正常双轴启机 -> 正常停机（模拟 EN 1->0 引发 PC14/PC7 下降沿）绝不误触发 */
	check_true(r5_test_zero_and_arm_both(&app, &fa, &fb), "dual-axis normal start OK");
	check_true(hw->nfault_irq_enabled[0] && hw->nfault_irq_enabled[1] &&
		       app.board.nfault_irq_enabled_mask == BSP_WG_R5_AXIS_MASK_BOTH &&
		       app.axis_app[0].motor.fsm.state == FOC_STATE_RUNNING &&
		       app.axis_app[1].motor.fsm.state == FOC_STATE_RUNNING,
		   "normal arm unmasked both nFAULT EXINT lines and entered RUNNING");

	wg_dual_r5_app_disable(&app, BSP_WG_R5_AXIS_MASK_BOTH);
	wg_dual_r5_app_medium_isr(&app);
	fa.index++;
	fb.index++;
	check_true(wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_A, &fa) &&
		       wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_B, &fb),
		   "fast ISR executes normal dual-axis disable");
	/* 模拟 r5_hw_inhibit 拉低 EN 瞬间在 PC14/PC7 上产生的正常下降沿 */
	wg_dual_r5_app_on_nfault_irq(&app, BSP_WG_R5_AXIS_A);
	wg_dual_r5_app_on_nfault_irq(&app, BSP_WG_R5_AXIS_B);
	check_true(!hw->nfault_irq_enabled[0] && !hw->nfault_irq_enabled[1] &&
		       app.board.error == BSP_WG_R5_OK && app.board.nfault_latched_mask == 0U &&
		       app.axis_app[0].motor.fsm.state == FOC_STATE_IDLE &&
		       app.axis_app[1].motor.fsm.state == FOC_STATE_IDLE,
		   "normal shutdown masks EXINT before EN low with zero false trigger");

	/* 3. 双轴 20 kHz 运行期间：轴 A (PC14) 出现 8 us 帧间短脉冲，下一帧前电平已恢复高 */
	check_true(r5_test_zero_and_arm_both(&app, &fa, &fb), "re-arm both axes for 8 us pulse A");
	bsp_wg_r5_sim_advance_us(10U);
	hw->hw_ready[BSP_WG_R5_AXIS_A] = false;
	wg_dual_r5_app_on_nfault_irq(&app, BSP_WG_R5_AXIS_A);
	bsp_wg_r5_sim_advance_us(8U);
	hw->hw_ready[BSP_WG_R5_AXIS_A] = true; /* 8 us 脉冲结束，距下一 50 us ADC 帧尚余 32 us */

	check_true(app.board.error == BSP_WG_R5_ERR_TRIPPED &&
		       app.board.nfault_latched_mask == BSP_WG_R5_AXIS_MASK_A && !hw->en_state[0] &&
		       !hw->en_state[1] && !hw->nfault_irq_enabled[0] &&
		       !hw->nfault_irq_enabled[1] && !app.board.axis[0].running &&
		       !app.board.axis[1].running,
		   "8 us inter-frame PC14 pulse latched and inhibited both axes immediately");
	check_true(
	    app.axis_app[0].motor.fsm.state == FOC_STATE_FAULT &&
		app.axis_app[1].motor.fsm.state == FOC_STATE_FAULT &&
		(foc_fault_get_latched(&app.axis_app[0].motor.fault) & FOC_FAULT_DRV_FAULT) != 0U &&
		(foc_fault_get_latched(&app.axis_app[1].motor.fault) & FOC_FAULT_HW_BREAK) != 0U,
	    "dual-axis motor FSM and fault flags stay consistent after PC14 8 us pulse");
	check_true(!bsp_wg_r5_grant_once(&app.board, BSP_WG_R5_AXIS_MASK_BOTH),
		   "PC9 ARM grant stays rejected while PC14 fault is latched despite ready=HIGH");
	fa.index++;
	fb.index++;
	check_true(!wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_A, &fa) &&
		       !wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_B, &fb),
		   "next 50 us fast ISR stays safely halted after 8 us pulse latch");

	/* 4. 故障恢复校验：硬件仍故障时拒绝清除；恢复后可清故障，但仍强制重做零偏与 PC9 授权 */
	hw->hw_ready[BSP_WG_R5_AXIS_A] = false;
	check_true(wg_dual_r5_app_clear_fault(&app) == FOC_ERR_NOT_READY &&
		       app.board.error == BSP_WG_R5_ERR_TRIPPED,
		   "clear_fault rejected while physical nFAULT is still low");
	hw->hw_ready[BSP_WG_R5_AXIS_A] = true;
	check_true(wg_dual_r5_app_clear_fault(&app) == FOC_OK && app.board.error == BSP_WG_R5_OK &&
		       app.board.nfault_latched_mask == 0U &&
		       app.axis_app[0].motor.fsm.state == FOC_STATE_IDLE &&
		       app.axis_app[1].motor.fsm.state == FOC_STATE_IDLE &&
		       foc_fault_get_latched(&app.axis_app[0].motor.fault) == FOC_FAULT_NONE &&
		       foc_fault_get_latched(&app.axis_app[1].motor.fault) == FOC_FAULT_NONE,
		   "clear_fault restored board and both motors cleanly to IDLE");
	check_true(wg_dual_r5_app_arm_and_enable(&app, BSP_WG_R5_AXIS_MASK_BOTH) ==
		       FOC_ERR_NOT_READY,
		   "re-arm after fault recovery still requires fresh 1024-frame zero calib");

	/* 跳帧序号模拟停机期间流逝的多拍 ADC 帧，验证恢复后可无缝重校零偏并重武装 */
	fa.index += 25U;
	fb.index += 25U;
	arm_before = hw->arm_pulse_count;
	check_true(r5_test_zero_and_arm_both(&app, &fa, &fb) &&
		       hw->arm_pulse_count == arm_before + 1U,
		   "post-recovery fresh zero calib + single-edge PC9 re-arm succeeded");

	/* 5. 验证与既有 PC5(CDCTL01A) 与 PB9/PC11(ABZ Z 相) 中断兼容互不干扰，再测轴 B (PC7) 8 us
	 * 短脉冲 */
	bsp_wg_r5_comm_on_cdctl_irq(&app.router);
	bsp_wg_r5_abz_on_z_index(&app.board, BSP_WG_R5_AXIS_A, 1234U);
	bsp_wg_r5_abz_on_z_index(&app.board, BSP_WG_R5_AXIS_B, 2345U);
	check_true(app.board.error == BSP_WG_R5_OK && app.board.axis[0].sensor.z_index_latched &&
		       app.board.axis[1].sensor.z_index_latched && app.router.cdctl_irq_pending,
		   "CDCTL01A PC5 and ABZ Z PB9/PC11 interrupts remain fully compatible");

	bsp_wg_r5_sim_advance_us(12U);
	hw->hw_ready[BSP_WG_R5_AXIS_B] = false;
	wg_dual_r5_app_on_nfault_irq(&app, BSP_WG_R5_AXIS_B);
	bsp_wg_r5_sim_advance_us(8U);
	hw->hw_ready[BSP_WG_R5_AXIS_B] = true;
	check_true(
	    app.board.error == BSP_WG_R5_ERR_TRIPPED &&
		app.board.nfault_latched_mask == BSP_WG_R5_AXIS_MASK_B && !hw->en_state[0] &&
		!hw->en_state[1] && app.axis_app[0].motor.fsm.state == FOC_STATE_FAULT &&
		app.axis_app[1].motor.fsm.state == FOC_STATE_FAULT &&
		(foc_fault_get_latched(&app.axis_app[1].motor.fault) & FOC_FAULT_DRV_FAULT) != 0U &&
		(foc_fault_get_latched(&app.axis_app[0].motor.fault) & FOC_FAULT_HW_BREAK) != 0U,
	    "8 us inter-frame PC7 pulse latched Axis B and faulted both axes consistently");

	/* 6. 保留原有 GPIO 电平轮询保护 + ES0003 CAN2 永久锁死不可被 clear_fault 清除 */
	check_true(wg_dual_r5_app_clear_fault(&app) == FOC_OK, "clear fault before polling check");
	fa.index += 10U;
	fb.index += 10U;
	check_true(r5_test_zero_and_arm_both(&app, &fa, &fb), "re-arm for GPIO polling check");
	hw->hw_ready[BSP_WG_R5_AXIS_A] = false; /* 不触发 EXINT，仅依赖既有快环 GPIO 电平轮询 */
	fa.index++;
	check_true(!wg_dual_r5_app_fast_isr(&app, BSP_WG_R5_AXIS_A, &fa) &&
		       app.board.error == BSP_WG_R5_ERR_NOT_READY &&
		       app.axis_app[0].motor.fsm.state == FOC_STATE_FAULT &&
		       app.axis_app[1].motor.fsm.state == FOC_STATE_FAULT,
		   "existing GPIO level polling preserved and syncs both axes to FAULT");

	hw->hw_ready[BSP_WG_R5_AXIS_A] = true;
	check_true(wg_dual_r5_app_clear_fault(&app) == FOC_OK, "clear polling fault OK");
	bsp_wg_r5_on_can2_error_irq(&app.board);
	check_true(wg_dual_r5_app_clear_fault(&app) == FOC_ERR_FAULT && app.board.can_locked,
		   "permanent ES0003 CAN2 lockout refuses clear_fault");
}

/**
 * main() - 运行 WG Dual FOC R5 全部单元测试与有感参数辨识闭环仿真测试
 *
 * Return: 全部通过返回 0，否则返回 1
 */
int main(void)
{
	test_r5_safety_pwm_ntc_slopes();
	test_r5_shared_arm_interlock();
	test_r5_sensored_decoders();
	test_r5_dual_axis_flash();
	test_r5_dual_mac_router_and_cdctl_pll();
	test_r5_sensored_spi_full_id_and_reboot();
	test_r5_digital_hall_learn_and_id();
	test_r5_studio_bus_rpc_and_sync_arm();
	test_r5_can2_mit_and_es0003_lockout();
	test_r5_port08_iap_and_protection();
	test_r5_nfault_exint_short_pulse_and_recovery();

	if (g_failures > 0) {
		fprintf(stderr, "test_wg_dual_r5 FAILED with %d failure(s).\n", g_failures);
		return 1;
	}
	printf("test_wg_dual_r5 PASSED (all 11 suites OK).\n");
	return 0;
}
