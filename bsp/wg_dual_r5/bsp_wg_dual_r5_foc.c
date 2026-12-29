/*
 * bsp_wg_dual_r5_foc.c - WG Dual FOC R5 (AT32F435RGT7) 双轴安全联锁、三电阻采样与有感驱动实现
 *
 * 设计特点：
 *  - 100% 遵循 hardware/WG-Dual-R5 的硬件安全不变量：
 *    1) 停机严格按 EN(PC4/PC8) -> __DSB() -> ARM(PC9) -> 6 路 PWM 拉低顺序执行；
 *    2) 共享 ARM(PC9) 单上升沿原子授权：双轴同步使能先集合再仅发 1 次脉冲；
 *    3) 1024 帧静态零偏均值/总体标准差/峰峰值三重筛查 + 2/3 相电流重构 + 峰值硬守护；
 *    4) TMR4(轴A)/TMR1(轴B) 均按硬件布线 W(CH1)/V(CH2)/U(CH3) 顺序装填比较寄存器；
 *    5) ABZ 编码器采用有符号 16 位模差展开，彻底规避 AT32F435 ES0003 溢出错向缺陷；
 *  - 双编译模式：
 *    * 定义 WG_FOC_USE_AT32F435_HAL 时直连雅特力 AT32F435_437 固件库寄存器；
 *    * 默认（PC / ARM 通用 CI 校验）提供完整安全仿真后端，可直接闭环仿真与单测。
 */

#include "bsp_wg_dual_r5_cfg.h"

#include <math.h>
#include <string.h>

#ifdef WG_FOC_USE_AT32F435_HAL
#include "at32f435_437.h"
#endif

/* ==================== 1. 内部通用数学与奇偶校验辅助 ==================== */

/**
 * r5_between() - 检查单精度浮点值是否有限且落在闭区间 [lo, hi] 内
 * @x: 待校验浮点数值
 * @lo: 允许下限
 * @hi: 允许上限
 *
 * Return: 有限且在闭区间内返回 true，否则返回 false
 */
static bool r5_between(float x, float lo, float hi)
{
	return isfinite(x) && x >= lo && x <= hi;
}

/**
 * r5_even_parity16() - 计算 16 位无符号整数的 1-bit 偶校验值（置 1 位数为奇数返回 1）
 * @v: 输入 16 位字
 *
 * Return: 偶校验位（0 或 1）
 */
static uint8_t r5_even_parity16(uint16_t v)
{
	v ^= (uint16_t)(v >> 8U);
	v ^= (uint16_t)(v >> 4U);
	v ^= (uint16_t)(v >> 2U);
	v ^= (uint16_t)(v >> 1U);
	return (uint8_t)(v & 1U);
}

/**
 * r5_even_parity8() - 计算 8 位无符号字节的偶校验值
 * @v: 输入字节
 *
 * Return: 偶校验位（0 或 1）
 */
static uint8_t r5_even_parity8(uint8_t v)
{
	v ^= (uint8_t)(v >> 4U);
	v ^= (uint8_t)(v >> 2U);
	v ^= (uint8_t)(v >> 1U);
	return (uint8_t)(v & 1U);
}

/* ==================== 2. 温度 NTC 查表与 PWM 比较计数换算 ==================== */

/**
 * bsp_wg_r5_board_ntc_c() - 将板载 HNTC0603-103F3950FB 12 位 ADC 码换算为摄氏温度
 * @raw_code: 12 位 ADC 采样码（PC3 轴 A / PA6 轴 B，10k 上拉至 3.3V）
 * @deg_c: 输出摄氏温度指针（范围 -40..+125 °C）
 *
 * Return: 采样值在合法 NTC 区间内返回 true；开路、短路或越界返回 false
 */
bool bsp_wg_r5_board_ntc_c(uint16_t raw_code, float *deg_c)
{
	/* 与 hardware/WG-Dual-R5/05_WG_FOC/wg_r5_ntc.h 完全一致的 34 点 5 °C 步进表 */
	static const uint16_t k_lut[34] = {
	    3981U, 3937U, 3880U, 3808U, 3717U, 3606U, 3473U, 3317U, 3139U, 2942U, 2729U, 2505U,
	    2276U, 2048U, 1827U, 1617U, 1421U, 1242U, 1082U, 939U,  813U,  703U,  608U,	 526U,
	    455U,  394U,  342U,	 297U,	259U,  226U,  198U,  174U,  153U,  135U};
	size_t i;

	if (deg_c == NULL || raw_code > k_lut[0])
		return false;

	for (i = 1U; i < (sizeof(k_lut) / sizeof(k_lut[0])); i++) {
		if (raw_code >= k_lut[i]) {
			int32_t span = (int32_t)k_lut[i - 1U] - (int32_t)k_lut[i];
			int32_t num =
			    ((int32_t)k_lut[i - 1U] - (int32_t)raw_code) * 5000 + span / 2;
			int32_t mc = ((int32_t)i - 1) * 5000 - 40000 + num / span;

			*deg_c = (float)mc * 0.001f;
			return true;
		}
	}
	return false;
}

/**
 * bsp_wg_r5_motor_ntc_c() - 将电机绕组 10k B3950 NTC 分压 12 位 ADC 码换算为摄氏温度
 * @raw_code: 12 位 ADC 采样码（PC0 轴 A / PC1 轴 B，10k 上拉至 3.3V）
 * @deg_c: 输出摄氏温度指针（范围 -40..+150 °C）
 *
 * 仅在慢环/中环调用，严禁在 20 kHz 快环 ISR 中调用 logf()。
 *
 * Return: 采样值合法且温度位于 [-40, +150] °C 返回 true，开路或短路返回 false
 */
bool bsp_wg_r5_motor_ntc_c(uint16_t raw_code, float *deg_c)
{
	float inv_t;
	float temp_c;

	if (deg_c == NULL || raw_code == 0U || raw_code >= 4095U)
		return false;

	inv_t = (1.0f / 298.15f) +
		logf((float)raw_code / (BSP_WG_R5_ADC_FULL_SCALE - (float)raw_code)) / 3950.0f;
	if (!isfinite(inv_t) || inv_t <= 0.0f)
		return false;

	temp_c = (1.0f / inv_t) - 273.15f;
	if (!r5_between(temp_c, -40.0f, 150.0f))
		return false;

	*deg_c = temp_c;
	return true;
}

/**
 * bsp_wg_r5_pwm_counts() - 按 R5 硬件 W/V/U 通道顺序将三相占空比换算为定时器 CCR1..CCR3 计数
 * @duty: 归一化三相占空比结构体指针（ta=U, tb=V, tc=W，每相须在 [0.10, 0.90] 内）
 * @arr: 定时器自动重载值（须 >= 100）
 * @cc: 输出 3 元硬件比较值数组（cc[0]=CH1=W, cc[1]=CH2=V, cc[2]=CH3=U）
 *
 * Return: 换算成功返回 true，任一占空比越界或参数非法返回 false
 */
bool bsp_wg_r5_pwm_counts(const foc_pwm_duty_t *duty, uint16_t arr, uint16_t cc[3])
{
	float ta, tb, tc;

	if (duty == NULL || cc == NULL || arr < 100U)
		return false;

	ta = FOC_TO_FLOAT(duty->ta);
	tb = FOC_TO_FLOAT(duty->tb);
	tc = FOC_TO_FLOAT(duty->tc);
	if (!r5_between(ta, BSP_WG_R5_DUTY_MIN, BSP_WG_R5_DUTY_MAX) ||
	    !r5_between(tb, BSP_WG_R5_DUTY_MIN, BSP_WG_R5_DUTY_MAX) ||
	    !r5_between(tc, BSP_WG_R5_DUTY_MIN, BSP_WG_R5_DUTY_MAX))
		return false;

	/* TMR4(轴A) 与 TMR1(轴B) 均为中心对齐 PWM 模式 1、高有效，引脚顺序均为 CH1=W, CH2=V, CH3=U
	 */
	cc[0] = (uint16_t)(tc * (float)arr + 0.5f);
	cc[1] = (uint16_t)(tb * (float)arr + 0.5f);
	cc[2] = (uint16_t)(ta * (float)arr + 0.5f);
	return true;
}

/* ==================== 3. 内置五款主流 SPI 磁编码器原生解码器 ==================== */

/**
 * bsp_wg_r5_decode_as5047p() - 解析并校验 AS5047P 16 位 SPI 角度回传字
 * @word: SPI Mode 1 读取的 16 位原始字（bit15=偶校验, bit14=EF 错误位, bit13..0=角度）
 * @raw_14b: 输出 14 位有效角度值 [0, 16383]
 *
 * Return: 偶校验通过且 EF=0 返回 true，否则返回 false
 */
bool bsp_wg_r5_decode_as5047p(uint16_t word, uint32_t *raw_14b)
{
	if (raw_14b == NULL)
		return false;
	if (r5_even_parity16(word) != 0U)
		return false;
	if ((word & 0x4000U) != 0U)
		return false;
	*raw_14b = (uint32_t)(word & 0x3FFFU);
	return true;
}

/**
 * bsp_wg_r5_decode_mt6816() - 解析并校验 MT6816 双寄存器 (0x03/0x04) 14 位角度数据
 * @reg03: 寄存器 0x03 读回字节（bit7..0 = Angle[13:6]）
 * @reg04: 寄存器 0x04 读回字节（bit7..2 = Angle[5:0], bit1 = NO_MAG, bit0 = PC 偶校验）
 * @raw_14b: 输出 14 位有效角度值 [0, 16383]
 *
 * Return: 磁场有效 (NO_MAG=0) 且 16 位偶校验通过返回 true，否则返回 false
 */
bool bsp_wg_r5_decode_mt6816(uint8_t reg03, uint8_t reg04, uint32_t *raw_14b)
{
	uint16_t combined;

	if (raw_14b == NULL)
		return false;
	if ((reg04 & 0x02U) != 0U)
		return false;
	combined = (uint16_t)(((uint16_t)reg03 << 8U) | (uint16_t)reg04);
	if (r5_even_parity16(combined) != 0U)
		return false;
	*raw_14b = (uint32_t)(combined >> 2U);
	return true;
}

/**
 * bsp_wg_r5_decode_mt6825() - 解析并校验 MT6825 三寄存器 (0x03/0x04/0x05) 18 位高精度角度
 * @reg03: 寄存器 0x03 读回字节（Angle[17:10]）
 * @reg04: 寄存器 0x04 读回字节（bit7..2=Angle[9:4], bit1=NO_MAG, bit0=PC1 偶校验）
 * @reg05: 寄存器 0x05 读回字节（bit7..4=Angle[3:0], bit3=OV_SPD, bit2=PC2 偶校验）
 * @raw_18b: 输出 18 位有效角度值 [0, 262143]
 *
 * Return: 无失磁、无超速且双组偶校验通过返回 true，否则返回 false
 */
bool bsp_wg_r5_decode_mt6825(uint8_t reg03, uint8_t reg04, uint8_t reg05, uint32_t *raw_18b)
{
	uint16_t hi16;
	uint8_t lo6;

	if (raw_18b == NULL)
		return false;
	if ((reg04 & 0x02U) != 0U || (reg05 & 0x08U) != 0U)
		return false;
	hi16 = (uint16_t)(((uint16_t)reg03 << 8U) | (uint16_t)reg04);
	if (r5_even_parity16(hi16) != 0U)
		return false;
	/* PC2 (bit2) 覆盖 reg05[7:2]（Angle[3:0] + OV_SPD + PC2） */
	lo6 = (uint8_t)(reg05 >> 2U);
	if (r5_even_parity8(lo6) != 0U)
		return false;

	*raw_18b =
	    ((uint32_t)reg03 << 10U) | (((uint32_t)reg04 >> 2U) << 4U) | ((uint32_t)reg05 >> 4U);
	return true;
}

/**
 * bsp_wg_r5_decode_ma730() - 解析 MA730 16 位 SPI 角度回传字为 14 位计数值
 * @word: SPI 读取的 16 位左对齐角度字
 * @raw_14b: 输出 14 位有效角度值 [0, 16383]
 *
 * Return: 输出指针非空返回 true，否则返回 false
 */
bool bsp_wg_r5_decode_ma730(uint16_t word, uint32_t *raw_14b)
{
	if (raw_14b == NULL)
		return false;
	*raw_14b = (uint32_t)(word >> 2U);
	return true;
}

/**
 * bsp_wg_r5_tle5014_crc8() - 计算 TLE5014 安全字所用的 SAE J1850 CRC-8 校验值
 * @data: 待校验字节数组指针
 * @len: 待校验字节数
 *
 * Return: 经 0xFF 异或翻转后的 8 位 CRC 结果
 */
uint8_t bsp_wg_r5_tle5014_crc8(const uint8_t *data, size_t len)
{
	uint8_t crc = 0xFFU;
	size_t i;

	if (data == NULL)
		return 0U;

	for (i = 0U; i < len; i++) {
		uint8_t bit;

		crc ^= data[i];
		for (bit = 0U; bit < 8U; bit++) {
			if ((crc & 0x80U) != 0U)
				crc = (uint8_t)((crc << 1U) ^ 0x1DU);
			else
				crc <<= 1U;
		}
	}
	return (uint8_t)(crc ^ 0xFFU);
}

/**
 * bsp_wg_r5_decode_tle5014() - 校验并解析 TLE5014 15 位 GMR 磁编码器角度与安全字
 * @cmd_word: 发送的 16 位读命令字（通常为 0x8001）
 * @angle_word: 读回的 16 位角度字（低 15 位为角度值）
 * @safety_word: 读回的 16 位安全字（低 8 位为 CRC-8，高 4 位 bit15..12 应全 1 表示无系统错误）
 * @raw_15b: 输出 15 位有效角度值 [0, 32767]
 *
 * Return: 系统状态正常且 CRC-8 一致返回 true，否则返回 false
 */
bool bsp_wg_r5_decode_tle5014(uint16_t cmd_word, uint16_t angle_word, uint16_t safety_word,
			      uint32_t *raw_15b)
{
	uint8_t buf[5];
	uint8_t expected_crc;

	if (raw_15b == NULL)
		return false;
	/* bit15..12 为系统复位/看门狗/角度有效/接口状态标志，正常态全为 1 */
	if ((safety_word & 0xF000U) != 0xF000U)
		return false;

	buf[0] = (uint8_t)(cmd_word >> 8U);
	buf[1] = (uint8_t)(cmd_word & 0xFFU);
	buf[2] = (uint8_t)(angle_word >> 8U);
	buf[3] = (uint8_t)(angle_word & 0xFFU);
	buf[4] = (uint8_t)(safety_word >> 8U);
	expected_crc = bsp_wg_r5_tle5014_crc8(buf, sizeof(buf));
	if (expected_crc != (uint8_t)(safety_word & 0xFFU))
		return false;

	*raw_15b = (uint32_t)(angle_word & 0x7FFFU);
	return true;
}

/* ==================== 4. ES0003 安全 ABZ 正交展开与开关霍尔辅助 ==================== */

/**
 * bsp_wg_r5_abz_update() - 使用 16 位有符号模差安全展开 ABZ 编码器单圈计数
 * @s: 单轴有感传感器状态指针
 * @hw_cnt16: TMR3 (轴 A) 或 TMR5 (轴 B) 当前 16 位硬件计数值
 *
 * 严格规避 AT32F435 ES0003 勘误中硬件方向位/溢出标志在翻转瞬间失真的风险，
 * 通过 (int16_t)(hw_cnt16 - prev) 无条件精确累积有符号脉冲增量并取模 [0, cpr - 1]。
 *
 * Return: 规范化至 [0, effective_cpr - 1] 的单圈原始计数
 */
uint32_t bsp_wg_r5_abz_update(bsp_wg_r5_sensor_t *s, uint16_t hw_cnt16)
{
	int32_t cpr;
	int32_t delta;
	int32_t pos;

	if (s == NULL)
		return 0U;

	cpr = (s->effective_cpr > 0U) ? (int32_t)s->effective_cpr : 4096;
	if (!s->abz_inited) {
		s->abz_prev_cnt = hw_cnt16;
		s->abz_pos_mod = (int32_t)((uint32_t)hw_cnt16 % (uint32_t)cpr);
		s->abz_inited = true;
		s->last_raw = (uint32_t)s->abz_pos_mod;
		return s->last_raw;
	}

	delta = (int32_t)(int16_t)(uint16_t)(hw_cnt16 - s->abz_prev_cnt);
	s->abz_prev_cnt = hw_cnt16;
	pos = s->abz_pos_mod + delta;
	pos %= cpr;
	if (pos < 0)
		pos += cpr;

	s->abz_pos_mod = pos;
	s->last_raw = (uint32_t)pos;
	return s->last_raw;
}

/**
 * bsp_wg_r5_abz_on_z_index() - 处理 ABZ Z 相零脉冲外部中断，锁存机械零点
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0=轴 A EXINT9, 1=轴 B EXINT11）
 * @hw_cnt16: 触发 Z 相瞬间捕获的定时器 16 位计数值
 */
void bsp_wg_r5_abz_on_z_index(bsp_wg_r5_board_t *b, uint8_t axis, uint16_t hw_cnt16)
{
	bsp_wg_r5_sensor_t *s;

	if (b == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return;
	s = &b->axis[axis].sensor;
	s->abz_prev_cnt = hw_cnt16;
	s->abz_pos_mod = 0;
	s->abz_inited = true;
	s->z_index_latched = true;
	s->last_raw = 0U;
}

/**
 * bsp_wg_r5_hall_update_raw() - 更新 3 路开关霍尔状态并计算换相边沿间隔微秒数
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0=轴 A, 1=轴 B）
 * @h1: 霍尔 H1 电平（非 0 为高）
 * @h2: 霍尔 H2 电平（非 0 为高）
 * @h3: 霍尔 H3 电平（非 0 为高）
 * @now_us: 当前单调微秒时间戳（建议取自 DWT->CYCCNT）
 */
void bsp_wg_r5_hall_update_raw(bsp_wg_r5_board_t *b, uint8_t axis, uint8_t h1, uint8_t h2,
			       uint8_t h3, uint32_t now_us)
{
	bsp_wg_r5_sensor_t *s;
	uint8_t state;

	if (b == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return;
	s = &b->axis[axis].sensor;
	state = (uint8_t)(((h1 != 0U) ? 1U : 0U) | ((h2 != 0U) ? 2U : 0U) | ((h3 != 0U) ? 4U : 0U));
	if (state != s->hall_state && state >= 1U && state <= 6U) {
		if (s->hall_last_us != 0U) {
			uint32_t dt = now_us - s->hall_last_us;

			if (dt >= 20U && dt <= 500000U)
				s->hall_period_us = dt;
		}
		s->hall_last_us = now_us;
	}
	s->hall_state = state;
}

/* ==================== 5. AT32F435 硬件端口 / PC 仿真安全端口 ==================== */

#ifdef WG_FOC_USE_AT32F435_HAL

#define R5_BIT(n) (1UL << (n))
#define R5_EN_MASK (R5_BIT(BSP_WG_R5_A_EN_PIN) | R5_BIT(BSP_WG_R5_B_EN_PIN))
#define R5_ARM_MASK R5_BIT(BSP_WG_R5_ARM_PIN)
#define R5_A_PWM_MASK \
	(R5_BIT(BSP_WG_R5_A_PW_PIN) | R5_BIT(BSP_WG_R5_A_PV_PIN) | R5_BIT(BSP_WG_R5_A_PU_PIN))
#define R5_B_PWM_MASK \
	(R5_BIT(BSP_WG_R5_B_PW_PIN) | R5_BIT(BSP_WG_R5_B_PV_PIN) | R5_BIT(BSP_WG_R5_B_PU_PIN))

/**
 * r5_gpio_cfg() - 按 AT32F435 寄存器规范配置单引脚模式、复用编号与中等驱动强度
 * @port: GPIO 端口寄存器基址
 * @pin: 引脚号 [0..15]
 * @mode: 0=输入, 1=推挽输出, 2=复用功能, 3=模拟
 * @mux: 复用编号 [0..15]
 */
static void r5_gpio_cfg(gpio_type *port, uint32_t pin, uint32_t mode, uint32_t mux)
{
	uint32_t shift2 = 2U * pin;
	uint32_t shift4 = 4U * (pin & 7U);
	volatile uint32_t *mux_reg = (pin < 8U) ? &port->muxl : &port->muxh;

	port->omode &= ~R5_BIT(pin);
	port->odrvr = (port->odrvr & ~(3UL << shift2)) | (2UL << shift2);
	port->pull &= ~(3UL << shift2);
	*mux_reg = (*mux_reg & ~(15UL << shift4)) | ((mux & 15UL) << shift4);
	port->cfgr = (port->cfgr & ~(3UL << shift2)) | ((mode & 3UL) << shift2);
}

/**
 * r5_hw_nfault_irq_set() - 控制指定轴 DRV8323H nFAULT 下降沿外部中断屏蔽与挂起标志
 * @axis: 轴索引（0=PC14 EXINT14, 1=PC7 EXINT7）
 * @enable: true 先清陈旧标志再解屏蔽；false 先屏蔽再清标志（防正常停机 EN 拉低引起误触发）
 */
static void r5_hw_nfault_irq_set(uint8_t axis, bool enable)
{
	uint32_t line = (axis == BSP_WG_R5_AXIS_A) ? EXINT_LINE_14 : EXINT_LINE_7;

	if (enable) {
		exint_flag_clear(line);
		__DSB();
		exint_interrupt_enable(line, TRUE);
	} else {
		exint_interrupt_enable(line, FALSE);
		__DSB();
		exint_flag_clear(line);
	}
}

/**
 * r5_hw_inhibit() - AT32F435 原生单轴关断：先屏蔽 nFAULT EXINT，再清 EN -> ARM -> 3 路 INHx
 * @ctx: 端口上下文指针（未使用）
 * @axis: 轴索引（0=轴 A, 1=轴 B）
 */
static void r5_hw_inhibit(void *ctx, uint8_t axis)
{
	uint16_t half_arr = (uint16_t)(BSP_WG_R5_PWM_ARR / 2U);

	(void)ctx;
	/* PC14/PC7 经 1k 上拉至本轴 EN，拉低 EN 前必须先屏蔽该轴下降沿 EXINT 以防停机误触 */
	r5_hw_nfault_irq_set(axis, false);
	if (axis == BSP_WG_R5_AXIS_A) {
		GPIOC->clr = R5_BIT(BSP_WG_R5_A_EN_PIN);
		__DSB();
		GPIOC->clr = R5_ARM_MASK;
		/* 保持 TMR4 与主定时器 TMR1 持续相位锁定，仅切换 GPIO 强拉低并预装 50% 零矢量 */
		r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PW_PIN, 1U, 0U);
		r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PV_PIN, 1U, 0U);
		r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PU_PIN, 1U, 0U);
		GPIOB->clr = R5_A_PWM_MASK;
		TMR4->c1dt = half_arr;
		TMR4->c2dt = half_arr;
		TMR4->c3dt = half_arr;
		exint_flag_clear(EXINT_LINE_14);
	} else {
		GPIOC->clr = R5_BIT(BSP_WG_R5_B_EN_PIN);
		__DSB();
		GPIOC->clr = R5_ARM_MASK;
		tmr_output_enable(TMR1, FALSE);
		r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PW_PIN, 1U, 0U);
		r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PV_PIN, 1U, 0U);
		r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PU_PIN, 1U, 0U);
		GPIOA->clr = R5_B_PWM_MASK;
		TMR1->c1dt = half_arr;
		TMR1->c2dt = half_arr;
		TMR1->c3dt = half_arr;
		exint_flag_clear(EXINT_LINE_7);
	}
}

/**
 * r5_hw_stage() - 写入 TMR4(轴 A) 或 TMR1(轴 B) 三路比较预装载寄存器 (CH1=W, CH2=V, CH3=U)
 * @ctx: 端口上下文指针（未使用）
 * @axis: 轴索引
 * @c1: CH1(W) 比较计数值
 * @c2: CH2(V) 比较计数值
 * @c3: CH3(U) 比较计数值
 *
 * Return: 写入成功返回 true
 */
static bool r5_hw_stage(void *ctx, uint8_t axis, uint16_t c1, uint16_t c2, uint16_t c3)
{
	tmr_type *t = (axis == BSP_WG_R5_AXIS_A) ? TMR4 : TMR1;

	(void)ctx;
	t->c1dt = c1;
	t->c2dt = c2;
	t->c3dt = c3;
	return true;
}

/**
 * r5_hw_ready() - 检查对应轴 DRV8323H nFAULT 电平状态（PC14=轴 A, PC7=轴 B，高电平为无故障）
 * @ctx: 端口上下文指针（未使用）
 * @axis: 轴索引
 *
 * Return: 硬件未报故障返回 true，触发 nFAULT 返回 false
 */
static bool r5_hw_ready(void *ctx, uint8_t axis)
{
	uint32_t flt_mask =
	    (axis == BSP_WG_R5_AXIS_A) ? R5_BIT(BSP_WG_R5_A_FLT_PIN) : R5_BIT(BSP_WG_R5_B_FLT_PIN);

	(void)ctx;
	/* 注意：DRV8323H 使能前 A_FLT/B_FLT 经 1k 随 EN 为低；使能后高电平为正常 */
	if (axis == BSP_WG_R5_AXIS_A) {
		if ((GPIOC->odt & R5_BIT(BSP_WG_R5_A_EN_PIN)) != 0U)
			return (GPIOC->idt & flt_mask) != 0U;
	} else {
		if ((GPIOC->odt & R5_BIT(BSP_WG_R5_B_EN_PIN)) != 0U)
			return (GPIOC->idt & flt_mask) != 0U;
	}
	return true;
}

/**
 * r5_hw_arm() - 按轴掩码配置 50% 零矢量、切换 PWM 复用、拉高目标 EN 并在 PC9 发单上升沿脉冲
 * @ctx: 端口上下文指针（未使用）
 * @axis_mask: 授权轴掩码（bit0=轴 A, bit1=轴 B）
 *
 * 启机建立期间屏蔽目标轴 nFAULT 下降沿 EXINT，待 EN 与 PC9 建立稳定并确认电平为高后，
 * 清除陈旧挂起标志、使能 EXINT 并复核一次电平以消除解屏蔽瞬间的盲区。
 *
 * Return: 武装后全部目标轴 nFAULT 正常返回 true，否则立即急停返回 false
 */
static bool r5_hw_arm(void *ctx, uint8_t axis_mask)
{
	uint16_t half_arr = (uint16_t)(BSP_WG_R5_PWM_ARR / 2U);
	uint32_t en_bits = 0UL;
	uint32_t n;

	(void)ctx;
	if (axis_mask == 0U || axis_mask > BSP_WG_R5_AXIS_MASK_BOTH)
		return false;

	/* 上电建立期间屏蔽目标轴 nFAULT 下降沿中断，避免上拉建立毛刺误触发 */
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U)
		r5_hw_nfault_irq_set(BSP_WG_R5_AXIS_A, false);
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U)
		r5_hw_nfault_irq_set(BSP_WG_R5_AXIS_B, false);

	GPIOC->clr = R5_ARM_MASK;
	__DSB();

	if ((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U) {
		TMR4->c1dt = half_arr;
		TMR4->c2dt = half_arr;
		TMR4->c3dt = half_arr;
		r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PW_PIN, 2U, BSP_WG_R5_A_PWM_MUX);
		r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PV_PIN, 2U, BSP_WG_R5_A_PWM_MUX);
		r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PU_PIN, 2U, BSP_WG_R5_A_PWM_MUX);
		tmr_counter_enable(TMR4, TRUE);
		en_bits |= R5_BIT(BSP_WG_R5_A_EN_PIN);
	}
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U) {
		TMR1->c1dt = half_arr;
		TMR1->c2dt = half_arr;
		TMR1->c3dt = half_arr;
		r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PW_PIN, 2U, BSP_WG_R5_B_PWM_MUX);
		r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PV_PIN, 2U, BSP_WG_R5_B_PWM_MUX);
		r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PU_PIN, 2U, BSP_WG_R5_B_PWM_MUX);
		tmr_output_enable(TMR1, TRUE);
		en_bits |= R5_BIT(BSP_WG_R5_B_EN_PIN);
	}

	/* 先释放目标轴触发器异步清零端 EN，等待建立时间后在 PC9 产生唯一上升沿并拉低 */
	GPIOC->scr = en_bits;
	__DSB();
	for (n = 0U; n < 32U; n++)
		__NOP();
	GPIOC->scr = R5_ARM_MASK;
	__DSB();
	for (n = 0U; n < 32U; n++)
		__NOP();
	GPIOC->clr = R5_ARM_MASK;
	__DSB();

	if (((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U && !r5_hw_ready(NULL, BSP_WG_R5_AXIS_A)) ||
	    ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U && !r5_hw_ready(NULL, BSP_WG_R5_AXIS_B))) {
		r5_hw_inhibit(NULL, BSP_WG_R5_AXIS_A);
		r5_hw_inhibit(NULL, BSP_WG_R5_AXIS_B);
		return false;
	}

	/* 电平已稳定为高：清除历史边沿标志并解屏蔽 EXINT，再复核一次电平闭合盲区 */
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U)
		r5_hw_nfault_irq_set(BSP_WG_R5_AXIS_A, true);
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U)
		r5_hw_nfault_irq_set(BSP_WG_R5_AXIS_B, true);

	if (((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U && !r5_hw_ready(NULL, BSP_WG_R5_AXIS_A)) ||
	    ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U && !r5_hw_ready(NULL, BSP_WG_R5_AXIS_B))) {
		r5_hw_inhibit(NULL, BSP_WG_R5_AXIS_A);
		r5_hw_inhibit(NULL, BSP_WG_R5_AXIS_B);
		return false;
	}
	return true;
}

/**
 * r5_hw_spi_xfer() - AT32F435 SPI1(轴 A) / SPI3(轴 B) 阻塞寄存器全双工收发（ISR 限时保护）
 * @axis: 轴索引（0=SPI1 PB9_CS, 1=SPI3 PH2_CS）
 * @tx: 发送缓冲指针（为 NULL 时发送 0x00）
 * @rx: 接收缓冲指针（可为 NULL）
 * @len: 收发字节数
 *
 * Return: 收发完成且无超时/错误返回 true，否则返回 false
 */
static bool r5_hw_spi_xfer(uint8_t axis, const uint8_t *tx, uint8_t *rx, size_t len)
{
	spi_type *spi = (axis == BSP_WG_R5_AXIS_A) ? SPI1 : SPI3;
	gpio_type *cs_port = (axis == BSP_WG_R5_AXIS_A) ? GPIOB : GPIOH;
	uint32_t cs_mask =
	    (axis == BSP_WG_R5_AXIS_A) ? R5_BIT(BSP_WG_R5_A_CS_PIN) : R5_BIT(BSP_WG_R5_B_CS_PIN);
	size_t i;

	cs_port->clr = cs_mask;
	__DSB();
	for (i = 0U; i < len; i++) {
		uint32_t timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
		uint8_t out_b = (tx != NULL) ? tx[i] : 0U;
		uint8_t in_b;

		while (!spi_i2s_flag_get(spi, SPI_I2S_TDBE_FLAG)) {
			if (--timeout == 0U) {
				cs_port->scr = cs_mask;
				return false;
			}
		}
		spi_i2s_data_transmit(spi, out_b);
		timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
		while (!spi_i2s_flag_get(spi, SPI_I2S_RDBF_FLAG)) {
			if (--timeout == 0U) {
				cs_port->scr = cs_mask;
				return false;
			}
		}
		in_b = (uint8_t)spi_i2s_data_receive(spi);
		if (rx != NULL)
			rx[i] = in_b;
	}
	cs_port->scr = cs_mask;
	__DSB();
	return true;
}

/**
 * r5_time_get_us() - 读取 Cortex-M4F DWT->CYCCNT 并换算为单调微秒时间戳
 * @ctx: 时间上下文指针（未使用）
 *
 * Return: 微秒计数值
 */
static uint32_t r5_time_get_us(void *ctx)
{
	(void)ctx;
	return DWT->CYCCNT / (uint32_t)BSP_WG_R5_SYSCLK_MHZ;
}

/**
 * r5_time_delay_us() - 基于 DWT->CYCCNT 执行微秒级精确延时
 * @ctx: 时间上下文指针（未使用）
 * @us: 目标延时微秒数
 */
static void r5_time_delay_us(void *ctx, uint32_t us)
{
	uint32_t start = DWT->CYCCNT;
	uint32_t ticks = us * (uint32_t)BSP_WG_R5_SYSCLK_MHZ;

	(void)ctx;
	while ((uint32_t)(DWT->CYCCNT - start) < ticks)
		;
}

/**
 * r5_enter_critical() - 保存 PRIMASK 并关全局中断进入临界区
 * @ctx: 时间上下文指针（未使用）
 *
 * Return: 原 PRIMASK 寄存值
 */
static uint32_t r5_enter_critical(void *ctx)
{
	uint32_t primask = __get_PRIMASK();

	(void)ctx;
	__disable_irq();
	return primask;
}

/**
 * r5_exit_critical() - 恢复 PRIMASK 退出临界区
 * @ctx: 时间上下文指针（未使用）
 * @primask: 由 r5_enter_critical() 返回的原中断屏蔽值
 */
static void r5_exit_critical(void *ctx, uint32_t primask)
{
	(void)ctx;
	__set_PRIMASK(primask);
}

#else /* PC / 通用无 SDK 仿真后端 */

static bsp_wg_r5_sim_hw_t s_sim_hw = {
    .hw_ready = {true, true},
    .en_state = {false, false},
    .arm_pin_high = false,
};

/**
 * bsp_wg_r5_sim_hw_state() - 获取 PC 仿真硬件端口状态快照指针（供单元测试检查与故障注入）
 *
 * Return: 指向静态仿真硬件状态结构体的指针
 */
bsp_wg_r5_sim_hw_t *bsp_wg_r5_sim_hw_state(void)
{
	return &s_sim_hw;
}

/**
 * bsp_wg_r5_sim_hw_reset() - 重置 PC 仿真硬件端口状态至安全默认态
 */
void bsp_wg_r5_sim_hw_reset(void)
{
	memset(&s_sim_hw, 0, sizeof(s_sim_hw));
	s_sim_hw.hw_ready[0] = true;
	s_sim_hw.hw_ready[1] = true;
}

/**
 * bsp_wg_r5_sim_advance_us() - 推进 PC 仿真微秒时钟
 * @delta_us: 推进微秒增量
 */
void bsp_wg_r5_sim_advance_us(uint32_t delta_us)
{
	s_sim_hw.sim_time_us += delta_us;
}

/**
 * bsp_wg_r5_sim_set_sensor_raw() - 向 PC 仿真中的指定轴注入编码器原始计数值
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 * @raw_count: 编码器原始计数 [0, cpr - 1]
 * @valid: 数据是否有效
 */
void bsp_wg_r5_sim_set_sensor_raw(bsp_wg_r5_board_t *b, uint8_t axis, uint32_t raw_count,
				  bool valid)
{
	if (b == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return;
	b->axis[axis].sensor.sim_override_active = true;
	b->axis[axis].sensor.sim_raw_count = raw_count;
	b->axis[axis].sensor.sim_raw_valid = valid;
}

/**
 * bsp_wg_r5_sim_set_hall() - 向 PC 仿真中的指定轴注入 3 位开关霍尔电平与换相间隔
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 * @hall_state: 3 位霍尔电平 [1..6]
 * @period_us: 最近一次换相周期 (us)
 */
void bsp_wg_r5_sim_set_hall(bsp_wg_r5_board_t *b, uint8_t axis, uint8_t hall_state,
			    uint32_t period_us)
{
	if (b == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return;
	b->axis[axis].sensor.sim_override_active = true;
	b->axis[axis].sensor.sim_hall_state = (uint8_t)(hall_state & 0x07U);
	b->axis[axis].sensor.sim_hall_period_us = period_us;
	b->axis[axis].sensor.hall_state = (uint8_t)(hall_state & 0x07U);
	b->axis[axis].sensor.hall_period_us = period_us;
}

/**
 * r5_hw_inhibit() - PC 仿真安全关断回调：记录关断次数并拉低 EN 与 ARM
 * @ctx: 端口上下文指针（未使用）
 * @axis: 轴索引
 */
static void r5_hw_inhibit(void *ctx, uint8_t axis)
{
	(void)ctx;
	if (axis < BSP_WG_R5_AXIS_COUNT) {
		s_sim_hw.nfault_irq_enabled[axis] = false;
		s_sim_hw.en_state[axis] = false;
		s_sim_hw.arm_pin_high = false;
		s_sim_hw.inhibit_calls[axis]++;
	}
}

/**
 * r5_hw_stage() - PC 仿真写入硬件 CCR1/CCR2/CCR3 预装载影子值
 * @ctx: 端口上下文指针（未使用）
 * @axis: 轴索引
 * @c1: CH1(W) 比较值
 * @c2: CH2(V) 比较值
 * @c3: CH3(U) 比较值
 *
 * Return: 轴索引合法返回 true，否则返回 false
 */
static bool r5_hw_stage(void *ctx, uint8_t axis, uint16_t c1, uint16_t c2, uint16_t c3)
{
	(void)ctx;
	if (axis >= BSP_WG_R5_AXIS_COUNT)
		return false;
	s_sim_hw.staged_cc[axis][0] = c1;
	s_sim_hw.staged_cc[axis][1] = c2;
	s_sim_hw.staged_cc[axis][2] = c3;
	return true;
}

/**
 * r5_hw_ready() - PC 仿真查询硬件就绪信号
 * @ctx: 端口上下文指针（未使用）
 * @axis: 轴索引
 *
 * Return: 对应轴仿真硬件就绪状态
 */
static bool r5_hw_ready(void *ctx, uint8_t axis)
{
	(void)ctx;
	return (axis < BSP_WG_R5_AXIS_COUNT) ? s_sim_hw.hw_ready[axis] : false;
}

/**
 * r5_hw_arm() - PC 仿真执行共享 ARM 单上升沿脉冲并置位授权轴 EN 与 nFAULT EXINT 使能
 * @ctx: 端口上下文指针（未使用）
 * @axis_mask: 授权轴掩码（1=A, 2=B, 3=A+B）
 *
 * Return: 所有目标轴均硬件就绪返回 true，否则返回 false
 */
static bool r5_hw_arm(void *ctx, uint8_t axis_mask)
{
	(void)ctx;
	if (axis_mask == 0U || axis_mask > BSP_WG_R5_AXIS_MASK_BOTH)
		return false;
	if (((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U && !s_sim_hw.hw_ready[0]) ||
	    ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U && !s_sim_hw.hw_ready[1]))
		return false;
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_A) != 0U) {
		s_sim_hw.en_state[0] = true;
		s_sim_hw.nfault_irq_enabled[0] = true;
	}
	if ((axis_mask & BSP_WG_R5_AXIS_MASK_B) != 0U) {
		s_sim_hw.en_state[1] = true;
		s_sim_hw.nfault_irq_enabled[1] = true;
	}
	s_sim_hw.arm_pulse_count++;
	s_sim_hw.last_arm_mask = axis_mask;
	s_sim_hw.arm_pin_high = false; /* 脉冲后必须回到低电平 */
	return true;
}

/**
 * r5_time_get_us() - 读取 PC 仿真微秒时间戳
 * @ctx: 时间上下文指针（未使用）
 *
 * Return: 当前仿真微秒计数值
 */
static uint32_t r5_time_get_us(void *ctx)
{
	(void)ctx;
	return s_sim_hw.sim_time_us;
}

/**
 * r5_time_delay_us() - 推进 PC 仿真微秒时间戳以模拟短延时
 * @ctx: 时间上下文指针（未使用）
 * @us: 延时微秒数
 */
static void r5_time_delay_us(void *ctx, uint32_t us)
{
	(void)ctx;
	s_sim_hw.sim_time_us += us;
}

/**
 * r5_enter_critical() - PC 端临界区占位实现
 * @ctx: 时间上下文指针（未使用）
 *
 * Return: 固定返回 0
 */
static uint32_t r5_enter_critical(void *ctx)
{
	(void)ctx;
	return 0U;
}

/**
 * r5_exit_critical() - PC 端临界区退出占位实现
 * @ctx: 时间上下文指针（未使用）
 * @primask: 未使用
 */
static void r5_exit_critical(void *ctx, uint32_t primask)
{
	(void)ctx;
	(void)primask;
}

#endif /* WG_FOC_USE_AT32F435_HAL */

/**
 * bsp_wg_r5_default_port() - 导出默认的 R5 同步功率端口回调句柄
 *
 * Return: 已绑定原生 AT32F435 寄存器或 PC 安全仿真后端的端口结构体
 */
bsp_wg_r5_port_t bsp_wg_r5_default_port(void)
{
	bsp_wg_r5_port_t p;

	p.inhibit = r5_hw_inhibit;
	p.stage = r5_hw_stage;
	p.ready = r5_hw_ready;
	p.arm = r5_hw_arm;
	p.ctx = NULL;
	return p;
}

/* ==================== 6. R5 双轴功率安全状态机与锁存联锁 ==================== */

/**
 * r5_axis_off() - 关断单轴功率输出并按策略清理本轴运行/授权/零偏状态
 * @a: 单轴运行时上下文指针
 */
static void r5_axis_off(bsp_wg_r5_axis_t *a)
{
	bsp_wg_r5_board_t *b = a->board;

	b->nfault_irq_enabled_mask &= (uint8_t) ~(1U << a->id);
	if (b->io.inhibit != NULL)
		b->io.inhibit(b->io.ctx, a->id);
	a->running = false;
	a->granted = false;
	a->fresh = false;
	if (b->rezero_on_disable) {
		a->calibrated = false;
		a->seen = false;
		memset(&a->zero, 0, sizeof(a->zero));
	}
}

/**
 * bsp_wg_r5_trip() - 立即锁存板级故障并按 EN -> ARM -> PWM 顺序强制关断双轴
 * @b: R5 整板上下文指针
 * @reason: 触发故障的原因枚举
 */
void bsp_wg_r5_trip(bsp_wg_r5_board_t *b, bsp_wg_r5_err_t reason)
{
	uint8_t i;

	if (b == NULL)
		return;
	if (b->error == BSP_WG_R5_OK)
		b->error = (reason == BSP_WG_R5_OK) ? BSP_WG_R5_ERR_TRIPPED : reason;
	b->nfault_irq_enabled_mask = 0U;
	b->requested = 0U;
	b->pending = 0U;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		if (b->io.inhibit != NULL)
			b->io.inhibit(b->io.ctx, i);
		b->axis[i].running = false;
		b->axis[i].granted = false;
		b->axis[i].fresh = false;
		b->axis[i].calibrated = false;
		memset(&b->axis[i].zero, 0, sizeof(b->axis[i].zero));
	}
	bsp_wg_r5_set_leds(false, true);
}

/**
 * bsp_wg_r5_clear_fault() - 安全清除可恢复板级故障与 nFAULT 锁存位
 * @b: R5 整板上下文指针
 *
 * 拒绝清除永久性故障（ES0003 CAN2 锁死或初始化绑定错误）、仍在运行/授权态的板卡，
 * 或物理 nFAULT 仍处于拉低故障态的情况；清除成功后保持双轴未校准态，仍强制要求重新完成
 * 1024 帧静态零偏筛查与单次 PC9 ARM 授权。
 *
 * Return: 故障清除成功返回 true，不满足安全恢复条件返回 false
 */
bool bsp_wg_r5_clear_fault(bsp_wg_r5_board_t *b)
{
	uint8_t i;

	if (b == NULL)
		return false;
	if (b->can_locked || b->error == BSP_WG_R5_ERR_CAN_LOCKED ||
	    b->error == BSP_WG_R5_ERR_BAD_BIND)
		return false;
	if (b->requested != 0U || b->pending != 0U || b->io.inhibit == NULL || b->io.ready == NULL)
		return false;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		if (b->axis[i].running || b->axis[i].granted || !b->io.ready(b->io.ctx, i))
			return false;
	}

	b->nfault_irq_enabled_mask = 0U;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		b->io.inhibit(b->io.ctx, i);
		b->axis[i].calibrated = false;
		b->axis[i].fresh = false;
		b->axis[i].seen = false;
		memset(&b->axis[i].zero, 0, sizeof(b->axis[i].zero));
	}
	b->nfault_latched_mask = 0U;
	b->error = BSP_WG_R5_OK;
	b->grant_ticks = 0U;
	b->supervision_ticks = 0U;
	bsp_wg_r5_set_leds(true, false);
	return true;
}

/**
 * r5_fail() - 内部简写：触发板级锁存故障并返回 false
 * @b: R5 整板上下文指针
 * @reason: 故障原因枚举
 *
 * Return: 恒返回 false
 */
static bool r5_fail(bsp_wg_r5_board_t *b, bsp_wg_r5_err_t reason)
{
	bsp_wg_r5_trip(b, reason);
	return false;
}

/**
 * bsp_wg_r5_axis_is_ready() - 查询指定轴是否满足全部软硬件上电就绪条件
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 *
 * Return: 无故障、无 nFAULT 锁存、母线/NTC 合法、本轴零偏已验且物理 ready() 为真时返回 true
 */
bool bsp_wg_r5_axis_is_ready(const bsp_wg_r5_board_t *b, uint8_t axis)
{
	const bsp_wg_r5_axis_t *a;

	if (b == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return false;
	a = &b->axis[axis];
	return (b->error == BSP_WG_R5_OK) && (b->nfault_latched_mask == 0U) && b->bus_ok &&
	       a->calibrated && a->ntc_ok && (b->io.ready != NULL) && b->io.ready(b->io.ctx, a->id);
}

/**
 * bsp_wg_r5_init() - 初始化 WG Dual FOC R5 整板上下文并强制拉低双轴功率级
 * @b: R5 整板上下文结构体指针
 * @port: 硬件同步功率端口回调指针（为 NULL 时自动使用 bsp_wg_r5_default_port()）
 * @arr: 定时器自动重载计数（20 kHz @ 288 MHz 为 7200，@ 144 MHz 为 3600）
 * @pwm_hz: PWM 载波频率（合法范围 [8000, 20000] Hz）
 * @measured_vref: 实测 ADC 基准电压（合法范围 [3.15, 3.45] V，标称 3.3 V）
 *
 * Return: 初始化成功返回 true，参数非法则锁存故障并返回 false
 */
bool bsp_wg_r5_init(bsp_wg_r5_board_t *b, const bsp_wg_r5_port_t *port, uint16_t arr, float pwm_hz,
		    float measured_vref)
{
	bsp_wg_r5_port_t io;
	uint8_t i, k;

	if (b == NULL)
		return false;
	io = (port != NULL) ? *port : bsp_wg_r5_default_port();
	if (io.inhibit == NULL)
		return false;

	/* 先物理关断双轴再清零内存状态，绝不留任何悬浮使能窗口 */
	io.inhibit(io.ctx, BSP_WG_R5_AXIS_A);
	io.inhibit(io.ctx, BSP_WG_R5_AXIS_B);

	memset(b, 0, sizeof(*b));
	b->io = io;
	if (io.ready == NULL || io.stage == NULL || io.arm == NULL || arr < 100U ||
	    !r5_between(pwm_hz, 8000.0f, 20000.0f) || !r5_between(measured_vref, 3.15f, 3.45f))
		return r5_fail(b, BSP_WG_R5_ERR_BAD_BIND);

	b->arr = arr;
	b->pwm_hz = pwm_hz;
	b->vref = measured_vref;
	b->bus_ratio = BSP_WG_R5_BUS_RATIO_NOM;
	b->peak_guard = BSP_WG_R5_PEAK_GUARD_BRINGUP_A;
	b->require_motor_ntc = true;
	b->rezero_on_disable = true;

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		bsp_wg_r5_sensor_cfg_t def_scfg;

		b->axis[i].board = b;
		b->axis[i].id = i;
		for (k = 0U; k < 3U; k++) {
			b->axis[i].amp_per_count[k] =
			    measured_vref /
			    (BSP_WG_R5_ADC_FULL_SCALE * BSP_WG_R5_CSA_GAIN * BSP_WG_R5_SHUNT_OHM);
		}
		memset(&def_scfg, 0, sizeof(def_scfg));
		def_scfg.mode = BSP_WG_R5_FB_SPI_ENCODER;
		def_scfg.spi_type = BSP_WG_R5_ENC_AS5047P;
		(void)bsp_wg_r5_config_sensor(b, i, &def_scfg);
	}
	return true;
}

/**
 * bsp_wg_r5_set_policy() - 配置 R5 温度与停机零偏复核策略
 * @b: R5 整板上下文指针
 * @require_motor_ntc: true 强制校验电机 NTC；false 允许未接电机 NTC 的裸电机辨识（板载 NTC
 * 仍强制保护）
 * @rezero_on_disable: true 每次关管均强制重做 1024 帧零偏；false 仅故障跳闸时强制重做
 */
void bsp_wg_r5_set_policy(bsp_wg_r5_board_t *b, bool require_motor_ntc, bool rezero_on_disable)
{
	if (b == NULL)
		return;
	b->require_motor_ntc = require_motor_ntc;
	b->rezero_on_disable = rezero_on_disable;
}

/**
 * bsp_wg_r5_set_peak_guard() - 更新板级瞬时相电流软件守护上限
 * @b: R5 整板上下文指针
 * @peak_guard_a: 峰值守护电流（合法范围 [0.1, 20.0] A）
 *
 * Return: 参数合法且板卡无锁存故障返回 true，否则返回 false
 */
bool bsp_wg_r5_set_peak_guard(bsp_wg_r5_board_t *b, float peak_guard_a)
{
	if (b == NULL || b->error != BSP_WG_R5_OK ||
	    !r5_between(peak_guard_a, 0.1f, BSP_WG_R5_PEAK_GUARD_MAX_A))
		return false;
	b->peak_guard = peak_guard_a;
	return true;
}

/**
 * bsp_wg_r5_set_slopes() - 一次性提交单板实测 6 通道电流灵敏度与母线分压比
 * @b: R5 整板上下文指针
 * @measured: 单板标定斜率结构体指针
 *
 * 必须在初始化后、首次采样与监视前调用，重复调用或超界将立即锁存板级故障。
 *
 * Return: 提交成功返回 true，失败并锁存故障返回 false
 */
bool bsp_wg_r5_set_slopes(bsp_wg_r5_board_t *b, const bsp_wg_r5_slopes_t *measured)
{
	uint8_t i, k;

	if (b == NULL || b->error != BSP_WG_R5_OK)
		return false;
	if (measured == NULL || b->bus_ok || b->slopes_set || !r5_between(b->vref, 3.15f, 3.45f) ||
	    !r5_between(measured->bus_ratio, 15.2f, 16.2f))
		return r5_fail(b, BSP_WG_R5_ERR_BAD_BIND);

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		const bsp_wg_r5_axis_t *a = &b->axis[i];

		if (a->board != b || a->seen || a->calibrated || a->running || a->granted ||
		    a->fresh)
			return r5_fail(b, BSP_WG_R5_ERR_BAD_BIND);
		for (k = 0U; k < 3U; k++) {
			if (!r5_between(measured->mv_per_amp[i][k], 45.0f, 55.0f))
				return r5_fail(b, BSP_WG_R5_ERR_BAD_BIND);
		}
	}

	b->bus_ratio = measured->bus_ratio;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		for (k = 0U; k < 3U; k++) {
			b->axis[i].amp_per_count[k] =
			    (1000.0f * b->vref) /
			    (BSP_WG_R5_ADC_FULL_SCALE * measured->mv_per_amp[i][k]);
		}
	}
	b->slopes_set = true;
	return true;
}

/**
 * bsp_wg_r5_housekeeping() - 更新并校验母线电压、双路板载 NTC 与电机绕组 NTC 监视采样
 * @b: R5 整板上下文指针
 * @bus_raw: PC2 (ADC1_IN12) 母线 12 位原始码
 * @ntc_a_raw: PC3 (ADC1_IN13) 轴 A 板载 NTC 12 位原始码
 * @ntc_b_raw: PA6 (ADC1_IN6) 轴 B 板载 NTC 12 位原始码
 * @motor_a_raw: PC0 (ADC1_IN10) 轴 A 电机绕组 NTC 12 位原始码
 * @motor_b_raw: PC1 (ADC1_IN11) 轴 B 电机绕组 NTC 12 位原始码
 *
 * 当 require_motor_ntc == false 时，若电机未接 NTC（开路/短路），绕组温度安全回退为 25 °C，
 * 但双路板载功率级 NTC (PC3/PA6) 与母线电压 (PC2) 始终执行强制保护。
 *
 * Return: 监视校验全部通过返回 true，任一超限触发板级故障并返回 false
 */
bool bsp_wg_r5_housekeeping(bsp_wg_r5_board_t *b, uint16_t bus_raw, uint16_t ntc_a_raw,
			    uint16_t ntc_b_raw, uint16_t motor_a_raw, uint16_t motor_b_raw)
{
	float voltage;
	float board_t[2];
	float motor_t[2];
	uint16_t m_raw[2];
	uint8_t i;

	if (b == NULL || b->error != BSP_WG_R5_OK)
		return false;
	if (!r5_between(b->bus_ratio, 15.2f, 16.2f))
		return r5_fail(b, BSP_WG_R5_ERR_BAD_BIND);

	voltage = (float)bus_raw * (b->bus_ratio * b->vref / BSP_WG_R5_ADC_FULL_SCALE);
	if (!r5_between(voltage, BSP_WG_R5_VBUS_MIN_V, BSP_WG_R5_VBUS_MAX_V))
		return r5_fail(b, BSP_WG_R5_ERR_BAD_BUS);

	if (!bsp_wg_r5_board_ntc_c(ntc_a_raw, &board_t[0]) ||
	    !bsp_wg_r5_board_ntc_c(ntc_b_raw, &board_t[1]) ||
	    board_t[0] >= BSP_WG_R5_BOARD_TEMP_MAX_C || board_t[1] >= BSP_WG_R5_BOARD_TEMP_MAX_C)
		return r5_fail(b, BSP_WG_R5_ERR_BAD_NTC);

	m_raw[0] = motor_a_raw;
	m_raw[1] = motor_b_raw;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		if (bsp_wg_r5_motor_ntc_c(m_raw[i], &motor_t[i])) {
			if (motor_t[i] >= BSP_WG_R5_MOTOR_TEMP_MAX_C)
				return r5_fail(b, BSP_WG_R5_ERR_BAD_NTC);
		} else if (b->require_motor_ntc) {
			return r5_fail(b, BSP_WG_R5_ERR_BAD_NTC);
		} else {
			motor_t[i] = BSP_WG_R5_DEFAULT_MOTOR_TEMP_C;
		}
	}

	b->supervision_ticks = 0U;
	b->bus = voltage;
	b->bus_ok = true;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		b->axis[i].temperature = board_t[i];
		b->axis[i].winding = motor_t[i];
		b->axis[i].ntc_ok = true;
	}
	return true;
}

/**
 * bsp_wg_r5_push_frame() - 向指定轴推入新一拍抢占同步三相电流 ADC 原始帧
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 * @frame: 新一拍采样帧指针
 *
 * Return: 帧序号连续、有效通道合法且未超界返回 true，异常锁存故障返回 false
 */
bool bsp_wg_r5_push_frame(bsp_wg_r5_board_t *b, uint8_t axis, const bsp_wg_r5_frame_t *frame)
{
	bsp_wg_r5_axis_t *a;
	uint16_t counts[3];
	uint8_t m;
	uint8_t k;

	if (b == NULL || b->error != BSP_WG_R5_OK)
		return false;
	if (axis >= BSP_WG_R5_AXIS_COUNT || frame == NULL)
		return r5_fail(b, BSP_WG_R5_ERR_BAD_ADC);

	a = &b->axis[axis];
	if (a->fresh || (a->seen && frame->index != (uint32_t)(a->last.index + 1U)))
		return r5_fail(b, BSP_WG_R5_ERR_LOST_SAMPLE);
	if (!a->calibrated && frame->valid != BSP_WG_R5_UVW_OK)
		return r5_fail(b, BSP_WG_R5_ERR_BAD_OFFSET);

	m = frame->valid;
	if (m != 3U && m != 5U && m != 6U && m != 7U)
		return r5_fail(b, BSP_WG_R5_ERR_BAD_ADC);

	counts[0] = frame->u;
	counts[1] = frame->v;
	counts[2] = frame->w;
	for (k = 0U; k < 3U; k++) {
		if (((m & (1U << k)) != 0U) &&
		    (counts[k] < BSP_WG_R5_ADC_CODE_MIN || counts[k] > BSP_WG_R5_ADC_CODE_MAX))
			return r5_fail(b, BSP_WG_R5_ERR_BAD_ADC);
	}

	a->last = *frame;
	a->fresh = true;
	a->seen = true;
	return true;
}

/**
 * bsp_wg_r5_zero_stats() - 计算某轴某相已采集静态零偏样本的均值、总体标准差与峰峰值
 * @a: 单轴上下文指针
 * @phase: 相序索引（0=U, 1=V, 2=W）
 * @mean: 输出均值指针 (ADC 码)
 * @sigma: 输出总体标准差指针 (ADC 码)
 * @pp: 输出峰峰值指针 (ADC 码)
 *
 * Return: 样本非空且参数合法返回 true，否则返回 false
 */
bool bsp_wg_r5_zero_stats(const bsp_wg_r5_axis_t *a, uint8_t phase, float *mean, float *sigma,
			  uint16_t *pp)
{
	const bsp_wg_r5_zero_t *z;
	uint64_t n;
	uint64_t sum;
	uint64_t var_num;

	if (a == NULL || mean == NULL || sigma == NULL || pp == NULL || phase >= 3U ||
	    a->zero.count == 0U)
		return false;

	z = &a->zero;
	n = (uint64_t)z->count;
	sum = (uint64_t)z->sum[phase];
	var_num = (n * z->sumsq[phase] >= sum * sum) ? (n * z->sumsq[phase] - sum * sum) : 0ULL;
	*mean = (float)sum / (float)n;
	*sigma = sqrtf((float)var_num) / (float)n;
	*pp = (uint16_t)(z->hi[phase] - z->lo[phase]);
	return true;
}

/**
 * bsp_wg_r5_grant_once() - 为目标轴掩码申请一次共享 PC9 ARM 脉冲使能授权
 * @b: R5 整板上下文指针
 * @axis_mask: 1=仅轴 A, 2=仅轴 B, 3=双轴同步
 *
 * 安全不变量：发起新授权时两轴必须均已停止且无挂起授权；
 * 授权轴必须已完成零偏、监视新鲜且硬件 ready() 为真。
 *
 * Return: 授权成功返回 true，不满足门禁条件返回 false
 */
bool bsp_wg_r5_grant_once(bsp_wg_r5_board_t *b, uint8_t axis_mask)
{
	uint8_t k;

	if (b == NULL || b->error != BSP_WG_R5_OK || axis_mask == 0U ||
	    axis_mask > BSP_WG_R5_AXIS_MASK_BOTH || b->requested != 0U)
		return false;

	for (k = 0U; k < BSP_WG_R5_AXIS_COUNT; k++) {
		const bsp_wg_r5_axis_t *a = &b->axis[k];

		if (a->running || a->granted)
			return false;
		if (((axis_mask & (1U << k)) != 0U) && (!a->seen || !bsp_wg_r5_axis_is_ready(b, k)))
			return false;
	}

	b->requested = axis_mask;
	b->pending = 0U;
	b->grant_ticks = 0U;
	for (k = 0U; k < BSP_WG_R5_AXIS_COUNT; k++)
		b->axis[k].granted = ((axis_mask & (1U << k)) != 0U);
	return true;
}

/* ==================== 7. PWM 与 ADC HAL 回调实现 ==================== */

/**
 * r5_pwm_init() - foc_hal_pwm_t 初始化回调：确保本轴处于物理安全停机态
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 板卡无故障返回 FOC_OK，否则返回错误码
 */
static foc_err_t r5_pwm_init(void *ctx)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;

	if (a == NULL || a->board == NULL)
		return FOC_ERR_INVALID_ARG;
	r5_axis_off(a);
	return (a->board->error != BSP_WG_R5_OK) ? FOC_ERR_FAULT : FOC_OK;
}

/**
 * r5_pwm_enable() - foc_hal_pwm_t 出力开关回调：执行单边沿共享 ARM 汇聚与安全关断
 * @ctx: bsp_wg_r5_axis_t 指针
 * @on: true 使能输出，false 立即关断本轴
 */
static void r5_pwm_enable(void *ctx, bool on)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;
	bsp_wg_r5_board_t *b;
	uint8_t bit;
	uint8_t mask;
	uint8_t k;

	if (a == NULL || a->board == NULL)
		return;
	b = a->board;

	if (!on) {
		if (b->requested != 0U) {
			bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
			return;
		}
		r5_axis_off(a);
		return;
	}

	bit = (uint8_t)(1U << a->id);
	if ((b->requested & bit) == 0U || (b->pending & bit) != 0U || !a->granted || a->running ||
	    !bsp_wg_r5_axis_is_ready(b, a->id)) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_NOT_READY);
		return;
	}

	/* 双轴授权时等待两轴 enable(true) 均到齐，再在共享 PC9 上输出唯一上升沿 */
	b->pending |= bit;
	if (b->pending != b->requested)
		return;

	mask = b->requested;
	for (k = 0U; k < BSP_WG_R5_AXIS_COUNT; k++) {
		if ((mask & (1U << k)) != 0U) {
			if (!bsp_wg_r5_axis_is_ready(b, k) || !b->axis[k].granted ||
			    b->axis[k].running) {
				bsp_wg_r5_trip(b, BSP_WG_R5_ERR_NOT_READY);
				return;
			}
		}
	}

	b->pending = 0U;
	b->requested = 0U;
	b->nfault_irq_enabled_mask |= mask;
	if (!b->io.arm(b->io.ctx, mask)) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
		return;
	}

	for (k = 0U; k < BSP_WG_R5_AXIS_COUNT; k++) {
		if ((mask & (1U << k)) != 0U) {
			if (!bsp_wg_r5_axis_is_ready(b, k)) {
				bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
				return;
			}
			b->axis[k].granted = false;
			b->axis[k].running = true;
		}
	}
}

/**
 * r5_pwm_set_duty() - foc_hal_pwm_t 占空比更新回调：校验就绪态、限幅并按 W/V/U 装填影子寄存器
 * @ctx: bsp_wg_r5_axis_t 指针
 * @duty: 三相归一化占空比指针
 */
static void r5_pwm_set_duty(void *ctx, const foc_pwm_duty_t *duty)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;
	bsp_wg_r5_board_t *b;
	uint16_t cc[3];

	if (a == NULL || a->board == NULL)
		return;
	b = a->board;
	if (b->error != BSP_WG_R5_OK)
		return;
	if (a->running && !bsp_wg_r5_axis_is_ready(b, a->id)) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
		return;
	}
	if (!bsp_wg_r5_pwm_counts(duty, b->arr, cc) ||
	    !b->io.stage(b->io.ctx, a->id, cc[0], cc[1], cc[2]))
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_BAD_PWM);
}

/**
 * r5_pwm_brake() - foc_hal_pwm_t 制动回调：R5 严禁擅自下桥短路制动，直接触发安全跳闸
 * @ctx: bsp_wg_r5_axis_t 指针
 */
static void r5_pwm_brake(void *ctx)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;

	if (a != NULL && a->board != NULL)
		bsp_wg_r5_trip(a->board, BSP_WG_R5_ERR_BRAKE_UNSUPPORTED);
}

/**
 * r5_pwm_get_freq() - 返回本板 PWM 载波开关频率 (Hz)
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 载波频率 (Hz)
 */
static float r5_pwm_get_freq(const void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	return (a != NULL && a->board != NULL) ? a->board->pwm_hz : BSP_WG_R5_PWM_FREQ_HZ;
}

/**
 * r5_adc_init() - foc_hal_adc_t 初始化回调
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 板卡无故障返回 FOC_OK
 */
static foc_err_t r5_adc_init(void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	if (a == NULL || a->board == NULL)
		return FOC_ERR_INVALID_ARG;
	return (a->board->error != BSP_WG_R5_OK) ? FOC_ERR_FAULT : FOC_OK;
}

/**
 * r5_adc_read_raw() - 在零偏校准态逐拍消费全新电流采样帧并累加均值/方差/峰峰值统计
 * @ctx: bsp_wg_r5_axis_t 指针
 * @raw_a: 输出 U 相原始码指针
 * @raw_b: 输出 V 相原始码指针
 * @raw_c: 输出 W 相原始码指针
 *
 * Return: 采样合法返回 FOC_OK，异常触发板级故障并返回错误码
 */
static foc_err_t r5_adc_read_raw(void *ctx, int32_t *raw_a, int32_t *raw_b, int32_t *raw_c)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;
	bsp_wg_r5_board_t *b;
	bsp_wg_r5_zero_t *z;
	uint16_t raw[3];
	uint8_t i;

	if (a == NULL || a->board == NULL || raw_a == NULL || raw_b == NULL || raw_c == NULL)
		return FOC_ERR_INVALID_ARG;
	b = a->board;
	if (b->error != BSP_WG_R5_OK)
		return FOC_ERR_FAULT;
	if (!a->fresh) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_LOST_SAMPLE);
		return FOC_ERR_NOT_READY;
	}

	z = &a->zero;
	if (a->calibrated || a->granted || a->running || a->last.valid != BSP_WG_R5_UVW_OK ||
	    z->count == UINT16_MAX || !b->bus_ok || !a->ntc_ok || !b->io.ready(b->io.ctx, a->id)) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_BAD_OFFSET);
		return FOC_ERR_FAULT;
	}

	raw[0] = a->last.u;
	raw[1] = a->last.v;
	raw[2] = a->last.w;
	for (i = 0U; i < 3U; i++) {
		if (z->count == 0U || raw[i] < z->lo[i])
			z->lo[i] = raw[i];
		if (z->count == 0U || raw[i] > z->hi[i])
			z->hi[i] = raw[i];
		z->sum[i] += raw[i];
		z->sumsq[i] += (uint64_t)raw[i] * (uint64_t)raw[i];
	}
	z->count++;
	a->fresh = false; /* 已用于零偏校准的帧绝不再流入电流闭环 */

	*raw_a = (int32_t)raw[0];
	*raw_b = (int32_t)raw[1];
	*raw_c = (int32_t)raw[2];
	return FOC_OK;
}

/**
 * r5_adc_set_offsets() - 提交静态零偏结果并执行 1024 帧均值/标准差/峰峰值严格筛查
 * @ctx: bsp_wg_r5_axis_t 指针
 * @off_a: U 相零偏均值
 * @off_b: V 相零偏均值
 * @off_c: W 相零偏均值
 *
 * 兼容上电 Flash 参数加载阶段（a->zero.count == 0 && !a->seen）：仅记录参考零偏而不跳闸，
 * 且保持 calibrated == false，仍强制要求本次上电完成实测零偏筛查后方可武装出力。
 */
static void r5_adc_set_offsets(void *ctx, float off_a, float off_b, float off_c)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;
	float provided[3];
	uint8_t i;

	if (a == NULL || a->board == NULL)
		return;

	provided[0] = off_a;
	provided[1] = off_b;
	provided[2] = off_c;

	/* 上电从 Flash 加载历史参数（尚未收到实时采样帧）时仅缓存参考值，不跳过本次实测 */
	if (a->zero.count == 0U && !a->seen && !a->running && !a->granted &&
	    a->board->error == BSP_WG_R5_OK) {
		for (i = 0U; i < 3U; i++) {
			if (r5_between(provided[i], BSP_WG_R5_ZERO_MEAN_MIN,
				       BSP_WG_R5_ZERO_MEAN_MAX))
				a->stored_offset[i] = provided[i];
		}
		return;
	}

	if (a->board->error != BSP_WG_R5_OK || a->running || a->granted || !a->seen || a->fresh ||
	    a->calibrated || a->zero.count < BSP_WG_R5_MIN_ZERO_FRAMES ||
	    !a->board->io.ready(a->board->io.ctx, a->id)) {
		bsp_wg_r5_trip(a->board, BSP_WG_R5_ERR_BAD_OFFSET);
		return;
	}

	for (i = 0U; i < 3U; i++) {
		float mean = 0.0f;
		float sigma = 0.0f;
		uint16_t pp = 0U;

		if (!bsp_wg_r5_zero_stats(a, i, &mean, &sigma, &pp) ||
		    !r5_between(mean, BSP_WG_R5_ZERO_MEAN_MIN, BSP_WG_R5_ZERO_MEAN_MAX) ||
		    !r5_between(provided[i], mean - 0.01f, mean + 0.01f) ||
		    sigma > BSP_WG_R5_ZERO_SIGMA_MAX || pp > BSP_WG_R5_ZERO_PP_MAX) {
			bsp_wg_r5_trip(a->board, BSP_WG_R5_ERR_BAD_OFFSET);
			return;
		}
		a->offset[i] = mean;
	}
	a->calibrated = true;
}

/**
 * r5_adc_get_currents() - 执行 2/3 相电流重构、非反相 50 mV/A 标定换算与瞬时峰值硬守护
 * @ctx: bsp_wg_r5_axis_t 指针
 * @svm_sector: 当前 SVPWM 扇区（R5 按实测窗口掩码重构，不使用此参数）
 * @i_abc: 输出三相相电流结构体指针 (A)
 *
 * Return: 读取并校验通过返回 FOC_OK，未校准/丢帧/过流返回对应错误码
 */
static foc_err_t r5_adc_get_currents(void *ctx, uint8_t svm_sector, foc_abc_t *i_abc)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;
	bsp_wg_r5_board_t *b;
	const bsp_wg_r5_frame_t *s;
	float u, v, w;
	uint8_t k;

	(void)svm_sector;
	if (a == NULL || a->board == NULL)
		return FOC_ERR_INVALID_ARG;
	b = a->board;
	if (i_abc == NULL) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_BAD_ADC);
		return FOC_ERR_INVALID_ARG;
	}
	i_abc->a = FOC_ZERO;
	i_abc->b = FOC_ZERO;
	i_abc->c = FOC_ZERO;

	if (b->error != BSP_WG_R5_OK)
		return FOC_ERR_FAULT;
	if (!a->fresh || !a->calibrated) {
		if (a->running || a->granted)
			bsp_wg_r5_trip(b, BSP_WG_R5_ERR_LOST_SAMPLE);
		return FOC_ERR_NOT_READY;
	}
	if ((a->running || a->granted) && !bsp_wg_r5_axis_is_ready(b, a->id)) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
		return FOC_ERR_FAULT;
	}

	a->fresh = false;
	s = &a->last;
	for (k = 0U; k < 3U; k++) {
		if (!r5_between(a->amp_per_count[k], 0.0139f, 0.0188f) ||
		    !r5_between(a->offset[k], BSP_WG_R5_ZERO_MEAN_MIN, BSP_WG_R5_ZERO_MEAN_MAX)) {
			bsp_wg_r5_trip(b, BSP_WG_R5_ERR_BAD_ADC);
			return FOC_ERR_FAULT;
		}
	}

	/* DRV8323H：流出逆变器的正相电流自 GND 经下桥采样电阻流入相端，使 SO 相对 Vref/2 升高 */
	u = ((float)s->u - a->offset[0]) * a->amp_per_count[0];
	v = ((float)s->v - a->offset[1]) * a->amp_per_count[1];
	w = ((float)s->w - a->offset[2]) * a->amp_per_count[2];
	if ((s->valid & BSP_WG_R5_U_OK) == 0U)
		u = -v - w;
	if ((s->valid & BSP_WG_R5_V_OK) == 0U)
		v = -w - u;
	if ((s->valid & BSP_WG_R5_W_OK) == 0U)
		w = -u - v;

	if (!r5_between(b->peak_guard, 0.1f, BSP_WG_R5_PEAK_GUARD_MAX_A) ||
	    fmaxf(fabsf(u), fmaxf(fabsf(v), fabsf(w))) > b->peak_guard) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_OVERCURRENT);
		return FOC_ERR_FAULT;
	}

	i_abc->a = FOC_FROM_FLOAT(u);
	i_abc->b = FOC_FROM_FLOAT(v);
	i_abc->c = FOC_FROM_FLOAT(w);
	return FOC_OK;
}

/**
 * r5_adc_get_vbus() - 返回当前已校验的直流母线电压 (V)
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 直流母线电压（foc_real_t）
 */
static foc_real_t r5_adc_get_vbus(void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	return (a != NULL && a->board != NULL) ? FOC_FROM_FLOAT(a->board->bus) : FOC_ZERO;
}

/**
 * r5_adc_get_temp_mos() - 返回本轴板载功率区 NTC 温度 (°C)
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 板载功率管区域温度（foc_real_t）
 */
static foc_real_t r5_adc_get_temp_mos(void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	return (a != NULL) ? FOC_FROM_FLOAT(a->temperature) : FOC_ZERO;
}

/**
 * r5_adc_get_temp_motor() - 返回本轴电机绕组 NTC 温度 (°C)
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 电机绕组温度（foc_real_t）
 */
static foc_real_t r5_adc_get_temp_motor(void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	return (a != NULL) ? FOC_FROM_FLOAT(a->winding) : FOC_ZERO;
}

/* ==================== 8. 有感编码器 / ABZ / 开关霍尔 HAL 实现 ==================== */

/**
 * r5_default_spi_cpr() - 根据 SPI 磁编码器型号返回默认机械单圈分辨率 CPR
 * @type: SPI 磁编码器型号枚举
 *
 * Return: 默认单圈 CPR 计数值
 */
static uint32_t r5_default_spi_cpr(bsp_wg_r5_spi_enc_type_t type)
{
	switch (type) {
	case BSP_WG_R5_ENC_AS5047P:
	case BSP_WG_R5_ENC_MT6816:
	case BSP_WG_R5_ENC_MA730:
		return 16384U;
	case BSP_WG_R5_ENC_TLE5014:
		return 32768U;
	case BSP_WG_R5_ENC_MT6825:
		return 262144U;
	default:
		return 16384U;
	}
}

/**
 * r5_sensor_spi_xfer() - 统一执行单轴 SPI 字节收发（优先用户自定义钩子，否则走 AT32F435 硬件）
 * @s: 单轴有感状态指针
 * @tx: 发送缓冲区指针
 * @rx: 接收缓冲区指针
 * @len: 收发字节长度
 *
 * Return: 收发成功返回 true，否则返回 false
 */
static bool r5_sensor_spi_xfer(const bsp_wg_r5_sensor_t *s, const uint8_t *tx, uint8_t *rx,
			       size_t len)
{
	if (s->cfg.spi_xfer != NULL)
		return s->cfg.spi_xfer(s->cfg.hook_ctx, s->axis_id, tx, rx, len);
#ifdef WG_FOC_USE_AT32F435_HAL
	return r5_hw_spi_xfer(s->axis_id, tx, rx, len);
#else
	(void)tx;
	(void)rx;
	(void)len;
	return false;
#endif
}

/**
 * bsp_wg_r5_config_sensor() - 配置单轴 J7(轴 A) 或 J8(轴 B) 的有感反馈模式与芯片型号
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 * @cfg: 有感传感器配置结构体指针
 *
 * Return: 配置成功返回 FOC_OK，参数非法返回 FOC_ERR_INVALID_ARG
 */
foc_err_t bsp_wg_r5_config_sensor(bsp_wg_r5_board_t *b, uint8_t axis,
				  const bsp_wg_r5_sensor_cfg_t *cfg)
{
	bsp_wg_r5_sensor_t *s;

	if (b == NULL || cfg == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return FOC_ERR_INVALID_ARG;

	s = &b->axis[axis].sensor;
	memset(s, 0, sizeof(*s));
	s->cfg = *cfg;
	s->axis_id = axis;
	if (cfg->mode == BSP_WG_R5_FB_SPI_ENCODER) {
		s->effective_cpr = (cfg->cpr > 0U) ? cfg->cpr : r5_default_spi_cpr(cfg->spi_type);
	} else if (cfg->mode == BSP_WG_R5_FB_ABZ) {
		s->effective_cpr = (cfg->cpr > 0U) ? cfg->cpr : 4096U;
	} else {
		s->effective_cpr = 6U;
	}

#ifdef WG_FOC_USE_AT32F435_HAL
	/* 根据轴与反馈模式切换 J7 (PB3/4/5/9) 或 J8 (PH2/PC10/11/12) 引脚复用与外设模式 */
	if (axis == BSP_WG_R5_AXIS_A) {
		if (cfg->mode == BSP_WG_R5_FB_SPI_ENCODER) {
			spi_init_type spi_cfg;

			crm_periph_clock_enable(CRM_SPI1_PERIPH_CLOCK, TRUE);
			GPIOB->scr = R5_BIT(BSP_WG_R5_A_CS_PIN);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_CS_PIN, 1U, 0U);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_SCK_PIN, 2U, BSP_WG_R5_A_SPI_MUX);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_MISO_PIN, 2U, BSP_WG_R5_A_SPI_MUX);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_MOSI_PIN, 2U, BSP_WG_R5_A_SPI_MUX);

			spi_default_para_init(&spi_cfg);
			spi_cfg.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;
			spi_cfg.master_slave_mode = SPI_MODE_MASTER;
			spi_cfg.mclk_freq_division = SPI_MCLK_DIV_32;
			spi_cfg.first_bit_transmission = SPI_FIRST_BIT_MSB;
			spi_cfg.frame_bit_num = SPI_FRAME_8BIT;
			spi_cfg.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
			if (cfg->spi_type == BSP_WG_R5_ENC_MT6816 ||
			    cfg->spi_type == BSP_WG_R5_ENC_MT6825) {
				spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_HIGH;
				spi_cfg.clock_phase = SPI_CLOCK_PHASE_2EDGE;
			} else if (cfg->spi_type == BSP_WG_R5_ENC_MA730) {
				spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_LOW;
				spi_cfg.clock_phase = SPI_CLOCK_PHASE_1EDGE;
			} else {
				/* AS5047P / TLE5014：Mode 1 (CPOL=0, CPHA=1) */
				spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_LOW;
				spi_cfg.clock_phase = SPI_CLOCK_PHASE_2EDGE;
			}
			spi_init(SPI1, &spi_cfg);
			spi_software_cs_internal_level_set(SPI1, SPI_SWCS_INTERNAL_LEVEL_HIGHT);
			spi_enable(SPI1, TRUE);
		} else if (cfg->mode == BSP_WG_R5_FB_ABZ) {
			crm_periph_clock_enable(CRM_TMR3_PERIPH_CLOCK, TRUE);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_MISO_PIN, 2U, BSP_WG_R5_A_ABZ_MUX);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_MOSI_PIN, 2U, BSP_WG_R5_A_ABZ_MUX);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_CS_PIN, 0U, 0U);
			tmr_base_init(TMR3, 0xFFFFU, 0U);
			tmr_encoder_mode_config(TMR3, TMR_ENCODER_MODE_C, TMR_INPUT_RISING_EDGE,
						TMR_INPUT_RISING_EDGE);
			tmr_counter_enable(TMR3, TRUE);
		} else {
			/* 120° 开关霍尔：PB4=H1, PB5=H2, PB9=H3 浮空输入（板外有上拉） */
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_MISO_PIN, 0U, 0U);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_MOSI_PIN, 0U, 0U);
			r5_gpio_cfg(GPIOB, BSP_WG_R5_A_CS_PIN, 0U, 0U);
		}
	} else {
		if (cfg->mode == BSP_WG_R5_FB_SPI_ENCODER) {
			spi_init_type spi_cfg;

			crm_periph_clock_enable(CRM_SPI3_PERIPH_CLOCK, TRUE);
			GPIOH->scr = R5_BIT(BSP_WG_R5_B_CS_PIN);
			r5_gpio_cfg(GPIOH, BSP_WG_R5_B_CS_PIN, 1U, 0U);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_SCK_PIN, 2U, BSP_WG_R5_B_SPI_MUX);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_MISO_PIN, 2U, BSP_WG_R5_B_SPI_MUX);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_MOSI_PIN, 2U, BSP_WG_R5_B_SPI_MUX);

			spi_default_para_init(&spi_cfg);
			spi_cfg.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;
			spi_cfg.master_slave_mode = SPI_MODE_MASTER;
			spi_cfg.mclk_freq_division = SPI_MCLK_DIV_32;
			spi_cfg.first_bit_transmission = SPI_FIRST_BIT_MSB;
			spi_cfg.frame_bit_num = SPI_FRAME_8BIT;
			spi_cfg.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
			if (cfg->spi_type == BSP_WG_R5_ENC_MT6816 ||
			    cfg->spi_type == BSP_WG_R5_ENC_MT6825) {
				spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_HIGH;
				spi_cfg.clock_phase = SPI_CLOCK_PHASE_2EDGE;
			} else if (cfg->spi_type == BSP_WG_R5_ENC_MA730) {
				spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_LOW;
				spi_cfg.clock_phase = SPI_CLOCK_PHASE_1EDGE;
			} else {
				spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_LOW;
				spi_cfg.clock_phase = SPI_CLOCK_PHASE_2EDGE;
			}
			spi_init(SPI3, &spi_cfg);
			spi_software_cs_internal_level_set(SPI3, SPI_SWCS_INTERNAL_LEVEL_HIGHT);
			spi_enable(SPI3, TRUE);
		} else if (cfg->mode == BSP_WG_R5_FB_ABZ) {
			crm_periph_clock_enable(CRM_TMR5_PERIPH_CLOCK, TRUE);
			r5_gpio_cfg(GPIOH, BSP_WG_R5_B_CS_PIN, 2U, BSP_WG_R5_B_ABZ_MUX);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_SCK_PIN, 2U, BSP_WG_R5_B_ABZ_MUX);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_MISO_PIN, 0U, 0U);
			tmr_base_init(TMR5, 0xFFFFU, 0U);
			tmr_encoder_mode_config(TMR5, TMR_ENCODER_MODE_C, TMR_INPUT_RISING_EDGE,
						TMR_INPUT_RISING_EDGE);
			tmr_counter_enable(TMR5, TRUE);
		} else {
			/* 120° 开关霍尔：PH2=H1, PC10=H2, PC11=H3 浮空输入 */
			r5_gpio_cfg(GPIOH, BSP_WG_R5_B_CS_PIN, 0U, 0U);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_SCK_PIN, 0U, 0U);
			r5_gpio_cfg(GPIOC, BSP_WG_R5_B_MISO_PIN, 0U, 0U);
		}
	}
#endif
	return FOC_OK;
}

/**
 * r5_enc_init() - foc_hal_encoder_t 初始化回调
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 参数有效返回 FOC_OK
 */
static foc_err_t r5_enc_init(void *ctx)
{
	return (ctx != NULL) ? FOC_OK : FOC_ERR_INVALID_ARG;
}

/**
 * r5_enc_read_raw() - 读取单轴 SPI 磁编码器或 ABZ 编码器当前原始计数值 [0, cpr - 1]
 * @ctx: bsp_wg_r5_axis_t 指针
 * @raw_count: 输出单圈计数值指针
 * @valid: 输出读取有效标志指针
 *
 * Return: 读取过程无参数错误返回 FOC_OK；校验失败时保留上次有效值并将 *valid 置 false
 */
static foc_err_t r5_enc_read_raw(void *ctx, uint32_t *raw_count, bool *valid)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;
	bsp_wg_r5_sensor_t *s;
	uint32_t raw = 0U;
	bool ok = false;

	if (a == NULL || raw_count == NULL || valid == NULL)
		return FOC_ERR_INVALID_ARG;

	s = &a->sensor;
	if (s->sim_override_active) {
		*raw_count = s->sim_raw_count % ((s->effective_cpr > 0U) ? s->effective_cpr : 1U);
		*valid = s->sim_raw_valid;
		if (s->sim_raw_valid)
			s->last_raw = *raw_count;
		return FOC_OK;
	}

	if (s->cfg.mode == BSP_WG_R5_FB_ABZ) {
#ifdef WG_FOC_USE_AT32F435_HAL
		uint16_t cnt16 =
		    (uint16_t)((s->axis_id == BSP_WG_R5_AXIS_A) ? TMR3->cval : TMR5->cval);

		raw = bsp_wg_r5_abz_update(s, cnt16);
		ok = true;
#else
		raw = s->last_raw;
		ok = true;
#endif
	} else if (s->cfg.mode == BSP_WG_R5_FB_SPI_ENCODER) {
		uint8_t tx[6];
		uint8_t rx[6];

		memset(tx, 0, sizeof(tx));
		memset(rx, 0, sizeof(rx));
		switch (s->cfg.spi_type) {
		case BSP_WG_R5_ENC_AS5047P:
			tx[0] = 0xFFU;
			tx[1] = 0xFFU;
			if (r5_sensor_spi_xfer(s, tx, rx, 2U)) {
				uint16_t w = (uint16_t)(((uint16_t)rx[0] << 8U) | rx[1]);

				ok = bsp_wg_r5_decode_as5047p(w, &raw);
			}
			break;
		case BSP_WG_R5_ENC_MT6816:
			tx[0] = 0x83U;
			tx[1] = 0x00U;
			tx[2] = 0x84U;
			tx[3] = 0x00U;
			if (r5_sensor_spi_xfer(s, tx, rx, 2U) &&
			    r5_sensor_spi_xfer(s, &tx[2], &rx[2], 2U))
				ok = bsp_wg_r5_decode_mt6816(rx[1], rx[3], &raw);
			break;
		case BSP_WG_R5_ENC_MT6825:
			tx[0] = 0x83U;
			tx[1] = 0x00U;
			tx[2] = 0x00U;
			tx[3] = 0x00U;
			if (r5_sensor_spi_xfer(s, tx, rx, 4U))
				ok = bsp_wg_r5_decode_mt6825(rx[1], rx[2], rx[3], &raw);
			break;
		case BSP_WG_R5_ENC_MA730:
			if (r5_sensor_spi_xfer(s, tx, rx, 2U)) {
				uint16_t w = (uint16_t)(((uint16_t)rx[0] << 8U) | rx[1]);

				ok = bsp_wg_r5_decode_ma730(w, &raw);
			}
			break;
		case BSP_WG_R5_ENC_TLE5014:
			tx[0] = 0x80U;
			tx[1] = 0x01U;
			if (r5_sensor_spi_xfer(s, tx, rx, 6U)) {
				uint16_t ang = (uint16_t)(((uint16_t)rx[2] << 8U) | rx[3]);
				uint16_t saf = (uint16_t)(((uint16_t)rx[4] << 8U) | rx[5]);

				ok = bsp_wg_r5_decode_tle5014(0x8001U, ang, saf, &raw);
			}
			break;
		case BSP_WG_R5_ENC_CUSTOM:
			if (s->cfg.custom_read != NULL) {
				foc_err_t cerr =
				    s->cfg.custom_read(s->cfg.hook_ctx, s->axis_id, &raw, &ok);

				if (cerr != FOC_OK)
					ok = false;
			}
			break;
		default:
			ok = false;
			break;
		}
	}

	if (ok) {
		s->last_raw = raw;
		*raw_count = raw;
		*valid = true;
	} else {
		s->err_count++;
		*raw_count = s->last_raw;
		*valid = false;
	}
	return FOC_OK;
}

/**
 * r5_enc_get_cpr() - 返回本轴有感编码器单圈机械分辨率 CPR
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 单圈分辨率计数值
 */
static uint32_t r5_enc_get_cpr(const void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	return (a != NULL && a->sensor.effective_cpr > 0U) ? a->sensor.effective_cpr : 16384U;
}

/**
 * r5_enc_read_hall_state() - 读取单轴 3 路 120° 开关霍尔电平 (bit0=H1, bit1=H2, bit2=H3)
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 3 位霍尔编码值 [0..7]（正常有效态为 1..6）
 */
static uint8_t r5_enc_read_hall_state(void *ctx)
{
	bsp_wg_r5_axis_t *a = (bsp_wg_r5_axis_t *)ctx;

	if (a == NULL)
		return 0U;
	if (a->sensor.sim_override_active)
		return a->sensor.sim_hall_state;
#ifdef WG_FOC_USE_AT32F435_HAL
	{
		uint8_t h1, h2, h3;

		if (a->id == BSP_WG_R5_AXIS_A) {
			h1 = ((GPIOB->idt & R5_BIT(BSP_WG_R5_A_MISO_PIN)) != 0U) ? 1U : 0U;
			h2 = ((GPIOB->idt & R5_BIT(BSP_WG_R5_A_MOSI_PIN)) != 0U) ? 1U : 0U;
			h3 = ((GPIOB->idt & R5_BIT(BSP_WG_R5_A_CS_PIN)) != 0U) ? 1U : 0U;
		} else {
			h1 = ((GPIOH->idt & R5_BIT(BSP_WG_R5_B_CS_PIN)) != 0U) ? 1U : 0U;
			h2 = ((GPIOC->idt & R5_BIT(BSP_WG_R5_B_SCK_PIN)) != 0U) ? 1U : 0U;
			h3 = ((GPIOC->idt & R5_BIT(BSP_WG_R5_B_MISO_PIN)) != 0U) ? 1U : 0U;
		}
		bsp_wg_r5_hall_update_raw(a->board, a->id, h1, h2, h3, r5_time_get_us(NULL));
		return a->sensor.hall_state;
	}
#else
	return a->sensor.hall_state;
#endif
}

/**
 * r5_enc_read_hall_period_us() - 返回最近一次捕获的开关霍尔换相边沿间隔 (us)
 * @ctx: bsp_wg_r5_axis_t 指针
 *
 * Return: 换相周期微秒数（无有效捕获时返回 0，交由 foc_hall_t 自动回退 dt 累加）
 */
static uint32_t r5_enc_read_hall_period_us(void *ctx)
{
	const bsp_wg_r5_axis_t *a = (const bsp_wg_r5_axis_t *)ctx;

	if (a == NULL)
		return 0U;
	return a->sensor.sim_override_active ? a->sensor.sim_hall_period_us
					     : a->sensor.hall_period_us;
}

/**
 * r5_enc_read_linear_hall() - R5 硬件 J7/J8 为 3.3V 纯数字逻辑接口，不支持模拟线性霍尔
 * @ctx: 未使用
 * @ha: 未使用
 * @hb: 未使用
 * @hc: 未使用
 *
 * Return: 恒返回 FOC_ERR_UNSUPPORTED
 */
static foc_err_t r5_enc_read_linear_hall(void *ctx, uint16_t *ha, uint16_t *hb, uint16_t *hc)
{
	(void)ctx;
	(void)ha;
	(void)hb;
	(void)hc;
	return FOC_ERR_UNSUPPORTED;
}

static const foc_hal_pwm_ops_t k_r5_pwm_ops = {
    .init = r5_pwm_init,
    .enable_output = r5_pwm_enable,
    .set_duty = r5_pwm_set_duty,
    .set_brake = r5_pwm_brake,
    .get_pwm_freq = r5_pwm_get_freq,
};

static const foc_hal_adc_ops_t k_r5_adc_ops = {
    .init = r5_adc_init,
    .read_currents_raw = r5_adc_read_raw,
    .set_current_offsets = r5_adc_set_offsets,
    .get_phase_currents = r5_adc_get_currents,
    .get_vbus = r5_adc_get_vbus,
    .get_temp_mos = r5_adc_get_temp_mos,
    .get_temp_motor = r5_adc_get_temp_motor,
};

static const foc_hal_encoder_ops_t k_r5_enc_ops = {
    .init = r5_enc_init,
    .read_raw_count = r5_enc_read_raw,
    .get_cpr = r5_enc_get_cpr,
    .read_hall_state = r5_enc_read_hall_state,
    .read_hall_period_us = r5_enc_read_hall_period_us,
    .read_linear_hall = r5_enc_read_linear_hall,
};

static const foc_hal_time_ops_t k_r5_time_ops = {
    .get_us = r5_time_get_us,
    .delay_us = r5_time_delay_us,
    .enter_critical = r5_enter_critical,
    .exit_critical = r5_exit_critical,
};

/**
 * bsp_wg_r5_pwm_hal() - 导出指定轴的 foc_hal_pwm_t 硬件抽象句柄
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 *
 * Return: 绑定对应轴上下文的 PWM HAL 句柄
 */
foc_hal_pwm_t bsp_wg_r5_pwm_hal(bsp_wg_r5_board_t *b, uint8_t axis)
{
	foc_hal_pwm_t h = {.ctx = NULL, .ops = &k_r5_pwm_ops};

	if (b != NULL && axis < BSP_WG_R5_AXIS_COUNT)
		h.ctx = &b->axis[axis];
	return h;
}

/**
 * bsp_wg_r5_adc_hal() - 导出指定轴的 foc_hal_adc_t 硬件抽象句柄
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 *
 * Return: 绑定对应轴上下文的 ADC HAL 句柄
 */
foc_hal_adc_t bsp_wg_r5_adc_hal(bsp_wg_r5_board_t *b, uint8_t axis)
{
	foc_hal_adc_t h = {.ctx = NULL, .ops = &k_r5_adc_ops};

	if (b != NULL && axis < BSP_WG_R5_AXIS_COUNT)
		h.ctx = &b->axis[axis];
	return h;
}

/**
 * bsp_wg_r5_encoder_hal() - 导出指定轴的有感反馈 foc_hal_encoder_t 句柄
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 *
 * Return: 绑定对应轴上下文的有感编码器/霍尔 HAL 句柄
 */
foc_hal_encoder_t bsp_wg_r5_encoder_hal(bsp_wg_r5_board_t *b, uint8_t axis)
{
	foc_hal_encoder_t h = {.ctx = NULL, .ops = &k_r5_enc_ops};

	if (b != NULL && axis < BSP_WG_R5_AXIS_COUNT)
		h.ctx = &b->axis[axis];
	return h;
}

/**
 * bsp_wg_r5_time_hal() - 导出基于 DWT 的微秒计时与 PRIMASK 临界区 HAL 句柄
 *
 * Return: 时间与临界区抽象句柄
 */
foc_hal_time_t bsp_wg_r5_time_hal(void)
{
	foc_hal_time_t h = {.ctx = NULL, .ops = &k_r5_time_ops};

	return h;
}

/**
 * bsp_wg_r5_apply_ctrl_safety_cfg() - 将 R5 硬件安全 SVPWM 窗口与监测阈值覆写至控制器配置
 * @b: R5 整板上下文指针
 * @axis: 轴索引（0/1）
 * @cfg: 目标控制器配置结构体指针
 *
 * Return: 绑定成功返回 true，参数非法或板卡已故障返回 false
 */
bool bsp_wg_r5_apply_ctrl_safety_cfg(bsp_wg_r5_board_t *b, uint8_t axis, foc_controller_cfg_t *cfg)
{
	if (b == NULL || b->error != BSP_WG_R5_OK || axis >= BSP_WG_R5_AXIS_COUNT || cfg == NULL ||
	    b->axis[axis].board != b)
		return false;

	cfg->hal_pwm = bsp_wg_r5_pwm_hal(b, axis);
	cfg->hal_adc = bsp_wg_r5_adc_hal(b, axis);
	cfg->hal_time = bsp_wg_r5_time_hal();
	cfg->svpwm_cfg.mode = FOC_SVPWM_7SEG;
	cfg->svpwm_cfg.enable_overmodulation = false;
	cfg->svpwm_cfg.enable_deadtime_comp = false;
	cfg->svpwm_cfg.duty_min = FOC_FROM_FLOAT(BSP_WG_R5_DUTY_MIN);
	cfg->svpwm_cfg.duty_max = FOC_FROM_FLOAT(BSP_WG_R5_DUTY_MAX);
	cfg->svpwm_cfg.max_mod_index = FOC_R(0.45);
	cfg->monitor_cfg.i_over_limit = FOC_FROM_FLOAT(b->peak_guard * 0.90f);
	cfg->monitor_cfg.i_over_debounce = 2U;
	cfg->monitor_cfg.i_slow_limit = FOC_FROM_FLOAT(b->peak_guard * 0.70f);
	cfg->monitor_cfg.i_slow_time_s = FOC_R(0.30);
	cfg->monitor_cfg.v_bus_min = FOC_FROM_FLOAT(BSP_WG_R5_VBUS_MIN_V);
	cfg->monitor_cfg.v_bus_max = FOC_FROM_FLOAT(BSP_WG_R5_VBUS_MAX_V);
	cfg->monitor_cfg.v_bus_regen_start = FOC_FROM_FLOAT(BSP_WG_R5_VBUS_REGEN_V);
	cfg->monitor_cfg.temp_mos_max = FOC_FROM_FLOAT(BSP_WG_R5_BOARD_TEMP_MAX_C);
	cfg->monitor_cfg.temp_motor_max = FOC_FROM_FLOAT(BSP_WG_R5_MOTOR_TEMP_MAX_C);
	return true;
}

/* ==================== 9. 板级平台初始化、LED、示波器探针与 CAN2 锁死 ==================== */

/**
 * bsp_wg_r5_hw_platform_init() - 初始化 AT32F435 硬件时钟、安全停机引脚、TMR1/4、ADC123 与 DWT
 *
 * 在 PC 仿真编译模式下直接重置仿真状态并返回 true。
 *
 * Return: 初始化全部就绪返回 true，时钟/ADC 校验失败返回 false
 */
bool bsp_wg_r5_hw_platform_init(void)
{
#ifdef WG_FOC_USE_AT32F435_HAL
	static const uint8_t k_shunt[3][2] = {
	    {BSP_WG_R5_A_SU_CH, BSP_WG_R5_B_SU_CH},
	    {BSP_WG_R5_A_SV_CH, BSP_WG_R5_B_SV_CH},
	    {BSP_WG_R5_A_SW_CH, BSP_WG_R5_B_SW_CH},
	};
	adc_type *const adcs[3] = {ADC1, ADC2, ADC3};
	adc_common_config_type adc_common;
	adc_base_config_type adc_base;
	tmr_output_config_type oc_cfg;
	uint32_t wait;
	uint8_t i, k;

	/* 1. 立即打开 GPIO 时钟并先拉低双轴 EN -> ARM -> 6 路 PWM，防止上电毛刺 */
	crm_periph_clock_enable(CRM_GPIOA_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_GPIOB_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_GPIOH_PERIPH_CLOCK, TRUE);
	__DSB();
	GPIOC->clr = R5_EN_MASK;
	__DSB();
	GPIOC->clr = R5_ARM_MASK;
	GPIOB->clr = R5_A_PWM_MASK;
	GPIOA->clr = R5_B_PWM_MASK;

	r5_gpio_cfg(GPIOC, BSP_WG_R5_A_EN_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOC, BSP_WG_R5_B_EN_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOC, BSP_WG_R5_ARM_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PW_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PV_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOB, BSP_WG_R5_A_PU_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PW_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PV_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOA, BSP_WG_R5_B_PU_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOA, BSP_WG_R5_SCOPE_OUT_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOB, BSP_WG_R5_LED_G_PIN, 1U, 0U);
	r5_gpio_cfg(GPIOB, BSP_WG_R5_LED_R_PIN, 1U, 0U);
	bsp_wg_r5_set_leds(false, true);

	/* 2. POR 时复位备份域禁用 LEXT 以释放 PC14 (A_FLT)，配置 16 MHz HEXT -> 144/288 MHz PLL */
	crm_periph_clock_enable(CRM_PWC_PERIPH_CLOCK, TRUE);
	if (CRM->ctrlsts_bit.porrstf) {
		pwc_battery_powered_domain_access(TRUE);
		crm_battery_powered_domain_reset(TRUE);
		__DSB();
		crm_battery_powered_domain_reset(FALSE);
		pwc_battery_powered_domain_access(FALSE);
		CRM->ctrlsts_bit.rstfc = 1U;
	}
	pwc_ldo_output_voltage_set((BSP_WG_R5_SYSCLK_MHZ == 288UL) ? PWC_LDO_OUTPUT_1V3
								   : PWC_LDO_OUTPUT_1V2);
	(void)crm_sysclk_switch_status_get();
	for (wait = 0U; wait < 1600U; wait++)
		__NOP();
	__DSB();
	__ISB();
	flash_clock_divider_set((BSP_WG_R5_SYSCLK_MHZ == 288UL) ? FLASH_CLOCK_DIV_3
								: FLASH_CLOCK_DIV_2);
	if (FLASH->psr_bit.nzw_bst || FLASH->psr_bit.nzw_bst_sts)
		return false;

	crm_clock_source_enable(CRM_CLOCK_SOURCE_HEXT, TRUE);
	wait = 200000U;
	while (!crm_flag_get(CRM_HEXT_STABLE_FLAG)) {
		if (--wait == 0U)
			return false;
	}
	crm_pll_config(CRM_PLL_SOURCE_HEXT, 144U, 2U,
		       (BSP_WG_R5_SYSCLK_MHZ == 288UL) ? CRM_PLL_FR_4 : CRM_PLL_FR_8);
	crm_clock_source_enable(CRM_CLOCK_SOURCE_PLL, TRUE);
	wait = 200000U;
	while (!crm_flag_get(CRM_PLL_STABLE_FLAG)) {
		if (--wait == 0U)
			return false;
	}
	crm_ahb_div_set(CRM_AHB_DIV_1);
	crm_apb1_div_set(CRM_APB1_DIV_2);
	crm_apb2_div_set(CRM_APB2_DIV_2);
	crm_auto_step_mode_enable(TRUE);
	crm_sysclk_switch(CRM_SCLK_PLL);
	wait = 200000U;
	while (crm_sysclk_switch_status_get() != CRM_SCLK_PLL) {
		if (--wait == 0U)
			return false;
	}
	crm_auto_step_mode_enable(FALSE);
	system_core_clock_update();

	/* 3. 开启 DWT 周期计数器供微秒计时与 ISR 耗时监测 */
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

	/* 4. 配置故障输入（无内部上拉）与 11 路模拟输入引脚，并初始化 PC14/PC7 下降沿
	 * EXINT（初始屏蔽） */
	r5_gpio_cfg(GPIOC, BSP_WG_R5_A_FLT_PIN, 0U, 0U);
	r5_gpio_cfg(GPIOC, BSP_WG_R5_B_FLT_PIN, 0U, 0U);
	{
		exint_init_type exint_cfg;

		crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);
		scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOC, SCFG_PINS_SOURCE14);
		scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOC, SCFG_PINS_SOURCE7);
		exint_default_para_init(&exint_cfg);
		exint_cfg.line_mode = EXINT_LINE_INTERRUPT;
		exint_cfg.line_polarity = EXINT_TRIGGER_FALLING_EDGE;
		exint_cfg.line_enable = FALSE;
		exint_cfg.line_select = EXINT_LINE_14;
		exint_init(&exint_cfg);
		exint_cfg.line_select = EXINT_LINE_7;
		exint_init(&exint_cfg);
		exint_flag_clear(EXINT_LINE_14 | EXINT_LINE_7);
	}
	r5_gpio_cfg(GPIOA, 0U, 3U, 0U);
	r5_gpio_cfg(GPIOA, 1U, 3U, 0U);
	r5_gpio_cfg(GPIOA, 2U, 3U, 0U);
	r5_gpio_cfg(GPIOA, 3U, 3U, 0U);
	r5_gpio_cfg(GPIOA, 4U, 3U, 0U);
	r5_gpio_cfg(GPIOA, 5U, 3U, 0U);
	r5_gpio_cfg(GPIOA, 6U, 3U, 0U);
	r5_gpio_cfg(GPIOC, 0U, 3U, 0U);
	r5_gpio_cfg(GPIOC, 1U, 3U, 0U);
	r5_gpio_cfg(GPIOC, 2U, 3U, 0U);
	r5_gpio_cfg(GPIOC, 3U, 3U, 0U);

	/* 5. 初始化 ADC1/ADC2/ADC3 三路抢占同步采样 (Rank1=轴A, Rank2=轴B, 47.5 cycles) */
	crm_periph_clock_enable(CRM_ADC1_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC2_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_ADC3_PERIPH_CLOCK, TRUE);
	adc_reset();
	adc_common_default_para_init(&adc_common);
	adc_common.combine_mode = ADC_PREEMPT_SMLT_ONLY_TWOSLAVE_MODE;
	adc_common.div = (BSP_WG_R5_SYSCLK_MHZ == 288UL) ? ADC_HCLK_DIV_4 : ADC_HCLK_DIV_2;
	adc_common_config(&adc_common);

	adc_base_default_para_init(&adc_base);
	adc_base.sequence_mode = TRUE;
	adc_base.ordinary_channel_length = 1U;
	for (i = 0U; i < 3U; i++) {
		adc_base_config(adcs[i], &adc_base);
		adc_resolution_set(adcs[i], ADC_RESOLUTION_12B);
		adc_preempt_channel_length_set(adcs[i], 2U);
		for (k = 0U; k < 2U; k++)
			adc_preempt_channel_set(adcs[i], k_shunt[i][k], k + 1U,
						ADC_SAMPLETIME_47_5);
		adc_enable(adcs[i], TRUE);
	}
	for (i = 0U; i < 3U; i++) {
		wait = 200000U;
		while (!adc_flag_get(adcs[i], ADC_RDY_FLAG)) {
			if (--wait == 0U)
				return false;
		}
		adc_calibration_init(adcs[i]);
		while (adc_calibration_init_status_get(adcs[i]))
			;
		adc_calibration_start(adcs[i]);
		while (adc_calibration_status_get(adcs[i]))
			;
	}

	/* 6. 初始化主定时器 TMR1(轴 B) 与从定时器 TMR4(轴 A) 中心对齐 20 kHz PWM */
	crm_periph_clock_enable(CRM_TMR1_PERIPH_CLOCK, TRUE);
	crm_periph_clock_enable(CRM_TMR4_PERIPH_CLOCK, TRUE);
	tmr_base_init(TMR1, BSP_WG_R5_PWM_ARR, 0U);
	tmr_base_init(TMR4, BSP_WG_R5_PWM_ARR, 0U);
	tmr_cnt_dir_set(TMR1, TMR_COUNT_TWO_WAY_1);
	tmr_cnt_dir_set(TMR4, TMR_COUNT_TWO_WAY_1);
	tmr_period_buffer_enable(TMR1, TRUE);
	tmr_period_buffer_enable(TMR4, TRUE);

	tmr_output_default_para_init(&oc_cfg);
	oc_cfg.oc_mode = TMR_OUTPUT_CONTROL_PWM_MODE_A;
	oc_cfg.oc_output_state = TRUE;
	oc_cfg.oc_polarity = TMR_OUTPUT_ACTIVE_HIGH;
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_1, &oc_cfg);
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_2, &oc_cfg);
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_3, &oc_cfg);
	tmr_output_channel_config(TMR4, TMR_SELECT_CHANNEL_1, &oc_cfg);
	tmr_output_channel_config(TMR4, TMR_SELECT_CHANNEL_2, &oc_cfg);
	tmr_output_channel_config(TMR4, TMR_SELECT_CHANNEL_3, &oc_cfg);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_3, TRUE);
	tmr_output_channel_buffer_enable(TMR4, TMR_SELECT_CHANNEL_1, TRUE);
	tmr_output_channel_buffer_enable(TMR4, TMR_SELECT_CHANNEL_2, TRUE);
	tmr_output_channel_buffer_enable(TMR4, TMR_SELECT_CHANNEL_3, TRUE);

	/* 配置 TMR1 CH4 内部比较通道（不复用外部 PA11，仅产生内部 CC4 事件触发 ADC1 抢占转换） */
	tmr_output_channel_config(TMR1, TMR_SELECT_CHANNEL_4, &oc_cfg);
	tmr_output_channel_buffer_enable(TMR1, TMR_SELECT_CHANNEL_4, TRUE);

	/* TMR1 主触发同步 TMR4 (IS0) 并以 CH4 内部比较事件触发 ADC1 抢占转换 */
	tmr_primary_mode_select(TMR1, TMR_PRIMARY_SEL_ENABLE);
	tmr_trigger_input_select(TMR4, TMR_SUB_INPUT_SEL_IS0);
	tmr_sub_mode_select(TMR4, TMR_SUB_TRIGGER_MODE);
	TMR1->c1dt = BSP_WG_R5_PWM_ARR / 2U;
	TMR1->c2dt = BSP_WG_R5_PWM_ARR / 2U;
	TMR1->c3dt = BSP_WG_R5_PWM_ARR / 2U;
	TMR1->c4dt = 1U;
	TMR4->c1dt = BSP_WG_R5_PWM_ARR / 2U;
	TMR4->c2dt = BSP_WG_R5_PWM_ARR / 2U;
	TMR4->c3dt = BSP_WG_R5_PWM_ARR / 2U;
	adc_preempt_conversion_trigger_set(ADC1, ADC_PREEMPT_TRIG_TMR1CH4, TRUE);
	adc_flag_clear(ADC1, ADC_PCCE_FLAG);
	adc_interrupt_enable(ADC1, ADC_PCCE_INT, TRUE);
	tmr_counter_enable(TMR1, TRUE);
	return true;
#else
	bsp_wg_r5_sim_hw_reset();
	return true;
#endif
}

/**
 * bsp_wg_r5_hw_read_preempt_frames() - 从 ADC1/ADC2/ADC3 抢占结果寄存器读取双轴同步电流帧
 * @frame_a: 轴 A 采样帧输出指针（可为 NULL）
 * @frame_b: 轴 B 采样帧输出指针（可为 NULL）
 *
 * 在 ADC1_2_3_IRQHandler 中确认 ADC1 PCCE 标志后调用：
 *  - Rank 1 (pdt1): ADC1=PA2(A_SU), ADC2=PA1(A_SV), ADC3=PA0(A_SW)
 *  - Rank 2 (pdt2): ADC1=PA5(B_SU), ADC2=PA4(B_SV), ADC3=PA3(B_SW)
 *
 * Return: 读到有效新抢占转换结果返回 true，无标志或参数错误返回 false
 */
bool bsp_wg_r5_hw_read_preempt_frames(bsp_wg_r5_frame_t *frame_a, bsp_wg_r5_frame_t *frame_b)
{
	static uint32_t s_frame_seq = 0U;

#ifdef WG_FOC_USE_AT32F435_HAL
	if (!adc_flag_get(ADC1, ADC_PCCE_FLAG))
		return false;
	adc_flag_clear(ADC1, ADC_PCCE_FLAG);
	s_frame_seq++;
	if (frame_a != NULL) {
		frame_a->index = s_frame_seq;
		frame_a->u = (uint16_t)(ADC1->pdt1 & 0x0FFFU);
		frame_a->v = (uint16_t)(ADC2->pdt1 & 0x0FFFU);
		frame_a->w = (uint16_t)(ADC3->pdt1 & 0x0FFFU);
		frame_a->valid = BSP_WG_R5_UVW_OK;
	}
	if (frame_b != NULL) {
		frame_b->index = s_frame_seq;
		frame_b->u = (uint16_t)(ADC1->pdt2 & 0x0FFFU);
		frame_b->v = (uint16_t)(ADC2->pdt2 & 0x0FFFU);
		frame_b->w = (uint16_t)(ADC3->pdt2 & 0x0FFFU);
		frame_b->valid = BSP_WG_R5_UVW_OK;
	}
	return true;
#else
	s_frame_seq++;
	if (frame_a != NULL) {
		frame_a->index = s_frame_seq;
		frame_a->u = 2048U;
		frame_a->v = 2048U;
		frame_a->w = 2048U;
		frame_a->valid = BSP_WG_R5_UVW_OK;
	}
	if (frame_b != NULL) {
		frame_b->index = s_frame_seq;
		frame_b->u = 2048U;
		frame_b->v = 2048U;
		frame_b->w = 2048U;
		frame_b->valid = BSP_WG_R5_UVW_OK;
	}
	return true;
#endif
}

#ifdef WG_FOC_USE_AT32F435_HAL
/**
 * r5_hw_adc1_read_ordinary() - 轮询采样 ADC1 单路普通通道（640.5 周期，带超时保护）
 * @ch: ADC1 通道号
 * @raw_out: 12 位原始码输出指针
 *
 * Return: 采样完成返回 true，超时返回 false
 */
static bool r5_hw_adc1_read_ordinary(uint8_t ch, uint16_t *raw_out)
{
	uint32_t timeout = 40000U;

	adc_ordinary_channel_set(ADC1, ch, 1U, ADC_SAMPLETIME_640_5);
	adc_flag_clear(ADC1, ADC_OCCE_FLAG);
	adc_ordinary_software_trigger_enable(ADC1, TRUE);
	while (!adc_flag_get(ADC1, ADC_OCCE_FLAG)) {
		if (--timeout == 0U)
			return false;
	}
	*raw_out = (uint16_t)(adc_ordinary_conversion_data_get(ADC1) & 0x0FFFU);
	return true;
}
#endif

/**
 * bsp_wg_r5_hw_read_housekeeping_raw() - 采集母线电压与四路板载/电机 NTC 的 ADC1 原始码
 * @bus_raw: 母线 VDC (PC2/CH12) 输出指针
 * @ntc_a_raw: 轴 A 功率板 NTC (PC3/CH13) 输出指针
 * @ntc_b_raw: 轴 B 功率板 NTC (PA6/CH6) 输出指针
 * @motor_a_raw: 轴 A 电机绕组 NTC (PC0/CH10) 输出指针
 * @motor_b_raw: 轴 B 电机绕组 NTC (PC1/CH11) 输出指针
 *
 * Return: 全部通道采样成功返回 true，否则返回 false
 */
bool bsp_wg_r5_hw_read_housekeeping_raw(uint16_t *bus_raw, uint16_t *ntc_a_raw, uint16_t *ntc_b_raw,
					uint16_t *motor_a_raw, uint16_t *motor_b_raw)
{
	if (bus_raw == NULL || ntc_a_raw == NULL || ntc_b_raw == NULL || motor_a_raw == NULL ||
	    motor_b_raw == NULL)
		return false;
#ifdef WG_FOC_USE_AT32F435_HAL
	return r5_hw_adc1_read_ordinary(BSP_WG_R5_VDC_CH, bus_raw) &&
	       r5_hw_adc1_read_ordinary(BSP_WG_R5_A_NTC_CH, ntc_a_raw) &&
	       r5_hw_adc1_read_ordinary(BSP_WG_R5_B_NTC_CH, ntc_b_raw) &&
	       r5_hw_adc1_read_ordinary(BSP_WG_R5_A_MNTC_CH, motor_a_raw) &&
	       r5_hw_adc1_read_ordinary(BSP_WG_R5_B_MNTC_CH, motor_b_raw);
#else
	*bus_raw = 1897U;
	*ntc_a_raw = 2048U;
	*ntc_b_raw = 2048U;
	*motor_a_raw = 2048U;
	*motor_b_raw = 2048U;
	return true;
#endif
}

/**
 * bsp_wg_r5_set_leds() - 控制板载状态指示灯（PB1=LED_G 绿灯, PB2=LED_R 红灯）
 * @green_on: true 点亮绿灯
 * @red_on: true 点亮红灯
 */
void bsp_wg_r5_set_leds(bool green_on, bool red_on)
{
#ifdef WG_FOC_USE_AT32F435_HAL
	if (green_on)
		GPIOB->scr = R5_BIT(BSP_WG_R5_LED_G_PIN);
	else
		GPIOB->clr = R5_BIT(BSP_WG_R5_LED_G_PIN);
	if (red_on)
		GPIOB->scr = R5_BIT(BSP_WG_R5_LED_R_PIN);
	else
		GPIOB->clr = R5_BIT(BSP_WG_R5_LED_R_PIN);
#else
	s_sim_hw.led_green = green_on;
	s_sim_hw.led_red = red_on;
#endif
}

/**
 * bsp_wg_r5_scope_out() - 控制 J4.4 时序探针引脚 PA15 (SCOPE_OUT) 电平
 * @high: true 输出高电平，false 输出低电平
 */
void bsp_wg_r5_scope_out(bool high)
{
#ifdef WG_FOC_USE_AT32F435_HAL
	if (high)
		GPIOA->scr = R5_BIT(BSP_WG_R5_SCOPE_OUT_PIN);
	else
		GPIOA->clr = R5_BIT(BSP_WG_R5_SCOPE_OUT_PIN);
#else
	s_sim_hw.scope_high = high;
#endif
}

/**
 * bsp_wg_r5_on_nfault_irq() - DRV8323H nFAULT 下降沿外部中断处理（PC14=轴 A, PC7=轴 B）
 * @b: R5 整板上下文指针
 * @axis: 触发故障的轴索引（0=轴 A, 1=轴 B）
 *
 * 捕获 20 kHz 帧间短脉冲（如 8 us）并锁存至 nfault_latched_mask，随即复用既有双轴安全关断
 * bsp_wg_r5_trip()；仅在本轴已武装允许响应中断（且 HAL 下本轴 EN 确实为高）时触发，
 * 避免正常停机拉低 EN 或上电建立过程引发误关断。
 */
void bsp_wg_r5_on_nfault_irq(bsp_wg_r5_board_t *b, uint8_t axis)
{
	uint8_t bit;

	if (b == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return;
	bit = (uint8_t)(1U << axis);
	if ((b->nfault_irq_enabled_mask & bit) == 0U && !b->axis[axis].running)
		return;
#ifdef WG_FOC_USE_AT32F435_HAL
	if ((GPIOC->odt & ((axis == BSP_WG_R5_AXIS_A) ? R5_BIT(BSP_WG_R5_A_EN_PIN)
						      : R5_BIT(BSP_WG_R5_B_EN_PIN))) == 0UL)
		return;
#endif
	b->nfault_latched_mask |= bit;
	bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
}

/**
 * bsp_wg_r5_on_can2_error_irq() - 遵循 AT32F435 ES0003 处理 CAN2 总线错误中断并永久锁死停机
 * @b: R5 整板上下文指针
 */
void bsp_wg_r5_on_can2_error_irq(bsp_wg_r5_board_t *b)
{
	if (b == NULL)
		return;
	b->can_locked = true;
#ifdef WG_FOC_USE_AT32F435_HAL
	NVIC_DisableIRQ(CAN2_SE_IRQn);
	can_reset(CAN2);
	r5_gpio_cfg(GPIOB, BSP_WG_R5_CAN_RX_PIN, 0U, 0U);
#endif
	bsp_wg_r5_trip(b, BSP_WG_R5_ERR_CAN_LOCKED);
}
