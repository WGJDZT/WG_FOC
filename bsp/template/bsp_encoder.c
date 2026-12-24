/*
 * bsp_encoder.c - 磁编码器 / 正交编码器、开关霍尔与线性霍尔板级驱动移植模板
 */

#include "bsp_board_cfg.h"

/**
 * bsp_enc_init() - 初始化位置传感器（编码器或霍尔）外设
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t bsp_enc_init(void *ctx)
{
	(void)ctx;
	/* TODO: 初始化 SPI 磁编 (AS5047P/MT6701)、I2C 磁编、定时器正交接口或线性霍尔 ADC */
	return FOC_OK;
}

/**
 * bsp_enc_read_raw_count() - 读取编码器原始单圈角度计数值
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 * @raw_count: 输出原始角度计数值指针（范围 0 ~ CPR-1，可为 NULL）
 * @valid: 输出数据校验有效标志指针（可为 NULL）
 *
 * Return: FOC_OK 表示读取成功
 */
static foc_err_t bsp_enc_read_raw_count(void *ctx, uint32_t *raw_count, bool *valid)
{
	(void)ctx;
	/* TODO: 从编码器外设读取原始角度计数，并校验奇偶位/CRC */
	if (raw_count != NULL)
		*raw_count = 0U;
	if (valid != NULL)
		*valid = true;
	return FOC_OK;
}

/**
 * bsp_enc_get_cpr() - 获取编码器每圈计数分辨率（CPR）
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 *
 * Return: 每圈计数脉冲数（单位：counts/rev）
 */
static uint32_t bsp_enc_get_cpr(const void *ctx)
{
	(void)ctx;
	return BSP_ENCODER_CPR;
}

/**
 * bsp_enc_read_hall_state() - 读取三相开关霍尔传感器电平状态
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 *
 * Return: 打包于 bit[2:0] 的霍尔状态码（合法范围 1~6）
 */
static uint8_t bsp_enc_read_hall_state(void *ctx)
{
	(void)ctx;
	/* TODO: 读取 H1/H2/H3 GPIO 电平并打包至 bit[2:0] */
	return 5U;
}

/**
 * bsp_enc_read_linear_hall() - 读取线性霍尔传感器多路 ADC 原始采样值
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 * @ha: 输出 A 路线性霍尔 ADC 原始值指针（12 位范围 0~4095，可为 NULL）
 * @hb: 输出 B 路线性霍尔 ADC 原始值指针（12 位范围 0~4095，可为 NULL）
 * @hc: 输出 C 路线性霍尔 ADC 原始值指针（12 位范围 0~4095，可为 NULL）
 *
 * Return: FOC_OK 表示读取成功
 */
static foc_err_t bsp_enc_read_linear_hall(void *ctx, uint16_t *ha, uint16_t *hb, uint16_t *hc)
{
	(void)ctx;
	/* TODO: 读取三路（或两路）线性霍尔 ADC 通道原始计数值 */
	if (ha != NULL)
		*ha = 2048U;
	if (hb != NULL)
		*hb = 2048U;
	if (hc != NULL)
		*hc = 2048U;
	return FOC_OK;
}

static const foc_hal_encoder_ops_t k_bsp_enc_ops = {.init = bsp_enc_init,
						    .read_raw_count = bsp_enc_read_raw_count,
						    .get_cpr = bsp_enc_get_cpr,
						    .read_hall_state = bsp_enc_read_hall_state,
						    .read_hall_period_us = NULL,
						    .read_linear_hall = bsp_enc_read_linear_hall};

/**
 * bsp_encoder_get_hal() - 导出板级位置传感器模板 HAL 接口句柄
 *
 * Return: 已绑定操作表的 foc_hal_encoder_t 句柄
 */
foc_hal_encoder_t bsp_encoder_get_hal(void)
{
	foc_hal_encoder_t hal = {.ctx = NULL, .ops = &k_bsp_enc_ops};

	return hal;
}
