/*
 * bsp_encoder.c - 磁编码器 / 正交编码器、开关霍尔与线性霍尔板级驱动移植模板
 */

#include "bsp_board_cfg.h"

static foc_err_t bsp_enc_init(void *ctx)
{
	(void)ctx;
	/* TODO: 初始化 SPI 磁编 (AS5047P/MT6701)、I2C 磁编、定时器正交接口或线性霍尔 ADC */
	return FOC_OK;
}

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

static uint32_t bsp_enc_get_cpr(const void *ctx)
{
	(void)ctx;
	return BSP_ENCODER_CPR;
}

static uint8_t bsp_enc_read_hall_state(void *ctx)
{
	(void)ctx;
	/* TODO: 读取 H1/H2/H3 GPIO 电平并打包至 bit[2:0] */
	return 5U;
}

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

foc_hal_encoder_t bsp_encoder_get_hal(void)
{
	foc_hal_encoder_t hal = {.ctx = NULL, .ops = &k_bsp_enc_ops};

	return hal;
}
