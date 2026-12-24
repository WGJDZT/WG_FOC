/*
 * bsp_adc.c - 相电流、母线电压与温度 ADC 板级驱动移植模板（含三电阻电流重构）
 */

#include "bsp_board_cfg.h"

#if FOC_USE_FLOAT
static float s_off_a = 2048.0f;
static float s_off_b = 2048.0f;
static float s_off_c = 2048.0f;
#else
/* 定点模式以 Q4 (1/16 LSB) 存原始偏移，快环电流重构零浮点指令且兼容 12/16 位 ADC */
static int32_t s_off_a_q4 = 2048 << 4;
static int32_t s_off_b_q4 = 2048 << 4;
static int32_t s_off_c_q4 = 2048 << 4;
#endif

static foc_err_t bsp_adc_init(void *ctx)
{
	(void)ctx;
	/* TODO: 配置由 PWM 定时器谷底 TRGO 触发的 ADC 注入采样通道 */
	return FOC_OK;
}

static foc_err_t bsp_adc_read_currents_raw(void *ctx, int32_t *raw_a, int32_t *raw_b,
					   int32_t *raw_c)
{
	(void)ctx;
	/* TODO: 读取 ADC1/ADC2/ADC3 注入通道原始计数值 */
	if (raw_a != NULL)
		*raw_a = 2048;
	if (raw_b != NULL)
		*raw_b = 2048;
	if (raw_c != NULL)
		*raw_c = 2048;
	return FOC_OK;
}

static void bsp_adc_set_offsets(void *ctx, float off_a, float off_b, float off_c)
{
	(void)ctx;
#if FOC_USE_FLOAT
	s_off_a = off_a;
	s_off_b = off_b;
	s_off_c = off_c;
#else
	s_off_a_q4 = (int32_t)(off_a * 16.0f + 0.5f);
	s_off_b_q4 = (int32_t)(off_b * 16.0f + 0.5f);
	s_off_c_q4 = (int32_t)(off_c * 16.0f + 0.5f);
#endif
}

static foc_err_t bsp_adc_get_phase_currents(void *ctx, uint8_t svm_sector, foc_abc_t *i_abc)
{
	const foc_real_t k_cur_scale = FOC_R((BSP_ADC_VREF_V / BSP_ADC_RESOLUTION) /
					     (BSP_SHUNT_RESISTANCE_OHM * BSP_CURRENT_AMP_GAIN));
	int32_t ra = 0, rb = 0, rc = 0;
	foc_err_t err;
	foc_real_t ia, ib, ic;

	if (i_abc == NULL)
		return FOC_ERR_INVALID_ARG;

	err = bsp_adc_read_currents_raw(ctx, &ra, &rb, &rc);
	if (err != FOC_OK)
		return err;

#if FOC_USE_FLOAT
	ia = ((float)ra - s_off_a) * k_cur_scale;
	ib = ((float)rb - s_off_b) * k_cur_scale;
	ic = ((float)rc - s_off_c) * k_cur_scale;
#else
	ia = (foc_real_t)(((int64_t)((ra << 4) - s_off_a_q4) * (int64_t)k_cur_scale) >> 4);
	ib = (foc_real_t)(((int64_t)((rb << 4) - s_off_b_q4) * (int64_t)k_cur_scale) >> 4);
	ic = (foc_real_t)(((int64_t)((rc << 4) - s_off_c_q4) * (int64_t)k_cur_scale) >> 4);
#endif

	/* 三电阻电流重构：按当前扇区剔除占空比最大（下桥臂导通窗口最短）的一相 */
	switch (svm_sector) {
	case 1U:
	case 6U:
		ia = -(ib + ic);
		break;
	case 2U:
	case 3U:
		ib = -(ia + ic);
		break;
	case 4U:
	case 5U:
		ic = -(ia + ib);
		break;
	default:
		break;
	}

	i_abc->a = ia;
	i_abc->b = ib;
	i_abc->c = ic;
	return FOC_OK;
}

static foc_real_t bsp_adc_get_vbus(void *ctx)
{
	(void)ctx;
	/* TODO: 读取母线电压 ADC 通道并乘以 (VREF / RES) * BSP_VBUS_DIVIDER_RATIO */
	return FOC_R(24.0);
}

static foc_real_t bsp_adc_get_temp_mos(void *ctx)
{
	(void)ctx;
	/* TODO: 将功率管 NTC ADC 读数通过查表或 Steinhart-Hart 换算为摄氏度 */
	return FOC_R(30.0);
}

static foc_real_t bsp_adc_get_temp_motor(void *ctx)
{
	(void)ctx;
	return FOC_R(30.0);
}

static const foc_hal_adc_ops_t k_bsp_adc_ops = {.init = bsp_adc_init,
						.read_currents_raw = bsp_adc_read_currents_raw,
						.set_current_offsets = bsp_adc_set_offsets,
						.get_phase_currents = bsp_adc_get_phase_currents,
						.get_vbus = bsp_adc_get_vbus,
						.get_temp_mos = bsp_adc_get_temp_mos,
						.get_temp_motor = bsp_adc_get_temp_motor};

foc_hal_adc_t bsp_adc_get_hal(void)
{
	foc_hal_adc_t hal = {.ctx = NULL, .ops = &k_bsp_adc_ops};

	return hal;
}
