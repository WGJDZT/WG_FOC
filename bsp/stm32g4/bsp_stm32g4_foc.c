/*
 * bsp_stm32g4_foc.c - STM32G4 (G431/G474) 参考 BSP 适配实现
 *
 * 使用方式：
 *  1. 使用 STM32CubeMX 生成 TIM1(PWM)、ADC1/2(注入组)、SPI1(磁编) 与 TIM6(1kHz) 初始化代码；
 *  2. 将本文件加入工程并取消对应 CubeMX 宏 `WG_FOC_USE_STM32G4_HAL` 注释，即可对接真实外设；
 *  3. 在 ADC1_2_IRQHandler 中调用 foc_app_fast_isr(&g_app)，在 TIM6_DAC_IRQHandler 中调用
 *     foc_app_medium_isr(&g_app)，在 main() 循环中调用 foc_app_slow_loop(&g_app)。
 */

#include "bsp_stm32g4_cfg.h"
#include <stddef.h>

#ifdef WG_FOC_USE_STM32G4_HAL
#include "main.h"
extern TIM_HandleTypeDef htim1;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern SPI_HandleTypeDef hspi1;
#endif

/* ADC 原始偏移（由 foc_app 零偏自校准自动回填）与换算系数 */
static float s_adc_off[3] = {2048.0f, 2048.0f, 2048.0f};
static volatile uint32_t s_hall_period_us = 0U;

/* 每 LSB 对应物理相电流 (A/count) 与母线电压 (V/count) */
#define STM32G4_I_SCALE_A_PER_LSB \
	(STM32G4_ADC_VREF_V / (STM32G4_ADC_FULL_SCALE * STM32G4_SHUNT_OHM * STM32G4_OPAMP_GAIN))
#define STM32G4_VBUS_SCALE_V_PER_LSB \
	((STM32G4_ADC_VREF_V / STM32G4_ADC_FULL_SCALE) * STM32G4_VBUS_DIV_RATIO)

/* ==================== 1. TIM1 三相中心对齐 PWM ==================== */

static foc_err_t g4_pwm_init(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	/* 启动三相主/互补通道及用于触发 ADC 注入采样的 CH4 */
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
	HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_4);
	__HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
#endif
	return FOC_OK;
}

static void g4_pwm_enable(void *ctx, bool enable)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	if (enable)
		__HAL_TIM_MOE_ENABLE(&htim1);
	else
		__HAL_TIM_MOE_DISABLE_UNCONDITIONALLY(&htim1);
#else
	(void)enable;
#endif
}

static inline uint32_t duty_to_ccr(foc_real_t duty, uint32_t arr)
{
	if (duty <= FOC_ZERO)
		return 0U;
	if (duty >= FOC_ONE)
		return arr;
#if FOC_USE_FLOAT
	return (uint32_t)(duty * (float)arr + 0.5f);
#else
	/* ARR 常大于 IQ20 上限 2048，使用 64 位整数移位换算避免溢出且零浮点 */
	return (uint32_t)(((int64_t)duty * (int64_t)arr) >> FOC_FIXED_Q);
#endif
}

static void g4_pwm_set_duty(void *ctx, const foc_pwm_duty_t *duty)
{
	uint32_t ccr_a, ccr_b, ccr_c;

	(void)ctx;
	if (duty == NULL)
		return;

	ccr_a = duty_to_ccr(duty->ta, STM32G4_PWM_ARR);
	ccr_b = duty_to_ccr(duty->tb, STM32G4_PWM_ARR);
	ccr_c = duty_to_ccr(duty->tc, STM32G4_PWM_ARR);
#ifdef WG_FOC_USE_STM32G4_HAL
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_a);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_b);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, ccr_c);
#else
	(void)ccr_a;
	(void)ccr_b;
	(void)ccr_c;
#endif
}

static void g4_pwm_set_brake(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0U);
	__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 0U);
	__HAL_TIM_MOE_ENABLE(&htim1);
#endif
}

static float g4_pwm_get_freq(const void *ctx)
{
	(void)ctx;
	return STM32G4_PWM_FREQ_HZ;
}

static const foc_hal_pwm_ops_t k_g4_pwm_ops = {
    .init = g4_pwm_init,
    .enable_output = g4_pwm_enable,
    .set_duty = g4_pwm_set_duty,
    .set_brake = g4_pwm_set_brake,
    .get_pwm_freq = g4_pwm_get_freq,
};

/* ==================== 2. ADC 注入采样与三电阻扇区重构 ==================== */

static foc_err_t g4_adc_init(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
	HAL_ADCEx_InjectedStart_IT(&hadc1);
	HAL_ADCEx_InjectedStart(&hadc2);
#endif
	return FOC_OK;
}

static foc_err_t g4_adc_read_raw(void *ctx, int32_t *raw_a, int32_t *raw_b, int32_t *raw_c)
{
	(void)ctx;
	if (raw_a == NULL || raw_b == NULL || raw_c == NULL)
		return FOC_ERR_INVALID_ARG;
#ifdef WG_FOC_USE_STM32G4_HAL
	*raw_a = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
	*raw_b = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_1);
	*raw_c = (int32_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
#else
	*raw_a = 2048;
	*raw_b = 2048;
	*raw_c = 2048;
#endif
	return FOC_OK;
}

static foc_err_t g4_adc_get_currents(void *ctx, uint8_t svm_sector, foc_abc_t *i_abc)
{
	int32_t raw_a = 2048, raw_b = 2048, raw_c = 2048;
	foc_real_t ia, ib, ic;

	if (i_abc == NULL)
		return FOC_ERR_INVALID_ARG;
	(void)g4_adc_read_raw(ctx, &raw_a, &raw_b, &raw_c);

	/* 按三电阻下桥臂重构策略：剔除当前扇区占空比最大（下桥导通窗最窄）的一相，由另两相推导 */
	ia = FOC_FROM_FLOAT(((float)raw_a - s_adc_off[0]) * STM32G4_I_SCALE_A_PER_LSB);
	ib = FOC_FROM_FLOAT(((float)raw_b - s_adc_off[1]) * STM32G4_I_SCALE_A_PER_LSB);
	ic = FOC_FROM_FLOAT(((float)raw_c - s_adc_off[2]) * STM32G4_I_SCALE_A_PER_LSB);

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

static foc_real_t g4_adc_get_vbus(void *ctx)
{
	uint16_t raw_vbus = 2482U; /* 约 24.0 V 占位 */

	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	raw_vbus = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
#endif
	return FOC_FROM_FLOAT((float)raw_vbus * STM32G4_VBUS_SCALE_V_PER_LSB);
}

static void g4_adc_set_offsets(void *ctx, float off_a, float off_b, float off_c)
{
	(void)ctx;
	s_adc_off[0] = off_a;
	s_adc_off[1] = off_b;
	s_adc_off[2] = off_c;
}

static const foc_hal_adc_ops_t k_g4_adc_ops = {
    .init = g4_adc_init,
    .read_currents_raw = g4_adc_read_raw,
    .set_current_offsets = g4_adc_set_offsets,
    .get_phase_currents = g4_adc_get_currents,
    .get_vbus = g4_adc_get_vbus,
    .get_temp_mos = NULL,
    .get_temp_motor = NULL,
};

/* ==================== 3. SPI 磁编码器与开关霍尔硬件捕获 ==================== */

static foc_err_t g4_enc_init(void *ctx)
{
	(void)ctx;
	return FOC_OK;
}

static foc_err_t g4_enc_read_raw(void *ctx, uint32_t *raw_count, bool *valid)
{
	(void)ctx;
	if (raw_count == NULL || valid == NULL)
		return FOC_ERR_INVALID_ARG;
#ifdef WG_FOC_USE_STM32G4_HAL
	{
		uint16_t tx = 0xFFFFU;
		uint16_t rx = 0U;

		HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_RESET);
		HAL_SPI_TransmitReceive(&hspi1, (uint8_t *)&tx, (uint8_t *)&rx, 1U, 1U);
		HAL_GPIO_WritePin(ENC_CS_GPIO_Port, ENC_CS_Pin, GPIO_PIN_SET);
		*raw_count = (uint32_t)(rx & 0x3FFFU);
		*valid = ((rx & 0x4000U) == 0U); /* AS5047P bit14=EF 错误位 */
	}
#else
	*raw_count = 0U;
	*valid = true;
#endif
	return FOC_OK;
}

static uint32_t g4_enc_get_cpr(const void *ctx)
{
	(void)ctx;
	return STM32G4_ENCODER_CPR;
}

static uint8_t g4_enc_read_hall_state(void *ctx)
{
	(void)ctx;
	return 5U;
}

static uint32_t g4_enc_read_hall_period_us(void *ctx)
{
	uint32_t p = s_hall_period_us;

	(void)ctx;
	s_hall_period_us = 0U;
	return p;
}

void bsp_stm32g4_on_hall_capture_us(uint32_t period_us)
{
	s_hall_period_us = period_us;
}

static const foc_hal_encoder_ops_t k_g4_enc_ops = {
    .init = g4_enc_init,
    .read_raw_count = g4_enc_read_raw,
    .get_cpr = g4_enc_get_cpr,
    .read_hall_state = g4_enc_read_hall_state,
    .read_hall_period_us = g4_enc_read_hall_period_us,
    .read_linear_hall = NULL,
};

/* ==================== 4. DWT 微秒时间与 PRIMASK 临界区 ==================== */

static uint32_t g4_get_us(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	return DWT->CYCCNT / (STM32G4_SYSCLK_HZ / 1000000UL);
#else
	return 0U;
#endif
}

static uint32_t g4_enter_critical(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	uint32_t primask = __get_PRIMASK();

	__disable_irq();
	return primask;
#else
	return 0U;
#endif
}

static void g4_exit_critical(void *ctx, uint32_t key)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	__set_PRIMASK(key);
#else
	(void)key;
#endif
}

static const foc_hal_time_ops_t k_g4_time_ops = {
    .get_us = g4_get_us,
    .delay_us = NULL,
    .enter_critical = g4_enter_critical,
    .exit_critical = g4_exit_critical,
};

/* ==================== 5. 句柄导出 ==================== */

foc_hal_pwm_t bsp_stm32g4_pwm_hal(void)
{
	foc_hal_pwm_t hal = {.ctx = NULL, .ops = &k_g4_pwm_ops};

	return hal;
}

foc_hal_adc_t bsp_stm32g4_adc_hal(void)
{
	foc_hal_adc_t hal = {.ctx = NULL, .ops = &k_g4_adc_ops};

	return hal;
}

foc_hal_encoder_t bsp_stm32g4_encoder_hal(void)
{
	foc_hal_encoder_t hal = {.ctx = NULL, .ops = &k_g4_enc_ops};

	return hal;
}

foc_hal_time_t bsp_stm32g4_time_hal(void)
{
	foc_hal_time_t hal = {.ctx = NULL, .ops = &k_g4_time_ops};

	return hal;
}
