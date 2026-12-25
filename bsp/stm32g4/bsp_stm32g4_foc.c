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

/**
 * g4_pwm_init() - 启动 STM32G4 TIM1 三相主/互补 PWM 通道及 CH4 触发通道
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: FOC_OK 表示初始化成功
 */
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

/**
 * g4_pwm_enable() - 控制 STM32G4 TIM1 主输出使能（MOE）开关
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @enable: true 表示使能主输出，false 表示无条件关断主输出
 */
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

/**
 * duty_to_ccr() - 将归一化占空比换算为定时器比较寄存器（CCR）计数值
 * @duty: 归一化占空比（范围 [0, 1]，超界时自动钳位）
 * @arr: 定时器自动重装载寄存器值（单位：timer ticks）
 *
 * Return: 钳位在 [0, arr] 范围内的比较寄存器计数值
 */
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

/**
 * g4_pwm_set_duty() - 将三相归一化占空比写入 TIM1 三路比较寄存器
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @duty: 三相归一化占空比结构体指针（ta/tb/tc 范围 [0, 1]，为空时忽略）
 */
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

/**
 * g4_pwm_set_brake() - 将 TIM1 三相比较值置零并使能 MOE 以执行下桥臂能耗制动
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 */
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

/**
 * g4_pwm_get_freq() - 获取 STM32G4 TIM1 PWM 载波开关频率
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: PWM 开关频率（单位：Hz）
 */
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

/**
 * g4_adc_init() - 校准并启动 STM32G4 ADC1/ADC2 单端注入采样及中断
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: FOC_OK 表示初始化成功
 */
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

/**
 * g4_adc_read_raw() - 读取 ADC1/ADC2 注入组三相电流原始计数值
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @raw_a: 输出 A 相原始 ADC 计数值指针（12 位范围 0~4095，不可为空）
 * @raw_b: 输出 B 相原始 ADC 计数值指针（12 位范围 0~4095，不可为空）
 * @raw_c: 输出 C 相原始 ADC 计数值指针（12 位范围 0~4095，不可为空）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示任一输出指针为空
 */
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

/**
 * g4_adc_get_currents() - 采样并按 SVPWM 扇区重构三相下桥臂物理电流
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @svm_sector: 当前 SVPWM 扇区编号（范围 1~6；其它值不做扇区重构）
 * @i_abc: 输出三相物理电流结构体指针（单位：A）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示 i_abc 为空
 */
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

/**
 * g4_adc_get_vbus() - 读取 ADC2 注入通道母线电压并换算为物理电压值
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 直流母线电压（单位：V）
 */
static foc_real_t g4_adc_get_vbus(void *ctx)
{
	uint16_t raw_vbus = 2482U; /* 约 24.0 V 占位 */

	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	raw_vbus = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc2, ADC_INJECTED_RANK_2);
#endif
	return FOC_FROM_FLOAT((float)raw_vbus * STM32G4_VBUS_SCALE_V_PER_LSB);
}

/**
 * g4_adc_set_offsets() - 更新三相电流采样 ADC 静态零偏值
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @off_a: A 相电流 ADC 零偏值（单位：LSB）
 * @off_b: B 相电流 ADC 零偏值（单位：LSB）
 * @off_c: C 相电流 ADC 零偏值（单位：LSB）
 */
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

/**
 * g4_enc_init() - 初始化 STM32G4 磁编码器与霍尔接口
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: FOC_OK 表示初始化成功
 */
static foc_err_t g4_enc_init(void *ctx)
{
	(void)ctx;
	return FOC_OK;
}

/**
 * g4_enc_read_raw() - 通过 SPI1 读取 AS5047P 14 位原始角度计数与错误标志
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @raw_count: 输出 14 位原始角度计数值指针（范围 0~16383，不可为空）
 * @valid: 输出数据有效标志指针（true 表示 EF 错误位为 0，不可为空）
 *
 * Return: FOC_OK 表示读取成功，FOC_ERR_INVALID_ARG 表示任一输出指针为空
 */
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

/**
 * g4_enc_get_cpr() - 获取 STM32G4 平台配置的编码器每圈计数分辨率（CPR）
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 每圈计数脉冲数（单位：counts/rev）
 */
static uint32_t g4_enc_get_cpr(const void *ctx)
{
	(void)ctx;
	return STM32G4_ENCODER_CPR;
}

/**
 * g4_enc_read_hall_state() - 读取三相开关霍尔状态码占位实现
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 打包于 bit[2:0] 的霍尔状态码（合法范围 1~6）
 */
static uint8_t g4_enc_read_hall_state(void *ctx)
{
	(void)ctx;
	return 5U;
}

/**
 * g4_enc_read_hall_period_us() - 读取并清零最近一次霍尔换相捕获周期
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 最近一次捕获的霍尔换相时间间隔（单位：us，无新捕获时返回 0）
 */
static uint32_t g4_enc_read_hall_period_us(void *ctx)
{
	uint32_t p = s_hall_period_us;

	(void)ctx;
	s_hall_period_us = 0U;
	return p;
}

/**
 * bsp_stm32g4_on_hall_capture_us() - 在霍尔定时器输入捕获中断中写入最新换相周期
 * @period_us: 本次捕获到的两次霍尔边沿时间间隔（单位：us）
 */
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

/**
 * g4_dwt_enable() - 自动开启 Cortex-M4 CoreDebug 与 DWT->CYCCNT 周期计数器
 *
 * 幂等操作：若 CubeMX 或启动代码尚未使能 TRCENA / CYCCNTENA，自动开启周期计数，
 * 避免 DWT->CYCCNT 停在 0 导致微秒时间戳与 ISR 耗时监控失效。
 */
static void g4_dwt_enable(void)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
		DWT->CYCCNT = 0U;
		DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
	}
#endif
}

/**
 * g4_get_us() - 基于 Cortex-M4 DWT 周期计数器获取微秒级时间戳
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 当前系统时间戳（单位：us）
 */
static uint32_t g4_get_us(void *ctx)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	return DWT->CYCCNT / (STM32G4_SYSCLK_HZ / 1000000UL);
#else
	return 0U;
#endif
}

/**
 * g4_delay_us() - 基于 DWT->CYCCNT 周期差值执行无回绕隐患的微秒级阻塞延时
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @us: 目标延时微秒数（单位：us）
 */
static void g4_delay_us(void *ctx, uint32_t us)
{
	(void)ctx;
#ifdef WG_FOC_USE_STM32G4_HAL
	uint32_t start = DWT->CYCCNT;
	uint32_t ticks = us * (STM32G4_SYSCLK_HZ / 1000000UL);

	while ((uint32_t)(DWT->CYCCNT - start) < ticks)
		;
#else
	(void)us;
#endif
}

/**
 * g4_enter_critical() - 保存 PRIMASK 并关闭全局中断以进入临界区
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 *
 * Return: 进入临界区前的 PRIMASK 寄存器值
 */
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

/**
 * g4_exit_critical() - 恢复 PRIMASK 寄存器以退出中断临界区
 * @ctx: 板级驱动上下文指针（未使用，可为 NULL）
 * @key: 由 g4_enter_critical() 保存的 PRIMASK 寄存器值
 */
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
    .delay_us = g4_delay_us,
    .enter_critical = g4_enter_critical,
    .exit_critical = g4_exit_critical,
};

/* ==================== 5. 句柄导出 ==================== */

/**
 * bsp_stm32g4_pwm_hal() - 导出 STM32G4 TIM1 PWM HAL 接口句柄
 *
 * Return: 已绑定 STM32G4 PWM 操作表的 foc_hal_pwm_t 句柄
 */
foc_hal_pwm_t bsp_stm32g4_pwm_hal(void)
{
	foc_hal_pwm_t hal = {.ctx = NULL, .ops = &k_g4_pwm_ops};

	return hal;
}

/**
 * bsp_stm32g4_adc_hal() - 导出 STM32G4 ADC 注入采样 HAL 接口句柄
 *
 * Return: 已绑定 STM32G4 ADC 操作表的 foc_hal_adc_t 句柄
 */
foc_hal_adc_t bsp_stm32g4_adc_hal(void)
{
	foc_hal_adc_t hal = {.ctx = NULL, .ops = &k_g4_adc_ops};

	return hal;
}

/**
 * bsp_stm32g4_encoder_hal() - 导出 STM32G4 磁编码器/霍尔 HAL 接口句柄
 *
 * Return: 已绑定 STM32G4 位置传感器操作表的 foc_hal_encoder_t 句柄
 */
foc_hal_encoder_t bsp_stm32g4_encoder_hal(void)
{
	foc_hal_encoder_t hal = {.ctx = NULL, .ops = &k_g4_enc_ops};

	return hal;
}

/**
 * bsp_stm32g4_time_hal() - 自动使能 DWT 周期计数并导出 STM32G4 时间与临界区 HAL 接口句柄
 *
 * Return: 已绑定 STM32G4 时间操作表的 foc_hal_time_t 句柄
 */
foc_hal_time_t bsp_stm32g4_time_hal(void)
{
	foc_hal_time_t hal = {.ctx = NULL, .ops = &k_g4_time_ops};

	g4_dwt_enable();
	return hal;
}
