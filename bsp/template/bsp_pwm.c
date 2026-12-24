/*
 * bsp_pwm.c - 三相互补 PWM 板级驱动移植模板（实现 foc_hal_pwm.h）
 *             移植时请将 TODO 处替换为目标 MCU 高级定时器（如 STM32 TIM1）操作
 */

#include "bsp_board_cfg.h"

static foc_err_t bsp_pwm_init(void *ctx)
{
	(void)ctx;
	/* TODO: 初始化中心对齐三相互补 PWM 定时器、死区时间与硬件刹车输入 */
	return FOC_OK;
}

static void bsp_pwm_enable_output(void *ctx, bool enable)
{
	(void)ctx;
	(void)enable;
	/* TODO: 控制定时器主输出使能 (MOE) 或预驱芯片使能引脚 */
}

static void bsp_pwm_set_duty(void *ctx, const foc_pwm_duty_t *duty)
{
	(void)ctx;
	if (duty == NULL)
		return;
	/*
	 * TODO: 将归一化占空比 duty->ta/tb/tc [0, 1] 写入定时器比较寄存器：
	 * uint32_t arr = TIM1->ARR;
	 * TIM1->CCR1 = (uint32_t)(FOC_TO_FLOAT(duty->ta) * (float)arr);
	 * TIM1->CCR2 = (uint32_t)(FOC_TO_FLOAT(duty->tb) * (float)arr);
	 * TIM1->CCR3 = (uint32_t)(FOC_TO_FLOAT(duty->tc) * (float)arr);
	 */
}

static void bsp_pwm_set_brake(void *ctx)
{
	(void)ctx;
	/* TODO: 下桥臂全导通实现三相能耗制动 */
}

static float bsp_pwm_get_freq(const void *ctx)
{
	(void)ctx;
	return BSP_PWM_FREQ_HZ;
}

static const foc_hal_pwm_ops_t k_bsp_pwm_ops = {.init = bsp_pwm_init,
						.enable_output = bsp_pwm_enable_output,
						.set_duty = bsp_pwm_set_duty,
						.set_brake = bsp_pwm_set_brake,
						.get_pwm_freq = bsp_pwm_get_freq};

foc_hal_pwm_t bsp_pwm_get_hal(void)
{
	foc_hal_pwm_t hal = {.ctx = NULL, .ops = &k_bsp_pwm_ops};

	return hal;
}
