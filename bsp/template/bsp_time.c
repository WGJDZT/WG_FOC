/*
 * bsp_time.c - 微秒时间戳与中断临界区锁板级驱动移植模板
 */

#include "bsp_board_cfg.h"

static uint32_t bsp_time_get_us(void *ctx)
{
	(void)ctx;
	/* TODO: 返回 DWT->CYCCNT / (SystemCoreClock / 1000000U) 或硬件微秒定时器计数 */
	return 0U;
}

static void bsp_time_delay_us(void *ctx, uint32_t us)
{
	uint32_t start = bsp_time_get_us(ctx);

	while ((uint32_t)(bsp_time_get_us(ctx) - start) < us)
		;
}

static uint32_t bsp_time_enter_critical(void *ctx)
{
	(void)ctx;
	/* TODO: Cortex-M 上保存 __get_PRIMASK() 并调用 __disable_irq() */
	return 0U;
}

static void bsp_time_exit_critical(void *ctx, uint32_t primask)
{
	(void)ctx;
	(void)primask;
	/* TODO: Cortex-M 上调用 __set_PRIMASK(primask) 恢复中断状态 */
}

static const foc_hal_time_ops_t k_bsp_time_ops = {.get_us = bsp_time_get_us,
						  .delay_us = bsp_time_delay_us,
						  .enter_critical = bsp_time_enter_critical,
						  .exit_critical = bsp_time_exit_critical};

foc_hal_time_t bsp_time_get_hal(void)
{
	foc_hal_time_t hal = {.ctx = NULL, .ops = &k_bsp_time_ops};

	return hal;
}
