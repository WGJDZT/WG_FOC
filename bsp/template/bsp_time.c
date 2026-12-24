/*
 * bsp_time.c - 微秒时间戳与中断临界区锁板级驱动移植模板
 */

#include "bsp_board_cfg.h"

/**
 * bsp_time_get_us() - 获取单调递增的微秒级系统时间戳
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 *
 * Return: 当前时间戳（单位：us，32 位无符号溢出回绕）
 */
static uint32_t bsp_time_get_us(void *ctx)
{
	(void)ctx;
	/* TODO: 返回 DWT->CYCCNT / (SystemCoreClock / 1000000U) 或硬件微秒定时器计数 */
	return 0U;
}

/**
 * bsp_time_delay_us() - 基于时间戳轮询的微秒级忙等待延时
 * @ctx: 板级驱动上下文指针（透传至 bsp_time_get_us）
 * @us: 目标延时时长（单位：us）
 */
static void bsp_time_delay_us(void *ctx, uint32_t us)
{
	uint32_t start = bsp_time_get_us(ctx);

	while ((uint32_t)(bsp_time_get_us(ctx) - start) < us)
		;
}

/**
 * bsp_time_enter_critical() - 进入中断临界区并关闭全局可屏蔽中断
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 *
 * Return: 进入临界区前的中断屏蔽状态字（如 PRIMASK），供退出时恢复
 */
static uint32_t bsp_time_enter_critical(void *ctx)
{
	(void)ctx;
	/* TODO: Cortex-M 上保存 __get_PRIMASK() 并调用 __disable_irq() */
	return 0U;
}

/**
 * bsp_time_exit_critical() - 退出中断临界区并恢复先前的中断屏蔽状态
 * @ctx: 板级驱动上下文指针（模板未使用，可为 NULL）
 * @primask: 由 bsp_time_enter_critical() 返回的中断状态字
 */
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

/**
 * bsp_time_get_hal() - 导出板级时间与临界区模板 HAL 接口句柄
 *
 * Return: 已绑定操作表的 foc_hal_time_t 句柄
 */
foc_hal_time_t bsp_time_get_hal(void)
{
	foc_hal_time_t hal = {.ctx = NULL, .ops = &k_bsp_time_ops};

	return hal;
}
