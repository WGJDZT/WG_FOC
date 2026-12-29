/*
 * wg_dual_r5_main_example.c - WG Dual FOC R5 (AT32F435RGT7) 开箱即用可烧录工程主入口与全部中断示例
 *
 * 完整闭环衔接硬件到软件：
 *  1. 启动顺序（严格遵循硬件防误触发与 ES0003 规范）：
 *     SCB->VTOR = BSP_WG_R5_APP_BASE -> bsp_wg_r5_hw_platform_init() (288/144MHz + 先拉低
 * EN/ARM/PWM
 *     + TMR1/TMR4 中心对齐相位锁定 + ADC123 三路抢占同步 + DWT) -> wg_dual_r5_app_init() ->
 *     (可选) wg_dual_r5_app_apply_slopes() -> 开启 NVIC 中断优先级与 1 kHz SysTick -> 主循环慢环。
 *  2. 7 路真实 AT32F435 中断向量挂接（在 -DWG_FOC_USE_AT32F435_HAL 下编译）：
 *     - ADC1_2_3_IRQHandler   (Prio 0): 20 kHz 读取 ADC123 抢占双轴帧并执行双轴快环电流环；
 *     - CAN2_SE_IRQHandler    (Prio 1): ES0003 立即拉低双轴 EN 并永久锁死 CAN2；
 *     - EXINT9_5_IRQHandler   (Prio 1): PC7 轴 B nFAULT 下降沿、PC5 CDCTL01A IRQ 与 PB9 轴 A ABZ
 * Z；
 *     - EXINT15_10_IRQHandler (Prio 1): PC14 轴 A nFAULT 下降沿与 PC11 轴 B ABZ Z 相零脉冲；
 *     - SysTick_Handler       (Prio 2): 1 kHz 调度双轴中环速度/位置环与 100 Hz 监视节拍；
 *     - CAN2_RX0_IRQHandler   (Prio 3): CAN2 FIFO0 双轴 MIT 关节指令入队；
 *     - USART6_IRQHandler     (Prio 4): USB-C (CH343P) 串口协议流接收。
 *  3. 本文件同时在 PC 单元测试与 ARM Cortex-M4F (-DWG_FOC_USE_AT32F435_HAL -Werror) CI 中实编，
 *     确保烧录入口与核心框架及外设 API 永不漂移。
 */

#include "wg_dual_r5_app.h"

#include <stddef.h>

#ifdef WG_FOC_USE_AT32F435_HAL
#include "at32f435_437.h"
#endif

static wg_dual_r5_app_t g_r5_app;
static volatile bool s_housekeeping_due = false;
static volatile uint16_t s_housekeeping_div = 0U;

/**
 * wg_dual_r5_example_boot_init() - 执行 R5 板级硬件初始化与双轴应用装配
 * @custom_cfg: 可选自定义应用配置指针（为 NULL 时采用默认双轴有感 SPI + USB-C + CAN2 MIT 配置）
 *
 * Return: 初始化成功返回 FOC_OK，时钟/ADC/总线初始化失败返回错误码
 */
foc_err_t wg_dual_r5_example_boot_init(const wg_dual_r5_app_cfg_t *custom_cfg)
{
	wg_dual_r5_app_cfg_t cfg;
	uint16_t bus_raw = 1897U;
	uint16_t ntc_a_raw = 2048U;
	uint16_t ntc_b_raw = 2048U;
	uint16_t motor_a_raw = 2048U;
	uint16_t motor_b_raw = 2048U;
	foc_err_t err;

	s_housekeeping_due = false;
	s_housekeeping_div = 0U;

#ifdef WG_FOC_USE_AT32F435_HAL
	/* APP 从 0x08008000 启动时重定位中断向量表，与 at32f435rg_r5.ld 保持一致 */
	SCB->VTOR = BSP_WG_R5_APP_BASE;
#endif

	if (!bsp_wg_r5_hw_platform_init()) {
		bsp_wg_r5_set_leds(false, true);
		return FOC_ERR_FAULT;
	}

	if (custom_cfg != NULL) {
		cfg = *custom_cfg;
	} else {
		wg_dual_r5_app_default_cfg(&cfg);
		cfg.enable_can_mit = true;
	}

	err = wg_dual_r5_app_init(&g_r5_app, &cfg);
	if (err != FOC_OK)
		return err;

	/* 首次进入慢环前先采集一次母线电压与板载/绕组 NTC 监视原始码 */
	if (bsp_wg_r5_hw_read_housekeeping_raw(&bus_raw, &ntc_a_raw, &ntc_b_raw, &motor_a_raw,
					       &motor_b_raw)) {
		(void)bsp_wg_r5_housekeeping(&g_r5_app.board, bus_raw, ntc_a_raw, ntc_b_raw,
					     motor_a_raw, motor_b_raw);
	}
	return FOC_OK;
}

/**
 * wg_dual_r5_example_slow_step() - 单拍慢环调度（含 100 Hz 电压/温度监视喂数与协议/辨识推进）
 */
void wg_dual_r5_example_slow_step(void)
{
	if (s_housekeeping_due) {
		uint16_t bus_raw = 0U;
		uint16_t ntc_a_raw = 0U;
		uint16_t ntc_b_raw = 0U;
		uint16_t motor_a_raw = 0U;
		uint16_t motor_b_raw = 0U;

		s_housekeeping_due = false;
		if (bsp_wg_r5_hw_read_housekeeping_raw(&bus_raw, &ntc_a_raw, &ntc_b_raw,
						       &motor_a_raw, &motor_b_raw)) {
			(void)bsp_wg_r5_housekeeping(&g_r5_app.board, bus_raw, ntc_a_raw, ntc_b_raw,
						     motor_a_raw, motor_b_raw);
		}
	}
	wg_dual_r5_app_slow_loop(&g_r5_app);
}

/**
 * wg_dual_r5_example_app() - 获取参考工程全局双轴应用实例指针
 *
 * Return: 指向 g_r5_app 的指针
 */
wg_dual_r5_app_t *wg_dual_r5_example_app(void)
{
	return &g_r5_app;
}

#ifdef WG_FOC_USE_AT32F435_HAL

/**
 * r5_example_enable_irqs() - 配置 R5 全部实时外设中断线与分级抢占优先级
 */
static void r5_example_enable_irqs(void)
{
	exint_init_type exint_cfg;

	crm_periph_clock_enable(CRM_SCFG_PERIPH_CLOCK, TRUE);

	/* PC5 (CDCTL01A INT 下降沿)、PB9 (轴 A Z 相上升沿)、PC11 (轴 B Z 相上升沿)；
	 * PC14 (EXINT14) 与 PC7 (EXINT7) 已在 bsp_wg_r5_hw_platform_init() 中配置为初始屏蔽，
	 * 仅在 r5_hw_arm() 授权建立后动态解屏蔽。 */
	if (g_r5_app.cfg.comm.mode == BSP_WG_R5_BUS_RS485_CDCTL) {
		scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOC, SCFG_PINS_SOURCE5);
		exint_default_para_init(&exint_cfg);
		exint_cfg.line_mode = EXINT_LINE_INTERRUPT;
		exint_cfg.line_select = EXINT_LINE_5;
		exint_cfg.line_polarity = EXINT_TRIGGER_FALLING_EDGE;
		exint_cfg.line_enable = TRUE;
		exint_init(&exint_cfg);
	}
	if (g_r5_app.cfg.sensor[BSP_WG_R5_AXIS_A].mode == BSP_WG_R5_FB_ABZ) {
		scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOB, SCFG_PINS_SOURCE9);
		exint_default_para_init(&exint_cfg);
		exint_cfg.line_mode = EXINT_LINE_INTERRUPT;
		exint_cfg.line_select = EXINT_LINE_9;
		exint_cfg.line_polarity = EXINT_TRIGGER_RISING_EDGE;
		exint_cfg.line_enable = TRUE;
		exint_init(&exint_cfg);
	}
	if (g_r5_app.cfg.sensor[BSP_WG_R5_AXIS_B].mode == BSP_WG_R5_FB_ABZ) {
		scfg_exint_line_config(SCFG_PORT_SOURCE_GPIOC, SCFG_PINS_SOURCE11);
		exint_default_para_init(&exint_cfg);
		exint_cfg.line_mode = EXINT_LINE_INTERRUPT;
		exint_cfg.line_select = EXINT_LINE_11;
		exint_cfg.line_polarity = EXINT_TRIGGER_RISING_EDGE;
		exint_cfg.line_enable = TRUE;
		exint_init(&exint_cfg);
	}

	/* 1 kHz SysTick 中环时基 */
	(void)SysTick_Config(BSP_WG_R5_SYSCLK_HZ / 1000UL);

	/* 中断优先级：ADC 快环 (0) > nFAULT EXINT / CAN2 ES0003 (1) > SysTick (2) > CAN2_RX (3) >
	 * 串口 (4) */
	NVIC_SetPriority(ADC1_2_3_IRQn, 0U);
	NVIC_EnableIRQ(ADC1_2_3_IRQn);

	NVIC_SetPriority(EXINT9_5_IRQn, 1U);
	NVIC_EnableIRQ(EXINT9_5_IRQn);
	NVIC_SetPriority(EXINT15_10_IRQn, 1U);
	NVIC_EnableIRQ(EXINT15_10_IRQn);

	if (g_r5_app.cfg.comm.mode == BSP_WG_R5_BUS_USB_USART6) {
		NVIC_SetPriority(USART6_IRQn, 4U);
		NVIC_EnableIRQ(USART6_IRQn);
	} else if (g_r5_app.cfg.comm.mode == BSP_WG_R5_BUS_RS485_USART3) {
		NVIC_SetPriority(USART3_IRQn, 4U);
		NVIC_EnableIRQ(USART3_IRQn);
	}

	if (g_r5_app.cfg.enable_can_mit) {
		NVIC_SetPriority(CAN2_SE_IRQn, 1U);
		NVIC_EnableIRQ(CAN2_SE_IRQn);
		NVIC_SetPriority(CAN2_RX0_IRQn, 3U);
		NVIC_EnableIRQ(CAN2_RX0_IRQn);
	}
}

/**
 * ADC1_2_3_IRQHandler() - 20 kHz 抢占同步采样完成中断：依次调度轴 A 与轴 B 快环 FOC
 */
void ADC1_2_3_IRQHandler(void)
{
	bsp_wg_r5_frame_t fa;
	bsp_wg_r5_frame_t fb;

	if (bsp_wg_r5_hw_read_preempt_frames(&fa, &fb)) {
		(void)wg_dual_r5_app_fast_isr(&g_r5_app, BSP_WG_R5_AXIS_A, &fa);
		(void)wg_dual_r5_app_fast_isr(&g_r5_app, BSP_WG_R5_AXIS_B, &fb);
	}
}

/**
 * SysTick_Handler() - 1 kHz 中环速度/位置/监测定时中断（每 10 ms 置位一次慢环电压温度采集）
 */
void SysTick_Handler(void)
{
	wg_dual_r5_app_medium_isr(&g_r5_app);
	if (++s_housekeeping_div >= 10U) {
		s_housekeeping_div = 0U;
		s_housekeeping_due = true;
	}
}

/**
 * USART6_IRQHandler() - USB-C CH343P 串口接收中断
 */
void USART6_IRQHandler(void)
{
	while (usart_flag_get(USART6, USART_RDBF_FLAG))
		bsp_wg_r5_comm_usart6_rx_byte((uint8_t)usart_data_receive(USART6));
}

/**
 * USART3_IRQHandler() - RS-485 备选 USART3 直连接收中断
 */
void USART3_IRQHandler(void)
{
	while (usart_flag_get(USART3, USART_RDBF_FLAG))
		bsp_wg_r5_comm_usart3_rx_byte((uint8_t)usart_data_receive(USART3));
}

/**
 * EXINT9_5_IRQHandler() - PC7 (轴 B nFAULT)、PC5 (CDCTL01A IRQ) 与 PB9 (轴 A ABZ Z 相) 外部中断
 */
void EXINT9_5_IRQHandler(void)
{
	if (exint_flag_get(EXINT_LINE_7)) {
		exint_flag_clear(EXINT_LINE_7);
		wg_dual_r5_app_on_nfault_irq(&g_r5_app, BSP_WG_R5_AXIS_B);
	}
	if (exint_flag_get(EXINT_LINE_5)) {
		exint_flag_clear(EXINT_LINE_5);
		bsp_wg_r5_comm_on_cdctl_irq(&g_r5_app.router);
	}
	if (exint_flag_get(EXINT_LINE_9)) {
		exint_flag_clear(EXINT_LINE_9);
		bsp_wg_r5_abz_on_z_index(&g_r5_app.board, BSP_WG_R5_AXIS_A, (uint16_t)TMR3->cval);
	}
}

/**
 * EXINT15_10_IRQHandler() - PC14 (轴 A nFAULT) 与 PC11 (轴 B ABZ Z 相零脉冲) 外部中断
 */
void EXINT15_10_IRQHandler(void)
{
	if (exint_flag_get(EXINT_LINE_14)) {
		exint_flag_clear(EXINT_LINE_14);
		wg_dual_r5_app_on_nfault_irq(&g_r5_app, BSP_WG_R5_AXIS_A);
	}
	if (exint_flag_get(EXINT_LINE_11)) {
		exint_flag_clear(EXINT_LINE_11);
		bsp_wg_r5_abz_on_z_index(&g_r5_app.board, BSP_WG_R5_AXIS_B, (uint16_t)TMR5->cval);
	}
}

/**
 * CAN2_RX0_IRQHandler() - CAN2 FIFO0 双轴 MIT 关节指令接收中断
 */
void CAN2_RX0_IRQHandler(void)
{
	bsp_wg_r5_can_on_rx_irq(&g_r5_app.can);
}

/**
 * CAN2_SE_IRQHandler() - AT32F435 ES0003 CAN2 错误中断：立即拉低双轴 EN 并永久锁死 CAN2
 */
void CAN2_SE_IRQHandler(void)
{
	bsp_wg_r5_on_can2_error_irq(&g_r5_app.board);
}

#ifndef WG_R5_EXAMPLE_NO_MAIN
/**
 * main() - WG Dual FOC R5 AT32F435RGT7 可烧录参考主入口
 *
 * Return: 正常永不返回
 */
int main(void)
{
	if (wg_dual_r5_example_boot_init(NULL) != FOC_OK) {
		for (;;) {
			bsp_wg_r5_set_leds(false, true);
		}
	}
	r5_example_enable_irqs();
	for (;;) {
		wg_dual_r5_example_slow_step();
	}
}
#endif /* WG_R5_EXAMPLE_NO_MAIN */

#endif /* WG_FOC_USE_AT32F435_HAL */
