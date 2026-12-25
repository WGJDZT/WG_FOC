/*
 * cdfoc_v4_app_example.c - CDFOC v4.3.1 开箱即用上板完整参考工程实现
 *
 * 完整串联：
 *  - STM32G431CBUx 170 MHz DWT 自动开启 + TIM1 3x PWM + ADC1/2 注入采样 + 内部 Flash A/B 乒乓存储；
 *  - DRV8323RS SPI3 配置、CSA 内部短接高精度零偏校准与 PB6 nFAULT 微秒级硬封波联动；
 *  - TLE5014SP16-E0001 15 位磁编码器（支持直采或 TIM1_CH4 + SPI1 DMA 零等待缓存模式）；
 *  - CDCTL01A (SPI2) RS-485 CDBUS + KPCD Rev4.4 协议（含动态 MAC/波特率与软复位钩子）；
 *  - PB10 (USART3_TX / DBG_TX) 独立高速 VOFA+ 波形输出与故障黑匣子 CSV 文本自动导出。
 *
 * 本文件同时在 PC 单元测试与 ARM Cortex-M4F CI 中实编验证，确保与核心框架 API 始终零漂移。
 */

#include "cdfoc_v4_app_example.h"

#include <stddef.h>

static foc_app_t g_cdfoc_app;
static bool s_csa_cal_pending = false;
#if FOC_ENABLE_BLACKBOX
static bool s_bb_dumped_for_fault = false;
#endif

/**
 * cdfoc_v4_example_init() - 初始化 CDFOC v4.3.1 整板驱动、应用编排与 KPCD 板级钩子
 *
 * 依次完成：CDCTL01A 初始化与外设 HAL 装配 -> foc_app_init()（自动从内部 Flash Page 62/63
 * 恢复电机/增益/齿槽与 INL 查找表）-> 绑定 CDCTL01A 动态改参/软复位钩子 -> 设置设备标识并点亮绿灯。
 *
 * Return: FOC_OK 表示整板初始化成功，其余为底层驱动错误码
 */
foc_err_t cdfoc_v4_example_init(void)
{
	foc_app_hw_t hw;
	foc_err_t err;

	s_csa_cal_pending = false;
#if FOC_ENABLE_BLACKBOX
	s_bb_dumped_for_fault = false;
#endif

	err = bsp_cdfoc_v4_init_hw(&hw);
	if (err != FOC_OK) {
		bsp_cdfoc_v4_set_leds(false, true);
		return err;
	}

	err = foc_app_init(&g_cdfoc_app, &hw);
	if (err != FOC_OK) {
		bsp_cdfoc_v4_set_leds(false, true);
		return err;
	}

	/* 挂载板级 KPCD 回调：写 MAC/BAUD 实时生效至 CDCTL01A，写 DO_REBOOT 安全关波并复位 */
	bsp_cdfoc_v4_bind_kpcd_hooks(&g_cdfoc_app);
	foc_protocol_set_info(&g_cdfoc_app.proto,
			      "M: cdfoc_v4; HW: v4.3.1; ENC: TLE5014; BUS: CDCTL01A; SW: WG_FOC");

	bsp_cdfoc_v4_set_leds(true, false);
	return FOC_OK;
}

/**
 * cdfoc_v4_example_fast_isr() - 20 kHz 快环中断服务函数（挂接 ADC1 注入完成回调）
 */
void cdfoc_v4_example_fast_isr(void)
{
	foc_app_fast_isr(&g_cdfoc_app);
}

/**
 * cdfoc_v4_example_medium_isr() - 1 kHz 中环中断服务函数（挂接 TIM6 周期溢出回调）
 */
void cdfoc_v4_example_medium_isr(void)
{
	foc_app_medium_isr(&g_cdfoc_app);
}

/**
 * cdfoc_v4_example_on_drv_fault_irq() - PB6 (DRV_FAULT) 下降沿外部中断服务函数
 *
 * 在微秒级直接封锁 TIM1 MOE 保护功率管并锁存 FOC_FAULT_DRV_FAULT，红灯常亮告警。
 */
void cdfoc_v4_example_on_drv_fault_irq(void)
{
	bsp_cdfoc_v4_on_drv_fault_exti(&g_cdfoc_app.motor);
	bsp_cdfoc_v4_set_leds(false, true);
}

/**
 * cdfoc_v4_example_on_cdbus_irq() - PC6 (CD_INT) 下降沿外部中断服务函数
 */
void cdfoc_v4_example_on_cdbus_irq(void)
{
	bsp_cdfoc_cdctl_on_exti();
}

/**
 * cdfoc_v4_example_start_csa_offset_calib() - 开启 DRV8323RS 内部短接模式并启动 ADC 零偏自校准
 *
 * 先关断 PWM 并短接 DRV8323RS 三路 CSA 输入至 VREF/2，以获得最纯净的运放零偏基准；
 * 校准结束后由 cdfoc_v4_example_slow_loop() 自动关闭 CSA 短接恢复正常相电流采集。
 *
 * Return: FOC_OK 表示已成功进入零偏校准态，其余为状态机或 SPI 错误码
 */
foc_err_t cdfoc_v4_example_start_csa_offset_calib(void)
{
	foc_err_t err;

	foc_disable(&g_cdfoc_app.motor);
	err = bsp_cdfoc_v4_drv8323_set_csa_cal(true);
	if (err != FOC_OK)
		return err;

	err = foc_app_start_offset_calib(&g_cdfoc_app);
	if (err != FOC_OK) {
		(void)bsp_cdfoc_v4_drv8323_set_csa_cal(false);
		return err;
	}

	s_csa_cal_pending = true;
	return FOC_OK;
}

/**
 * cdfoc_v4_example_slow_loop() - 主循环慢环调度：通信、波形、CSA 校准收尾、故障巡检与黑匣子导出
 */
void cdfoc_v4_example_slow_loop(void)
{
	foc_state_t st;
	bool faulted;

	/* 1. 优先响应 CDCTL01A 中断标志或常规轮询，再推进 KPCD 协议、LQR 离线整定与 VOFA+ 波形 */
	if (bsp_cdfoc_cdctl_is_irq_pending() || bsp_cdfoc_cdctl_tx_pending_count() > 0U)
		bsp_cdfoc_cdctl_poll();
	foc_app_slow_loop(&g_cdfoc_app);

	/* 2. 若带 CSA 内部短接的零偏校准已退出 CALIB_OFFSET 态且无待切换请求，立即恢复正常电流采样
	 */
	st = g_cdfoc_app.motor.fsm.state;
	if (s_csa_cal_pending && st != FOC_STATE_CALIB_OFFSET &&
	    g_cdfoc_app.motor.fsm.requested_state != FOC_STATE_CALIB_OFFSET) {
		(void)bsp_cdfoc_v4_drv8323_set_csa_cal(false);
		s_csa_cal_pending = false;
	}

	/* 3. 巡检 DRV8323RS 硬件故障寄存器并刷新板载绿/红指示灯 */
	(void)bsp_cdfoc_v4_poll_drv_fault(&g_cdfoc_app.motor, NULL);
	faulted = (foc_fault_get_latched(&g_cdfoc_app.motor.fault) != FOC_FAULT_NONE);
	bsp_cdfoc_v4_set_leds(!faulted, faulted);

	/* 4. 致命故障触发黑匣子冻结后，经独立 DBG_TX 口自动导出一次 CSV 事故现场并重装 */
#if FOC_ENABLE_BLACKBOX
	if (g_cdfoc_app.motor.blackbox.state == FOC_BB_FROZEN && !s_bb_dumped_for_fault) {
		(void)foc_app_dump_blackbox(&g_cdfoc_app, true);
		s_bb_dumped_for_fault = true;
	} else if (!faulted) {
		s_bb_dumped_for_fault = false;
	}
#endif
}

/**
 * cdfoc_v4_example_get_app() - 导出示例工程内部的全局 foc_app_t 实例指针
 *
 * Return: 指向静态全局 g_cdfoc_app 的指针
 */
foc_app_t *cdfoc_v4_example_get_app(void)
{
	return &g_cdfoc_app;
}
