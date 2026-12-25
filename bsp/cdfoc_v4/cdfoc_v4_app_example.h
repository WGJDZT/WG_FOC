/*
 * cdfoc_v4_app_example.h - CDFOC v4.3.1 (STM32G431 + DRV8323RS + TLE5014 + CDCTL01A) 上板示例入口
 *
 * CubeMX 挂接清单（外设初始化完成后只需调用以下 6 个入口）：
 *  1. main() 初始化阶段       : cdfoc_v4_example_init()
 *  2. main() while(1) 主循环  : cdfoc_v4_example_slow_loop()
 *  3. ADC1 注入中断 (20 kHz)  : cdfoc_v4_example_fast_isr()
 *  4. TIM6 定时中断 (1 kHz)   : cdfoc_v4_example_medium_isr()
 *  5. EXTI PB6 (DRV_FAULT)    : cdfoc_v4_example_on_drv_fault_irq()
 *  6. EXTI PC6 (CD_INT)       : cdfoc_v4_example_on_cdbus_irq()
 */

#ifndef WG_FOC_CDFOC_V4_APP_EXAMPLE_H
#define WG_FOC_CDFOC_V4_APP_EXAMPLE_H

#include "bsp_cdfoc_v4_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 一键初始化 CDFOC v4.3.1 硬件、A/B Flash 参数恢复、KPCD 协议与板级总线/复位钩子 */
foc_err_t cdfoc_v4_example_init(void);

/* 20 kHz 快环电流/SVPWM 中断入口（挂接 HAL_ADCEx_InjectedConvCpltCallback） */
void cdfoc_v4_example_fast_isr(void);

/* 1 kHz 中环速度/位置/轨迹/保护中断入口（挂接 HAL_TIM_PeriodElapsedCallback(&htim6)） */
void cdfoc_v4_example_medium_isr(void);

/* PB6 (DRV8323RS nFAULT) 下降沿外部中断入口：微秒级硬件封波并锁存预驱故障 */
void cdfoc_v4_example_on_drv_fault_irq(void);

/* PC6 (CDCTL01A CD_INT) 下降沿外部中断入口：置位非阻塞通信事件标志 */
void cdfoc_v4_example_on_cdbus_irq(void);

/* 启动带 DRV8323RS 内部短接 CSA 校准模式的零偏自校准（完成后慢环自动退出短接） */
foc_err_t cdfoc_v4_example_start_csa_offset_calib(void);

/* 主循环慢环调度：推进 CDBUS/KPCD 协议、VOFA+ 示波器、预驱故障巡检、黑匣子导出与状态灯 */
void cdfoc_v4_example_slow_loop(void);

/* 获取示例工程全局 foc_app_t 实例句柄（供用户扩展或 PC 测试检查） */
foc_app_t *cdfoc_v4_example_get_app(void);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CDFOC_V4_APP_EXAMPLE_H */
