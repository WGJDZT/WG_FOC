/*
 * dual_motor.h - 双轴 FOC 错相 180 度同步调度与故障联动协同模块
 *
 * 适用场景：
 *  - 双轮差速机器人、双关节机械臂、双驱云台等单 MCU 双轴 FOC 系统；
 *  - 硬件上 TIM1（轴 0）与 TIM8（轴 1）错相 180 度触发 ADC
 * 注入中断，可显著降低直流母线电容纹波电流；
 *  - 支持跨轴故障联动急停（任一轴触发致命故障时立即封锁另一轴）与共享母线总电流估算。
 */

#ifndef WG_FOC_DUAL_MOTOR_H
#define WG_FOC_DUAL_MOTOR_H

#include "core/controller.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_motor_t *axis[2]; /* 轴 0 与轴 1 的核控实例指针 */
	bool link_fatal_fault; /* 任一轴致命故障时是否联动急停另一轴（默认 true） */
	bool phase_shift_180_active; /* 标记硬件是否采用 180 度错相 PWM 调度 */
	foc_real_t total_i_bus_est;  /* 双轴合计估算直流母线电流 (A) */
	uint32_t isr_count[2];	     /* 两轴快环中断计数（供错相健康诊断） */
} foc_dual_motor_t;

void foc_dual_motor_init(foc_dual_motor_t *dual, foc_motor_t *axis0, foc_motor_t *axis1,
			 bool link_fatal_fault, bool phase_shift_180);

/* 单轴快环中断入口（axis_id = 0 挂 TIM1/ADC1，axis_id = 1 挂错相 180 度的 TIM8/ADC2） */
void foc_dual_motor_fast_isr(foc_dual_motor_t *dual, uint8_t axis_id, foc_real_t dt);

/* 双轴同步中环调度入口（1~4 kHz 定时器中断），推进外环并汇总母线总电流 */
void foc_dual_motor_medium_isr(foc_dual_motor_t *dual, foc_real_t dt);

/* 同步使能 / 停机 / 清故障 */
foc_err_t foc_dual_motor_enable_all(foc_dual_motor_t *dual);
void foc_dual_motor_disable_all(foc_dual_motor_t *dual);
foc_err_t foc_dual_motor_clear_fault_all(foc_dual_motor_t *dual);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_DUAL_MOTOR_H */
