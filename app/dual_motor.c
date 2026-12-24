/*
 * dual_motor.c - 双轴 FOC 错相 180 度同步调度与故障联动协同实现（快/中环零浮点）
 */

#include "app/dual_motor.h"
#include <string.h>

/**
 * foc_dual_motor_init() - 初始化双轴 FOC 协同调度器并绑定两轴控制器实例
 * @dual: 双轴协同调度器结构体指针（NULL 时直接返回）
 * @axis0: 轴 0 电机控制器指针（可为 NULL）
 * @axis1: 轴 1 电机控制器指针（可为 NULL）
 * @link_fatal_fault: 是否启用跨轴致命故障联动停机
 * @phase_shift_180: 是否启用双轴 PWM 180° 错相调度标志
 */
void foc_dual_motor_init(foc_dual_motor_t *dual, foc_motor_t *axis0, foc_motor_t *axis1,
			 bool link_fatal_fault, bool phase_shift_180)
{
	if (dual == NULL)
		return;
	memset(dual, 0, sizeof(*dual));
	dual->axis[0] = axis0;
	dual->axis[1] = axis1;
	dual->link_fatal_fault = link_fatal_fault;
	dual->phase_shift_180_active = phase_shift_180;
}

/**
 * foc_dual_motor_fast_isr() - 执行指定轴的快环电流控制中断并处理跨轴致命故障联动
 * @dual: 双轴协同调度器结构体指针
 * @axis_id: 当前触发中断的轴编号（范围 0~1）
 * @dt: 快环控制步长（单位：s）
 */
void foc_dual_motor_fast_isr(foc_dual_motor_t *dual, uint8_t axis_id, foc_real_t dt)
{
	foc_motor_t *cur;
	foc_motor_t *peer;

	if (dual == NULL || axis_id >= 2U)
		return;
	cur = dual->axis[axis_id];
	peer = dual->axis[axis_id ^ 1U];
	if (cur == NULL)
		return;

	foc_controller_fast_tick(cur, dt);
	dual->isr_count[axis_id]++;

	/* 跨轴安全联动：本轴出现致命故障时，立即强制对端轴切入故障停机 */
	if (dual->link_fatal_fault && peer != NULL && foc_fault_has_fatal(&cur->fault))
		foc_fsm_force_fault(&peer->fsm);
}

/**
 * foc_dual_motor_medium_isr() - 同步执行双轴中环控制、汇总母线估算电流并联动故障状态
 * @dual: 双轴协同调度器结构体指针
 * @dt: 中环控制步长（单位：s，需大于 0）
 */
void foc_dual_motor_medium_isr(foc_dual_motor_t *dual, foc_real_t dt)
{
	foc_real_t ibus_sum = FOC_ZERO;
	uint8_t i;

	if (dual == NULL || dt <= FOC_ZERO)
		return;

	for (i = 0U; i < 2U; i++) {
		if (dual->axis[i] != NULL) {
			foc_controller_medium_tick(dual->axis[i], dt);
			ibus_sum += dual->axis[i]->tel.i_bus_est;
		}
	}
	dual->total_i_bus_est = ibus_sum;

	if (dual->link_fatal_fault && dual->axis[0] != NULL && dual->axis[1] != NULL) {
		if (foc_fault_has_fatal(&dual->axis[0]->fault) ||
		    foc_fault_has_fatal(&dual->axis[1]->fault)) {
			foc_fsm_force_fault(&dual->axis[0]->fsm);
			foc_fsm_force_fault(&dual->axis[1]->fsm);
		}
	}
}

/**
 * foc_dual_motor_enable_all() - 同时使能双轴电机控制器
 * @dual: 双轴协同调度器结构体指针
 *
 * Return: 双轴均使能成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回首个失败轴的错误码
 */
foc_err_t foc_dual_motor_enable_all(foc_dual_motor_t *dual)
{
	foc_err_t err0 = FOC_OK, err1 = FOC_OK;

	if (dual == NULL)
		return FOC_ERR_INVALID_ARG;
	if (dual->axis[0] != NULL)
		err0 = foc_enable(dual->axis[0]);
	if (dual->axis[1] != NULL)
		err1 = foc_enable(dual->axis[1]);
	return (err0 != FOC_OK) ? err0 : err1;
}

/**
 * foc_dual_motor_disable_all() - 同时失能双轴电机控制器
 * @dual: 双轴协同调度器结构体指针（NULL 时直接返回）
 */
void foc_dual_motor_disable_all(foc_dual_motor_t *dual)
{
	if (dual == NULL)
		return;
	if (dual->axis[0] != NULL)
		foc_disable(dual->axis[0]);
	if (dual->axis[1] != NULL)
		foc_disable(dual->axis[1]);
}

/**
 * foc_dual_motor_clear_fault_all() - 同时清除双轴电机控制器的锁存故障
 * @dual: 双轴协同调度器结构体指针
 *
 * Return: 双轴均清除成功返回 FOC_OK，参数无效返回 FOC_ERR_INVALID_ARG，否则返回首个失败轴的错误码
 */
foc_err_t foc_dual_motor_clear_fault_all(foc_dual_motor_t *dual)
{
	foc_err_t err0 = FOC_OK, err1 = FOC_OK;

	if (dual == NULL)
		return FOC_ERR_INVALID_ARG;
	if (dual->axis[0] != NULL)
		err0 = foc_clear_fault(dual->axis[0]);
	if (dual->axis[1] != NULL)
		err1 = foc_clear_fault(dual->axis[1]);
	return (err0 != FOC_OK) ? err0 : err1;
}
