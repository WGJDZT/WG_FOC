/*
 * foc_monitor.c - 实时安全边界巡检实现（兼容浮点与定点）
 */

#include "foc_monitor.h"
#include "foc_math.h"

void foc_monitor_default_cfg(foc_monitor_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->i_over_limit = FOC_R(30.0);
	cfg->i_over_debounce = 3U;
	cfg->v_bus_max = FOC_R(60.0);
	cfg->v_bus_min = FOC_R(8.0);
	cfg->temp_mos_max = FOC_R(85.0);
	cfg->temp_motor_max = FOC_R(100.0);
	cfg->stall_current_th = FOC_R(10.0);
	cfg->stall_speed_th = FOC_R(0.5);
	cfg->stall_time_s = FOC_R(1.0);
}

void foc_monitor_init(foc_monitor_t *mon, const foc_monitor_cfg_t *cfg)
{
	if (mon == NULL)
		return;
	if (cfg != NULL)
		mon->cfg = *cfg;
	else
		foc_monitor_default_cfg(&mon->cfg);
	foc_monitor_reset(mon);
}

void foc_monitor_reset(foc_monitor_t *mon)
{
	if (mon == NULL)
		return;
	mon->oc_count = 0U;
	mon->ov_count = 0U;
	mon->uv_count = 0U;
	mon->stall_timer_s = FOC_ZERO;
}

void foc_monitor_fast_check(foc_monitor_t *mon, foc_fault_mgr_t *fault, const foc_abc_t *i_abc)
{
	foc_real_t lim;
	bool over;

	if (mon == NULL || fault == NULL || i_abc == NULL)
		return;
	lim = mon->cfg.i_over_limit;
	if (lim <= FOC_ZERO)
		return;

	over = (foc_abs(i_abc->a) > lim) || (foc_abs(i_abc->b) > lim) || (foc_abs(i_abc->c) > lim);
	if (over) {
		mon->oc_count++;
		if (mon->oc_count >= mon->cfg.i_over_debounce)
			foc_fault_raise(fault, FOC_FAULT_OVER_CURRENT);
	} else {
		mon->oc_count = 0U;
	}
}

void foc_monitor_medium_check(foc_monitor_t *mon, foc_fault_mgr_t *fault,
			      const foc_telemetry_t *tel, bool sensor_valid, bool is_running,
			      foc_real_t dt)
{
	if (mon == NULL || fault == NULL || tel == NULL)
		return;

	/* 母线过压/欠压检测（连续 5 次中环采样去抖） */
	if (mon->cfg.v_bus_max > FOC_ZERO && tel->v_bus > mon->cfg.v_bus_max) {
		if (++mon->ov_count >= 5U)
			foc_fault_raise(fault, FOC_FAULT_OVER_VOLTAGE);
	} else {
		mon->ov_count = 0U;
		foc_fault_clear_active(fault, FOC_FAULT_OVER_VOLTAGE);
	}

	if (mon->cfg.v_bus_min > FOC_ZERO && tel->v_bus < mon->cfg.v_bus_min) {
		if (++mon->uv_count >= 5U)
			foc_fault_raise(fault, FOC_FAULT_UNDER_VOLTAGE);
	} else {
		mon->uv_count = 0U;
		foc_fault_clear_active(fault, FOC_FAULT_UNDER_VOLTAGE);
	}

	/* 功率管与电机绕组过温检测 */
	if (mon->cfg.temp_mos_max > FOC_ZERO && tel->temp_mos > mon->cfg.temp_mos_max)
		foc_fault_raise(fault, FOC_FAULT_OVER_TEMP_MOS);
	else
		foc_fault_clear_active(fault, FOC_FAULT_OVER_TEMP_MOS);

	if (mon->cfg.temp_motor_max > FOC_ZERO && tel->temp_motor > mon->cfg.temp_motor_max)
		foc_fault_raise(fault, FOC_FAULT_OVER_TEMP_MOTOR);
	else
		foc_fault_clear_active(fault, FOC_FAULT_OVER_TEMP_MOTOR);

	/* 运行态下的传感器健康与堵转定时判定 */
	if (is_running) {
		foc_real_t i_sq, i_mag;

		if (!sensor_valid)
			foc_fault_raise(fault, FOC_FAULT_SENSOR_INVALID);

		i_sq = foc_mul(tel->i_dq.d, tel->i_dq.d) + foc_mul(tel->i_dq.q, tel->i_dq.q);
		i_mag = foc_sqrt(i_sq);
		if (mon->cfg.stall_time_s > FOC_ZERO && i_mag > mon->cfg.stall_current_th &&
		    foc_abs(tel->mech_speed) < mon->cfg.stall_speed_th) {
			mon->stall_timer_s += dt;
			if (mon->stall_timer_s >= mon->cfg.stall_time_s)
				foc_fault_raise(fault, FOC_FAULT_STALL);
		} else {
			mon->stall_timer_s = FOC_ZERO;
		}
	} else {
		mon->stall_timer_s = FOC_ZERO;
	}
}
