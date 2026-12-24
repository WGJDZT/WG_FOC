/*
 * monitor.c - 实时安全边界巡检实现（模块化分解，兼容浮点与定点）
 */

#include "protection/monitor.h"
#include "core/math_util.h"

void foc_monitor_default_cfg(foc_monitor_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->i_over_limit = FOC_R(30.0);
	cfg->i_over_debounce = 3U;
	cfg->i_slow_limit = FOC_R(15.0);
	cfg->i_slow_time_s = FOC_R(0.5);
	cfg->v_bus_max = FOC_R(60.0);
	cfg->v_bus_regen_start = FOC_ZERO;
	cfg->v_bus_min = FOC_R(8.0);
	cfg->voltage_time_s = FOC_R(0.05);
	cfg->temp_mos_max = FOC_R(85.0);
	cfg->temp_motor_max = FOC_R(100.0);
	cfg->temp_derate_span = FOC_R(15.0);
	cfg->stall_current_th = FOC_R(10.0);
	cfg->stall_speed_th = FOC_R(0.5);
	cfg->stall_time_s = FOC_R(1.0);
	cfg->tp_max_err = FOC_ZERO;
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
	mon->ocp_slow_timer_s = FOC_ZERO;
	mon->ov_timer_s = FOC_ZERO;
	mon->uv_timer_s = FOC_ZERO;
	mon->stall_timer_s = FOC_ZERO;
	mon->thermal_derate_scale = FOC_ONE;
	mon->ov_temp_inhibit = false;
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

/* 母线过压（先临时抑止输出，持续超过 voltage_time_s 再报错停机）与欠压检测 */
static void check_bus_voltage(foc_monitor_t *mon, foc_fault_mgr_t *fault, foc_real_t v_bus,
			      foc_real_t dt)
{
	foc_real_t tmo = (mon->cfg.voltage_time_s > FOC_ZERO) ? mon->cfg.voltage_time_s : dt;

	if (mon->cfg.v_bus_max > FOC_ZERO && v_bus > mon->cfg.v_bus_max) {
		mon->ov_temp_inhibit = true;
		mon->ov_timer_s += dt;
		if (mon->ov_timer_s >= tmo)
			foc_fault_raise(fault, FOC_FAULT_OVER_VOLTAGE);
	} else {
		mon->ov_temp_inhibit = false;
		mon->ov_timer_s = FOC_ZERO;
		foc_fault_clear_active(fault, FOC_FAULT_OVER_VOLTAGE);
	}

	if (mon->cfg.v_bus_min > FOC_ZERO && v_bus < mon->cfg.v_bus_min) {
		mon->uv_timer_s += dt;
		if (mon->uv_timer_s >= tmo)
			foc_fault_raise(fault, FOC_FAULT_UNDER_VOLTAGE);
	} else {
		mon->uv_timer_s = FOC_ZERO;
		foc_fault_clear_active(fault, FOC_FAULT_UNDER_VOLTAGE);
	}
}

static foc_real_t calc_temp_scale(foc_real_t temp, foc_real_t t_max, foc_real_t span)
{
	foc_real_t t_start;

	if (t_max <= FOC_ZERO || span <= FOC_R(0.5))
		return FOC_ONE;
	t_start = t_max - span;
	if (temp <= t_start)
		return FOC_ONE;
	if (temp >= t_max)
		return FOC_R(0.2);
	/* 在 [t_max - span, t_max] 区间内线性将最大电流平滑降额至 20% 维持保持力矩 */
	return FOC_R(0.2) + foc_mul(FOC_R(0.8), foc_div(t_max - temp, span));
}

/* 功率管与电机绕组过温检测及热降额系数计算 */
static void check_thermal(foc_monitor_t *mon, foc_fault_mgr_t *fault, const foc_telemetry_t *tel)
{
	foc_real_t s_mos, s_mot;

	if (mon->cfg.temp_mos_max > FOC_ZERO && tel->temp_mos > mon->cfg.temp_mos_max)
		foc_fault_raise(fault, FOC_FAULT_OVER_TEMP_MOS);
	else
		foc_fault_clear_active(fault, FOC_FAULT_OVER_TEMP_MOS);

	if (mon->cfg.temp_motor_max > FOC_ZERO && tel->temp_motor > mon->cfg.temp_motor_max)
		foc_fault_raise(fault, FOC_FAULT_OVER_TEMP_MOTOR);
	else
		foc_fault_clear_active(fault, FOC_FAULT_OVER_TEMP_MOTOR);

	s_mos = calc_temp_scale(tel->temp_mos, mon->cfg.temp_mos_max, mon->cfg.temp_derate_span);
	s_mot =
	    calc_temp_scale(tel->temp_motor, mon->cfg.temp_motor_max, mon->cfg.temp_derate_span);
	mon->thermal_derate_scale = (s_mos < s_mot) ? s_mos : s_mot;
}

/* 运行态监测：传感器有效性、慢速持续过流、堵转与位置跟随超差 */
static void check_running_limits(foc_monitor_t *mon, foc_fault_mgr_t *fault,
				 const foc_telemetry_t *tel, foc_real_t pos_follow_err,
				 bool sensor_valid, foc_real_t dt)
{
	foc_real_t i_mag = foc_hypot(tel->i_dq.d, tel->i_dq.q);

	if (!sensor_valid)
		foc_fault_raise(fault, FOC_FAULT_SENSOR_INVALID);

	/* 慢速持续过流定时保护 */
	if (mon->cfg.i_slow_limit > FOC_ZERO && mon->cfg.i_slow_time_s > FOC_ZERO &&
	    i_mag > mon->cfg.i_slow_limit) {
		mon->ocp_slow_timer_s += dt;
		if (mon->ocp_slow_timer_s >= mon->cfg.i_slow_time_s)
			foc_fault_raise(fault, FOC_FAULT_OVER_CURRENT_SLOW);
	} else {
		mon->ocp_slow_timer_s = FOC_ZERO;
	}

	/* 堵转定时保护 */
	if (mon->cfg.stall_time_s > FOC_ZERO && mon->cfg.stall_speed_th > FOC_ZERO &&
	    i_mag > mon->cfg.stall_current_th &&
	    foc_abs(tel->mech_speed) < mon->cfg.stall_speed_th) {
		mon->stall_timer_s += dt;
		if (mon->stall_timer_s >= mon->cfg.stall_time_s)
			foc_fault_raise(fault, FOC_FAULT_STALL);
	} else {
		mon->stall_timer_s = FOC_ZERO;
	}

	/* 位置规划跟随超差保护 */
	if (mon->cfg.tp_max_err > FOC_ZERO && foc_abs(pos_follow_err) > mon->cfg.tp_max_err)
		foc_fault_raise(fault, FOC_FAULT_FOLLOW_ERR);
}

void foc_monitor_medium_check(foc_monitor_t *mon, foc_fault_mgr_t *fault,
			      const foc_telemetry_t *tel, foc_real_t pos_follow_err,
			      bool sensor_valid, bool is_running, foc_real_t dt)
{
	if (mon == NULL || fault == NULL || tel == NULL || dt <= FOC_ZERO)
		return;

	check_bus_voltage(mon, fault, tel->v_bus, dt);
	check_thermal(mon, fault, tel);

	if (is_running) {
		check_running_limits(mon, fault, tel, pos_follow_err, sensor_valid, dt);
	} else {
		mon->ocp_slow_timer_s = FOC_ZERO;
		mon->stall_timer_s = FOC_ZERO;
	}
}
