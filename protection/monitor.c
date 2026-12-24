/*
 * monitor.c - 实时安全边界巡检实现（模块化分解，兼容浮点与定点）
 */

#include "protection/monitor.h"
#include "core/math_util.h"

/**
 * foc_monitor_default_cfg() - 初始化实时安全保护巡检器的默认阈值配置
 * @cfg: 安全保护配置结构体指针（NULL 时直接返回）
 */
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
	cfg->phase_unbal_limit = FOC_R(2.0);
	cfg->phase_loss_time_s = FOC_R(0.05);
}

/**
 * foc_monitor_init() - 初始化安全保护巡检器并复位内部计时与降额状态
 * @mon: 安全保护巡检器结构体指针（NULL 时直接返回）
 * @cfg: 保护阈值配置结构体指针（NULL 时自动加载默认配置）
 */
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

/**
 * foc_monitor_reset() - 清零安全保护巡检器的各类防抖计数、计时器与降额标志
 * @mon: 安全保护巡检器结构体指针（NULL 时直接返回）
 */
void foc_monitor_reset(foc_monitor_t *mon)
{
	if (mon == NULL)
		return;
	mon->oc_count = 0U;
	mon->ocp_slow_timer_s = FOC_ZERO;
	mon->ov_timer_s = FOC_ZERO;
	mon->uv_timer_s = FOC_ZERO;
	mon->stall_timer_s = FOC_ZERO;
	mon->phase_loss_timer_s = FOC_ZERO;
	mon->thermal_derate_scale = FOC_ONE;
	mon->ov_temp_inhibit = false;
}

/**
 * foc_monitor_fast_check() - 在电流快环中执行三相瞬时过流防抖检测
 * @mon: 安全保护巡检器结构体指针
 * @fault: 故障管理器结构体指针
 * @i_abc: 当前三相相电流采样值指针（单位：A）
 */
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

/**
 * check_bus_voltage() - 执行母线过压（先临时抑止输出，持续超过 voltage_time_s
 * 再报错停机）与欠压检测
 * @mon: 安全保护巡检器结构体指针
 * @fault: 故障管理器结构体指针
 * @v_bus: 当前直流母线电压（单位：V）
 * @dt: 中环巡检周期（单位：s）
 */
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

/**
 * calc_temp_scale() - 根据当前温度与限温区间计算线性电流热降额系数
 * @temp: 当前实测温度（单位：°C）
 * @t_max: 最高允许温度阈值（单位：°C，不大于 0 时不降额）
 * @span: 热降额过渡温区宽度（单位：°C，不大于 0.5 时不降额）
 *
 * Return: 热降额比例系数（无量纲，范围 [0.2, 1.0]）
 */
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

/**
 * check_thermal() - 执行功率管与电机绕组过温检测并更新综合热降额系数
 * @mon: 安全保护巡检器结构体指针
 * @fault: 故障管理器结构体指针
 * @tel: 当前电机遥测数据结构体指针（读取 MOS 与电机温度）
 */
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

/**
 * check_running_limits() - 执行运行态安全监测（传感器有效性、慢速持续过流、堵转与位置跟随超差）
 * @mon: 安全保护巡检器结构体指针
 * @fault: 故障管理器结构体指针
 * @tel: 当前电机遥测数据结构体指针
 * @pos_follow_err: 当前位置跟随误差（单位：rad）
 * @sensor_valid: 位置/角度传感器是否有效标志
 * @dt: 中环巡检周期（单位：s）
 */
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

	/* 三相电流零序不平衡 / 采样断相定时保护：正常星型绕组应满足 ia + ib + ic ≈ 0 */
	if (mon->cfg.phase_unbal_limit > FOC_ZERO && mon->cfg.phase_loss_time_s > FOC_ZERO) {
		foc_real_t i_sum = foc_abs(tel->i_abc.a + tel->i_abc.b + tel->i_abc.c);

		if (i_sum > mon->cfg.phase_unbal_limit) {
			mon->phase_loss_timer_s += dt;
			if (mon->phase_loss_timer_s >= mon->cfg.phase_loss_time_s)
				foc_fault_raise(fault, FOC_FAULT_PHASE_LOSS);
		} else {
			mon->phase_loss_timer_s = FOC_ZERO;
		}
	} else {
		mon->phase_loss_timer_s = FOC_ZERO;
	}
}

/**
 * foc_monitor_medium_check() - 在中环执行母线电压、温度热降额及运行态综合安全巡检
 * @mon: 安全保护巡检器结构体指针
 * @fault: 故障管理器结构体指针
 * @tel: 当前电机遥测数据结构体指针
 * @pos_follow_err: 当前位置规划跟随误差（单位：rad）
 * @sensor_valid: 角度传感器反馈是否有效
 * @is_running: 电机是否处于闭环运行状态
 * @dt: 中环控制步长（单位：s，需大于 0）
 */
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
		mon->phase_loss_timer_s = FOC_ZERO;
	}
}
