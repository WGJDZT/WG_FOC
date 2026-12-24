/*
 * foc_controller.c - 单轴 FOC 顶层总控实现（快环电流调制与中环外环/状态机调度）
 */

#include "foc_controller.h"
#include <string.h>
#include "foc_math.h"
#include "foc_transform.h"

static void set_pwm_output(foc_motor_t *m, bool enable)
{
	if (m->pwm_enabled != enable) {
		m->pwm_enabled = enable;
		if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->enable_output != NULL)
			m->hal_pwm.ops->enable_output(m->hal_pwm.ctx, enable);
	}
}

static void apply_zero_duty(foc_motor_t *m)
{
	foc_pwm_duty_t zero = {FOC_HALF, FOC_HALF, FOC_HALF};

	m->tel.duty = zero;
	m->tel.u_dq.d = FOC_ZERO;
	m->tel.u_dq.q = FOC_ZERO;
	m->tel.u_ab.alpha = FOC_ZERO;
	m->tel.u_ab.beta = FOC_ZERO;
	if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->set_duty != NULL)
		m->hal_pwm.ops->set_duty(m->hal_pwm.ctx, &zero);
}

static foc_real_t get_total_mech_pos(const foc_motor_t *m)
{
	return foc_mul(FOC_FROM_INT(m->tel.mech_turns), FOC_TWO_PI) + m->tel.mech_angle;
}

void foc_controller_default_cfg(foc_controller_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->motor_param.pole_pairs = 7U;
	cfg->motor_param.rs = FOC_R(0.2);
	cfg->motor_param.ld = FOC_R(0.0002);
	cfg->motor_param.lq = FOC_R(0.0002);
	cfg->motor_param.flux_linkage = FOC_R(0.01);
	cfg->motor_param.i_max = FOC_R(10.0);
	cfg->motor_param.v_max = FOC_ZERO;
	cfg->motor_param.speed_max = FOC_R(200.0);

	foc_svpwm_default_cfg(&cfg->svpwm_cfg);
	foc_fsm_default_cfg(&cfg->fsm_cfg);
	foc_monitor_default_cfg(&cfg->monitor_cfg);
}

foc_err_t foc_controller_init(foc_motor_t *m, const foc_controller_cfg_t *cfg)
{
	if (m == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(m, 0, sizeof(*m));

	m->param = cfg->motor_param;
	m->svpwm_cfg = cfg->svpwm_cfg;
	m->hal_pwm = cfg->hal_pwm;
	m->hal_adc = cfg->hal_adc;
	m->sensor = cfg->sensor;

	foc_comp_init(&m->comp);
	foc_current_loop_init(&m->current_loop);
	foc_current_loop_auto_tune(&m->current_loop, &m->param, FOC_R(500.0));
	if (m->param.v_max > FOC_ZERO)
		m->current_loop.v_abs_limit = m->param.v_max;

	foc_speed_pos_loop_init(&m->speed_pos_loop, m->param.i_max, m->param.speed_max);
	foc_fsm_init(&m->fsm, &cfg->fsm_cfg);
	foc_fault_init(&m->fault);
	foc_monitor_init(&m->monitor, &cfg->monitor_cfg);

	m->mode = FOC_MODE_TORQUE_IQ;
	m->tel.svm_sector = 1U;
	m->tel.v_bus = FOC_R(24.0);

	if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->init != NULL) {
		foc_err_t err = m->hal_pwm.ops->init(m->hal_pwm.ctx);

		if (err != FOC_OK)
			return err;
	}
	if (m->hal_adc.ops != NULL && m->hal_adc.ops->init != NULL) {
		foc_err_t err = m->hal_adc.ops->init(m->hal_adc.ctx);

		if (err != FOC_OK)
			return err;
	}
	if (m->sensor.ops != NULL && m->sensor.ops->init != NULL) {
		foc_err_t err = m->sensor.ops->init(m->sensor.ctx);

		if (err != FOC_OK)
			return err;
	}

	set_pwm_output(m, false);
	apply_zero_duty(m);
	return FOC_OK;
}

void foc_controller_set_calib_hook(foc_motor_t *m, foc_calib_fast_hook_t hook, void *ctx)
{
	if (m == NULL)
		return;
	m->calib_hook = hook;
	m->calib_ctx = ctx;
}

void foc_controller_fast_tick(foc_motor_t *m, foc_real_t dt)
{
	foc_state_t st;
	foc_real_t ctrl_angle, sin_t, cos_t;

	if (m == NULL || dt <= FOC_ZERO)
		return;

	/* 1. 采样三相相电流与直流母线电压 */
	if (m->hal_adc.ops != NULL) {
		if (m->hal_adc.ops->get_phase_currents != NULL)
			(void)m->hal_adc.ops->get_phase_currents(m->hal_adc.ctx, m->tel.svm_sector,
								 &m->tel.i_abc);
		if (m->hal_adc.ops->get_vbus != NULL)
			m->tel.v_bus = m->hal_adc.ops->get_vbus(m->hal_adc.ctx);
	}

	/* 2. 快环瞬时过流保护，触发致命故障时立刻封锁 PWM */
	foc_monitor_fast_check(&m->monitor, &m->fault, &m->tel.i_abc);
	if (foc_fault_has_fatal(&m->fault)) {
		foc_fsm_force_fault(&m->fsm);
		set_pwm_output(m, false);
		apply_zero_duty(m);
		return;
	}

	/* 3. Clarke 变换：abc -> alpha/beta */
	foc_clarke_3ph(&m->tel.i_abc, &m->tel.i_ab);

	/* 4. 更新有感传感器或无感观测器 */
	if (m->sensor.ops != NULL) {
		if (m->sensor.ops->update_fast != NULL) {
			foc_obs_input_t obs_in = {
			    .u_ab = m->tel.u_ab, .i_ab = m->tel.i_ab, .v_bus = m->tel.v_bus};

			m->sensor.ops->update_fast(m->sensor.ctx, &obs_in, dt);
		}
		if (m->sensor.ops->get_elec_angle != NULL)
			m->tel.elec_angle = m->sensor.ops->get_elec_angle(m->sensor.ctx);
		if (m->sensor.ops->get_elec_speed != NULL) {
			foc_real_t pp = (m->param.pole_pairs > 0U)
					    ? FOC_FROM_INT(m->param.pole_pairs)
					    : FOC_ONE;

			m->tel.elec_speed = m->sensor.ops->get_elec_speed(m->sensor.ctx);
			m->tel.mech_speed = foc_div(m->tel.elec_speed, pp);
		}
		if (m->sensor.ops->get_mech_angle != NULL)
			m->tel.mech_angle = m->sensor.ops->get_mech_angle(m->sensor.ctx);
		if (m->sensor.ops->get_mech_turns != NULL)
			m->tel.mech_turns = m->sensor.ops->get_mech_turns(m->sensor.ctx);
	}

	/* 5. 按当前状态机分支生成目标电压矢量 */
	st = m->fsm.state;
	if (st == FOC_STATE_IDLE || st == FOC_STATE_FAULT) {
		set_pwm_output(m, false);
		apply_zero_duty(m);
		return;
	}

	if (st == FOC_STATE_CALIB_OFFSET || st == FOC_STATE_CALIB_MOTOR ||
	    st == FOC_STATE_CALIB_ENCODER) {
		foc_ab_t u_ab_ov = {FOC_ZERO, FOC_ZERO};
		bool use_ov = false;

		if (m->calib_hook != NULL)
			m->calib_hook(m->calib_ctx, st, &m->tel, &u_ab_ov, &use_ov, dt);
		if (use_ov) {
			set_pwm_output(m, true);
			m->tel.u_ab = u_ab_ov;
			(void)foc_svpwm_calc(&m->svpwm_cfg, &m->tel.u_ab, m->tel.v_bus,
					     &m->tel.duty, &m->tel.svm_sector);
			if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->set_duty != NULL)
				m->hal_pwm.ops->set_duty(m->hal_pwm.ctx, &m->tel.duty);
		} else {
			set_pwm_output(m, false);
			apply_zero_duty(m);
		}
		return;
	}

	set_pwm_output(m, true);
	ctrl_angle = m->tel.elec_angle;

	if (st == FOC_STATE_ALIGN) {
		ctrl_angle = FOC_ZERO;
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		m->tel.u_dq.d = m->fsm.cfg.align_voltage;
		m->tel.u_dq.q = FOC_ZERO;
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
	} else if (st == FOC_STATE_OPENLOOP_START) {
		m->fsm.openloop_angle =
		    foc_wrap_2pi(m->fsm.openloop_angle + foc_mul(m->fsm.openloop_speed, dt));
		ctrl_angle = m->fsm.openloop_angle;
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q = m->fsm.cfg.openloop_iq;
		foc_current_loop_step(&m->current_loop, &m->param, &m->tel.i_dq_ref, &m->tel.i_dq,
				      m->fsm.openloop_speed, m->tel.v_bus, dt, &m->tel.u_dq);
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
	} else if (m->mode == FOC_MODE_OPENLOOP_VOLTAGE) {
		m->openloop_angle =
		    foc_wrap_2pi(m->openloop_angle + foc_mul(m->openloop_elec_speed, dt));
		ctrl_angle = m->openloop_angle;
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		m->tel.u_dq.d = FOC_ZERO;
		m->tel.u_dq.q = m->openloop_v_mag;
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
	} else {
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		if (m->mode == FOC_MODE_VOLTAGE_DQ) {
			m->tel.u_dq = m->target_u_dq;
		} else {
			foc_dq_t i_ref_eff = m->tel.i_dq_ref;
#if FOC_ENABLE_COMP
			foc_real_t iq_ff = foc_comp_calc_total_iq_ff(
			    &m->comp, m->tel.mech_angle, m->tel.mech_speed, m->tel.i_dq_ref.q);

			i_ref_eff.q =
			    foc_clamp(i_ref_eff.q + iq_ff, -m->param.i_max, m->param.i_max);
#endif
			foc_current_loop_step(&m->current_loop, &m->param, &i_ref_eff, &m->tel.i_dq,
					      m->tel.elec_speed, m->tel.v_bus, dt, &m->tel.u_dq);
		}
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
	}

	/* 6. SVPWM 调制、可选死区补偿并更新硬件比较寄存器 */
	(void)foc_svpwm_calc(&m->svpwm_cfg, &m->tel.u_ab, m->tel.v_bus, &m->tel.duty,
			     &m->tel.svm_sector);
	foc_svpwm_deadtime_comp(&m->svpwm_cfg, &m->tel.i_abc, &m->tel.duty);

	if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->set_duty != NULL)
		m->hal_pwm.ops->set_duty(m->hal_pwm.ctx, &m->tel.duty);
}

void foc_controller_medium_tick(foc_motor_t *m, foc_real_t dt)
{
	bool sensor_valid = true;
	bool is_running, require_sensor, changed;

	if (m == NULL || dt <= FOC_ZERO)
		return;

	/* 1. 采样慢速温度传感器 */
	if (m->hal_adc.ops != NULL) {
		if (m->hal_adc.ops->get_temp_mos != NULL)
			m->tel.temp_mos = m->hal_adc.ops->get_temp_mos(m->hal_adc.ctx);
		if (m->hal_adc.ops->get_temp_motor != NULL)
			m->tel.temp_motor = m->hal_adc.ops->get_temp_motor(m->hal_adc.ctx);
	}

	/* 2. 中环传感器更新与健康检查 */
	if (m->sensor.ops != NULL) {
		if (m->sensor.ops->update_medium != NULL)
			m->sensor.ops->update_medium(m->sensor.ctx, dt);
		if (m->sensor.ops->is_valid != NULL)
			sensor_valid = m->sensor.ops->is_valid(m->sensor.ctx);
	}

	/* 3. 中环安全边界巡检（过压/欠压/过温/堵转/传感器掉线） */
	is_running = (m->fsm.state == FOC_STATE_RUNNING);
	require_sensor = is_running && (m->mode != FOC_MODE_OPENLOOP_VOLTAGE);
	foc_monitor_medium_check(&m->monitor, &m->fault, &m->tel,
				 require_sensor ? sensor_valid : true, is_running, dt);

	/* 4. 推进主状态机，状态切换时复位积分器与规划器 */
	changed = foc_fsm_step(&m->fsm, foc_fault_has_fatal(&m->fault), sensor_valid, dt);
	if (changed) {
		foc_real_t total_pos = get_total_mech_pos(m);

		if (m->fsm.state == FOC_STATE_IDLE || m->fsm.state == FOC_STATE_FAULT) {
			foc_current_loop_reset(&m->current_loop);
			foc_speed_pos_loop_reset(&m->speed_pos_loop, total_pos, m->tel.mech_speed);
			m->tel.i_dq_ref.d = FOC_ZERO;
			m->tel.i_dq_ref.q = FOC_ZERO;
		} else if (m->fsm.state == FOC_STATE_RUNNING) {
			foc_speed_pos_loop_reset(&m->speed_pos_loop, total_pos, m->tel.mech_speed);
		}
	}

	/* 5. 外环计算（力矩/速度/位置/阻抗模式） */
	if (m->fsm.state == FOC_STATE_RUNNING) {
		if (m->mode == FOC_MODE_TORQUE_IQ) {
			m->tel.i_dq_ref.d =
			    foc_clamp(m->target_i_dq.d, -m->param.i_max, m->param.i_max);
			m->tel.i_dq_ref.q =
			    foc_clamp(m->target_i_dq.q, -m->param.i_max, m->param.i_max);
		} else if (m->mode == FOC_MODE_SPEED) {
			m->tel.i_dq_ref.d = FOC_ZERO;
			m->tel.i_dq_ref.q = foc_speed_loop_step(&m->speed_pos_loop, m->target_speed,
								m->tel.mech_speed, dt);
		} else if (m->mode == FOC_MODE_POSITION) {
			foc_real_t total_pos = get_total_mech_pos(m);

			m->tel.i_dq_ref.d = FOC_ZERO;
			m->tel.i_dq_ref.q = foc_pos_loop_step(&m->speed_pos_loop, m->target_pos,
							      total_pos, m->tel.mech_speed, dt);
		} else if (m->mode == FOC_MODE_IMPEDANCE) {
			foc_real_t total_pos = get_total_mech_pos(m);
			foc_real_t iq_cmd = m->target_iq_ff +
					    foc_mul(m->imp_kp, m->target_pos - total_pos) +
					    foc_mul(m->imp_kd, m->target_speed - m->tel.mech_speed);

			m->tel.i_dq_ref.d = FOC_ZERO;
			m->tel.i_dq_ref.q = foc_clamp(iq_cmd, -m->param.i_max, m->param.i_max);
		}
	}
}

foc_err_t foc_enable(foc_motor_t *m)
{
	if (m == NULL)
		return FOC_ERR_INVALID_ARG;
	return foc_fsm_request_state(&m->fsm, FOC_STATE_RUNNING);
}

void foc_disable(foc_motor_t *m)
{
	if (m == NULL)
		return;
	(void)foc_fsm_request_state(&m->fsm, FOC_STATE_IDLE);
}

foc_err_t foc_clear_fault(foc_motor_t *m)
{
	if (m == NULL)
		return FOC_ERR_INVALID_ARG;
	foc_fault_clear_all(&m->fault);
	foc_monitor_reset(&m->monitor);
	return foc_fsm_request_state(&m->fsm, FOC_STATE_IDLE);
}

foc_err_t foc_set_mode(foc_motor_t *m, foc_ctrl_mode_t mode)
{
	if (m == NULL)
		return FOC_ERR_INVALID_ARG;
	m->mode = mode;
	return FOC_OK;
}

void foc_set_target_voltage_dq(foc_motor_t *m, foc_real_t ud, foc_real_t uq)
{
	if (m == NULL)
		return;
	m->target_u_dq.d = ud;
	m->target_u_dq.q = uq;
}

void foc_set_target_iq(foc_motor_t *m, foc_real_t iq)
{
	if (m == NULL)
		return;
	m->target_i_dq.d = FOC_ZERO;
	m->target_i_dq.q = iq;
}

void foc_set_target_idq(foc_motor_t *m, foc_real_t id, foc_real_t iq)
{
	if (m == NULL)
		return;
	m->target_i_dq.d = id;
	m->target_i_dq.q = iq;
}

void foc_set_target_speed(foc_motor_t *m, foc_real_t mech_rad_s)
{
	if (m == NULL)
		return;
	m->target_speed = foc_clamp(mech_rad_s, -m->param.speed_max, m->param.speed_max);
}

void foc_set_target_pos(foc_motor_t *m, foc_real_t mech_rad)
{
	if (m == NULL)
		return;
	m->target_pos = mech_rad;
}

void foc_set_impedance(foc_motor_t *m, foc_real_t kp, foc_real_t kd, foc_real_t iq_ff)
{
	if (m == NULL)
		return;
	m->imp_kp = kp;
	m->imp_kd = kd;
	m->target_iq_ff = iq_ff;
}

void foc_set_openloop_voltage(foc_motor_t *m, foc_real_t v_mag, foc_real_t elec_rad_s)
{
	if (m == NULL)
		return;
	m->openloop_v_mag = v_mag;
	m->openloop_elec_speed = elec_rad_s;
}
