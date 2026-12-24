/*
 * controller.c - 单轴 FOC 顶层总控实现（分层模块化快/中环调度与临界区保护）
 */

#include "core/controller.h"
#include <string.h>
#include "core/math_util.h"
#include "core/motor_model.h"
#include "core/transform.h"

/**
 * foc_controller_lock() - 进入可选硬件中断临界区保护（未挂载 hal_time 时退化为空操作）
 * @m: FOC 电机控制实例指针
 *
 * Return: 临界区保存的中断屏蔽键值；未挂载时返回 0
 */
uint32_t foc_controller_lock(const foc_motor_t *m)
{
	if (m != NULL && m->hal_time.ops != NULL && m->hal_time.ops->enter_critical != NULL)
		return m->hal_time.ops->enter_critical(m->hal_time.ctx);
	return 0U;
}

/**
 * foc_controller_unlock() - 退出可选硬件中断临界区保护并恢复中断状态
 * @m: FOC 电机控制实例指针
 * @key: 由 foc_controller_lock() 返回的中断屏蔽键值
 */
void foc_controller_unlock(const foc_motor_t *m, uint32_t key)
{
	if (m != NULL && m->hal_time.ops != NULL && m->hal_time.ops->exit_critical != NULL)
		m->hal_time.ops->exit_critical(m->hal_time.ctx, key);
}

/**
 * lock_irq() - 内部内联封装：进入电机控制器中断临界区
 * @m: FOC 电机控制实例指针
 *
 * Return: 临界区保存的中断屏蔽键值
 */
static inline uint32_t lock_irq(const foc_motor_t *m)
{
	return foc_controller_lock(m);
}

/**
 * unlock_irq() - 内部内联封装：退出电机控制器中断临界区
 * @m: FOC 电机控制实例指针
 * @primask: 由 lock_irq() 返回的中断屏蔽键值
 */
static inline void unlock_irq(const foc_motor_t *m, uint32_t primask)
{
	foc_controller_unlock(m, primask);
}

/**
 * set_pwm_output() - 仅在状态变化时切换逆变器 PWM 硬件输出使能
 * @m: FOC 电机控制实例指针
 * @enable: true 使能 PWM 输出，false 关闭 PWM 输出
 */
static void set_pwm_output(foc_motor_t *m, bool enable)
{
	if (m->pwm_enabled != enable) {
		m->pwm_enabled = enable;
		if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->enable_output != NULL)
			m->hal_pwm.ops->enable_output(m->hal_pwm.ctx, enable);
	}
}

/**
 * apply_zero_duty() - 将三相占空比置为 50% 零矢量并清零遥测输出电压
 * @m: FOC 电机控制实例指针
 */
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

/**
 * get_current_mech_pos() - 从当前遥测字段组合并规范化多圈机械位置
 * @m: FOC 电机控制实例指针
 *
 * Return: 规范化后的当前多圈机械位置
 */
static foc_pos_t get_current_mech_pos(const foc_motor_t *m)
{
	return foc_pos_make(m->tel.mech_turns, m->tel.mech_angle);
}

/* ==================== 快环内部子阶段 ==================== */

/**
 * fast_sample_adc() - 在快环中采样三相相电流与直流母线电压并写入遥测
 * @m: FOC 电机控制实例指针
 */
static void fast_sample_adc(foc_motor_t *m)
{
	if (m->hal_adc.ops == NULL)
		return;
	if (m->hal_adc.ops->get_phase_currents != NULL)
		(void)m->hal_adc.ops->get_phase_currents(m->hal_adc.ctx, m->tel.svm_sector,
							 &m->tel.i_abc);
	if (m->hal_adc.ops->get_vbus != NULL)
		m->tel.v_bus = m->hal_adc.ops->get_vbus(m->hal_adc.ctx);
}

/**
 * fast_update_sensor() - 在快环中更新角度传感器或无感观测器并刷新遥测角度与转速
 * @m: FOC 电机控制实例指针
 * @dt: 快环时间步长 (s)
 */
static void fast_update_sensor(foc_motor_t *m, foc_real_t dt)
{
	if (m->sensor.ops == NULL)
		return;

	if (m->sensor.ops->update_fast != NULL) {
		foc_obs_input_t obs_in = {
		    .u_ab = m->tel.u_ab, .i_ab = m->tel.i_ab, .v_bus = m->tel.v_bus};

		m->sensor.ops->update_fast(m->sensor.ctx, &obs_in, dt);
	}
	if (m->sensor.ops->get_elec_angle != NULL)
		m->tel.elec_angle = m->sensor.ops->get_elec_angle(m->sensor.ctx);
	if (m->sensor.ops->get_elec_speed != NULL) {
		foc_real_t pp =
		    (m->param.pole_pairs > 0U) ? FOC_FROM_INT(m->param.pole_pairs) : FOC_ONE;

		m->tel.elec_speed = m->sensor.ops->get_elec_speed(m->sensor.ctx);
		m->tel.mech_speed = foc_div(m->tel.elec_speed, pp);
	}
	if (m->sensor.ops->get_mech_angle != NULL)
		m->tel.mech_angle = m->sensor.ops->get_mech_angle(m->sensor.ctx);
	if (m->sensor.ops->get_mech_turns != NULL)
		m->tel.mech_turns = m->sensor.ops->get_mech_turns(m->sensor.ctx);
}

/**
 * fast_run_direct_calib() - 处理快环直接接管输出的离线校准状态（ADC 零偏/电机辨识/编码器对齐）
 * @m: FOC 电机控制实例指针
 * @st: 当前处于离线校准的状态枚举值
 * @dt: 快环时间步长 (s)
 */
static void fast_run_direct_calib(foc_motor_t *m, foc_state_t st, foc_real_t dt)
{
	foc_ab_t u_ab_ov = {FOC_ZERO, FOC_ZERO};
	bool use_ov = false;

	if (m->calib_hook != NULL)
		m->calib_hook(m->calib_ctx, st, &m->tel, &u_ab_ov, &use_ov, dt);

	if (use_ov) {
		set_pwm_output(m, true);
		m->tel.u_ab = u_ab_ov;
		(void)foc_svpwm_calc(&m->svpwm_cfg, &m->tel.u_ab, m->tel.v_bus, &m->tel.duty,
				     &m->tel.svm_sector);
		if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->set_duty != NULL)
			m->hal_pwm.ops->set_duty(m->hal_pwm.ctx, &m->tel.duty);
	} else {
		set_pwm_output(m, false);
		apply_zero_duty(m);
	}
}

/**
 * fast_compute_voltage() - 按当前运行态与控制模式计算目标静止电压矢量 u_ab 及死区补偿参考电流
 * @m: FOC 电机控制实例指针
 * @st: 当前状态机运行状态
 * @dt: 快环时间步长 (s)
 * @dt_comp_i_abc: 输出用于死区补偿的三相电流参考指针 (A)
 */
static void fast_compute_voltage(foc_motor_t *m, foc_state_t st, foc_real_t dt,
				 foc_abc_t *dt_comp_i_abc)
{
	foc_real_t ctrl_angle = m->tel.elec_angle;
	foc_real_t sin_t, cos_t;
#if FOC_ENABLE_MOTOR_MODEL
	foc_real_t i_max_eff = m->param.i_max;

#if FOC_ENABLE_THERMAL_DERATING
	i_max_eff = foc_mul(i_max_eff, m->monitor.thermal_derate_scale);
#endif
#endif

	*dt_comp_i_abc = m->tel.i_abc;

	if (st == FOC_STATE_ALIGN) {
		ctrl_angle = FOC_ZERO;
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		m->tel.u_dq.d = m->fsm.cfg.align_voltage;
		m->tel.u_dq.q = FOC_ZERO;
#if FOC_ENABLE_MOTOR_MODEL
		foc_motor_model_limit_vdq(&m->param, i_max_eff, FOC_ZERO, m->tel.v_bus,
					  &m->tel.u_dq);
#endif
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
		return;
	}

	if (st == FOC_STATE_OPENLOOP_START) {
		m->fsm.openloop_angle =
		    foc_wrap_2pi(m->fsm.openloop_angle + foc_mul(m->fsm.openloop_speed, dt));
		ctrl_angle = m->fsm.openloop_angle;
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q = m->fsm.cfg.openloop_iq;
#if FOC_ENABLE_CURRENT_LOOP
		if (!m->use_voltage_model) {
			foc_ctrl_path_step_current(&m->ctrl, &m->param, &m->tel.i_dq_ref,
						   &m->tel.i_dq, m->fsm.openloop_speed,
						   m->tel.v_bus, dt, &m->tel.u_dq);
		} else
#endif
		{
#if FOC_ENABLE_MOTOR_MODEL
			foc_motor_model_calc_vdq(&m->param, &m->tel.i_dq_ref, m->fsm.openloop_speed,
						 m->tel.v_bus, &m->tel.u_dq);
#else
			m->tel.u_dq.d = FOC_ZERO;
			m->tel.u_dq.q = foc_mul(m->param.rs, m->tel.i_dq_ref.q);
#endif
		}
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
		return;
	}

	if (st == FOC_STATE_RUNNING && m->mode == FOC_MODE_OPENLOOP_VOLTAGE) {
		m->openloop_angle =
		    foc_wrap_2pi(m->openloop_angle + foc_mul(m->openloop_elec_speed, dt));
		ctrl_angle = m->openloop_angle;
		foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
		foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);
		m->tel.u_dq.d = FOC_ZERO;
		m->tel.u_dq.q = m->openloop_v_mag;
#if FOC_ENABLE_MOTOR_MODEL
		/* 开环电压拉转同样受电机稳态阻抗与反电动势包络保护，防止低速过流烧管 */
		foc_motor_model_limit_vdq(&m->param, i_max_eff, m->openloop_elec_speed,
					  m->tel.v_bus, &m->tel.u_dq);
#endif
		foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
		return;
	}

	/* 常规闭环运行（含 FOC_STATE_CALIB_ANTICOG 齿槽表标定时的位置-电流闭环） */
	foc_sin_cos(ctrl_angle, &sin_t, &cos_t);
	foc_park(&m->tel.i_ab, sin_t, cos_t, &m->tel.i_dq);

	if (st == FOC_STATE_RUNNING && m->mode == FOC_MODE_VOLTAGE_DQ) {
		m->tel.u_dq = m->target_u_dq;
#if FOC_ENABLE_MOTOR_MODEL
		/* 电压直驱模式：按当前电角速度反电动势与稳态阻抗包络限幅，低速防过流、高速不误限速
		 */
		foc_motor_model_limit_vdq(&m->param, i_max_eff, m->tel.elec_speed, m->tel.v_bus,
					  &m->tel.u_dq);
#endif
	} else {
		foc_dq_t i_ref_eff = m->tel.i_dq_ref;

#if FOC_ENABLE_COMP
		/* 齿槽自标定期间屏蔽旧齿槽前馈，防止自激叠加 */
		if (st == FOC_STATE_RUNNING) {
			foc_real_t iq_ff = foc_comp_calc_total_iq_ff(
			    &m->comp, m->tel.mech_angle, m->tel.mech_speed, m->tel.i_dq_ref.q);

			i_ref_eff.q =
			    foc_clamp(i_ref_eff.q + iq_ff, -m->param.i_max, m->param.i_max);
		}
#endif
#if FOC_ENABLE_CURRENT_LOOP
		if (!m->use_voltage_model) {
			foc_ctrl_path_step_current(&m->ctrl, &m->param, &i_ref_eff, &m->tel.i_dq,
						   m->tel.elec_speed, m->tel.v_bus, dt,
						   &m->tel.u_dq);
#if FOC_ENABLE_HARMONIC_PR
			if (m->hpr_d.enabled || m->hpr_q.enabled) {
				foc_real_t v_lim =
				    foc_motor_model_vbus_limit(&m->param, m->tel.v_bus);

				m->tel.u_dq.d += foc_harmonic_pr_step(
				    &m->hpr_d, i_ref_eff.d - m->tel.i_dq.d, m->tel.elec_speed, dt);
				m->tel.u_dq.q += foc_harmonic_pr_step(
				    &m->hpr_q, i_ref_eff.q - m->tel.i_dq.q, m->tel.elec_speed, dt);
				if (v_lim > FOC_ZERO)
					foc_vec_limit(&m->tel.u_dq.d, &m->tel.u_dq.q, v_lim);
			}
#endif
		} else
#endif
		{
#if FOC_ENABLE_MOTOR_MODEL
			/* 无电流环电压型 FOC：由 PMSM
			 * 稳态模型解析计算前馈电压，无缝复用全部外环与补偿 */
			foc_motor_model_calc_vdq(&m->param, &i_ref_eff, m->tel.elec_speed,
						 m->tel.v_bus, &m->tel.u_dq);
			/* 若硬件未挂载相电流采样，同步用稳态模型估算 i_dq 供遥测与母线电流估算使用
			 */
			if (m->hal_adc.ops == NULL || m->hal_adc.ops->get_phase_currents == NULL)
				foc_motor_model_est_idq(&m->param, &m->tel.u_dq, m->tel.elec_speed,
							&m->tel.i_dq);
#else
			m->tel.u_dq.d = foc_mul(m->param.rs, i_ref_eff.d);
			m->tel.u_dq.q = foc_mul(m->param.rs, i_ref_eff.q);
#endif
		}

#if FOC_ENABLE_COMP
		/* 可选使用参考电流方向进行死区补偿，避免轻载采样噪声引起过零抖动 */
		if (m->comp.deadtime.enabled && m->comp.deadtime.use_ref_current) {
			foc_ab_t i_ref_ab;

			foc_inv_park(&i_ref_eff, sin_t, cos_t, &i_ref_ab);
			foc_inv_clarke(&i_ref_ab, dt_comp_i_abc);
		}
#endif
	}

	foc_inv_park(&m->tel.u_dq, sin_t, cos_t, &m->tel.u_ab);
}

/* ==================== 中环内部子阶段 ==================== */

/**
 * medium_sample_slow_and_estimate() - 在中环中采样温度、执行电阻温补并估算直流母线电流
 * @m: FOC 电机控制实例指针
 */
static void medium_sample_slow_and_estimate(foc_motor_t *m)
{
	if (m->hal_adc.ops != NULL) {
		if (m->hal_adc.ops->get_temp_mos != NULL)
			m->tel.temp_mos = m->hal_adc.ops->get_temp_mos(m->hal_adc.ctx);
		if (m->hal_adc.ops->get_temp_motor != NULL) {
			m->tel.temp_motor = m->hal_adc.ops->get_temp_motor(m->hal_adc.ctx);
#if FOC_ENABLE_RS_TEMP_COMP
			if (m->rs_nominal > FOC_ZERO) {
				/*
				 * 铜绕组电阻温度在线补偿：Rs(T) = Rs0 * [1 + 0.00393 * (T - T_ref)]
				 * 温差限幅 [-60, +160] °C，倍率限幅
				 * [0.75, 1.65]，防传感器异常拉偏电阻。
				 */
				foc_real_t dt_c = foc_clamp(m->tel.temp_motor - m->rs_temp_ref,
							    FOC_R(-60.0), FOC_R(160.0));
				foc_real_t scale =
				    foc_clamp(FOC_ONE + foc_mul(FOC_R(0.00393), dt_c), FOC_R(0.75),
					      FOC_R(1.65));

				m->rs_effective = foc_mul(m->rs_nominal, scale);
				m->param.rs = m->rs_effective;
			}
#endif
		}
	}

	/*
	 * 基于三相功率守恒估算直流母线电流：I_bus ~= (1.5 * ud / v_bus) * id + (1.5 * uq / v_bus) *
	 * iq 先除 v_bus 得到有界调制系数，避免高电压大功率下 ud*id + uq*iq 在 IQ20 定点中溢出。
	 */
	if (m->tel.v_bus > FOC_R(1.0) && m->pwm_enabled) {
		foc_real_t inv_vbus = foc_div(FOC_R(1.5), m->tel.v_bus);
		foc_real_t k_d = foc_mul(m->tel.u_dq.d, inv_vbus);
		foc_real_t k_q = foc_mul(m->tel.u_dq.q, inv_vbus);

		m->tel.i_bus_est = foc_mul(k_d, m->tel.i_dq.d) + foc_mul(k_q, m->tel.i_dq.q);
	} else {
		m->tel.i_bus_est = FOC_ZERO;
	}
}

/**
 * reset_iq_notches() - 将两级 q 轴电流指令陷波器状态复位至指定初值
 * @m: FOC 电机控制实例指针
 * @init_iq: 陷波器复位初始电流值 (A)
 */
static void reset_iq_notches(foc_motor_t *m, foc_real_t init_iq)
{
#if FOC_ENABLE_NOTCH
	foc_notch_reset(&m->iq_notch[0], init_iq);
	foc_notch_reset(&m->iq_notch[1], init_iq);
#else
	(void)m;
	(void)init_iq;
#endif
}

/**
 * medium_on_state_change() - 响应状态机迁移事件并复位对应的控制环路、陷波器或传感器状态
 * @m: FOC 电机控制实例指针
 */
static void medium_on_state_change(foc_motor_t *m)
{
	foc_pos_t cur_pos = get_current_mech_pos(m);

	if (m->fsm.state == FOC_STATE_IDLE || m->fsm.state == FOC_STATE_FAULT) {
		foc_ctrl_path_reset(&m->ctrl, &cur_pos, m->tel.mech_speed);
		reset_iq_notches(m, FOC_ZERO);
#if FOC_ENABLE_HARMONIC_PR
		foc_harmonic_pr_reset(&m->hpr_d);
		foc_harmonic_pr_reset(&m->hpr_q);
#endif
		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q = FOC_ZERO;
	} else if (m->fsm.state == FOC_STATE_ALIGN) {
		if (m->sensor.ops != NULL && m->sensor.ops->reset != NULL)
			m->sensor.ops->reset(m->sensor.ctx, FOC_ZERO);
	} else if (m->fsm.state == FOC_STATE_RUNNING || m->fsm.state == FOC_STATE_CALIB_ANTICOG) {
		if (!m->pwm_enabled)
			foc_ctrl_path_preload_current(&m->ctrl, &m->param, m->tel.elec_speed);
		foc_ctrl_path_reset_outer(&m->ctrl, &cur_pos, m->tel.mech_speed);
		reset_iq_notches(m, FOC_ZERO);
	}
}

/**
 * medium_run_outer_loop() - 执行中环外环控制（速度/位置/阻抗）、陷波滤波、再生限流、MTPA 与热降额
 * @m: FOC 电机控制实例指针
 * @dt: 中环时间步长 (s)
 */
static void medium_run_outer_loop(foc_motor_t *m, foc_real_t dt)
{
	foc_pos_t cur_pos = get_current_mech_pos(m);

	if (m->fsm.state == FOC_STATE_CALIB_ANTICOG) {
		foc_pos_t cal_pos = cur_pos;
		bool use_cal_pos = false;

		if (m->calib_med_hook != NULL)
			m->calib_med_hook(m->calib_ctx, m->fsm.state, &m->tel, &cal_pos,
					  &use_cal_pos, dt);
		if (use_cal_pos) {
			m->tel.i_dq_ref.d = FOC_ZERO;
			m->tel.i_dq_ref.q = foc_ctrl_path_step_pos(&m->ctrl, &cal_pos, &cur_pos,
								   m->tel.mech_speed, false, dt);
		}
		return;
	}

	if (m->fsm.state != FOC_STATE_RUNNING)
		return;

	/* 运行态切换模式时执行无扰切换：对齐轨迹与外环积分状态 */
	if (m->mode_changed) {
		m->mode_changed = false;
		foc_ctrl_path_reset_outer(&m->ctrl, &cur_pos, m->tel.mech_speed);
		reset_iq_notches(m, m->tel.i_dq_ref.q);
	}

	switch (m->mode) {
	case FOC_MODE_DISABLED:
		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q = FOC_ZERO;
		break;
	case FOC_MODE_TORQUE_IQ:
		m->tel.i_dq_ref.d = foc_clamp(m->target_i_dq.d, -m->param.i_max, m->param.i_max);
		m->tel.i_dq_ref.q = foc_clamp(m->target_i_dq.q, -m->param.i_max, m->param.i_max);
		break;
	case FOC_MODE_SPEED:
		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q =
		    foc_ctrl_path_step_speed(&m->ctrl, m->target_speed, m->tel.mech_speed, dt);
		break;
	case FOC_MODE_POSITION:
		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q = foc_ctrl_path_step_pos(&m->ctrl, &m->target_pos, &cur_pos,
							   m->tel.mech_speed, true, dt);
		break;
	case FOC_MODE_IMPEDANCE: {
		foc_real_t iq_cmd = foc_ctrl_path_step_impedance(
		    &m->ctrl, &m->target_pos, &cur_pos, m->target_speed, m->tel.mech_speed,
		    m->imp_kp, m->imp_kd, m->target_iq_ff);

		m->tel.i_dq_ref.d = FOC_ZERO;
		m->tel.i_dq_ref.q = foc_clamp(iq_cmd, -m->param.i_max, m->param.i_max);
		break;
	}
	default:
		break;
	}

#if FOC_ENABLE_NOTCH
	/* 闭环外环模式（速度/位置/阻抗）可选经过 2 级机械谐振二阶陷波器滤波 */
	if (m->mode == FOC_MODE_SPEED || m->mode == FOC_MODE_POSITION ||
	    m->mode == FOC_MODE_IMPEDANCE) {
		foc_real_t iq_f = foc_notch_step(&m->iq_notch[0], m->tel.i_dq_ref.q);

		iq_f = foc_notch_step(&m->iq_notch[1], iq_f);
		m->tel.i_dq_ref.q = foc_clamp(iq_f, -m->param.i_max, m->param.i_max);
	}
#endif

#if FOC_ENABLE_REGEN_LIMIT
	/*
	 * 直流母线再生制动过压主动限流：
	 * 当母线电压超过起始阈值且处于发电制动象限（iq * speed < 0）时，
	 * 线性收窄发电转矩电流，平滑抑制母线泵升，避免直接触发硬过压停机。
	 */
	if (m->monitor.cfg.v_bus_max > FOC_R(4.0) &&
	    (m->mode == FOC_MODE_TORQUE_IQ || m->mode == FOC_MODE_SPEED ||
	     m->mode == FOC_MODE_POSITION || m->mode == FOC_MODE_IMPEDANCE)) {
		foc_real_t v_start = m->monitor.cfg.v_bus_regen_start;

		if (v_start <= FOC_ZERO || v_start >= m->monitor.cfg.v_bus_max)
			v_start = m->monitor.cfg.v_bus_max - FOC_R(2.0);
		if (m->tel.v_bus > v_start &&
		    ((m->tel.i_dq_ref.q > FOC_ZERO && m->tel.mech_speed < FOC_ZERO) ||
		     (m->tel.i_dq_ref.q < FOC_ZERO && m->tel.mech_speed > FOC_ZERO))) {
			foc_real_t span = m->monitor.cfg.v_bus_max - v_start;
			foc_real_t scale =
			    (span > FOC_R(0.1))
				? foc_clamp(foc_div(m->monitor.cfg.v_bus_max - m->tel.v_bus, span),
					    FOC_ZERO, FOC_ONE)
				: FOC_ZERO;

			m->tel.i_dq_ref.q = foc_mul(m->tel.i_dq_ref.q, scale);
		}
	}
#endif

#if FOC_ENABLE_MTPA
	/*
	 * 内置式永磁电机（IPMSM, Lq > Ld）MTPA 最大转矩电流比解析分配（零浮点、防小 dL 除零）：
	 *  k = (Lq - Ld) / psi_f,  id* = -2 * (k * iq) * iq / (1 + sqrt(1 + (2 * k * iq)^2))
	 * 表贴式电机（Lq <= Ld）自动零开销旁路保持 id = 0。
	 */
	if ((m->mode == FOC_MODE_SPEED || m->mode == FOC_MODE_POSITION ||
	     m->mode == FOC_MODE_IMPEDANCE) &&
	    m->param.lq > m->param.ld + FOC_R(0.00001) && m->param.flux_linkage > FOC_R(0.0001)) {
		foc_real_t iq = m->tel.i_dq_ref.q;
		foc_real_t k = foc_div(m->param.lq - m->param.ld, m->param.flux_linkage);
		foc_real_t two_k_iq = foc_mul(FOC_R(2.0), foc_mul(k, iq));
		foc_real_t denom = FOC_ONE + foc_hypot(FOC_ONE, two_k_iq);
		foc_real_t id_mtpa = -foc_div(foc_mul(two_k_iq, iq), denom);

		m->tel.i_dq_ref.d = id_mtpa;
		(void)foc_vec_limit(&m->tel.i_dq_ref.d, &m->tel.i_dq_ref.q, m->param.i_max);
	}
#endif

#if FOC_ENABLE_THERMAL_DERATING
	/* 功率管/电机绕组温升软降额：超温前线性收窄合成电流上限，平滑降温防突断力矩 */
	if (m->monitor.thermal_derate_scale < FOC_ONE &&
	    (m->mode == FOC_MODE_TORQUE_IQ || m->mode == FOC_MODE_SPEED ||
	     m->mode == FOC_MODE_POSITION || m->mode == FOC_MODE_IMPEDANCE)) {
		foc_real_t i_eff_max = foc_mul(m->param.i_max, m->monitor.thermal_derate_scale);

		(void)foc_vec_limit(&m->tel.i_dq_ref.d, &m->tel.i_dq_ref.q, i_eff_max);
	}
#endif
}

/* ==================== 公共初始化与调度入口 ==================== */

/**
 * foc_controller_default_cfg() - 填充单轴 FOC 顶层控制器的默认安全配置参数
 * @cfg: 待初始化的控制器配置结构体指针
 */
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

/**
 * foc_controller_init() - 初始化单轴 FOC 控制器、各内部子模块及已挂载硬件接口
 * @m: 待初始化的 FOC 电机控制实例指针
 * @cfg: 控制器配置指针（包含电机参数、HAL 及传感器接口）
 *
 * Return: FOC_OK 表示初始化成功，FOC_ERR_INVALID_ARG 表示参数为空，
 *         或返回底层 PWM/ADC/传感器 init 回调的错误码
 */
foc_err_t foc_controller_init(foc_motor_t *m, const foc_controller_cfg_t *cfg)
{
	if (m == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(m, 0, sizeof(*m));

	m->param = cfg->motor_param;
#if FOC_ENABLE_RS_TEMP_COMP
	m->rs_nominal = m->param.rs;
	m->rs_temp_ref = FOC_R(25.0);
	m->rs_effective = m->param.rs;
#endif
	m->svpwm_cfg = cfg->svpwm_cfg;
	m->hal_pwm = cfg->hal_pwm;
	m->hal_adc = cfg->hal_adc;
	m->hal_time = cfg->hal_time;
	m->sensor = cfg->sensor;

	foc_comp_init(&m->comp);
	foc_ctrl_path_init(&m->ctrl, &m->param);
#if FOC_ENABLE_NOTCH
	foc_notch_init(&m->iq_notch[0]);
	foc_notch_init(&m->iq_notch[1]);
#endif
#if FOC_ENABLE_HARMONIC_PR
	foc_harmonic_pr_init(&m->hpr_d, 6U, FOC_R(1.0), FOC_R(30.0), FOC_R(2.0));
	foc_harmonic_pr_init(&m->hpr_q, 6U, FOC_R(1.0), FOC_R(30.0), FOC_R(2.0));
#endif
	foc_fsm_init(&m->fsm, &cfg->fsm_cfg);
	foc_fault_init(&m->fault);
	foc_monitor_init(&m->monitor, &cfg->monitor_cfg);
#if FOC_ENABLE_BLACKBOX
	foc_blackbox_init(&m->blackbox, 1U, 0U);
#endif

	m->mode = FOC_MODE_TORQUE_IQ;
	m->use_voltage_model = (FOC_ENABLE_CURRENT_LOOP == 0);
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

/**
 * foc_controller_set_rs_nominal() - 在临界区保护下设置电机标称相电阻及温度补偿基准温度
 * @m: FOC 电机控制实例指针
 * @rs_ohm: 基准温度下的标称相电阻 (Ohm)，需大于 0
 * @ref_temp_c: 标称相电阻对应的参考温度 (°C)
 */
void foc_controller_set_rs_nominal(foc_motor_t *m, foc_real_t rs_ohm, foc_real_t ref_temp_c)
{
	uint32_t key;

	if (m == NULL || rs_ohm <= FOC_ZERO)
		return;
	key = lock_irq(m);
	m->param.rs = rs_ohm;
#if FOC_ENABLE_RS_TEMP_COMP
	m->rs_nominal = rs_ohm;
	m->rs_temp_ref = ref_temp_c;
	m->rs_effective = rs_ohm;
#else
	(void)ref_temp_c;
#endif
	unlock_irq(m, key);
}

/**
 * foc_controller_get_rs_effective() - 获取当前生效的电机相电阻（启用温补时返回温补后阻值）
 * @m: FOC 电机控制实例指针
 *
 * Return: 当前生效相电阻 (Ohm)；m 为 NULL 时返回 0
 */
foc_real_t foc_controller_get_rs_effective(const foc_motor_t *m)
{
	if (m == NULL)
		return FOC_ZERO;
#if FOC_ENABLE_RS_TEMP_COMP
	return m->rs_effective;
#else
	return m->param.rs;
#endif
}

/**
 * foc_controller_set_voltage_model() - 切换内环工作在无电流环稳态电压模型或电流闭环模式
 * @m: FOC 电机控制实例指针
 * @enable: true 启用无电流环稳态电压模型，false 使用电流闭环（仅在编译启用电流环时生效）
 */
void foc_controller_set_voltage_model(foc_motor_t *m, bool enable)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
#if FOC_ENABLE_CURRENT_LOOP
	m->use_voltage_model = enable;
#else
	(void)enable;
	m->use_voltage_model = true;
#endif
	unlock_irq(m, key);
}

/**
 * foc_controller_set_calib_hook() - 注册快环离线校准钩子函数及其上下文指针
 * @m: FOC 电机控制实例指针
 * @hook: 快环校准回调函数指针（传 NULL 以注销）
 * @ctx: 传递给校准回调的上下文指针
 */
void foc_controller_set_calib_hook(foc_motor_t *m, foc_calib_fast_hook_t hook, void *ctx)
{
	if (m == NULL)
		return;
	m->calib_hook = hook;
	m->calib_ctx = ctx;
}

/**
 * foc_controller_set_calib_medium_hook() - 注册中环校准钩子函数（如齿槽自标定）及其上下文指针
 * @m: FOC 电机控制实例指针
 * @hook: 中环校准回调函数指针（传 NULL 以注销）
 * @ctx: 传递给校准回调的上下文指针
 */
void foc_controller_set_calib_medium_hook(foc_motor_t *m, foc_calib_medium_hook_t hook, void *ctx)
{
	if (m == NULL)
		return;
	m->calib_med_hook = hook;
	m->calib_ctx = ctx;
}

/**
 * foc_controller_get_telemetry() - 在临界区保护下原子拷贝当前电机实时遥测快照
 * @m: FOC 电机控制实例指针
 * @out: 输出遥测结构体指针
 */
void foc_controller_get_telemetry(const foc_motor_t *m, foc_telemetry_t *out)
{
	uint32_t key;

	if (m == NULL || out == NULL)
		return;
	key = lock_irq(m);
	*out = m->tel;
	unlock_irq(m, key);
}

/**
 * foc_controller_fast_tick() - 执行 FOC 快环周期任务（采样、保护、观测器、内环、SVPWM 与死区补偿）
 * @m: FOC 电机控制实例指针
 * @dt: 快环执行周期 (s)，需大于 0
 */
void foc_controller_fast_tick(foc_motor_t *m, foc_real_t dt)
{
	foc_state_t st;
	foc_abc_t dt_comp_i;

	if (m == NULL || dt <= FOC_ZERO)
		return;

	/* 1. 电流/母线采样与瞬时过流硬保护 */
	fast_sample_adc(m);
	foc_monitor_fast_check(&m->monitor, &m->fault, &m->tel.i_abc);
	if (foc_fault_has_fatal(&m->fault)) {
		foc_fsm_force_fault(&m->fsm);
		set_pwm_output(m, false);
		apply_zero_duty(m);
#if FOC_ENABLE_BLACKBOX
		foc_blackbox_record(&m->blackbox, &m->tel, foc_fault_get_latched(&m->fault), true);
#endif
		return;
	}

	/* 2. Clarke 变换与电角度传感器更新 */
	foc_clarke_3ph(&m->tel.i_abc, &m->tel.i_ab);
	fast_update_sensor(m, dt);

	/* 3. 状态分发与母线瞬时超压/飞车高阻态测速/禁用模式临时抑止 */
	st = m->fsm.state;
	if (st == FOC_STATE_IDLE || st == FOC_STATE_FAULT || st == FOC_STATE_FLYING_START ||
	    m->monitor.ov_temp_inhibit ||
	    (st == FOC_STATE_RUNNING && m->mode == FOC_MODE_DISABLED)) {
		set_pwm_output(m, false);
		apply_zero_duty(m);
#if FOC_ENABLE_BLACKBOX
		foc_blackbox_record(&m->blackbox, &m->tel, foc_fault_get_latched(&m->fault),
				    foc_fault_has_fatal(&m->fault));
#endif
		return;
	}

	if (st == FOC_STATE_CALIB_OFFSET || st == FOC_STATE_CALIB_MOTOR ||
	    st == FOC_STATE_CALIB_ENCODER) {
		fast_run_direct_calib(m, st, dt);
		return;
	}

	/* 4. 电压矢量计算、SVPWM 调制与死区补偿输出 */
	set_pwm_output(m, true);
	fast_compute_voltage(m, st, dt, &dt_comp_i);
	(void)foc_svpwm_calc(&m->svpwm_cfg, &m->tel.u_ab, m->tel.v_bus, &m->tel.duty,
			     &m->tel.svm_sector);
	foc_svpwm_deadtime_comp(&m->svpwm_cfg, &dt_comp_i, &m->tel.duty);

	if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->set_duty != NULL)
		m->hal_pwm.ops->set_duty(m->hal_pwm.ctx, &m->tel.duty);
#if FOC_ENABLE_BLACKBOX
	foc_blackbox_record(&m->blackbox, &m->tel, foc_fault_get_latched(&m->fault),
			    foc_fault_has_fatal(&m->fault));
#endif
}

/**
 * foc_controller_medium_tick() - 执行 FOC 中环周期任务（慢速采样、监控、状态机推进与外环控制）
 * @m: FOC 电机控制实例指针
 * @dt: 中环执行周期 (s)，需大于 0
 */
void foc_controller_medium_tick(foc_motor_t *m, foc_real_t dt)
{
	bool sensor_valid = true;
	bool is_running, require_sensor;
	foc_real_t follow_err = FOC_ZERO;

	if (m == NULL || dt <= FOC_ZERO)
		return;

	medium_sample_slow_and_estimate(m);

	if (m->sensor.ops != NULL) {
		if (m->sensor.ops->update_medium != NULL)
			m->sensor.ops->update_medium(m->sensor.ctx, dt);
		if (m->sensor.ops->is_valid != NULL)
			sensor_valid = m->sensor.ops->is_valid(m->sensor.ctx);
	}

	is_running = (m->fsm.state == FOC_STATE_RUNNING || m->fsm.state == FOC_STATE_CALIB_ANTICOG);
	require_sensor = is_running && (m->mode != FOC_MODE_OPENLOOP_VOLTAGE);
	if (m->fsm.state == FOC_STATE_RUNNING && m->mode == FOC_MODE_POSITION)
		follow_err = foc_ctrl_path_get_pos_err(&m->ctrl);

	foc_monitor_medium_check(&m->monitor, &m->fault, &m->tel, follow_err,
				 require_sensor ? sensor_valid : true, is_running, dt);

	m->fsm.coasting_elec_speed = m->tel.elec_speed;
	if (foc_fsm_step(&m->fsm, foc_fault_has_fatal(&m->fault), sensor_valid, dt))
		medium_on_state_change(m);

	medium_run_outer_loop(m, dt);
}

/* ==================== 线程/中断安全用户控制 API ==================== */

/**
 * foc_enable() - 请求使能电机并切换至运行态（中断安全）
 * @m: FOC 电机控制实例指针
 *
 * Return: FOC_OK 表示请求已接收，FOC_ERR_INVALID_ARG 表示指针为空，
 *         FOC_ERR_FAULT 表示当前存在未清除故障
 */
foc_err_t foc_enable(foc_motor_t *m)
{
	uint32_t key;
	foc_err_t err;

	if (m == NULL)
		return FOC_ERR_INVALID_ARG;
	key = lock_irq(m);
	err = foc_fsm_request_state(&m->fsm, FOC_STATE_RUNNING);
	unlock_irq(m, key);
	return err;
}

/**
 * foc_disable() - 请求禁用电机并切换回 IDLE 待机态（中断安全）
 * @m: FOC 电机控制实例指针
 */
void foc_disable(foc_motor_t *m)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	(void)foc_fsm_request_state(&m->fsm, FOC_STATE_IDLE);
	unlock_irq(m, key);
}

/**
 * foc_clear_fault() - 清除所有故障标志、复位监控器并请求返回 IDLE 状态（中断安全）
 * @m: FOC 电机控制实例指针
 *
 * Return: FOC_OK 表示清除成功，FOC_ERR_INVALID_ARG 表示指针为空
 */
foc_err_t foc_clear_fault(foc_motor_t *m)
{
	uint32_t key;
	foc_err_t err;

	if (m == NULL)
		return FOC_ERR_INVALID_ARG;
	key = lock_irq(m);
	foc_fault_clear_all(&m->fault);
	foc_monitor_reset(&m->monitor);
	err = foc_fsm_request_state(&m->fsm, FOC_STATE_IDLE);
	unlock_irq(m, key);
	return err;
}

/**
 * foc_set_mode() - 切换 FOC 控制模式并标记无扰切换标志（中断安全）
 * @m: FOC 电机控制实例指针
 * @mode: 目标控制模式枚举值
 *
 * Return: FOC_OK 表示设置成功，FOC_ERR_INVALID_ARG 表示指针为空
 */
foc_err_t foc_set_mode(foc_motor_t *m, foc_ctrl_mode_t mode)
{
	uint32_t key;

	if (m == NULL)
		return FOC_ERR_INVALID_ARG;
	key = lock_irq(m);
	if (m->mode != mode) {
		m->mode = mode;
		m->mode_changed = true;
	}
	unlock_irq(m, key);
	return FOC_OK;
}

/**
 * foc_set_target_voltage_dq() - 设置电压直驱模式的目标 d/q 轴电压指令（中断安全）
 * @m: FOC 电机控制实例指针
 * @ud: 目标 d 轴电压 (V)
 * @uq: 目标 q 轴电压 (V)
 */
void foc_set_target_voltage_dq(foc_motor_t *m, foc_real_t ud, foc_real_t uq)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	m->target_u_dq.d = ud;
	m->target_u_dq.q = uq;
	unlock_irq(m, key);
}

/**
 * foc_set_target_iq() - 设置力矩模式的目标 q 轴电流指令并将 d 轴指令清零（中断安全）
 * @m: FOC 电机控制实例指针
 * @iq: 目标 q 轴电流 (A)
 */
void foc_set_target_iq(foc_motor_t *m, foc_real_t iq)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	m->target_i_dq.d = FOC_ZERO;
	m->target_i_dq.q = iq;
	unlock_irq(m, key);
}

/**
 * foc_set_target_idq() - 同时设置力矩模式的目标 d/q 轴电流指令（中断安全）
 * @m: FOC 电机控制实例指针
 * @id: 目标 d 轴电流 (A)
 * @iq: 目标 q 轴电流 (A)
 */
void foc_set_target_idq(foc_motor_t *m, foc_real_t id, foc_real_t iq)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	m->target_i_dq.d = id;
	m->target_i_dq.q = iq;
	unlock_irq(m, key);
}

/**
 * foc_set_target_speed() - 设置目标机械角速度并按电机最大转速限幅（中断安全）
 * @m: FOC 电机控制实例指针
 * @mech_rad_s: 目标机械角速度 (rad/s)，限幅在 [-speed_max, speed_max]
 */
void foc_set_target_speed(foc_motor_t *m, foc_real_t mech_rad_s)
{
	uint32_t key;
	foc_real_t spd;

	if (m == NULL)
		return;
	spd = foc_clamp(mech_rad_s, -m->param.speed_max, m->param.speed_max);
	key = lock_irq(m);
	m->target_speed = spd;
	unlock_irq(m, key);
}

/**
 * foc_set_target_pos() - 以连续机械弧度设置目标位置（内部转换为多圈位置）
 * @m: FOC 电机控制实例指针
 * @mech_rad: 目标机械位置 (rad)
 */
void foc_set_target_pos(foc_motor_t *m, foc_real_t mech_rad)
{
	foc_pos_t pos = foc_pos_from_rad(mech_rad);

	foc_set_target_pos_mt(m, &pos);
}

/**
 * foc_set_target_pos_mt() - 以多圈位置结构设置目标机械位置并自动规范化（中断安全）
 * @m: FOC 电机控制实例指针
 * @pos: 目标多圈机械位置指针
 */
void foc_set_target_pos_mt(foc_motor_t *m, const foc_pos_t *pos)
{
	uint32_t key;
	foc_pos_t norm;

	if (m == NULL || pos == NULL)
		return;
	norm = *pos;
	foc_pos_normalize(&norm);
	key = lock_irq(m);
	m->target_pos = norm;
	unlock_irq(m, key);
}

/**
 * foc_set_impedance() - 设置 MIT 阻抗控制模式的刚度、阻尼与前馈电流参数（中断安全）
 * @m: FOC 电机控制实例指针
 * @kp: 位置刚度增益 (A/rad)
 * @kd: 速度阻尼增益 (A/(rad/s))
 * @iq_ff: 前馈 q 轴力矩电流 (A)
 */
void foc_set_impedance(foc_motor_t *m, foc_real_t kp, foc_real_t kd, foc_real_t iq_ff)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	m->imp_kp = kp;
	m->imp_kd = kd;
	m->target_iq_ff = iq_ff;
	unlock_irq(m, key);
}

/**
 * foc_set_openloop_voltage() - 设置开环电压拉转模式的电压幅值与电角速度（中断安全）
 * @m: FOC 电机控制实例指针
 * @v_mag: 开环 q 轴电压幅值 (V)
 * @elec_rad_s: 开环旋转电角速度 (rad/s)
 */
void foc_set_openloop_voltage(foc_motor_t *m, foc_real_t v_mag, foc_real_t elec_rad_s)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	m->openloop_v_mag = v_mag;
	m->openloop_elec_speed = elec_rad_s;
	unlock_irq(m, key);
}

#if FOC_ENABLE_NOTCH
/**
 * foc_controller_set_notch() - 配置指定级次的 q 轴指令二阶陷波器并无扰切换状态（中断安全）
 * @m: FOC 电机控制实例指针
 * @stage: 陷波器级次索引，范围 [0, 1]
 * @enable: 是否启用该级陷波器
 * @center_hz: 陷波中心频率 (Hz)
 * @q_factor: 品质因数 Q
 * @sample_hz: 中环采样频率 (Hz)
 *
 * Return: FOC_OK 表示配置成功，FOC_ERR_INVALID_ARG 表示参数越界或无效
 */
foc_err_t foc_controller_set_notch(foc_motor_t *m, uint8_t stage, bool enable, float center_hz,
				   float q_factor, float sample_hz)
{
	foc_notch_t tmp;
	foc_err_t err;
	uint32_t key;

	if (m == NULL || stage >= 2U)
		return FOC_ERR_INVALID_ARG;
	foc_notch_init(&tmp);
	err = foc_notch_config(&tmp, enable, center_hz, q_factor, sample_hz);
	if (err != FOC_OK)
		return err;

	key = lock_irq(m);
	m->iq_notch[stage] = tmp;
	foc_notch_reset(&m->iq_notch[stage], m->tel.i_dq_ref.q);
	unlock_irq(m, key);
	return FOC_OK;
}
#endif

#if FOC_ENABLE_HARMONIC_PR
/**
 * foc_controller_set_harmonic_pr() - 在临界区保护下配置 d/q 轴自适应频率谐波准谐振抑制器
 * @m: FOC 电机控制实例指针
 * @enable: 是否启用谐波抑制
 * @harmonic_order: 目标电角度谐波次数（典型为 6）
 * @kr: 谐振峰增益 Kr（单位：V/A）
 * @wc_rad_s: 阻尼截止角频率 wc（单位：rad/s）
 * @out_limit: 谐波补偿电压安全限幅（单位：V）
 */
void foc_controller_set_harmonic_pr(foc_motor_t *m, bool enable, uint8_t harmonic_order,
				    foc_real_t kr, foc_real_t wc_rad_s, foc_real_t out_limit)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	foc_harmonic_pr_init(&m->hpr_d, harmonic_order, kr, wc_rad_s, out_limit);
	foc_harmonic_pr_init(&m->hpr_q, harmonic_order, kr, wc_rad_s, out_limit);
	m->hpr_d.enabled = enable;
	m->hpr_q.enabled = enable;
	unlock_irq(m, key);
}
#endif

#if FOC_ENABLE_BLACKBOX
/**
 * foc_controller_rearm_blackbox() - 在临界区保护下重装故障黑匣子录波器重新进入待命态
 * @m: FOC 电机控制实例指针
 */
void foc_controller_rearm_blackbox(foc_motor_t *m)
{
	uint32_t key;

	if (m == NULL)
		return;
	key = lock_irq(m);
	foc_blackbox_rearm(&m->blackbox);
	unlock_irq(m, key);
}

/**
 * foc_controller_read_blackbox() - 在临界区保护下按时间正序读取故障黑匣子录波快照
 * @m: FOC 电机控制只读实例指针
 * @chronological_idx: 时间正序索引（0 表示最早一帧）
 * @out: 输出帧结构体指针
 *
 * Return: true 表示读取有效，false 表示越界或参数无效
 */
bool foc_controller_read_blackbox(const foc_motor_t *m, uint16_t chronological_idx,
				  foc_blackbox_frame_t *out)
{
	uint32_t key;
	bool ok;

	if (m == NULL || out == NULL)
		return false;
	key = lock_irq(m);
	ok = foc_blackbox_read(&m->blackbox, chronological_idx, out);
	unlock_irq(m, key);
	return ok;
}
#endif
