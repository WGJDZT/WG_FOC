/*
 * calib_motor.c - 离线相电阻 Rs 与相电感 Ls 辨识实现
 */

#include "calibration/calib_motor.h"
#include <math.h>
#include <string.h>
#include "core/math_util.h"

/**
 * foc_calib_motor_default_cfg() - 初始化电机相电阻与相电感离线辨识的默认配置
 * @cfg: 电机参数辨识配置结构体指针（NULL 时直接返回）
 */
void foc_calib_motor_default_cfg(foc_calib_motor_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->test_current = FOC_R(2.0);
	cfg->max_voltage = FOC_R(6.0);
	cfg->rs_duration_s = FOC_R(0.5);
	cfg->discharge_s = FOC_R(0.05);
	cfg->ls_test_v = FOC_R(2.0);
	cfg->ls_pulses = 400U;
}

/**
 * foc_calib_motor_start() - 启动电机相电阻 Rs 与相电感 Ls 离线辨识流程
 * @cal: 电机参数辨识状态结构体指针（NULL 时直接返回）
 * @cfg: 辨识配置结构体指针（NULL 时自动加载默认配置）
 */
void foc_calib_motor_start(foc_calib_motor_t *cal, const foc_calib_motor_cfg_t *cfg)
{
	if (cal == NULL)
		return;
	memset(cal, 0, sizeof(*cal));
	if (cfg != NULL)
		cal->cfg = *cfg;
	else
		foc_calib_motor_default_cfg(&cal->cfg);
	cal->stage = FOC_MCAL_MEASURE_RS;
	cal->ls_sign = 1;
}

/**
 * foc_calib_motor_step() - 执行单步恒流测电阻、残余电流泄放与方波激励测电感
 * @cal: 电机参数辨识状态结构体指针
 * @i_ab: 当前 alpha-beta 轴反馈电流指针（单位：A）
 * @u_ab_out: 输出的 alpha-beta 轴激励电压指令指针（单位：V）
 * @dt: 控制步长（单位：s，需大于 0）
 *
 * Return: 辨识结束（成功或失败）时返回 true，仍在进行中或参数无效时返回 false
 */
bool foc_calib_motor_step(foc_calib_motor_t *cal, const foc_ab_t *i_ab, foc_ab_t *u_ab_out,
			  foc_real_t dt)
{
	float dt_f, ia_f;

	if (cal == NULL || i_ab == NULL || u_ab_out == NULL || dt <= FOC_ZERO)
		return false;

	u_ab_out->alpha = FOC_ZERO;
	u_ab_out->beta = FOC_ZERO;

	dt_f = FOC_TO_FLOAT(dt);
	ia_f = FOC_TO_FLOAT(i_ab->alpha);

	if (cal->stage == FOC_MCAL_MEASURE_RS) {
		float err, v_cmd, v_max;

		cal->timer_s += dt;
		/* 沿 alpha 轴积分调节至恒定测试电流 */
		err = FOC_TO_FLOAT(cal->cfg.test_current) - ia_f;
		v_cmd = FOC_TO_FLOAT(cal->v_alpha_cmd) + 5.0f * err * dt_f;
		v_max = FOC_TO_FLOAT(cal->cfg.max_voltage);
		if (v_cmd > v_max)
			v_cmd = v_max;
		if (v_cmd < -v_max)
			v_cmd = -v_max;
		cal->v_alpha_cmd = FOC_FROM_FLOAT(v_cmd);
		u_ab_out->alpha = cal->v_alpha_cmd;

		/* 后半段电流稳态后采样平均 */
		if (cal->timer_s >= foc_mul(cal->cfg.rs_duration_s, FOC_HALF)) {
			cal->sum_v += v_cmd;
			cal->sum_i += ia_f;
			cal->sample_cnt++;
		}

		if (cal->timer_s >= cal->cfg.rs_duration_s) {
			if (cal->sample_cnt > 0U && fabsf(cal->sum_i) > 1e-3f) {
				float rs = cal->sum_v / cal->sum_i;

				if (rs > 1e-4f && rs < 100.0f) {
					cal->rs_est = FOC_FROM_FLOAT(rs);
					cal->stage = FOC_MCAL_DISCHARGE;
					cal->timer_s = FOC_ZERO;
					cal->v_alpha_cmd = FOC_ZERO;
					return false;
				}
			}
			cal->stage = FOC_MCAL_FAILED;
			return true;
		}
		return false;
	}

	if (cal->stage == FOC_MCAL_DISCHARGE) {
		/* 施加零电压泄放直流残余电流，避免 Ls 辨识初期出现直流偏置误差 */
		foc_real_t dis_t =
		    (cal->cfg.discharge_s > FOC_ZERO) ? cal->cfg.discharge_s : FOC_R(0.05);

		cal->timer_s += dt;
		if (cal->timer_s >= dis_t) {
			cal->stage = FOC_MCAL_MEASURE_LS;
			cal->timer_s = FOC_ZERO;
			cal->prev_i_alpha = ia_f;
			cal->sum_v_eff = 0.0f;
			cal->sum_di_dt = 0.0f;
			cal->ls_pulse_cnt = 0U;
			cal->ls_sign = 1;
		}
		return false;
	}

	if (cal->stage == FOC_MCAL_MEASURE_LS) {
		/* 高频正负方波电压激励，扣除电阻压降 Rs * i_avg 后按 L = V_eff / (di/dt) 反推电感
		 */
		float v_test = FOC_TO_FLOAT(cal->cfg.ls_test_v);
		float v_inj = (float)cal->ls_sign * v_test;

		if (cal->ls_pulse_cnt > 0U) {
			float di = ia_f - cal->prev_i_alpha;
			float i_avg = 0.5f * (ia_f + cal->prev_i_alpha);
			float prev_sign = (float)(-cal->ls_sign);
			float v_prev = prev_sign * v_test;
			float v_eff = prev_sign * (v_prev - FOC_TO_FLOAT(cal->rs_est) * i_avg);

			if (v_eff > 0.0f) {
				cal->sum_v_eff += v_eff;
				cal->sum_di_dt += (prev_sign * di) / dt_f;
			}
		}
		cal->prev_i_alpha = ia_f;
		u_ab_out->alpha = FOC_FROM_FLOAT(v_inj);
		cal->ls_sign = (int8_t)(-cal->ls_sign);
		cal->ls_pulse_cnt++;

		if (cal->ls_pulse_cnt >= cal->cfg.ls_pulses) {
			if (cal->sum_di_dt > 1e-2f && cal->sum_v_eff > 0.0f) {
				float ls = cal->sum_v_eff / cal->sum_di_dt;

				if (ls > 1e-6f && ls < 0.5f) {
					cal->ls_est = FOC_FROM_FLOAT(ls);
					cal->stage = FOC_MCAL_DONE;
					return true;
				}
			}
			cal->stage = FOC_MCAL_FAILED;
			return true;
		}
		return false;
	}

	return true;
}

/* ==================== 永磁体磁链 psi_f 恒速稳态辨识实现 ==================== */

/**
 * foc_calib_flux_default_cfg() - 依据当前电机参数填充永磁磁链辨识默认配置
 * @cfg: 磁链辨识配置结构体指针
 * @param: 当前电机参数指针（用于读取极对数、Rs 与 Ld，可为 NULL）
 */
void foc_calib_flux_default_cfg(foc_calib_flux_cfg_t *cfg, const foc_motor_param_t *param)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->pole_pairs = (param != NULL && param->pole_pairs > 0U) ? param->pole_pairs : 7U;
	cfg->rs = (param != NULL) ? param->rs : FOC_R(0.2);
	cfg->ld = (param != NULL) ? param->ld : FOC_R(0.0002);
	cfg->target_mech_speed = FOC_R(30.0);
	cfg->min_elec_speed = FOC_R(30.0);
	cfg->settle_time_s = FOC_R(0.4);
	cfg->measure_time_s = FOC_R(0.6);
}

/**
 * foc_calib_flux_start() - 启动永磁体磁链 psi_f 稳态辨识状态机并复位采样累加器
 * @cal: 磁链辨识状态结构体指针
 * @cfg: 辨识配置指针（为 NULL 时使用默认配置）
 */
void foc_calib_flux_start(foc_calib_flux_t *cal, const foc_calib_flux_cfg_t *cfg)
{
	if (cal == NULL)
		return;
	memset(cal, 0, sizeof(*cal));
	if (cfg != NULL)
		cal->cfg = *cfg;
	else
		foc_calib_flux_default_cfg(&cal->cfg, NULL);
	cal->stage = FOC_FCAL_SETTLE;
}

/**
 * foc_calib_flux_step() - 单步推进永磁体磁链辨识（建议在中环 1~4 kHz 恒速空载时调用）
 * @cal: 磁链辨识状态结构体指针
 * @u_dq: 当前 d/q 轴电压矢量指针（单位：V）
 * @i_dq: 当前 d/q 轴电流矢量指针（单位：A）
 * @elec_speed: 当前电角速度（单位：rad/s）
 * @dt: 中环采样周期（单位：s，需 > 0）
 *
 * 按 PMSM 稳态 q 轴电压方程：u_q = R_s * i_q + w_e * L_d * i_d + w_e * psi_f，
 * 在转速稳定后整段积分平均反电势与电角速度比值，自动平滑单拍采样与齿槽波动。
 *
 * Return: 辨识结束（成功或失败）返回 true，仍在进行返回 false
 */
bool foc_calib_flux_step(foc_calib_flux_t *cal, const foc_dq_t *u_dq, const foc_dq_t *i_dq,
			 foc_real_t elec_speed, foc_real_t dt)
{
	float dt_f, we_f, abs_we;

	if (cal == NULL || u_dq == NULL || i_dq == NULL || dt <= FOC_ZERO)
		return true;

	dt_f = FOC_TO_FLOAT(dt);
	we_f = FOC_TO_FLOAT(elec_speed);
	abs_we = fabsf(we_f);

	if (cal->stage == FOC_FCAL_SETTLE) {
		cal->timer_s += dt_f;
		if (cal->timer_s >= FOC_TO_FLOAT(cal->cfg.settle_time_s)) {
			if (abs_we < FOC_TO_FLOAT(cal->cfg.min_elec_speed)) {
				cal->stage = FOC_FCAL_FAILED;
				return true;
			}
			cal->stage = FOC_FCAL_MEASURE;
			cal->timer_s = 0.0f;
			cal->sum_bemf = 0.0f;
			cal->sum_abs_we = 0.0f;
			cal->sample_cnt = 0U;
		}
		return false;
	}

	if (cal->stage == FOC_FCAL_MEASURE) {
		float rs_f = FOC_TO_FLOAT(cal->cfg.rs);
		float ld_f = FOC_TO_FLOAT(cal->cfg.ld);
		float uq_f = FOC_TO_FLOAT(u_dq->q);
		float iq_f = FOC_TO_FLOAT(i_dq->q);
		float id_f = FOC_TO_FLOAT(i_dq->d);
		float bemf = uq_f - rs_f * iq_f - we_f * ld_f * id_f;
		float sign = (we_f >= 0.0f) ? 1.0f : -1.0f;

		if (abs_we >= FOC_TO_FLOAT(cal->cfg.min_elec_speed)) {
			cal->sum_bemf += sign * bemf;
			cal->sum_abs_we += abs_we;
			cal->sample_cnt++;
		}
		cal->timer_s += dt_f;

		if (cal->timer_s >= FOC_TO_FLOAT(cal->cfg.measure_time_s)) {
			if (cal->sample_cnt >= 20U && cal->sum_abs_we > 1.0f) {
				float psi = cal->sum_bemf / cal->sum_abs_we;

				if (psi > 1e-5f && psi < 2.0f) {
					cal->flux_est = FOC_FROM_FLOAT(psi);
					cal->kt_est = 1.5f * (float)cal->cfg.pole_pairs * psi;
					cal->stage = FOC_FCAL_DONE;
					return true;
				}
			}
			cal->stage = FOC_FCAL_FAILED;
			return true;
		}
		return false;
	}

	return true;
}
