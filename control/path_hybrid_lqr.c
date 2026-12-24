/*
 * path_hybrid_lqr.c - 混用 LQR 控制路径实现（外环全状态反馈 LQI + 内环 FOC 电流环）
 *                     仅在 FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR 时编译生效
 */

#include "control/ctrl_path.h"
#include <string.h>

#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR

const char *foc_ctrl_path_name(void)
{
	return "hybrid_lqr";
}

void foc_ctrl_path_init(foc_ctrl_path_t *path, const foc_motor_param_t *param)
{
	foc_real_t im, sm;

	if (path == NULL)
		return;
	memset(path, 0, sizeof(*path));

	im = (param != NULL && param->i_max > FOC_ZERO) ? param->i_max : FOC_R(10.0);
	sm = (param != NULL && param->speed_max > FOC_ZERO) ? param->speed_max : FOC_R(200.0);

	/* 内环保留高速 FOC d/q 电流闭环 */
	foc_current_loop_init(&path->current_loop);
	if (param != NULL) {
		foc_current_loop_auto_tune(&path->current_loop, param, FOC_R(500.0));
		if (param->v_max > FOC_ZERO)
			path->current_loop.v_abs_limit = param->v_max;
	}

	/* 外环初始化默认保守稳定的 LQI 增益，支持后续调用 foc_path_lqr_design_* 按实机惯量 DARE
	 * 精确整定 */
	foc_lqr_speed_init(&path->speed_lqr, FOC_R(0.18), FOC_R(2.5), -im, im);
	foc_lqr_pos_init(&path->pos_lqr, FOC_R(4.0), FOC_R(0.22), FOC_R(1.5), -im, im, sm);

	foc_ramp_init(&path->speed_ramp, FOC_ZERO, FOC_ZERO);
	foc_lpf_init(&path->speed_lpf, FOC_R(120.0), FOC_R(0.001));
	foc_traj_init(&path->traj, sm, foc_mul(sm, FOC_R(4.0)), foc_mul(sm, FOC_R(4.0)));
	path->pos_err = FOC_ZERO;
}

void foc_ctrl_path_reset_outer(foc_ctrl_path_t *path, const foc_pos_t *cur_pos,
			       foc_real_t cur_speed)
{
	if (path == NULL)
		return;
	foc_lqr_speed_reset(&path->speed_lqr);
	foc_lqr_pos_reset(&path->pos_lqr);
	path->speed_ramp.current = cur_speed;
	foc_lpf_reset(&path->speed_lpf, cur_speed);
	foc_traj_reset(&path->traj, cur_pos, cur_speed);
	path->pos_err = FOC_ZERO;
}

void foc_ctrl_path_reset(foc_ctrl_path_t *path, const foc_pos_t *cur_pos, foc_real_t cur_speed)
{
	if (path == NULL)
		return;
	foc_current_loop_reset(&path->current_loop);
	foc_ctrl_path_reset_outer(path, cur_pos, cur_speed);
}

void foc_ctrl_path_auto_tune_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				     foc_real_t bandwidth_hz)
{
	if (path == NULL)
		return;
	foc_current_loop_auto_tune(&path->current_loop, param, bandwidth_hz);
}

void foc_ctrl_path_step_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				const foc_dq_t *i_dq_ref, const foc_dq_t *i_dq_fbk,
				foc_real_t elec_speed, foc_real_t v_bus, foc_real_t dt,
				foc_dq_t *u_dq_out)
{
	if (path == NULL)
		return;
	foc_current_loop_step(&path->current_loop, param, i_dq_ref, i_dq_fbk, elec_speed, v_bus, dt,
			      u_dq_out);
}

foc_real_t foc_ctrl_path_step_speed(foc_ctrl_path_t *path, foc_real_t speed_ref,
				    foc_real_t speed_fbk, foc_real_t dt)
{
	foc_real_t ramped_ref, filt_fbk;

	if (path == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;
	path->pos_err = FOC_ZERO;
	ramped_ref = foc_ramp_step(&path->speed_ramp, speed_ref, dt);
	filt_fbk = foc_lpf_step(&path->speed_lpf, speed_fbk);
	return foc_lqr_speed_step(&path->speed_lqr, ramped_ref, filt_fbk, FOC_ZERO, dt);
}

foc_real_t foc_ctrl_path_step_pos(foc_ctrl_path_t *path, const foc_pos_t *pos_ref,
				  const foc_pos_t *pos_fbk, foc_real_t speed_fbk, bool use_traj,
				  foc_real_t dt)
{
	const foc_pos_t *active_ref = pos_ref;
	foc_real_t vel_ref = FOC_ZERO;
	foc_real_t acc_ref = FOC_ZERO;
	foc_real_t filt_fbk;

	if (path == NULL || pos_ref == NULL || pos_fbk == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;

	if (use_traj && path->traj.enabled) {
		foc_traj_step(&path->traj, pos_ref, dt);
		active_ref = &path->traj.pos;
		vel_ref = path->traj.vel;
		acc_ref = path->traj.accel;
	}

	path->pos_err = foc_pos_diff_rad(active_ref, pos_fbk, FOC_POS_ERR_CLAMP);
	filt_fbk = foc_lpf_step(&path->speed_lpf, speed_fbk);
	return foc_lqr_pos_step(&path->pos_lqr, path->pos_err, vel_ref, filt_fbk, acc_ref, FOC_ZERO,
				dt);
}

foc_real_t foc_ctrl_path_step_impedance(foc_ctrl_path_t *path, const foc_pos_t *pos_ref,
					const foc_pos_t *pos_fbk, foc_real_t speed_ref,
					foc_real_t speed_fbk, foc_real_t kp, foc_real_t kd,
					foc_real_t iq_ff)
{
	foc_real_t filt_fbk, iq_cmd;

	if (path == NULL || pos_ref == NULL || pos_fbk == NULL)
		return FOC_ZERO;
	path->pos_err = foc_pos_diff_rad(pos_ref, pos_fbk, FOC_POS_ERR_CLAMP);
	filt_fbk = foc_lpf_step(&path->speed_lpf, speed_fbk);
	iq_cmd = iq_ff + foc_mul(kp, path->pos_err) + foc_mul(kd, speed_ref - filt_fbk);
	return foc_clamp(iq_cmd, path->pos_lqr.out_min, path->pos_lqr.out_max);
}

foc_traj_t *foc_ctrl_path_get_traj(foc_ctrl_path_t *path)
{
	return (path != NULL) ? &path->traj : NULL;
}

const foc_traj_t *foc_ctrl_path_get_traj_const(const foc_ctrl_path_t *path)
{
	return (path != NULL) ? &path->traj : NULL;
}

foc_real_t foc_ctrl_path_get_pos_err(const foc_ctrl_path_t *path)
{
	return (path != NULL) ? path->pos_err : FOC_ZERO;
}

void foc_ctrl_path_set_current_gains(foc_ctrl_path_t *path, bool is_q_axis, foc_real_t kp,
				     foc_real_t ki)
{
	if (path == NULL)
		return;
	if (is_q_axis)
		foc_pid_set_gains(&path->current_loop.pid_iq, kp, ki, FOC_ZERO);
	else
		foc_pid_set_gains(&path->current_loop.pid_id, kp, ki, FOC_ZERO);
}

void foc_ctrl_path_get_current_gains(const foc_ctrl_path_t *path, bool is_q_axis, foc_real_t *kp,
				     foc_real_t *ki)
{
	const foc_pid_t *pid;

	if (path == NULL)
		return;
	pid = is_q_axis ? &path->current_loop.pid_iq : &path->current_loop.pid_id;
	if (kp != NULL)
		*kp = pid->kp;
	if (ki != NULL)
		*ki = pid->ki;
}

void foc_ctrl_path_set_current_vlimit(foc_ctrl_path_t *path, foc_real_t v_abs_limit)
{
	if (path == NULL)
		return;
	path->current_loop.v_abs_limit = v_abs_limit;
}

void foc_ctrl_path_set_speed_gains(foc_ctrl_path_t *path, foc_real_t kp, foc_real_t ki)
{
	if (path == NULL)
		return;
	/* 通用调参适配：仅更新速度 LQI 反馈矩阵 [K_vel, K_int]，避免误覆写已整定的位置阻尼 */
	foc_lqr_speed_set_gains(&path->speed_lqr, kp, ki);
}

void foc_ctrl_path_get_speed_gains(const foc_ctrl_path_t *path, foc_real_t *kp, foc_real_t *ki)
{
	if (path == NULL)
		return;
	if (kp != NULL)
		*kp = path->speed_lqr.k_vel;
	if (ki != NULL)
		*ki = path->speed_lqr.k_int;
}

void foc_ctrl_path_set_current_limits(foc_ctrl_path_t *path, foc_real_t i_min, foc_real_t i_max)
{
	if (path == NULL || i_min >= i_max)
		return;
	foc_lqr_speed_set_limits(&path->speed_lqr, i_min, i_max);
	foc_lqr_pos_set_limits(&path->pos_lqr, i_min, i_max);
}

void foc_ctrl_path_set_pos_gains(foc_ctrl_path_t *path, foc_real_t kp, foc_real_t ki)
{
	if (path == NULL)
		return;
	/* 通用调参适配：映射位置 LQI 的刚度增益 K_pos 与积分增益 K_int */
	path->pos_lqr.k_pos = kp;
	path->pos_lqr.k_int = ki;
}

void foc_ctrl_path_get_pos_gains(const foc_ctrl_path_t *path, foc_real_t *kp, foc_real_t *ki)
{
	if (path == NULL)
		return;
	if (kp != NULL)
		*kp = path->pos_lqr.k_pos;
	if (ki != NULL)
		*ki = path->pos_lqr.k_int;
}

void foc_ctrl_path_set_pos_speed_limits(foc_ctrl_path_t *path, foc_real_t spd_min,
					foc_real_t spd_max)
{
	foc_real_t abs_min, abs_max;

	if (path == NULL || spd_min >= spd_max)
		return;
	abs_min = foc_abs(spd_min);
	abs_max = foc_abs(spd_max);
	path->pos_lqr.speed_max = (abs_max > abs_min) ? abs_max : abs_min;
}

foc_err_t foc_path_lqr_design_pos(foc_path_hybrid_lqr_t *path, const foc_lqr_plant_t *plant,
				  const foc_lqr_pos_weights_t *weights, float dt_s)
{
	if (path == NULL)
		return FOC_ERR_INVALID_ARG;
	return foc_lqr_design_pos_dare(&path->pos_lqr, plant, weights, dt_s);
}

foc_err_t foc_path_lqr_design_speed(foc_path_hybrid_lqr_t *path, const foc_lqr_plant_t *plant,
				    const foc_lqr_speed_weights_t *weights, float dt_s)
{
	if (path == NULL)
		return FOC_ERR_INVALID_ARG;
	return foc_lqr_design_speed_dare(&path->speed_lqr, plant, weights, dt_s);
}

#else
typedef int foc_path_hybrid_lqr_disabled_t;
#endif /* FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR */
