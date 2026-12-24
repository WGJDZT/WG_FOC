/*
 * foc_speed_pos_loop.c - 速度/位置级联环与梯形速度规划器实现（兼容浮点与定点）
 */

#include "foc_speed_pos_loop.h"

void foc_traj_init(foc_traj_t *traj, foc_real_t max_vel, foc_real_t max_accel, foc_real_t max_decel)
{
	if (traj == NULL)
		return;
	traj->enabled = false;
	traj->pos = FOC_ZERO;
	traj->vel = FOC_ZERO;
	traj->max_vel = (max_vel > FOC_ZERO) ? max_vel : FOC_R(50.0);
	traj->max_accel = (max_accel > FOC_ZERO) ? max_accel : FOC_R(200.0);
	traj->max_decel = (max_decel > FOC_ZERO) ? max_decel : traj->max_accel;
}

void foc_traj_step(foc_traj_t *traj, foc_real_t target_pos, foc_real_t dt)
{
	foc_real_t err, dist, dir, v_stop, v_des, dv, accel, max_dv, decel_dt;

	if (traj == NULL || dt <= FOC_ZERO)
		return;
	if (!traj->enabled) {
		traj->pos = target_pos;
		traj->vel = FOC_ZERO;
		return;
	}

	err = target_pos - traj->pos;
	dist = foc_abs(err);
	dir = foc_sign(err);

	/* 按剩余制动距离计算期望速度：v_stop = sqrt(2 * a_decel * dist) */
	v_stop = foc_sqrt(foc_mul(FOC_R(2.0), foc_mul(traj->max_decel, dist)));
	v_des = foc_mul(dir, foc_clamp(v_stop, FOC_ZERO, traj->max_vel));

	dv = v_des - traj->vel;
	accel = (foc_abs(v_des) > foc_abs(traj->vel)) ? traj->max_accel : traj->max_decel;
	max_dv = foc_mul(accel, dt);
	traj->vel += foc_clamp(dv, -max_dv, max_dv);
	traj->pos += foc_mul(traj->vel, dt);

	/* 临近目标且速度接近零时直接吸附到终点，消除微抖 */
	decel_dt = foc_mul(traj->max_decel, dt);
	if (foc_abs(target_pos - traj->pos) <= foc_mul(decel_dt, dt) &&
	    foc_abs(traj->vel) <= decel_dt) {
		traj->pos = target_pos;
		traj->vel = FOC_ZERO;
	}
}

void foc_speed_pos_loop_init(foc_speed_pos_loop_t *loop, foc_real_t i_max, foc_real_t speed_max)
{
	foc_real_t im, sm;

	if (loop == NULL)
		return;
	im = (i_max > FOC_ZERO) ? i_max : FOC_R(5.0);
	sm = (speed_max > FOC_ZERO) ? speed_max : FOC_R(200.0);

	foc_pid_init(&loop->pid_speed, FOC_R(0.15), FOC_R(2.0), FOC_ZERO, -im, im);
	foc_pid_init(&loop->pid_pos, FOC_R(15.0), FOC_ZERO, FOC_ZERO, -sm, sm);
	foc_ramp_init(&loop->speed_ramp, FOC_ZERO, FOC_ZERO);
	foc_lpf_init(&loop->speed_lpf, FOC_R(100.0), FOC_R(0.001));
	foc_traj_init(&loop->traj, sm, foc_mul(sm, FOC_R(4.0)), foc_mul(sm, FOC_R(4.0)));
	loop->vel_ff_gain = FOC_ONE;
}

void foc_speed_pos_loop_reset(foc_speed_pos_loop_t *loop, foc_real_t current_pos,
			      foc_real_t current_speed)
{
	if (loop == NULL)
		return;
	foc_pid_reset(&loop->pid_speed);
	foc_pid_reset(&loop->pid_pos);
	loop->speed_ramp.current = current_speed;
	foc_lpf_reset(&loop->speed_lpf, current_speed);
	loop->traj.pos = current_pos;
	loop->traj.vel = current_speed;
}

foc_real_t foc_speed_loop_step(foc_speed_pos_loop_t *loop, foc_real_t speed_ref,
			       foc_real_t speed_fbk, foc_real_t dt)
{
	foc_real_t ramped_ref, filt_fbk;

	if (loop == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;
	ramped_ref = foc_ramp_step(&loop->speed_ramp, speed_ref, dt);
	filt_fbk = foc_lpf_step(&loop->speed_lpf, speed_fbk);
	return foc_pid_step(&loop->pid_speed, ramped_ref, filt_fbk, FOC_ZERO, dt);
}

foc_real_t foc_pos_loop_step(foc_speed_pos_loop_t *loop, foc_real_t pos_ref, foc_real_t pos_fbk,
			     foc_real_t speed_fbk, foc_real_t dt)
{
	foc_real_t vel_ff, speed_cmd, filt_fbk;

	if (loop == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;
	foc_traj_step(&loop->traj, pos_ref, dt);
	vel_ff = loop->traj.enabled ? foc_mul(loop->vel_ff_gain, loop->traj.vel) : FOC_ZERO;
	speed_cmd = foc_pid_step(&loop->pid_pos, loop->traj.pos, pos_fbk, vel_ff, dt);
	filt_fbk = foc_lpf_step(&loop->speed_lpf, speed_fbk);
	return foc_pid_step(&loop->pid_speed, speed_cmd, filt_fbk, FOC_ZERO, dt);
}
