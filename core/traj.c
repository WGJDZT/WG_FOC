/*
 * traj.c - 公共无溢出多圈梯形速度轨迹规划器实现（兼容浮点与 IQ20 定点）
 */

#include "core/traj.h"

void foc_traj_init(foc_traj_t *traj, foc_real_t max_vel, foc_real_t max_accel, foc_real_t max_decel)
{
	if (traj == NULL)
		return;
	traj->enabled = false;
	traj->pos = foc_pos_make(0, FOC_ZERO);
	traj->vel = FOC_ZERO;
	traj->accel = FOC_ZERO;
	traj->max_vel = (max_vel > FOC_ZERO) ? max_vel : FOC_R(50.0);
	traj->max_accel = (max_accel > FOC_ZERO) ? max_accel : FOC_R(200.0);
	traj->max_decel = (max_decel > FOC_ZERO) ? max_decel : traj->max_accel;
	traj->max_jerk_ms = FOC_ZERO;
}

void foc_traj_reset(foc_traj_t *traj, const foc_pos_t *cur_pos, foc_real_t cur_vel)
{
	if (traj == NULL)
		return;
	if (cur_pos != NULL)
		traj->pos = *cur_pos;
	else
		traj->pos = foc_pos_make(0, FOC_ZERO);
	traj->vel = cur_vel;
	traj->accel = FOC_ZERO;
}

void foc_traj_set_jerk(foc_traj_t *traj, float max_jerk_rad_s3)
{
	if (traj == NULL)
		return;
	if (max_jerk_rad_s3 > 0.0f)
		traj->max_jerk_ms = FOC_FROM_FLOAT(max_jerk_rad_s3 * 0.001f);
	else
		traj->max_jerk_ms = FOC_ZERO;
}

void foc_traj_step(foc_traj_t *traj, const foc_pos_t *target_pos, foc_real_t dt)
{
	foc_real_t err, dist, dir, v_stop, v_des, dv, accel, max_dv, applied_dv;
	foc_real_t decel_dt, rem_err;

	if (traj == NULL || target_pos == NULL || dt <= FOC_ZERO)
		return;
	if (!traj->enabled) {
		traj->pos = *target_pos;
		traj->vel = FOC_ZERO;
		traj->accel = FOC_ZERO;
		return;
	}

	err = foc_pos_diff_rad(target_pos, &traj->pos, FOC_POS_ERR_CLAMP);
	dist = foc_abs(err);
	dir = foc_sign(err);

	/* 按剩余制动距离计算期望速度：v_stop = sqrt(2) * sqrt(a_decel * dist)，防定点乘积溢出 */
	v_stop = foc_sqrt_mul(traj->max_decel, dist);
	if (v_stop >= traj->max_vel)
		v_des = foc_mul(dir, traj->max_vel);
	else
		v_des =
		    foc_mul(dir, foc_clamp(foc_mul(FOC_SQRT2, v_stop), FOC_ZERO, traj->max_vel));

	dv = v_des - traj->vel;
	accel = (foc_abs(v_des) > foc_abs(traj->vel)) ? traj->max_accel : traj->max_decel;

	if (traj->max_jerk_ms > FOC_ZERO) {
		/* S 型加加速度受限规划：平滑斜坡过渡加速度，消除起停冲击（零浮点） */
		foc_real_t a_des = foc_clamp(foc_div(dv, dt), -accel, accel);
		foc_real_t max_da = foc_mul(traj->max_jerk_ms, foc_mul(FOC_R(1000.0), dt));

		traj->accel += foc_clamp(a_des - traj->accel, -max_da, max_da);
		traj->vel =
		    foc_clamp(traj->vel + foc_mul(traj->accel, dt), -traj->max_vel, traj->max_vel);
	} else {
		/* 传统梯形速度规划 */
		max_dv = foc_mul(accel, dt);
		applied_dv = foc_clamp(dv, -max_dv, max_dv);
		traj->vel += applied_dv;
		traj->accel = foc_div(applied_dv, dt);
	}
	foc_pos_add_rad(&traj->pos, foc_mul(traj->vel, dt));

	/* 临近目标且速度接近零时直接吸附到终点，消除微抖 */
	decel_dt = foc_mul(traj->max_decel, dt);
	rem_err = foc_abs(foc_pos_diff_rad(target_pos, &traj->pos, FOC_POS_ERR_CLAMP));
	if (rem_err <= foc_mul(decel_dt, dt) && foc_abs(traj->vel) <= decel_dt) {
		traj->pos = *target_pos;
		traj->vel = FOC_ZERO;
		traj->accel = FOC_ZERO;
	}
}
