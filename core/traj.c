/*
 * traj.c - 公共无溢出多圈梯形速度轨迹规划器实现（兼容浮点与 IQ20 定点）
 */

#include "core/traj.h"

/**
 * foc_traj_init() - 初始化多圈速度轨迹规划器及运动学限值
 * @traj: 待初始化的轨迹规划器实例指针
 * @max_vel: 最大巡航角速度 (rad/s)，小于等于 0 时默认 50.0 rad/s
 * @max_accel: 最大角加速度 (rad/s^2)，小于等于 0 时默认 200.0 rad/s^2
 * @max_decel: 最大角减速度 (rad/s^2)，小于等于 0 时与 max_accel 相同
 */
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

/**
 * foc_traj_reset() - 将轨迹规划器内部位置、速度重置为当前状态并清零加速度
 * @traj: 轨迹规划器实例指针
 * @cur_pos: 当前多圈机械位置指针（传 NULL 时归零）
 * @cur_vel: 当前机械角速度 (rad/s)
 */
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

/**
 * foc_traj_set_jerk() - 配置 S 型轨迹最大加加速度（设为 0 退化为梯形规划）
 * @traj: 轨迹规划器实例指针
 * @max_jerk_rad_s3: 最大加加速度 (rad/s^3)，内部按 0.001 缩放存储以防 IQ20 溢出
 */
void foc_traj_set_jerk(foc_traj_t *traj, float max_jerk_rad_s3)
{
	if (traj == NULL)
		return;
	if (max_jerk_rad_s3 > 0.0f)
		traj->max_jerk_ms = FOC_FROM_FLOAT(max_jerk_rad_s3 * 0.001f);
	else
		traj->max_jerk_ms = FOC_ZERO;
}

/**
 * scurve_stop_dist() - 计算 S 型加加速度受限条件下无超调刹停所需的精确制动距离
 * @v1: 起始同向速度 (rad/s)，需大于 0 且起始加速度为 0
 * @a_d: 最大允许减速度 (rad/s^2)，需大于 0
 * @j_ms: 缩放后的最大加加速度 (rad/s^2/ms)，对应物理加加速度 J = 1000 * j_ms
 *
 * 兼容三角形与梯形减速度段，全程零浮点，确保无超调刹停至 (v = 0, a = 0)。
 *
 * Return: 所需制动距离 (rad)；任一输入小于等于 0 时返回 0
 */
static foc_real_t scurve_stop_dist(foc_real_t v1, foc_real_t a_d, foc_real_t j_ms)
{
	foc_real_t t_j_ms, t_j_s, v_tri;

	if (v1 <= FOC_ZERO || a_d <= FOC_ZERO || j_ms <= FOC_ZERO)
		return FOC_ZERO;

	t_j_ms = foc_clamp(foc_div(a_d, j_ms), FOC_ZERO, FOC_R(1000.0));
	t_j_s = foc_mul(t_j_ms, FOC_R(0.001));
	v_tri = foc_mul(a_d, t_j_s); /* 刚好触及最大减速度的临界速度 a_d^2 / J */

	if (v1 >= v_tri) {
		/* 梯形减速度段：d = 0.5 * v1 * (v1 / a_d + a_d / J) */
		foc_real_t t_dec = foc_div(v1, a_d);
		return foc_mul(FOC_HALF, foc_mul(v1, t_dec + t_j_s));
	}
	/* 短行程三角形减速度段：d = v1 * sqrt(v1 / J) */
	return foc_mul(v1, foc_sqrt(foc_mul(foc_div(v1, j_ms), FOC_R(0.001))));
}

/**
 * foc_traj_step() - 单步推进多圈梯形或 7 段 S 型轨迹规划器
 * @traj: 轨迹规划器实例指针（未启用时直接透传目标位置并清零速度与加速度）
 * @target_pos: 目标多圈机械位置指针
 * @dt: 本步时间步长 (s)，需大于 0
 */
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

	if (traj->max_jerk_ms > FOC_ZERO) {
		/*
		 * 精确 S 型加加速度受限规划（7 段式在线无超调，零浮点）：
		 * 1. 计算从当前 (v_toward, a_toward) 立刻刹停所需的精确距离 d_stop；
		 * 2. 若 d_stop >= dist 则进入制动相 (v_des = 0)，否则向巡航速度推进；
		 * 3. 通过 v_pred = v + 0.5*a*(|a|/J) 提前退坡加速度至 0，消除速度与位置超调。
		 */
		foc_real_t v_toward = foc_mul(traj->vel, dir);
		foc_real_t a_toward = foc_mul(traj->accel, dir);
		foc_real_t max_da = foc_mul(traj->max_jerk_ms, foc_mul(FOC_R(1000.0), dt));
		foc_real_t t_a_ms, dv_ramp, v_pred, v_err, a_step;
		bool must_brake = false;

		if (v_toward > FOC_ZERO) {
			if (a_toward >= FOC_ZERO) {
				foc_real_t t0_s =
				    foc_mul(foc_clamp(foc_div(a_toward, traj->max_jerk_ms),
						      FOC_ZERO, FOC_R(1000.0)),
					    FOC_R(0.001));
				foc_real_t v1 =
				    v_toward + foc_mul(FOC_HALF, foc_mul(a_toward, t0_s));
				foc_real_t d0 =
				    foc_mul(t0_s, v_toward + foc_mul(FOC_R(0.3333333),
								     foc_mul(a_toward, t0_s)));
				foc_real_t d_stop =
				    d0 + scurve_stop_dist(v1, traj->max_decel, traj->max_jerk_ms);
				must_brake = (d_stop >= dist);
			} else {
				foc_real_t a_abs = -a_toward;
				foc_real_t tr_s =
				    foc_mul(foc_clamp(foc_div(a_abs, traj->max_jerk_ms), FOC_ZERO,
						      FOC_R(1000.0)),
					    FOC_R(0.001));
				foc_real_t vr = v_toward - foc_mul(FOC_HALF, foc_mul(a_abs, tr_s));

				if (vr <= FOC_ZERO) {
					must_brake = true;
				} else {
					foc_real_t dr =
					    foc_mul(tr_s, v_toward - foc_mul(FOC_R(0.3333333),
									     foc_mul(a_abs, tr_s)));
					foc_real_t d_stop =
					    dr + scurve_stop_dist(vr, traj->max_decel,
								  traj->max_jerk_ms);
					must_brake = (d_stop >= dist);
				}
			}
		}

		v_des = must_brake ? FOC_ZERO : foc_mul(dir, traj->max_vel);
		dv = v_des - traj->vel;
		accel = (foc_abs(v_des) > foc_abs(traj->vel)) ? traj->max_accel : traj->max_decel;

		t_a_ms = foc_clamp(foc_div(foc_abs(traj->accel), traj->max_jerk_ms), FOC_ZERO,
				   FOC_R(1000.0));
		dv_ramp = foc_mul(FOC_HALF, foc_mul(traj->accel, foc_mul(t_a_ms, FOC_R(0.001))));
		v_pred = traj->vel + dv_ramp;
		v_err = v_des - v_pred;

		if (foc_abs(v_err) <= foc_mul(max_da, dt)) {
			foc_real_t a_des = foc_clamp(foc_div(dv, dt), -accel, accel);
			a_step = foc_clamp(a_des - traj->accel, -max_da, max_da);
		} else if (v_err > FOC_ZERO) {
			a_step = max_da;
		} else {
			a_step = -max_da;
		}
		traj->accel = foc_clamp(traj->accel + a_step, -accel, accel);
		traj->vel =
		    foc_clamp(traj->vel + foc_mul(traj->accel, dt), -traj->max_vel, traj->max_vel);
	} else {
		/* 传统梯形速度规划：按剩余制动距离计算期望速度，防定点乘积溢出 */
		v_stop = foc_sqrt_mul(traj->max_decel, dist);
		if (v_stop >= traj->max_vel)
			v_des = foc_mul(dir, traj->max_vel);
		else
			v_des = foc_mul(
			    dir, foc_clamp(foc_mul(FOC_SQRT2, v_stop), FOC_ZERO, traj->max_vel));

		dv = v_des - traj->vel;
		accel = (foc_abs(v_des) > foc_abs(traj->vel)) ? traj->max_accel : traj->max_decel;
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
