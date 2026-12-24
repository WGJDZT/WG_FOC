/*
 * speed_pos_loop.h - 速度环、无溢出多圈位置环与梯形速度轨迹规划器
 */

#ifndef WG_FOC_SPEED_POS_LOOP_H
#define WG_FOC_SPEED_POS_LOOP_H

#include "core/math_util.h"
#include "core/pid.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 梯形速度曲线轨迹规划器（采用多圈 foc_pos_t，支持无限圈连续规划不溢出） */
typedef struct {
	bool enabled;
	foc_pos_t pos;	      /* 当前规划多圈位置 */
	foc_real_t vel;	      /* 当前规划速度 (rad/s) */
	foc_real_t max_vel;   /* 最大巡航速度 (rad/s) */
	foc_real_t max_accel; /* 最大加速度 (rad/s^2) */
	foc_real_t max_decel; /* 最大减速度 (rad/s^2) */
} foc_traj_t;

typedef struct {
	foc_pid_t pid_speed;
	foc_pid_t pid_pos;
	foc_ramp_t speed_ramp;
	foc_lpf_t speed_lpf;
	foc_traj_t traj;
	foc_real_t vel_ff_gain; /* 位置模式下的规划速度前馈增益 */
	foc_real_t pos_err;	/* 最近一次规划位置与实际位置的跟随误差 (rad) */
} foc_speed_pos_loop_t;

void foc_speed_pos_loop_init(foc_speed_pos_loop_t *loop, foc_real_t i_max, foc_real_t speed_max);
void foc_speed_pos_loop_reset(foc_speed_pos_loop_t *loop, const foc_pos_t *current_pos,
			      foc_real_t current_speed);

void foc_traj_init(foc_traj_t *traj, foc_real_t max_vel, foc_real_t max_accel,
		   foc_real_t max_decel);
void foc_traj_step(foc_traj_t *traj, const foc_pos_t *target_pos, foc_real_t dt);

/* 速度环单步计算：返回目标 q 轴电流 (A) */
foc_real_t foc_speed_loop_step(foc_speed_pos_loop_t *loop, foc_real_t speed_ref,
			       foc_real_t speed_fbk, foc_real_t dt);

/* 位置环单步计算（级联 位置 -> 速度 -> Iq）：返回目标 q 轴电流 (A) */
foc_real_t foc_pos_loop_step(foc_speed_pos_loop_t *loop, const foc_pos_t *pos_ref,
			     const foc_pos_t *pos_fbk, foc_real_t speed_fbk, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SPEED_POS_LOOP_H */
