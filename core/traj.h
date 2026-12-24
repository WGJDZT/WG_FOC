/*
 * traj.h - 公共无溢出多圈梯形 / S 型（加加速度受限）速度轨迹规划器
 *          供串级 PID、混用 LQR、ADRC 等各控制路径共享
 */

#ifndef WG_FOC_TRAJ_H
#define WG_FOC_TRAJ_H

#include "core/math_util.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 多圈位置误差计算安全上限（保证 IQ20 定点永不溢出） */
#define FOC_POS_ERR_CLAMP FOC_R(500.0)

/* 多圈速度轨迹规划器（支持梯形速度与可选 S 型加加速度受限曲线） */
typedef struct {
	bool enabled;
	foc_pos_t pos;	  /* 当前规划多圈位置（圈数 + 单圈角） */
	foc_real_t vel;	  /* 当前规划机械角速度 (rad/s) */
	foc_real_t accel; /* 当前步实际规划加速度 (rad/s^2，供 LQR/前馈控制使用) */
	foc_real_t max_vel;   /* 最大巡航速度 (rad/s) */
	foc_real_t max_accel; /* 最大加速度 (rad/s^2) */
	foc_real_t max_decel; /* 最大减速度 (rad/s^2) */
	foc_real_t
	    max_jerk_ms; /* 缩放最大加加速度 J*1e-3 (rad/s^2 per ms，0=传统梯形，>0=S 曲线) */
} foc_traj_t;

void foc_traj_init(foc_traj_t *traj, foc_real_t max_vel, foc_real_t max_accel,
		   foc_real_t max_decel);
void foc_traj_reset(foc_traj_t *traj, const foc_pos_t *cur_pos, foc_real_t cur_vel);

/* 设置 S 型曲线加加速度上限 (rad/s^3，传 <= 0 退回传统梯形规划) */
void foc_traj_set_jerk(foc_traj_t *traj, float max_jerk_rad_s3);

/* 推进单步多圈轨迹规划（快/中环零浮点） */
void foc_traj_step(foc_traj_t *traj, const foc_pos_t *target_pos, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_TRAJ_H */
