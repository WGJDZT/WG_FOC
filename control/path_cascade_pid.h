/*
 * path_cascade_pid.h - 控制路径 1（默认）：纯 PID 串级控制路径
 *                      位置 PID -> 速度 PI -> d/q 电流 PI（含梯形轨迹规划与速度前馈）
 */

#ifndef WG_FOC_PATH_CASCADE_PID_H
#define WG_FOC_PATH_CASCADE_PID_H

#include "control/current_loop.h"
#include "control/pid.h"
#include "core/math_util.h"
#include "core/traj.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_current_loop_t current_loop; /* d/q 轴双电流环（PI + 解耦 + 圆形电压限幅） */
	foc_pid_t pid_speed;		 /* 速度环 PI，输出目标 q 轴电流 (A) */
	foc_pid_t pid_pos;		 /* 位置环 P/PI，输出目标机械角速度 (rad/s) */
	foc_ramp_t speed_ramp;		 /* 速度模式指令斜坡限幅器 */
	foc_lpf_t speed_lpf;		 /* 反馈机械角速度一阶低通滤波器 */
	foc_traj_t traj;		 /* 公共无溢出多圈梯形速度轨迹规划器 */
	foc_real_t vel_ff_gain;		 /* 轨迹速度前馈权重 [0, 1]，默认 1.0 */
	foc_real_t pos_err;		 /* 最新有界位置跟踪误差 (rad) */
} foc_path_cascade_pid_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PATH_CASCADE_PID_H */
