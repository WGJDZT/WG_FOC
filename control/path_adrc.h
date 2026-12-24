/*
 * path_adrc.h - 线性自抗扰控制路径（外环位置 PID -> 速度 LADRC + 内环 FOC 电流环）
 *               仅在 FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC 时启用
 */

#ifndef WG_FOC_PATH_ADRC_H
#define WG_FOC_PATH_ADRC_H

#include "control/adrc.h"
#include "control/current_loop.h"
#include "control/pid.h"
#include "core/math_util.h"
#include "core/traj.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_current_loop_t current_loop; /* 内环：d/q 轴 FOC 电流闭环 */
	foc_adrc_speed_t speed_adrc; /* 速度环：一阶线性自抗扰控制器（主动抗负载扰动） */
	foc_pid_t pid_pos;	/* 位置外环（输出速度指令） */
	foc_ramp_t speed_ramp;	/* 速度斜坡发生器 */
	foc_lpf_t speed_lpf;	/* 速度反馈低通滤波 */
	foc_traj_t traj;	/* 多圈无溢出梯形速度轨迹规划器 */
	foc_real_t vel_ff_gain; /* 轨迹速度前馈增益 */
	foc_real_t pos_err;	/* 当前位置跟随误差 (rad) */
} foc_path_adrc_t;

/* ADRC 路径专属带宽与增益配置入口（在 FOC_CTRL_PATH_ADRC 下可用） */
void foc_path_adrc_set_speed_params(foc_path_adrc_t *path, foc_real_t wc_hz, foc_real_t wo_hz,
				    foc_real_t b0_ms);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PATH_ADRC_H */
