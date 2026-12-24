/*
 * foc_pid.h - 通用离散 PID 控制器（支持抗积分饱和、微分滤波与前馈）
 */

#ifndef WG_FOC_PID_H
#define WG_FOC_PID_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t kp;
	foc_real_t ki;
	foc_real_t kd;
	foc_real_t kb; /* 抗积分饱和回算系数（0 表示使用条件钳位） */
	foc_real_t out_min;
	foc_real_t out_max;
	foc_real_t d_lpf_alpha; /* 微分项低通滤波系数，范围 (0, 1] */

	/* 内部状态 */
	foc_real_t integral;
	foc_real_t prev_err;
	foc_real_t d_filt;
	foc_real_t last_out;
	bool initialized;
} foc_pid_t;

void foc_pid_init(foc_pid_t *pid, foc_real_t kp, foc_real_t ki, foc_real_t kd, foc_real_t out_min,
		  foc_real_t out_max);
void foc_pid_set_gains(foc_pid_t *pid, foc_real_t kp, foc_real_t ki, foc_real_t kd);
void foc_pid_set_limits(foc_pid_t *pid, foc_real_t out_min, foc_real_t out_max);
void foc_pid_reset(foc_pid_t *pid);

/* 执行单步离散 PID 计算，ff 为输出限幅前叠加的前馈项 */
foc_real_t foc_pid_step(foc_pid_t *pid, foc_real_t ref, foc_real_t fbk, foc_real_t ff,
			foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PID_H */
