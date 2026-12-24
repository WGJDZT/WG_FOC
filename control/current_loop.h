/*
 * current_loop.h - d/q 轴双电流闭环控制器（含解耦前馈与圆形电压限幅）
 */

#ifndef WG_FOC_CURRENT_LOOP_H
#define WG_FOC_CURRENT_LOOP_H

#include "control/pid.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_pid_t pid_id;
	foc_pid_t pid_iq;
	bool enable_decoupling; /* 是否启用交叉耦合与反电动势前馈 */
	foc_real_t v_mod_limit; /* 相对母线电压的最大调制系数（默认 1/sqrt(3)） */
	foc_real_t v_abs_limit; /* 可选绝对电压上限 (V, 0 表示仅受母线电压约束) */
} foc_current_loop_t;

void foc_current_loop_init(foc_current_loop_t *loop);
void foc_current_loop_reset(foc_current_loop_t *loop);

/*
 * 基于极零点对消的电流环带宽自整定：
 * Kp_d = Ld * wc, Ki_d = Rs * wc; Kp_q = Lq * wc, Ki_q = Rs * wc
 */
void foc_current_loop_auto_tune(foc_current_loop_t *loop, const foc_motor_param_t *param,
				foc_real_t bandwidth_hz);

/* 执行单步快环 d/q 轴电流闭环计算 */
void foc_current_loop_step(foc_current_loop_t *loop, const foc_motor_param_t *param,
			   const foc_dq_t *i_dq_ref, const foc_dq_t *i_dq_fbk,
			   foc_real_t elec_speed, foc_real_t v_bus, foc_real_t dt,
			   foc_dq_t *u_dq_out);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CURRENT_LOOP_H */
