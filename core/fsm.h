/*
 * fsm.h - FOC 电机运行状态机
 */

#ifndef WG_FOC_FSM_H
#define WG_FOC_FSM_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t align_voltage;	/* 转子预定位 d 轴吸合电压 (V) */
	foc_real_t align_time_s;	/* 转子预定位保持时间 (s) */
	foc_real_t openloop_iq;		/* 无感开环强拖电流 (A) */
	foc_real_t openloop_accel_elec; /* 无感开环强拖电角加速度 (rad/s^2) */
	foc_real_t handover_elec_speed; /* 切入闭环的电角速度阈值 (rad/s) */
	bool use_sensorless_startup; /* 为 true 时运行前自动经过 ALIGN -> OPENLOOP_START */
	bool enable_flying_start; /* 为 true 时使能前先短暂高阻态捕捉飞车转速，达标直接无冲击切环 */
	foc_real_t flying_start_time_s; /* 飞车捕捉窗口时长 (s，默认 0.02 s) */
	foc_real_t flying_start_min_elec_speed; /* 判定为飞车直切的最低电角速度 (rad/s，默认 30) */
} foc_fsm_cfg_t;

typedef struct {
	foc_fsm_cfg_t cfg;
	foc_state_t state;
	foc_state_t requested_state;
	foc_real_t state_timer_s;
	foc_real_t openloop_angle;
	foc_real_t openloop_speed;
	foc_real_t coasting_elec_speed; /* 飞车捕捉期间由传感器/观测器测得的实时电角速度 (rad/s) */
	bool calib_done;
	bool calib_failed;
} foc_fsm_t;

void foc_fsm_default_cfg(foc_fsm_cfg_t *cfg);
void foc_fsm_init(foc_fsm_t *fsm, const foc_fsm_cfg_t *cfg);
foc_err_t foc_fsm_request_state(foc_fsm_t *fsm, foc_state_t target);
void foc_fsm_notify_calib_result(foc_fsm_t *fsm, bool ok);
void foc_fsm_force_fault(foc_fsm_t *fsm);

/*
 * 推进状态机定时与状态跳转（在中环周期调用）
 * 返回 true 表示本次调用发生了状态切换
 */
bool foc_fsm_step(foc_fsm_t *fsm, bool has_fatal_fault, bool sensor_valid, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_FSM_H */
