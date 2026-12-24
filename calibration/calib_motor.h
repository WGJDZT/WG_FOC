/*
 * calib_motor.h - 电机电气参数（相电阻 Rs 与相电感 Ls）离线辨识
 */

#ifndef WG_FOC_CALIB_MOTOR_H
#define WG_FOC_CALIB_MOTOR_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_MCAL_IDLE = 0,
	FOC_MCAL_MEASURE_RS,
	FOC_MCAL_DISCHARGE, /* Rs 测量后短暂零电压泄放直流电流，消除 Ls 辨识偏置 */
	FOC_MCAL_MEASURE_LS,
	FOC_MCAL_DONE,
	FOC_MCAL_FAILED
} foc_calib_motor_stage_t;

typedef struct {
	foc_real_t test_current;  /* Rs 测量目标直流电流 (A) */
	foc_real_t max_voltage;	  /* 辨识过程安全电压上限 (V) */
	foc_real_t rs_duration_s; /* Rs 稳定与平均采样总时长 (s) */
	foc_real_t discharge_s;	  /* Rs 完成后泄放时长 (s)，默认 0.05 s */
	foc_real_t ls_test_v;	  /* Ls 测量高频方波激励电压幅值 (V) */
	uint32_t ls_pulses;	  /* Ls 测量方波翻转次数 */
} foc_calib_motor_cfg_t;

typedef struct {
	foc_calib_motor_cfg_t cfg;
	foc_calib_motor_stage_t stage;
	foc_real_t timer_s;
	foc_real_t v_alpha_cmd;
	foc_real_t rs_est;
	foc_real_t ls_est;

	/* 累加统计状态 */
	float sum_v;
	float sum_i;
	uint32_t sample_cnt;
	float prev_i_alpha;
	float sum_v_eff; /* 扣除电阻压降后的有效电感电压累加 */
	float sum_di_dt;
	int8_t ls_sign;
	uint32_t ls_pulse_cnt;
} foc_calib_motor_t;

void foc_calib_motor_default_cfg(foc_calib_motor_cfg_t *cfg);
void foc_calib_motor_start(foc_calib_motor_t *cal, const foc_calib_motor_cfg_t *cfg);

/* 快环辨识单步推进，结束返回 true（成功与否见 cal->stage == FOC_MCAL_DONE） */
bool foc_calib_motor_step(foc_calib_motor_t *cal, const foc_ab_t *i_ab, foc_ab_t *u_ab_out,
			  foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CALIB_MOTOR_H */
