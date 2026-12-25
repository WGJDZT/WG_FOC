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

/* ==================== 永磁体磁链 psi_f 恒速稳态在线/离线辨识 ==================== */

typedef enum {
	FOC_FCAL_IDLE = 0,
	FOC_FCAL_SETTLE,  /* 恒速提速稳定等待阶段 */
	FOC_FCAL_MEASURE, /* 稳态采样积分计算 psi_f = (uq - Rs*iq - we*Ld*id) / we */
	FOC_FCAL_DONE,
	FOC_FCAL_FAILED
} foc_calib_flux_stage_t;

typedef struct {
	uint8_t pole_pairs;	      /* 电机极对数（用于同步计算转矩常数 Kt） */
	foc_real_t rs;		      /* 定子相电阻 (Ohm) */
	foc_real_t ld;		      /* d 轴电感 (H) */
	foc_real_t target_mech_speed; /* 标定目标恒定机械角速度 (rad/s，默认 30 rad/s) */
	foc_real_t min_elec_speed; /* 有效采样最低电角速度阈值 (rad/s，默认 30 rad/s) */
	foc_real_t settle_time_s;  /* 转速稳定等待时长 (s，默认 0.4 s) */
	foc_real_t measure_time_s; /* 稳态平均采样时长 (s，默认 0.6 s) */
} foc_calib_flux_cfg_t;

typedef struct {
	foc_calib_flux_cfg_t cfg;
	foc_calib_flux_stage_t stage;
	float timer_s;
	float sum_bemf;
	float sum_abs_we;
	uint32_t sample_cnt;

	/* 辨识结果 */
	foc_real_t flux_est; /* 辨识得到的永磁体磁链 psi_f (Wb) */
	float kt_est;	     /* 同步推导的转矩常数 Kt = 1.5 * pole_pairs * psi_f (N*m/A) */
} foc_calib_flux_t;

void foc_calib_flux_default_cfg(foc_calib_flux_cfg_t *cfg, const foc_motor_param_t *param);
void foc_calib_flux_start(foc_calib_flux_t *cal, const foc_calib_flux_cfg_t *cfg);

/*
 * 中环（1~4 kHz）步进执行永磁磁链辨识：
 *  在速度闭环恒速空载运行下，由稳态电压方程解析辨识 psi_f 与 Kt。
 *  返回 true 表示辨识结束（成功与否见 cal->stage == FOC_FCAL_DONE）。
 */
bool foc_calib_flux_step(foc_calib_flux_t *cal, const foc_dq_t *u_dq, const foc_dq_t *i_dq,
			 foc_real_t elec_speed, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CALIB_MOTOR_H */
