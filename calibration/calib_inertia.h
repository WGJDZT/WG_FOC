/*
 * calib_inertia.h - 基于锁相正弦激励的机械转动惯量 J 与粘滞阻尼 B 在线/离线辨识模块
 *
 * 原理说明：
 *  在电流闭环下注入正弦力矩激励 iq(t) = iq_amp * sin(w_exc * t)，对稳态机械转速 w(t) 做整周期
 *  正交锁相解调（自动免疫直流负载扰动与微分噪声），解析求得转动惯量 J (kg*m^2) 与粘滞阻尼 B
 *  (N*m*s/rad)，可直接喂入 foc_lqr_design_pos_dare() / foc_lqr_design_speed_dare() 自动整定 LQR。
 */

#ifndef WG_FOC_CALIB_INERTIA_H
#define WG_FOC_CALIB_INERTIA_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_ICAL_IDLE = 0,
	FOC_ICAL_WARMUP,  /* 预热周期，等待机械瞬态衰减进入正弦稳态 */
	FOC_ICAL_MEASURE, /* 整周期正交锁相积分采样 */
	FOC_ICAL_DONE,
	FOC_ICAL_FAILED
} foc_calib_inertia_stage_t;

typedef struct {
	float kt;	   /* 电机转矩常数 Kt = 1.5 * pole_pairs * flux_linkage (N*m/A) */
	foc_real_t iq_amp; /* 正弦激励 q 轴电流幅值 (A)，默认 1.5 A */
	float exc_freq_hz; /* 激励正弦频率 (Hz)，默认 3.0 Hz */
	uint16_t warmup_cycles;	 /* 预热完整周期数，默认 2 */
	uint16_t measure_cycles; /* 采样积分完整周期数，默认 6 */
} foc_calib_inertia_cfg_t;

typedef struct {
	foc_calib_inertia_cfg_t cfg;
	foc_calib_inertia_stage_t stage;
	float phase_rad;
	float measure_time_s;
	float sin_acc;
	float cos_acc;

	/* 辨识结果（SI 国际单位，可直接填入 foc_lqr_plant_t） */
	float inertia_j; /* 转动惯量 J (kg*m^2) */
	float damping_b; /* 粘滞阻尼 B (N*m*s/rad) */
} foc_calib_inertia_t;

void foc_calib_inertia_default_cfg(foc_calib_inertia_cfg_t *cfg, float kt);
void foc_calib_inertia_start(foc_calib_inertia_t *cal, const foc_calib_inertia_cfg_t *cfg);

/*
 * 中环（1~4 kHz）步进执行惯量辨识：
 *  @mech_speed: 当前实测机械角速度 (rad/s)
 *  @iq_cmd_out: 输出给电流环的目标 q 轴电流 (A)
 *  @dt:         中环采样周期 (s)
 *  返回 true 表示辨识结束（成功与否见 cal->stage == FOC_ICAL_DONE）
 */
bool foc_calib_inertia_step(foc_calib_inertia_t *cal, foc_real_t mech_speed, foc_real_t *iq_cmd_out,
			    foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CALIB_INERTIA_H */
