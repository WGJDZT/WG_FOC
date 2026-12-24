/*
 * calib_encoder.h - 有感编码器方向检测与电角度零点偏移自动对齐
 */

#ifndef WG_FOC_CALIB_ENCODER_H
#define WG_FOC_CALIB_ENCODER_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_ECAL_IDLE = 0,
	FOC_ECAL_ALIGN_HOLD,
	FOC_ECAL_SWEEP_FWD,
	FOC_ECAL_SWEEP_REV,
	FOC_ECAL_DONE,
	FOC_ECAL_FAILED
} foc_calib_encoder_stage_t;

typedef struct {
	uint8_t pole_pairs;
	foc_real_t align_voltage; /* 吸合与开环扫描电压幅值 (V) */
	foc_real_t align_time_s;  /* 初始 0 度吸合保持时间 (s) */
	foc_real_t sweep_speed;	  /* 开环扫描电角速度 (rad/s) */
	foc_real_t sweep_angle;	  /* 正反转扫描电角度范围（默认 2*pi） */
} foc_calib_encoder_cfg_t;

typedef struct {
	foc_calib_encoder_cfg_t cfg;
	foc_calib_encoder_stage_t stage;
	foc_real_t timer_s;
	foc_real_t cmd_elec_angle;
	foc_real_t prev_raw_mech;
	float mech_accum_fwd; /* 正向扫描累计机械角位移 (rad)，用于方向与极对数校验 */
	float fwd_sin_pos;
	float fwd_cos_pos;
	float fwd_sin_neg;
	float fwd_cos_neg;
	uint32_t fwd_samples;
	float rev_sin_sum;
	float rev_cos_sum;
	uint32_t rev_samples;

	/* 校准结果 */
	int8_t detected_dir;
	uint8_t detected_pole_pairs; /* 实测估算极对数（供诊断核对配置是否一致） */
	bool pole_pairs_matched;     /* 实测极对数与 cfg.pole_pairs 是否一致 */
	foc_real_t detected_elec_offset;
} foc_calib_encoder_t;

void foc_calib_encoder_default_cfg(foc_calib_encoder_cfg_t *cfg);
void foc_calib_encoder_start(foc_calib_encoder_t *cal, const foc_calib_encoder_cfg_t *cfg);

/* 快环推进编码器方向与零偏校准，结束返回 true */
bool foc_calib_encoder_step(foc_calib_encoder_t *cal, foc_real_t raw_mech_angle, foc_ab_t *u_ab_out,
			    foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CALIB_ENCODER_H */
