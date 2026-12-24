/*
 * foc_calib_anticog.h - 齿槽转矩查找表自动正反转扫描标定模块
 */

#ifndef WG_FOC_CALIB_ANTICOG_H
#define WG_FOC_CALIB_ANTICOG_H

#include "foc_comp.h"
#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_ACAL_IDLE = 0,
	FOC_ACAL_SWEEP_FWD,
	FOC_ACAL_SWEEP_REV,
	FOC_ACAL_DONE,
	FOC_ACAL_FAILED
} foc_calib_anticog_stage_t;

typedef struct {
	foc_real_t hold_time_s;	 /* 每个槽位稳定保持采集时长 (s)，默认 0.02 s */
	foc_real_t settle_ratio; /* 前半段稳定丢弃比例 (0..1)，默认 0.5 */
	foc_real_t max_iq_limit; /* 标定过程允许的最大电流保护上限 (A) */
} foc_calib_anticog_cfg_t;

typedef struct {
	foc_calib_anticog_cfg_t cfg;
	foc_calib_anticog_stage_t stage;
	uint16_t slot_idx;
	foc_real_t slot_timer_s;
	float slot_iq_sum;
	uint32_t slot_samples;
	float fwd_iq[FOC_ANTICOG_LUT_SIZE];
	float rev_iq[FOC_ANTICOG_LUT_SIZE];

	/* 标定输出（直接可写入 foc_comp_anticog_set_table） */
	int8_t out_lut[FOC_ANTICOG_LUT_SIZE];
	foc_real_t out_max_iq;
} foc_calib_anticog_t;

void foc_calib_anticog_default_cfg(foc_calib_anticog_cfg_t *cfg);
void foc_calib_anticog_start(foc_calib_anticog_t *cal, const foc_calib_anticog_cfg_t *cfg);

/*
 * 在中环（1 kHz）位置闭环下推进齿槽表正反转扫描标定：
 * 正反转各扫一圈并求均值，自然抵消方向相反的静/库仑摩擦，仅保留纯周期性齿槽转矩。
 * @target_pos_out: 输出当前步骤应保持的目标单圈机械位置
 * @iq_fbk:         当前实际 q 轴维持电流 (A)
 * 返回 true 表示标定结束（检查 cal->stage == FOC_ACAL_DONE）
 */
bool foc_calib_anticog_step(foc_calib_anticog_t *cal, foc_real_t iq_fbk, foc_pos_t *target_pos_out,
			    foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CALIB_ANTICOG_H */
