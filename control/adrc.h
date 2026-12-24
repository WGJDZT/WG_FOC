/*
 * adrc.h - 一阶线性自抗扰速度控制器（LADRC）积木
 *
 * 原理说明：
 *  - 将负载转矩、摩擦力、阻尼与转动惯量摄动统一视为「总扰动」f，建立扩张状态模型：
 *      d(w)/dt = b0 * iq + f,   d(f)/dt = h
 *  - 通过二阶线性扩张状态观测器（LESO，观测器带宽 wo）实时估计转速 z1 与总扰动 z2，
 *    在前馈中主动抵消总扰动：iq = (wc * (w_ref - z1) - z2) / b0；
 *  - 加速度/扰动与控制增益 b0 统一按 1e-3 缩放到「rad/s per ms」量纲，保证 IQ20
 * 定点零溢出、零浮点。
 */

#ifndef WG_FOC_ADRC_H
#define WG_FOC_ADRC_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t wc_hz; /* 控制器带宽 fc (Hz)，决定速度跟踪响应快慢（默认 20 Hz） */
	foc_real_t wo_hz; /* 扩张状态观测器带宽 fo (Hz)，通常取 2~4 倍 fc（默认 35 Hz） */
	foc_real_t b0_ms;   /* 缩放控制增益 b0 * 1e-3 (rad/s per ms per A)，默认 1.0 */
	foc_real_t out_min; /* 输出电流下限 (A) */
	foc_real_t out_max; /* 输出电流上限 (A) */

	/* LESO 运行态 */
	foc_real_t z1;	     /* 估计机械角速度 (rad/s) */
	foc_real_t z2_ms;    /* 估计缩放总扰动加速度 (rad/s per ms) */
	foc_real_t last_out; /* 上一拍输出 q 轴电流 (A) */
} foc_adrc_speed_t;

void foc_adrc_speed_init(foc_adrc_speed_t *adrc, foc_real_t wc_hz, foc_real_t wo_hz,
			 foc_real_t b0_ms, foc_real_t out_min, foc_real_t out_max);
void foc_adrc_speed_reset(foc_adrc_speed_t *adrc, foc_real_t init_speed);
void foc_adrc_speed_set_params(foc_adrc_speed_t *adrc, foc_real_t wc_hz, foc_real_t wo_hz,
			       foc_real_t b0_ms);
void foc_adrc_speed_set_limits(foc_adrc_speed_t *adrc, foc_real_t out_min, foc_real_t out_max);

/* 在线步进计算（中环零浮点），返回目标 q 轴电流 Iq_ref (A) */
foc_real_t foc_adrc_speed_step(foc_adrc_speed_t *adrc, foc_real_t vel_ref, foc_real_t vel_fbk,
			       foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_ADRC_H */
