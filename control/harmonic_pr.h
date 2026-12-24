/*
 * harmonic_pr.h - 自适应频率准比例谐振（Quasi-PR / SOGI）谐波电流抑制器
 *
 * 原理说明：
 *  逆变器死区非线性与永磁体 5/7 次空间谐波会在旋转 d/q 坐标系中产生 6*we（及 12*we）周期性电流
 *  脉动。本模块采用二阶广义积分器（SOGI）状态空间实现自适应准谐振控制器：
 *    G_PR(s) = (2 * Kr * wc * s) / (s^2 + 2 * wc * s + w0^2),  w0 = harmonic_order * |we|
 *  具备零除法、频率实时跟踪转速、低速自动旁路与输出幅值安全钳位特性（快环零浮点）。
 */

#ifndef WG_FOC_HARMONIC_PR_H
#define WG_FOC_HARMONIC_PR_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	bool enabled; /* 是否启用谐波抑制器（默认 false，运行期按需开启） */
	uint8_t harmonic_order; /* 抑制的电角度谐波次数（典型为 6，对应 5/7 次空间谐波） */
	foc_real_t kr;	     /* 谐振峰增益 Kr（单位：V/A） */
	foc_real_t wc_rad_s; /* 准谐振阻尼带宽 wc = 2*pi*fc（单位：rad/s，典型 20~60） */
	foc_real_t min_we; /* 启动谐波抑制的最低电角速度阈值（单位：rad/s，防静止漂移） */
	foc_real_t out_limit; /* 谐波补偿电压输出安全限幅（单位：V，如 2.0 V） */
	foc_real_t x1;	      /* SOGI 同相状态（谐振输出电压，单位：V） */
	foc_real_t x2;	      /* SOGI 正交内部状态 */
} foc_harmonic_pr_t;

void foc_harmonic_pr_init(foc_harmonic_pr_t *pr, uint8_t harmonic_order, foc_real_t kr,
			  foc_real_t wc_rad_s, foc_real_t out_limit);
void foc_harmonic_pr_reset(foc_harmonic_pr_t *pr);

/* 单步推进自适应频率准谐振控制器，返回补偿电压 (V)（快环零浮点） */
foc_real_t foc_harmonic_pr_step(foc_harmonic_pr_t *pr, foc_real_t err, foc_real_t elec_speed,
				foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HARMONIC_PR_H */
