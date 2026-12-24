/*
 * svpwm.h - 空间矢量脉宽调制（SVPWM，支持 7 段/5 段与死区补偿）
 */

#ifndef WG_FOC_SVPWM_H
#define WG_FOC_SVPWM_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_SVPWM_7SEG = 0, /* 中心对称 7 段式（谐波更低） */
	FOC_SVPWM_5SEG = 1  /* 下钳位 5 段式（开关损耗更低） */
} foc_svpwm_mode_t;

typedef struct {
	foc_svpwm_mode_t mode;
	foc_real_t max_mod_index; /* 最大线性调制比（默认 1/sqrt(3) ~= 0.57735） */
	bool enable_overmodulation; /* 是否启用六边形等相角过调制（最高利用 2/3 母线电压，默认
				       false） */
	foc_real_t duty_min;	   /* 允许最小占空比 [0, 1]（预留自举充电时间） */
	foc_real_t duty_max;	   /* 允许最大占空比 [0, 1]（预留 ADC 采样窗口） */
	bool enable_deadtime_comp; /* 是否启用基于相电流方向的死区补偿 */
	foc_real_t deadtime_comp;  /* 死区补偿占空比幅值 (t_dead / T_pwm) */
	foc_real_t deadtime_i_th;  /* 过零平滑过渡电流阈值 (A) */
} foc_svpwm_cfg_t;

/* 填充默认 SVPWM 配置 */
void foc_svpwm_default_cfg(foc_svpwm_cfg_t *cfg);

/*
 * 根据静止坐标系电压矢量 (u_alpha, u_beta) 与母线电压计算三相归一化占空比
 * @cfg:    SVPWM 配置（传 NULL 使用默认配置）
 * @u_ab:   目标静止坐标系电压矢量 (V)
 * @v_bus:  当前直流母线电压 (V)
 * @duty:   输出三相占空比 [0.0, 1.0]
 * @sector: 可选输出扇区号 [1..6]
 */
foc_err_t foc_svpwm_calc(const foc_svpwm_cfg_t *cfg, const foc_ab_t *u_ab, foc_real_t v_bus,
			 foc_pwm_duty_t *duty, uint8_t *sector);

/* 基于相电流方向叠加死区补偿 */
void foc_svpwm_deadtime_comp(const foc_svpwm_cfg_t *cfg, const foc_abc_t *i_abc,
			     foc_pwm_duty_t *duty);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SVPWM_H */
