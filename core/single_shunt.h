/*
 * single_shunt.h - 单电阻（Single-Shunt）非对称移相采样窗口与三相电流重构模块
 *
 * 原理说明：
 *  在低成本单母线电阻采样拓扑中，当三相中心对称 SVPWM 占空比的两相邻相脉宽差小于 ADC 采样
 *  建立最小窗口 min_window_duty（典型 2~4 us 对应占空比）时，常规采样会出现盲区。
 *  本模块在左半周期对最大相上移、最小相下移，并在右半周期做等量反向补偿：
 *   - 保持每相平均占空比严格不变（零基波电压畸变）；
 *   - 在左半周期保证两个可采样有效窗口，分别测得 +i_max 与 -i_min，再按基尔霍夫定律
 *     重构第三相电流 i_mid = -(i_max + i_min)。
 */

#ifndef WG_FOC_SINGLE_SHUNT_H
#define WG_FOC_SINGLE_SHUNT_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 单电阻非对称移相输出与采样触发描述符 */
typedef struct {
	foc_pwm_duty_t duty_left; /* 左半周期移相后三相占空比 [0, 1] */
	foc_pwm_duty_t duty_right; /* 右半周期等量反向补偿占空比 [0, 1]（均值严格等于原占空比） */
	foc_real_t trig1_duty; /* 第 1 次 ADC 触发归一化位置（仅 idx_max 高边导通窗口中点） */
	foc_real_t trig2_duty; /* 第 2 次 ADC 触发归一化位置（仅 idx_min 低边导通窗口中点） */
	uint8_t idx_max; /* 最大占空比相索引（0=A, 1=B, 2=C），对应 +i_shunt1 */
	uint8_t idx_mid; /* 中间占空比相索引（0=A, 1=B, 2=C），由基尔霍夫定律重构 */
	uint8_t idx_min; /* 最小占空比相索引（0=A, 1=B, 2=C），对应 -i_shunt2 */
	bool shifted;	 /* 本拍是否触发了非对称移相补偿 */
} foc_single_shunt_win_t;

/* 计算单电阻非对称移相占空比与双 ADC 采样触发点（快环零浮点） */
void foc_single_shunt_calc_window(const foc_pwm_duty_t *duty_in, foc_real_t min_window_duty,
				  foc_single_shunt_win_t *win_out);

/* 根据两次母线电阻采样电流与窗口相序映射重构三相相电流（满足 ia + ib + ic = 0，零浮点） */
void foc_single_shunt_reconstruct(const foc_single_shunt_win_t *win, foc_real_t i_shunt1,
				  foc_real_t i_shunt2, foc_abc_t *i_abc_out);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SINGLE_SHUNT_H */
