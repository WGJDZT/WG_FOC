/*
 * single_shunt.c - 单电阻非对称移相采样窗口与三相电流重构实现（兼容浮点与 IQ20 定点，零浮点）
 */

#include "core/single_shunt.h"
#include "core/math_util.h"

#if FOC_ENABLE_SINGLE_SHUNT

/**
 * sort_three_duties() - 对三相占空比按升序排序并输出对应的相索引
 * @d: 输入三相占空比数组 [3]（0=A, 1=B, 2=C）
 * @idx: 输出升序排序后的相索引数组 [3]（idx[0]=min, idx[1]=mid, idx[2]=max）
 */
static void sort_three_duties(const foc_real_t d[3], uint8_t idx[3])
{
	uint8_t tmp;

	idx[0] = 0U;
	idx[1] = 1U;
	idx[2] = 2U;

	if (d[idx[0]] > d[idx[1]]) {
		tmp = idx[0];
		idx[0] = idx[1];
		idx[1] = tmp;
	}
	if (d[idx[1]] > d[idx[2]]) {
		tmp = idx[1];
		idx[1] = idx[2];
		idx[2] = tmp;
	}
	if (d[idx[0]] > d[idx[1]]) {
		tmp = idx[0];
		idx[0] = idx[1];
		idx[1] = tmp;
	}
}

/**
 * foc_single_shunt_calc_window() - 计算单电阻非对称移相占空比与双 ADC 采样触发时刻
 * @duty_in: 标准中心对称 SVPWM 三相占空比指针（范围 [0, 1]）
 * @min_window_duty: 满足 ADC 采样与运放建立所需的最小有效窗口占空比（如 0.04~0.08）
 * @win_out: 输出的非对称移相比较值、双触发时刻与相序映射结构体指针
 */
void foc_single_shunt_calc_window(const foc_pwm_duty_t *duty_in, foc_real_t min_window_duty,
				  foc_single_shunt_win_t *win_out)
{
	foc_real_t d_in[3], d_l[3], d_r[3];
	uint8_t idx[3];
	foc_real_t d_min, d_mid, d_max, w1, w2;
	foc_real_t shift_max = FOC_ZERO;
	foc_real_t shift_min = FOC_ZERO;

	if (duty_in == NULL || win_out == NULL)
		return;

	d_in[0] = foc_clamp(duty_in->ta, FOC_ZERO, FOC_ONE);
	d_in[1] = foc_clamp(duty_in->tb, FOC_ZERO, FOC_ONE);
	d_in[2] = foc_clamp(duty_in->tc, FOC_ZERO, FOC_ONE);
	sort_three_duties(d_in, idx);

	win_out->idx_min = idx[0];
	win_out->idx_mid = idx[1];
	win_out->idx_max = idx[2];

	d_min = d_in[idx[0]];
	d_mid = d_in[idx[1]];
	d_max = d_in[idx[2]];

	d_l[0] = d_in[0];
	d_l[1] = d_in[1];
	d_l[2] = d_in[2];
	d_r[0] = d_in[0];
	d_r[1] = d_in[1];
	d_r[2] = d_in[2];

	/*
	 * 若相邻两相占空比之差小于最小采样窗口：
	 * - w1 = d_max - d_mid < min_win：左半周期上移最大相、右半周期等量下移，保持均值不变；
	 * - w2 = d_mid - d_min < min_win：左半周期下移最小相、右半周期等量上移，保持均值不变。
	 */
	w1 = d_max - d_mid;
	w2 = d_mid - d_min;
	if (min_window_duty > FOC_ZERO) {
		if (w1 < min_window_duty) {
			foc_real_t req = min_window_duty - w1;
			foc_real_t head = FOC_ONE - d_max;

			shift_max = (req < head) ? req : head;
			if (shift_max > d_max)
				shift_max = d_max;
			d_l[idx[2]] = d_max + shift_max;
			d_r[idx[2]] = d_max - shift_max;
		}
		if (w2 < min_window_duty) {
			foc_real_t req = min_window_duty - w2;
			foc_real_t foot = d_min;
			foc_real_t head_r = FOC_ONE - d_min;

			shift_min = (req < foot) ? req : foot;
			if (shift_min > head_r)
				shift_min = head_r;
			d_l[idx[0]] = d_min - shift_min;
			d_r[idx[0]] = d_min + shift_min;
		}
	}

	win_out->duty_left.ta = d_l[0];
	win_out->duty_left.tb = d_l[1];
	win_out->duty_left.tc = d_l[2];
	win_out->duty_right.ta = d_r[0];
	win_out->duty_right.tb = d_r[1];
	win_out->duty_right.tc = d_r[2];

	/* 两个 ADC 触发点分别落在左半周期两有效矢量窗口中点，避开开关振铃 */
	win_out->trig1_duty = foc_mul(FOC_HALF, d_l[idx[2]] + d_l[idx[1]]);
	win_out->trig2_duty = foc_mul(FOC_HALF, d_l[idx[1]] + d_l[idx[0]]);
	win_out->shifted = (shift_max > FOC_ZERO || shift_min > FOC_ZERO);
}

/**
 * foc_single_shunt_reconstruct() - 依据双母线采样电流与窗口相序重构三相相电流
 * @win: 与采样时刻匹配的单电阻采样窗口结构体指针
 * @i_shunt1: 第 1 次触发采得的母线电阻电流（对应 +i_max，单位：A）
 * @i_shunt2: 第 2 次触发采得的母线电阻电流（对应 -i_min，单位：A）
 * @i_abc_out: 输出的重构三相相电流结构体指针（严格满足 ia + ib + ic = 0，单位：A）
 */
void foc_single_shunt_reconstruct(const foc_single_shunt_win_t *win, foc_real_t i_shunt1,
				  foc_real_t i_shunt2, foc_abc_t *i_abc_out)
{
	foc_real_t ph[3];

	if (win == NULL || i_abc_out == NULL)
		return;
	if (win->idx_max > 2U || win->idx_mid > 2U || win->idx_min > 2U)
		return;

	ph[win->idx_max] = i_shunt1;
	ph[win->idx_min] = -i_shunt2;
	ph[win->idx_mid] = i_shunt2 - i_shunt1; /* -(i_max + i_min) */

	i_abc_out->a = ph[0];
	i_abc_out->b = ph[1];
	i_abc_out->c = ph[2];
}

#else
typedef int foc_single_shunt_disabled_t;
#endif /* FOC_ENABLE_SINGLE_SHUNT */
