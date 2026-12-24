/*
 * math_util.h - 面向实时 FOC 的轻量级数学与通用校验原语（支持浮点与 IQ 定点）
 */

#ifndef WG_FOC_MATH_H
#define WG_FOC_MATH_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 一阶低通滤波器 */
typedef struct {
	foc_real_t y;	  /* 滤波输出状态 */
	foc_real_t alpha; /* 平滑系数，范围 (0, 1] */
	bool initialized;
} foc_lpf_t;

/* 斜率限幅器 / 斜坡发生器 */
typedef struct {
	foc_real_t current;
	foc_real_t max_rate; /* 最大变化率（单位/秒，> 0 生效） */
} foc_ramp_t;

/* 正交锁相环（PLL），用于角度平滑跟踪与角速度估算 */
typedef struct {
	foc_real_t kp; /* 比例增益 (2 * zeta * wn) */
	foc_real_t wn; /* 自然角频率 (rad/s)，积分项按 wn*dt*(wn*err) 防止定点溢出 */
	foc_real_t angle;	/* 估计角度 [0, 2*pi) (rad) */
	foc_real_t speed;	/* 估计角速度 (rad/s) */
	foc_real_t speed_limit; /* 可选角速度限幅 (rad/s, 0 表示不限幅) */
} foc_pll_t;

/* 基础标量运算 */
static inline foc_real_t foc_clamp(foc_real_t x, foc_real_t min_v, foc_real_t max_v)
{
	if (x < min_v)
		return min_v;
	if (x > max_v)
		return max_v;
	return x;
}

static inline foc_real_t foc_abs(foc_real_t x)
{
	return (x < FOC_ZERO) ? -x : x;
}

static inline foc_real_t foc_sign(foc_real_t x)
{
	if (x > FOC_ZERO)
		return FOC_ONE;
	if (x < FOC_ZERO)
		return -FOC_ONE;
	return FOC_ZERO;
}

static inline foc_real_t foc_sat(foc_real_t x, foc_real_t width)
{
	if (width <= FOC_ZERO)
		return foc_sign(x);
	return foc_clamp(foc_div(x, width), -FOC_ONE, FOC_ONE);
}

/* 角度归一化（常见区间无 fmodf 快速路径） */
foc_real_t foc_wrap_2pi(foc_real_t angle);
foc_real_t foc_wrap_pi(foc_real_t angle);

/* 多圈机械位置运算（消除定点大圈数溢出） */
void foc_pos_normalize(foc_pos_t *pos);
foc_pos_t foc_pos_make(int32_t turns, foc_real_t angle);
foc_pos_t foc_pos_from_rad(foc_real_t rad);
void foc_pos_add_rad(foc_pos_t *pos, foc_real_t delta_rad);
/* 计算 target - actual (rad)，先对圈数差限幅，保证定点大偏差不溢出 */
foc_real_t foc_pos_diff_rad(const foc_pos_t *target, const foc_pos_t *actual, foc_real_t max_abs);

/* 快速三角函数、防溢出开方与二维矢量模长 */
void foc_sin_cos(foc_real_t angle, foc_real_t *sin_out, foc_real_t *cos_out);
foc_real_t foc_atan2(foc_real_t y, foc_real_t x);
foc_real_t foc_sqrt(foc_real_t x);
/* 计算 sqrt(a*a + b*b)，定点下采用 64 位中间运算避免大电流/大电压平方溢出 */
foc_real_t foc_hypot(foc_real_t a, foc_real_t b);
/* 计算 sqrt(a * b)（a, b >= 0），定点下采用 64 位乘积开方避免中间乘积溢出 */
foc_real_t foc_sqrt_mul(foc_real_t a, foc_real_t b);

/* 二维矢量幅值限幅（发生限幅时返回 true） */
bool foc_vec_limit(foc_real_t *x, foc_real_t *y, foc_real_t max_mag);

/* 公共 Modbus CRC-16 校验（多项式 0xA001，初值 0xFFFF），供协议与查找表共用 */
uint16_t foc_crc16_modbus_update(uint16_t crc, const uint8_t *data, size_t len);
uint16_t foc_crc16_modbus(const uint8_t *data, size_t len);

/* 一阶低通滤波器接口 */
void foc_lpf_init(foc_lpf_t *lpf, foc_real_t cutoff_hz, foc_real_t dt);
void foc_lpf_reset(foc_lpf_t *lpf, foc_real_t init_val);
foc_real_t foc_lpf_step(foc_lpf_t *lpf, foc_real_t x);

/* 斜坡发生器接口 */
void foc_ramp_init(foc_ramp_t *ramp, foc_real_t init_val, foc_real_t max_rate);
foc_real_t foc_ramp_step(foc_ramp_t *ramp, foc_real_t target, foc_real_t dt);

/* 正交锁相环接口 */
void foc_pll_init(foc_pll_t *pll, foc_real_t bandwidth_hz, foc_real_t damping,
		  foc_real_t speed_limit);
void foc_pll_reset(foc_pll_t *pll, foc_real_t angle, foc_real_t speed);
void foc_pll_step_sincos(foc_pll_t *pll, foc_real_t sin_meas, foc_real_t cos_meas, foc_real_t dt);
void foc_pll_step_angle(foc_pll_t *pll, foc_real_t meas_angle, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_MATH_H */
