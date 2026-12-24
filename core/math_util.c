/*
 * math_util.c - 快速三角函数、角度归一化、多圈位置、CRC16、滤波与 PLL 实现
 *              同时兼容单精度浮点 (FOC_USE_FLOAT=1) 与 IQ 定点 (FOC_USE_FLOAT=0)
 */

#include "core/math_util.h"
#include <math.h>

#if FOC_USE_FAST_TRIG_LUT
#define FOC_TRIG_LUT_BITS 8U
#define FOC_TRIG_LUT_SIZE (1U << FOC_TRIG_LUT_BITS)
#define FOC_TRIG_LUT_MASK (FOC_TRIG_LUT_SIZE - 1U)

/* 65 点四分之一周期正弦查找表，覆盖 [0, pi/2] */
static const foc_real_t k_sin_q_lut[65] = {
    FOC_R(0.00000000), FOC_R(0.02454123), FOC_R(0.04906767), FOC_R(0.07356456), FOC_R(0.09801714),
    FOC_R(0.12241068), FOC_R(0.14673047), FOC_R(0.17096189), FOC_R(0.19509032), FOC_R(0.21910124),
    FOC_R(0.24298018), FOC_R(0.26671276), FOC_R(0.29028468), FOC_R(0.31368174), FOC_R(0.33688985),
    FOC_R(0.35989504), FOC_R(0.38268343), FOC_R(0.40524131), FOC_R(0.42755509), FOC_R(0.44961133),
    FOC_R(0.47139674), FOC_R(0.49289819), FOC_R(0.51410274), FOC_R(0.53499762), FOC_R(0.55557023),
    FOC_R(0.57580819), FOC_R(0.59569930), FOC_R(0.61523159), FOC_R(0.63439328), FOC_R(0.65317284),
    FOC_R(0.67155895), FOC_R(0.68954054), FOC_R(0.70710678), FOC_R(0.72424708), FOC_R(0.74095113),
    FOC_R(0.75720885), FOC_R(0.77301045), FOC_R(0.78834643), FOC_R(0.80320753), FOC_R(0.81758481),
    FOC_R(0.83146961), FOC_R(0.84485357), FOC_R(0.85772861), FOC_R(0.87008699), FOC_R(0.88192126),
    FOC_R(0.89322430), FOC_R(0.90398929), FOC_R(0.91420976), FOC_R(0.92387953), FOC_R(0.93299280),
    FOC_R(0.94154407), FOC_R(0.94952818), FOC_R(0.95694034), FOC_R(0.96377607), FOC_R(0.97003125),
    FOC_R(0.97570213), FOC_R(0.98078528), FOC_R(0.98527764), FOC_R(0.98917651), FOC_R(0.99247953),
    FOC_R(0.99518473), FOC_R(0.99729046), FOC_R(0.99879546), FOC_R(0.99969882), FOC_R(1.00000000)};

/**
 * foc_sin_cos_lut_0_2pi() - 通过单次四分之一波查表同时输出 sin(a) 与 cos(a)
 * @a: 已归一化至 [0, 2*pi) 区间的输入角度 (rad)
 * @sin_out: 可选输出正弦值指针，范围 [-1, 1]（可为 NULL）
 * @cos_out: 可选输出余弦值指针，范围 [-1, 1]（可为 NULL）
 *
 * 利用 sin(u) 与 cos(u)=sin(pi/2-u) 的互补索引共享 idx/frac，快环三角运算提速近 2 倍。
 */
static void foc_sin_cos_lut_0_2pi(foc_real_t a, foc_real_t *sin_out, foc_real_t *cos_out)
{
	foc_real_t scaled = foc_mul(a, FOC_R(256.0 / 6.28318530717958647692));
	uint32_t idx = (uint32_t)FOC_TO_INT(scaled);
	foc_real_t frac = scaled - FOC_FROM_INT((int32_t)idx);
	uint32_t quadrant, offset;
	foc_real_t su, cu, s_res, c_res;

	idx &= FOC_TRIG_LUT_MASK;
	quadrant = idx >> 6U;
	offset = idx & 63U;

	su = k_sin_q_lut[offset] + foc_mul(frac, k_sin_q_lut[offset + 1U] - k_sin_q_lut[offset]);
	cu = k_sin_q_lut[64U - offset] +
	     foc_mul(frac, k_sin_q_lut[63U - offset] - k_sin_q_lut[64U - offset]);

	switch (quadrant) {
	case 0U:
		s_res = su;
		c_res = cu;
		break;
	case 1U:
		s_res = cu;
		c_res = -su;
		break;
	case 2U:
		s_res = -su;
		c_res = -cu;
		break;
	default:
		s_res = -cu;
		c_res = su;
		break;
	}

	if (sin_out != NULL)
		*sin_out = s_res;
	if (cos_out != NULL)
		*cos_out = c_res;
}
#endif /* FOC_USE_FAST_TRIG_LUT */

/**
 * foc_wrap_2pi() - 将任意角度归一化至 [0, 2*pi) 区间
 * @angle: 输入角度 (rad)
 *
 * Return: 归一化后的角度 (rad)，范围 [0, 2*pi)
 */
foc_real_t foc_wrap_2pi(foc_real_t angle)
{
#if FOC_USE_FLOAT
	/* 常见 [-2*pi, 4*pi) 区间采用单次加减快速路径，避免高频调用 fmodf */
	if (angle >= 0.0f && angle < FOC_TWO_PI)
		return angle;
	if (angle >= FOC_TWO_PI && angle < (2.0f * FOC_TWO_PI))
		return angle - FOC_TWO_PI;
	if (angle < 0.0f && angle >= -FOC_TWO_PI)
		return angle + FOC_TWO_PI;

	{
		foc_real_t a = fmodf(angle, FOC_TWO_PI);

		if (a < 0.0f)
			a += FOC_TWO_PI;
		if (a >= FOC_TWO_PI)
			a -= FOC_TWO_PI;
		return a;
	}
#else
	foc_real_t a = angle % FOC_TWO_PI;

	if (a < 0)
		a += FOC_TWO_PI;
	return a;
#endif
}

/**
 * foc_wrap_pi() - 将任意角度归一化至 [-pi, pi) 区间
 * @angle: 输入角度 (rad)
 *
 * Return: 归一化后的角度 (rad)，范围 [-pi, pi)
 */
foc_real_t foc_wrap_pi(foc_real_t angle)
{
	if (angle >= -FOC_PI && angle < FOC_PI)
		return angle;
	if (angle >= FOC_PI && angle < (FOC_PI + FOC_TWO_PI))
		return angle - FOC_TWO_PI;
	if (angle < -FOC_PI && angle >= (-FOC_PI - FOC_TWO_PI))
		return angle + FOC_TWO_PI;
	return foc_wrap_2pi(angle + FOC_PI) - FOC_PI;
}

/**
 * foc_pos_normalize() - 规范化多圈位置结构，使单圈角度保持在 [0, 2*pi) 内并同步进位圈数
 * @pos: 输入/输出多圈位置结构体指针
 */
void foc_pos_normalize(foc_pos_t *pos)
{
	if (pos == NULL)
		return;
	while (pos->angle >= FOC_TWO_PI) {
		pos->angle -= FOC_TWO_PI;
		pos->turns++;
	}
	while (pos->angle < FOC_ZERO) {
		pos->angle += FOC_TWO_PI;
		pos->turns--;
	}
}

/**
 * foc_pos_make() - 由整数圈数与单圈角度构造并规范化多圈位置
 * @turns: 整数圈数 (rev)
 * @angle: 单圈角度偏移 (rad)
 *
 * Return: 规范化后的多圈位置结构体
 */
foc_pos_t foc_pos_make(int32_t turns, foc_real_t angle)
{
	foc_pos_t p;

	p.turns = turns;
	p.angle = angle;
	foc_pos_normalize(&p);
	return p;
}

/**
 * foc_pos_from_rad() - 将连续弧度值转换为规范化的多圈位置结构体
 * @rad: 连续机械或电角度弧度值 (rad)
 *
 * Return: 规范化后的多圈位置结构体
 */
foc_pos_t foc_pos_from_rad(foc_real_t rad)
{
	foc_pos_t p;
	int32_t turns = FOC_TO_INT(foc_div(rad, FOC_TWO_PI));

	p.turns = turns;
	p.angle = rad - foc_mul(FOC_FROM_INT(turns), FOC_TWO_PI);
	foc_pos_normalize(&p);
	return p;
}

/**
 * foc_pos_add_rad() - 在多圈位置上累加弧度增量并自动规范化进位
 * @pos: 输入/输出多圈位置结构体指针
 * @delta_rad: 待累加的弧度增量 (rad)
 */
void foc_pos_add_rad(foc_pos_t *pos, foc_real_t delta_rad)
{
	if (pos == NULL)
		return;
	pos->angle += delta_rad;
	foc_pos_normalize(pos);
}

/**
 * foc_pos_diff_rad() - 计算两个多圈位置的有符号弧度差并执行防溢出限幅
 * @target: 目标多圈位置指针
 * @actual: 实际多圈位置指针
 * @max_abs: 差值绝对值上限 (rad)，小于等于 0 时默认 1000.0 rad
 *
 * Return: 限幅在 [-max_abs, max_abs] 内的位置差 target - actual (rad)
 */
foc_real_t foc_pos_diff_rad(const foc_pos_t *target, const foc_pos_t *actual, foc_real_t max_abs)
{
	int64_t dt_turns;
	foc_real_t da, max_limit, diff;
	int32_t max_turns;

	if (target == NULL || actual == NULL)
		return FOC_ZERO;

	/* 定点模式安全上限约 256 圈（1608 rad < IQ20 上限 2048 rad） */
	max_limit = (max_abs > FOC_ZERO) ? max_abs : FOC_R(1000.0);
	max_turns = FOC_TO_INT(foc_div(max_limit, FOC_TWO_PI)) + 2;

	dt_turns = (int64_t)target->turns - (int64_t)actual->turns;
	if (dt_turns > (int64_t)max_turns)
		return max_limit;
	if (dt_turns < -(int64_t)max_turns)
		return -max_limit;

	da = target->angle - actual->angle;
	diff = foc_mul(FOC_FROM_INT((int32_t)dt_turns), FOC_TWO_PI) + da;
	return foc_clamp(diff, -max_limit, max_limit);
}

/**
 * foc_sin_cos() - 计算任意角度的正弦与余弦值（支持快速查表与标准库切换）
 * @angle: 输入角度 (rad)
 * @sin_out: 可选输出正弦值指针，范围 [-1, 1]（可为 NULL）
 * @cos_out: 可选输出余弦值指针，范围 [-1, 1]（可为 NULL）
 */
void foc_sin_cos(foc_real_t angle, foc_real_t *sin_out, foc_real_t *cos_out)
{
#if FOC_USE_FAST_TRIG_LUT
	foc_sin_cos_lut_0_2pi(foc_wrap_2pi(angle), sin_out, cos_out);
#else
	float af = FOC_TO_FLOAT(angle);

	if (sin_out != NULL)
		*sin_out = FOC_FROM_FLOAT(sinf(af));
	if (cos_out != NULL)
		*cos_out = FOC_FROM_FLOAT(cosf(af));
#endif
}

/**
 * foc_atan2() - 计算二维向量 (x, y) 的四象限反正切角（兼容浮点与零浮点定点）
 * @y: 纵坐标分量
 * @x: 横坐标分量
 *
 * Return: 夹角弧度值 (rad)，范围 [-pi, pi]；当 x 与 y 同为 0 时返回 0
 */
foc_real_t foc_atan2(foc_real_t y, foc_real_t x)
{
#if FOC_USE_FLOAT
	return atan2f(y, x);
#else
	/* 定点三阶多项式近似 atan2（最大误差 < 0.005 rad / 0.3 度，全程零浮点） */
	foc_real_t abs_y, r, r2, poly, angle;

	if (x == 0 && y == 0)
		return FOC_ZERO;
	abs_y = foc_abs(y) + 1; /* 避免 0/0 */
	if (x >= 0) {
		r = foc_div(x - abs_y, x + abs_y);
		r2 = foc_mul(r, r);
		poly = foc_mul(FOC_R(0.1963), r2) - FOC_R(0.9817);
		angle = FOC_R(0.78539816) + foc_mul(poly, r);
	} else {
		r = foc_div(x + abs_y, abs_y - x);
		r2 = foc_mul(r, r);
		poly = foc_mul(FOC_R(0.1963), r2) - FOC_R(0.9817);
		angle = FOC_R(2.35619449) + foc_mul(poly, r);
	}
	return (y < 0) ? -angle : angle;
#endif
}

#if !FOC_USE_FLOAT
/**
 * isqrt_u64() - 64 位无符号整数逐位开方辅助函数
 * @val: 待开方的 64 位无符号整数
 *
 * Return: 向下取整的整数平方根 floor(sqrt(val))
 */
static uint64_t isqrt_u64(uint64_t val)
{
	uint64_t res = 0ULL;
	uint64_t bit = 1ULL << 62U;

	while (bit > val)
		bit >>= 2U;
	while (bit != 0ULL) {
		if (val >= res + bit) {
			val -= res + bit;
			res = (res >> 1U) + bit;
		} else {
			res >>= 1U;
		}
		bit >>= 2U;
	}
	return res;
}
#endif

/**
 * foc_sqrt() - 计算非负实数的平方根（兼容浮点与 IQ 定点）
 * @x: 输入值，小于等于 0 时返回 0
 *
 * Return: sqrt(x)，非负
 */
foc_real_t foc_sqrt(foc_real_t x)
{
	if (x <= FOC_ZERO)
		return FOC_ZERO;
#if FOC_USE_FLOAT
	return sqrtf(x);
#else
	return (foc_real_t)isqrt_u64(((uint64_t)(uint32_t)x) << FOC_FIXED_Q);
#endif
}

/**
 * foc_hypot() - 计算二维向量的欧几里得模长 sqrt(a^2 + b^2) 并防止定点中间溢出
 * @a: 第一分量
 * @b: 第二分量
 *
 * Return: 向量模长，非负（定点模式下饱和至 INT32_MAX）
 */
foc_real_t foc_hypot(foc_real_t a, foc_real_t b)
{
#if FOC_USE_FLOAT
	return sqrtf(a * a + b * b);
#else
	int64_t a64 = (int64_t)a;
	int64_t b64 = (int64_t)b;
	uint64_t sum = (uint64_t)(a64 * a64) + (uint64_t)(b64 * b64);
	uint64_t res = isqrt_u64(sum);

	return (res > (uint64_t)INT32_MAX) ? INT32_MAX : (foc_real_t)res;
#endif
}

/**
 * foc_sqrt_mul() - 计算两个正数乘积的平方根 sqrt(a * b) 并防止定点乘积溢出
 * @a: 第一正数因子
 * @b: 第二正数因子
 *
 * Return: sqrt(a * b)；任一输入小于等于 0 时返回 0
 */
foc_real_t foc_sqrt_mul(foc_real_t a, foc_real_t b)
{
	if (a <= FOC_ZERO || b <= FOC_ZERO)
		return FOC_ZERO;
#if FOC_USE_FLOAT
	return sqrtf(a * b);
#else
	uint64_t prod = (uint64_t)(uint32_t)a * (uint64_t)(uint32_t)b;
	uint64_t res = isqrt_u64(prod);

	return (res > (uint64_t)INT32_MAX) ? INT32_MAX : (foc_real_t)res;
#endif
}

/**
 * foc_vec_limit() - 对二维向量 (x, y) 执行等相角圆形幅值限幅
 * @x: 输入/输出 X 分量指针
 * @y: 输入/输出 Y 分量指针
 * @max_mag: 允许的最大向量模长，需大于 0
 *
 * Return: true 表示向量超出上限并被等比例缩放，false 表示未限幅或参数无效
 */
bool foc_vec_limit(foc_real_t *x, foc_real_t *y, foc_real_t max_mag)
{
	if (x == NULL || y == NULL || max_mag <= FOC_ZERO)
		return false;
#if FOC_USE_FLOAT
	{
		foc_real_t mag_sq = (*x) * (*x) + (*y) * (*y);
		foc_real_t max_sq = max_mag * max_mag;

		if (mag_sq > max_sq) {
			foc_real_t scale = max_mag / foc_sqrt(mag_sq);

			*x *= scale;
			*y *= scale;
			return true;
		}
		return false;
	}
#else
	{
		int64_t x64 = (int64_t)(*x);
		int64_t y64 = (int64_t)(*y);
		int64_t m64 = (int64_t)max_mag;
		int64_t mag_sq = x64 * x64 + y64 * y64;

		if (mag_sq > m64 * m64) {
			uint64_t res = isqrt_u64((uint64_t)mag_sq);

			if (res > 0ULL) {
				*x = (foc_real_t)((x64 * m64) / (int64_t)res);
				*y = (foc_real_t)((y64 * m64) / (int64_t)res);
			}
			return true;
		}
		return false;
	}
#endif
}

/**
 * foc_crc16_modbus_update() - 增量更新 Modbus CRC16 (多项式 0xA001) 校验值
 * @crc: 上一步的 CRC16 校验值（首次调用传 0xFFFF）
 * @data: 待校验字节数组指针
 * @len: 待校验字节长度 (bytes)
 *
 * Return: 更新后的 16 位 CRC 校验值
 */
uint16_t foc_crc16_modbus_update(uint16_t crc, const uint8_t *data, size_t len)
{
	size_t i;

	if (data == NULL)
		return crc;
	for (i = 0U; i < len; i++) {
		uint8_t b;

		crc ^= (uint16_t)data[i];
		for (b = 0U; b < 8U; b++) {
			if ((crc & 0x0001U) != 0U)
				crc = (uint16_t)((crc >> 1U) ^ 0xA001U);
			else
				crc = (uint16_t)(crc >> 1U);
		}
	}
	return crc;
}

/**
 * foc_crc16_modbus() - 计算字节数组的完整 Modbus CRC16 校验值
 * @data: 待校验字节数组指针
 * @len: 待校验字节长度 (bytes)
 *
 * Return: 计算得到的 16 位 Modbus CRC 校验值
 */
uint16_t foc_crc16_modbus(const uint8_t *data, size_t len)
{
	return foc_crc16_modbus_update(0xFFFFU, data, len);
}

/**
 * foc_lpf_init() - 初始化一阶低通滤波器并按截止频率与采样周期计算滤波系数
 * @lpf: 待初始化的一阶低通滤波器实例指针
 * @cutoff_hz: 截止频率 (Hz)，小于等于 0 时透传输入 (alpha = 1)
 * @dt: 采样周期 (s)，小于等于 0 时透传输入 (alpha = 1)
 */
void foc_lpf_init(foc_lpf_t *lpf, foc_real_t cutoff_hz, foc_real_t dt)
{
	if (lpf == NULL)
		return;
	if (cutoff_hz <= FOC_ZERO || dt <= FOC_ZERO) {
		lpf->alpha = FOC_ONE;
	} else {
		foc_real_t rc = foc_div(FOC_ONE, foc_mul(FOC_TWO_PI, cutoff_hz));

		lpf->alpha = foc_clamp(foc_div(dt, rc + dt), FOC_ZERO, FOC_ONE);
	}
	lpf->y = FOC_ZERO;
	lpf->initialized = false;
}

/**
 * foc_lpf_reset() - 重置一阶低通滤波器输出状态为指定初值
 * @lpf: 一阶低通滤波器实例指针
 * @init_val: 滤波状态初始输出值
 */
void foc_lpf_reset(foc_lpf_t *lpf, foc_real_t init_val)
{
	if (lpf == NULL)
		return;
	lpf->y = init_val;
	lpf->initialized = true;
}

/**
 * foc_lpf_step() - 单步更新一阶低通滤波器（首次调用直接对齐输入以消除启动阶跃）
 * @lpf: 一阶低通滤波器实例指针
 * @x: 当前采样输入值
 *
 * Return: 滤波后的输出值；lpf 为 NULL 时直接返回 x
 */
foc_real_t foc_lpf_step(foc_lpf_t *lpf, foc_real_t x)
{
	if (lpf == NULL)
		return x;
	if (!lpf->initialized) {
		lpf->y = x;
		lpf->initialized = true;
		return lpf->y;
	}
	lpf->y += foc_mul(lpf->alpha, x - lpf->y);
	return lpf->y;
}

/**
 * foc_ramp_init() - 初始化斜坡限速器初值与最大变化率
 * @ramp: 待初始化的斜坡限速器实例指针
 * @init_val: 初始当前值
 * @max_rate: 最大变化速率 (单位/s)，小于等于 0 表示不限速
 */
void foc_ramp_init(foc_ramp_t *ramp, foc_real_t init_val, foc_real_t max_rate)
{
	if (ramp == NULL)
		return;
	ramp->current = init_val;
	ramp->max_rate = (max_rate > FOC_ZERO) ? max_rate : FOC_ZERO;
}

/**
 * foc_ramp_step() - 按最大变化率单步平滑逼近目标值
 * @ramp: 斜坡限速器实例指针
 * @target: 目标设定值
 * @dt: 本步时间步长 (s)
 *
 * Return: 限速后的当前输出值；ramp 为 NULL 时直接返回 target
 */
foc_real_t foc_ramp_step(foc_ramp_t *ramp, foc_real_t target, foc_real_t dt)
{
	foc_real_t max_step, diff;

	if (ramp == NULL)
		return target;
	if (ramp->max_rate <= FOC_ZERO || dt <= FOC_ZERO) {
		ramp->current = target;
		return ramp->current;
	}
	max_step = foc_mul(ramp->max_rate, dt);
	diff = target - ramp->current;
	ramp->current += foc_clamp(diff, -max_step, max_step);
	return ramp->current;
}

/**
 * foc_pll_init() - 初始化二阶锁相环 (PLL) 角度/转速跟踪器参数
 * @pll: 待初始化的 PLL 实例指针
 * @bandwidth_hz: 闭环自然带宽 (Hz)，小于等于 0 时默认 50.0 Hz
 * @damping: 阻尼比 zeta，小于等于 0 时默认 0.7071
 * @speed_limit: 跟踪角速度绝对值上限 (rad/s)，小于等于 0 表示不限幅
 */
void foc_pll_init(foc_pll_t *pll, foc_real_t bandwidth_hz, foc_real_t damping,
		  foc_real_t speed_limit)
{
	foc_real_t bw, zeta, wn;

	if (pll == NULL)
		return;
	bw = (bandwidth_hz > FOC_ZERO) ? bandwidth_hz : FOC_R(50.0);
	zeta = (damping > FOC_ZERO) ? damping : FOC_R(0.7071);
	wn = foc_mul(FOC_TWO_PI, bw);
	pll->kp = foc_mul(FOC_R(2.0), foc_mul(zeta, wn));
	pll->wn = wn;
	pll->angle = FOC_ZERO;
	pll->speed = FOC_ZERO;
	pll->speed_limit = (speed_limit > FOC_ZERO) ? speed_limit : FOC_ZERO;
}

/**
 * foc_pll_reset() - 重置二阶锁相环的内部估计角度与转速
 * @pll: PLL 实例指针
 * @angle: 初始估计角度 (rad)，内部归一化至 [0, 2*pi)
 * @speed: 初始估计角速度 (rad/s)
 */
void foc_pll_reset(foc_pll_t *pll, foc_real_t angle, foc_real_t speed)
{
	if (pll == NULL)
		return;
	pll->angle = foc_wrap_2pi(angle);
	pll->speed = speed;
}

/**
 * pll_update_err() - PLL 公共二阶误差更新内核，积分更新估计转速与角度
 * @pll: PLL 实例指针
 * @err: 当前鉴相角度误差 (rad)
 * @dt: 本步时间步长 (s)
 */
static void pll_update_err(foc_pll_t *pll, foc_real_t err, foc_real_t dt)
{
	foc_real_t wn_dt = foc_mul(pll->wn, dt);

	pll->speed += foc_mul(wn_dt, foc_mul(pll->wn, err));
	if (pll->speed_limit > FOC_ZERO)
		pll->speed = foc_clamp(pll->speed, -pll->speed_limit, pll->speed_limit);
	pll->angle = foc_wrap_2pi(pll->angle + foc_mul(pll->speed + foc_mul(pll->kp, err), dt));
}

/**
 * foc_pll_step_sincos() - 使用正交正余弦测量信号执行一步 PLL 角度与转速跟踪
 * @pll: PLL 实例指针
 * @sin_meas: 归一化正弦测量分量，范围 [-1, 1]
 * @cos_meas: 归一化余弦测量分量，范围 [-1, 1]
 * @dt: 本步时间步长 (s)，需大于 0
 */
void foc_pll_step_sincos(foc_pll_t *pll, foc_real_t sin_meas, foc_real_t cos_meas, foc_real_t dt)
{
	foc_real_t s_est, c_est, err;

	if (pll == NULL || dt <= FOC_ZERO)
		return;
	foc_sin_cos(pll->angle, &s_est, &c_est);
	err = foc_mul(sin_meas, c_est) - foc_mul(cos_meas, s_est);
	pll_update_err(pll, err, dt);
}

/**
 * foc_pll_step_angle() - 使用直接角度测量值执行一步 PLL 角度与转速跟踪
 * @pll: PLL 实例指针
 * @meas_angle: 实测角度值 (rad)
 * @dt: 本步时间步长 (s)，需大于 0
 */
void foc_pll_step_angle(foc_pll_t *pll, foc_real_t meas_angle, foc_real_t dt)
{
	if (pll == NULL || dt <= FOC_ZERO)
		return;
	pll_update_err(pll, foc_wrap_pi(meas_angle - pll->angle), dt);
}
