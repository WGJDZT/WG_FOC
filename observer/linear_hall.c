/*
 * linear_hall.c - 线性霍尔电角度解算、量程自动标定与全速域自适应测速实现
 *                 兼容单精度浮点 (FOC_USE_FLOAT=1) 与 IQ 定点 (FOC_USE_FLOAT=0)
 */

#include "observer/linear_hall.h"
#include <string.h>
#include "core/transform.h"

#if FOC_ENABLE_LINEAR_HALL

/**
 * normalize_channel() - 将单路线性霍尔原始 ADC 计数值按量程归一化到 [-1.0, +1.0]（定点下零浮点）
 * @raw: 原始 ADC 采样计数值
 * @range: 通道量程数组，range[0] 为最小值、range[1] 为最大值
 *
 * Return: 归一化后的通道信号值（标称范围 [-1.0, +1.0]）；量程跨度非正时返回 0
 */
static foc_real_t normalize_channel(uint16_t raw, const uint16_t range[2])
{
	int32_t min_v = (int32_t)range[0];
	int32_t max_v = (int32_t)range[1];
	int32_t span = max_v - min_v;
	int32_t centered;

	if (span <= 0)
		return FOC_ZERO;
	centered = 2 * ((int32_t)raw - min_v) - span;
#if FOC_USE_FLOAT
	return (foc_real_t)centered / (foc_real_t)span;
#else
	return (foc_real_t)((((int64_t)centered) << FOC_FIXED_Q) / (int64_t)span);
#endif
}

/**
 * lhall_ops_init() - 线性霍尔传感器接口初始化回调，初始化底层 HAL 并复位状态标志
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 *
 * Return: 成功返回 FOC_OK；参数无效或底层 HAL 初始化失败返回对应错误码
 */
static foc_err_t lhall_ops_init(void *ctx)
{
	foc_linear_hall_t *lh = (foc_linear_hall_t *)ctx;

	if (lh == NULL)
		return FOC_ERR_INVALID_ARG;
	if (lh->cfg.hal.ops != NULL && lh->cfg.hal.ops->init != NULL) {
		foc_err_t err = lh->cfg.hal.ops->init(lh->cfg.hal.ctx);

		if (err != FOC_OK)
			return err;
	}
	lh->initialized = false;
	lh->valid = true;
	return FOC_OK;
}

/**
 * lhall_ops_reset() - 线性霍尔传感器接口重置回调，同步初始电角度并复位 PLL 与测速器
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 * @init_elec_angle: 初始电角度（rad，内部自动归一化到 [0, 2*pi)）
 */
static void lhall_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_linear_hall_t *lh = (foc_linear_hall_t *)ctx;
	foc_real_t ang;

	if (lh == NULL)
		return;
	ang = foc_wrap_2pi(init_elec_angle);
	lh->raw_elec_angle = ang;
	lh->elec_angle = ang;
	lh->elec_speed = FOC_ZERO;
	lh->elec_turns = 0;
	lh->mech_turns = 0;
	foc_pll_reset(&lh->angle_pll, ang, FOC_ZERO);
	foc_speed_est_reset(&lh->speed_est, ang, FOC_ZERO);
}

/**
 * lhall_ops_update_fast() -
 * 线性霍尔快环更新回调，完成采样归一化、幅值健检、电角度解算、测速与机械角推算
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 * @in: 观测器输入量指针（线性霍尔模式未使用）
 * @dt: 快环采样周期（s，须大于 0）
 */
static void lhall_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_linear_hall_t *lh = (foc_linear_hall_t *)ctx;
	uint16_t ha = 2048U, hb = 2048U, hc = 2048U;
	foc_real_t na, nb, nc, alpha, beta, mag, raw_ang, elec_ang, lead;

	(void)in;
	if (lh == NULL || dt <= FOC_ZERO)
		return;

	if (lh->cfg.hal.ops != NULL && lh->cfg.hal.ops->read_linear_hall != NULL) {
		if (lh->cfg.hal.ops->read_linear_hall(lh->cfg.hal.ctx, &ha, &hb, &hc) != FOC_OK) {
			lh->valid = false;
			return;
		}
	}

	lh->raw_a = ha;
	lh->raw_b = hb;
	lh->raw_c = hc;

	/* 若处于量程自动标定状态，实时记录三路极值 */
	if (lh->cali_active) {
		if (ha < lh->cali_min[0])
			lh->cali_min[0] = ha;
		if (ha > lh->cali_max[0])
			lh->cali_max[0] = ha;
		if (hb < lh->cali_min[1])
			lh->cali_min[1] = hb;
		if (hb > lh->cali_max[1])
			lh->cali_max[1] = hb;
		if (hc < lh->cali_min[2])
			lh->cali_min[2] = hc;
		if (hc > lh->cali_max[2])
			lh->cali_max[2] = hc;
	}

	na = normalize_channel(ha, lh->cfg.range_a);
	nb = normalize_channel(hb, lh->cfg.range_b);
	if (lh->cfg.mode == FOC_LHALL_2CH_90DEG) {
		alpha = na;
		beta = nb;
	} else {
		foc_abc_t h_abc;
		foc_ab_t h_ab;

		nc = normalize_channel(hc, lh->cfg.range_c);
		h_abc.a = na;
		h_abc.b = nb;
		h_abc.c = nc;
		foc_clarke_3ph(&h_abc, &h_ab);
		alpha = h_ab.alpha;
		beta = h_ab.beta;
	}

	/* 合成矢量幅值健康检查（用于发现霍尔断线、供电异常或磁钢脱落） */
	mag = foc_hypot(alpha, beta);
	if (mag < lh->cfg.mag_min || mag > lh->cfg.mag_max) {
		lh->valid = false;
		return;
	}
	lh->valid = true;

	raw_ang = foc_wrap_2pi(foc_atan2(beta, alpha));
	lh->hall_angle = raw_ang;

	if (lh->cfg.direction < 0)
		elec_ang = foc_wrap_2pi(-raw_ang - lh->cfg.elec_offset);
	else
		elec_ang = foc_wrap_2pi(raw_ang - lh->cfg.elec_offset);

	if (!lh->initialized) {
		lh->raw_elec_angle = elec_ang;
		lh->elec_turns = (elec_ang > FOC_PI) ? -1 : 0;
		lh->mech_turns = 0;
		foc_pll_reset(&lh->angle_pll, elec_ang, FOC_ZERO);
		foc_speed_est_reset(&lh->speed_est, elec_ang, FOC_ZERO);
#if FOC_SPEED_EST_DIV > 1U
		lh->speed_div_cnt = 0U;
		lh->speed_dt_acc = FOC_ZERO;
#endif
		lh->elec_speed = FOC_ZERO;
		lh->initialized = true;
	} else {
		foc_real_t diff = elec_ang - lh->raw_elec_angle;

		if (diff > FOC_PI)
			lh->elec_turns--;
		else if (diff < -FOC_PI)
			lh->elec_turns++;
		lh->raw_elec_angle = elec_ang;
#if FOC_SPEED_EST_DIV > 1U
		lh->speed_dt_acc += dt;
		lh->speed_div_cnt++;
		if (lh->speed_div_cnt >= (uint8_t)FOC_SPEED_EST_DIV) {
			lh->elec_speed =
			    foc_speed_est_step(&lh->speed_est, elec_ang, lh->speed_dt_acc);
			lh->speed_div_cnt = 0U;
			lh->speed_dt_acc = FOC_ZERO;
		}
#else
		lh->elec_speed = foc_speed_est_step(&lh->speed_est, elec_ang, dt);
#endif
		if (lh->cfg.enable_angle_pll)
			foc_pll_step_angle(&lh->angle_pll, elec_ang, dt);
	}

	lead = (lh->cfg.phase_lead_s > FOC_ZERO) ? foc_mul(lh->elec_speed, lh->cfg.phase_lead_s)
						 : FOC_ZERO;
	/* 启用锁相输出时采用独立高速正交 PLL 跟踪角度，平滑抑制 ADC 噪声与空间谐波 */
	lh->elec_angle = foc_wrap_2pi(
	    (lh->cfg.enable_angle_pll ? lh->angle_pll.angle : lh->raw_elec_angle) + lead);

	/* 由累计电周期数推算机械圈数与机械角度（单线性霍尔无外置编码器时使用） */
	if (lh->cfg.pole_pairs > 0U) {
		int32_t pp = (int32_t)lh->cfg.pole_pairs;
		int32_t q = lh->elec_turns / pp;
		int32_t rem = lh->elec_turns % pp;

		if (rem < 0) {
			rem += pp;
			q--;
		}
		lh->mech_turns = q;
		lh->mech_angle = foc_div(
		    foc_mul(FOC_FROM_INT(rem), FOC_TWO_PI) + lh->raw_elec_angle, FOC_FROM_INT(pp));
	}
}

/**
 * lhall_ops_get_elec_angle() - 获取线性霍尔解算后的当前电角度
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 *
 * Return: 电角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t lhall_ops_get_elec_angle(const void *ctx)
{
	const foc_linear_hall_t *lh = (const foc_linear_hall_t *)ctx;

	return (lh != NULL) ? lh->elec_angle : FOC_ZERO;
}

/**
 * lhall_ops_get_elec_speed() - 获取线性霍尔估算的当前电角速度
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 *
 * Return: 电角速度（rad/s）；上下文为空返回 0
 */
static foc_real_t lhall_ops_get_elec_speed(const void *ctx)
{
	const foc_linear_hall_t *lh = (const foc_linear_hall_t *)ctx;

	return (lh != NULL) ? lh->elec_speed : FOC_ZERO;
}

/**
 * lhall_ops_get_mech_angle() - 获取由线性霍尔电周期推算的单圈机械角度
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 *
 * Return: 机械角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t lhall_ops_get_mech_angle(const void *ctx)
{
	const foc_linear_hall_t *lh = (const foc_linear_hall_t *)ctx;

	return (lh != NULL) ? lh->mech_angle : FOC_ZERO;
}

/**
 * lhall_ops_get_mech_turns() - 获取由线性霍尔电周期累计推算的多圈机械圈数
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 *
 * Return: 有符号累计机械圈数；上下文为空返回 0
 */
static int32_t lhall_ops_get_mech_turns(const void *ctx)
{
	const foc_linear_hall_t *lh = (const foc_linear_hall_t *)ctx;

	return (lh != NULL) ? lh->mech_turns : 0;
}

/**
 * lhall_ops_is_valid() - 查询线性霍尔当前采样与合成矢量幅值是否有效
 * @ctx: 传感器上下文指针（指向 foc_linear_hall_t）
 *
 * Return: 有效返回 true；上下文为空、读取失败或幅值越界返回 false
 */
static bool lhall_ops_is_valid(const void *ctx)
{
	const foc_linear_hall_t *lh = (const foc_linear_hall_t *)ctx;

	return (lh != NULL) ? lh->valid : false;
}

static const foc_sensor_ops_t k_linear_hall_ops = {.init = lhall_ops_init,
						   .reset = lhall_ops_reset,
						   .update_fast = lhall_ops_update_fast,
						   .update_medium = NULL,
						   .get_elec_angle = lhall_ops_get_elec_angle,
						   .get_elec_speed = lhall_ops_get_elec_speed,
						   .get_mech_angle = lhall_ops_get_mech_angle,
						   .get_mech_turns = lhall_ops_get_mech_turns,
						   .is_valid = lhall_ops_is_valid};

/**
 * foc_linear_hall_default_cfg() - 填充线性霍尔默认配置参数与全速域测速参数
 * @cfg: 待填充的配置结构体指针
 */
void foc_linear_hall_default_cfg(foc_linear_hall_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->mode = FOC_LHALL_3CH_120DEG;
	cfg->pole_pairs = 7U;
	cfg->direction = 1;
	cfg->elec_offset = FOC_ZERO;
	cfg->max_elec_speed = FOC_R(1500.0);
	cfg->phase_lead_s = FOC_ZERO;
	cfg->enable_angle_pll = true;
	cfg->angle_pll_bw_hz = FOC_R(120.0);

	/* 面向线性霍尔电角度（含 ADC 噪声与空间谐波）的默认全速域测速参数 */
	foc_speed_est_default_cfg(&cfg->speed_cfg);
	cfg->speed_cfg.bw_low_hz = FOC_R(12.0);
	cfg->speed_cfg.bw_high_hz = FOC_R(100.0);
	cfg->speed_cfg.speed_low_th = FOC_R(25.0);
	cfg->speed_cfg.speed_high_th = FOC_R(250.0);
	cfg->speed_cfg.err_boost_th = FOC_R(0.03);
	cfg->speed_cfg.err_boost_span = FOC_R(0.25);
	cfg->speed_cfg.mt_min_angle = FOC_R(0.015);
	cfg->speed_cfg.max_speed = cfg->max_elec_speed;

	cfg->range_a[0] = 1024U;
	cfg->range_a[1] = 3072U;
	cfg->range_b[0] = 1024U;
	cfg->range_b[1] = 3072U;
	cfg->range_c[0] = 1024U;
	cfg->range_c[1] = 3072U;
	cfg->mag_min = FOC_R(0.15);
	cfg->mag_max = FOC_R(2.0);
}

/**
 * foc_linear_hall_init() - 初始化线性霍尔实例、角度锁相环、速度解算器及底层 HAL
 * @lh: 线性霍尔实例指针
 * @cfg: 配置参数指针
 *
 * Return: 成功返回 FOC_OK；参数无效或底层 HAL 初始化失败返回对应错误码
 */
foc_err_t foc_linear_hall_init(foc_linear_hall_t *lh, const foc_linear_hall_cfg_t *cfg)
{
	foc_speed_est_cfg_t scfg;
	foc_real_t pll_bw;

	if (lh == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(lh, 0, sizeof(*lh));
	lh->cfg = *cfg;
	if (lh->cfg.direction == 0)
		lh->cfg.direction = 1;
	pll_bw = (lh->cfg.angle_pll_bw_hz > FOC_ZERO) ? lh->cfg.angle_pll_bw_hz : FOC_R(120.0);
	foc_pll_init(&lh->angle_pll, pll_bw, FOC_R(0.7071), lh->cfg.max_elec_speed);
	scfg = lh->cfg.speed_cfg;
	if (lh->cfg.max_elec_speed > FOC_ZERO)
		scfg.max_speed = lh->cfg.max_elec_speed;
	foc_speed_est_init(&lh->speed_est, &scfg);
	return lhall_ops_init(lh);
}

/**
 * foc_linear_hall_set_ranges() - 手动设置三路线性霍尔 ADC 采样的最小/最大量程
 * @lh: 线性霍尔实例指针
 * @range_a: A 路量程数组 [min, max]（为 NULL 或 max <= min 时忽略）
 * @range_b: B 路量程数组 [min, max]（为 NULL 或 max <= min 时忽略）
 * @range_c: C 路量程数组 [min, max]（为 NULL 或 max <= min 时忽略）
 */
void foc_linear_hall_set_ranges(foc_linear_hall_t *lh, const uint16_t range_a[2],
				const uint16_t range_b[2], const uint16_t range_c[2])
{
	if (lh == NULL)
		return;
	if (range_a != NULL && range_a[1] > range_a[0]) {
		lh->cfg.range_a[0] = range_a[0];
		lh->cfg.range_a[1] = range_a[1];
	}
	if (range_b != NULL && range_b[1] > range_b[0]) {
		lh->cfg.range_b[0] = range_b[0];
		lh->cfg.range_b[1] = range_b[1];
	}
	if (range_c != NULL && range_c[1] > range_c[0]) {
		lh->cfg.range_c[0] = range_c[0];
		lh->cfg.range_c[1] = range_c[1];
	}
}

/**
 * foc_linear_hall_set_calibration() - 设置线性霍尔旋转方向与电角度零点偏移标定值
 * @lh: 线性霍尔实例指针
 * @direction: 旋转方向符号（< 0 为反向 -1，其余为正向 +1）
 * @elec_offset: 电角度零点偏移（rad，内部自动归一化到 [0, 2*pi)）
 */
void foc_linear_hall_set_calibration(foc_linear_hall_t *lh, int8_t direction,
				     foc_real_t elec_offset)
{
	if (lh == NULL)
		return;
	lh->cfg.direction = (direction < 0) ? -1 : 1;
	lh->cfg.elec_offset = foc_wrap_2pi(elec_offset);
}

/**
 * foc_linear_hall_cali_start() - 启动线性霍尔三路 ADC 极值在线自动量程标定
 * @lh: 线性霍尔实例指针
 */
void foc_linear_hall_cali_start(foc_linear_hall_t *lh)
{
	if (lh == NULL)
		return;
	lh->cali_min[0] = 0xFFFFU;
	lh->cali_min[1] = 0xFFFFU;
	lh->cali_min[2] = 0xFFFFU;
	lh->cali_max[0] = 0U;
	lh->cali_max[1] = 0U;
	lh->cali_max[2] = 0U;
	lh->cali_active = true;
}

/**
 * foc_linear_hall_cali_stop() - 停止在线量程标定并在有效跨度满足阈值时应用新量程
 * @lh: 线性霍尔实例指针
 *
 * Return: 各有效通道跨度均大于 50 LSB 并成功更新量程返回 true；否则返回 false
 */
bool foc_linear_hall_cali_stop(foc_linear_hall_t *lh)
{
	bool ok;

	if (lh == NULL || !lh->cali_active)
		return false;
	lh->cali_active = false;

	ok = (lh->cali_max[0] > lh->cali_min[0] + 50U) && (lh->cali_max[1] > lh->cali_min[1] + 50U);
	if (lh->cfg.mode == FOC_LHALL_3CH_120DEG)
		ok = ok && (lh->cali_max[2] > lh->cali_min[2] + 50U);

	if (ok) {
		lh->cfg.range_a[0] = lh->cali_min[0];
		lh->cfg.range_a[1] = lh->cali_max[0];
		lh->cfg.range_b[0] = lh->cali_min[1];
		lh->cfg.range_b[1] = lh->cali_max[1];
		if (lh->cfg.mode == FOC_LHALL_3CH_120DEG) {
			lh->cfg.range_c[0] = lh->cali_min[2];
			lh->cfg.range_c[1] = lh->cali_max[2];
		}
	}
	return ok;
}

/**
 * foc_linear_hall_as_sensor() - 将线性霍尔实例封装为统一传感器接口
 * @lh: 线性霍尔实例指针
 *
 * Return: 绑定了线性霍尔操作表的传感器接口结构体
 */
foc_sensor_if_t foc_linear_hall_as_sensor(foc_linear_hall_t *lh)
{
	foc_sensor_if_t iface = {.ctx = lh, .ops = &k_linear_hall_ops};

	return iface;
}

#else
typedef int foc_linear_hall_disabled_t;
#endif /* FOC_ENABLE_LINEAR_HALL */
