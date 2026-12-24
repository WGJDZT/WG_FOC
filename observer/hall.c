/*
 * hall.c - 三路开关霍尔 6 扇区解码、自适应 PLL 锁相电角度解算与全速域测速实现（快环零浮点）
 */

#include "observer/hall.h"
#include <string.h>

#if FOC_ENABLE_HALL

#define HALL_SECTOR_RAD FOC_R(1.04719755119659774615)	   /* pi / 3 (60 度) */
#define HALL_HALF_SECTOR_RAD FOC_R(0.52359877559829887308) /* pi / 6 (30 度) */
/* PLL 扇区安全窗：半扇区 30 度 + 5 度安装误差裕度，既容忍 +-4 度不对称又防跨扇区失锁 */
#define HALL_PLL_WINDOW_RAD FOC_R(0.61086523819801535192)
/* 离散 PLL 稳定性上限：限制 wn * dt <= 0.20 */
#define HALL_PLL_MAX_LAMBDA FOC_R(0.20)

/**
 * hall_clear_period_ring() - 清空 6 扇区周期环形缓存与换相方向记录
 * @h: 开关霍尔实例指针
 */
static void hall_clear_period_ring(foc_hall_t *h)
{
	uint8_t i;

	for (i = 0U; i < 6U; i++)
		h->sector_dt[i] = FOC_ZERO;
	h->sector_idx = 0U;
	h->sector_count = 0U;
	h->last_dir = 0;
}

/**
 * hall_ops_init() - 开关霍尔传感器接口初始化回调，复位解算与锁相状态
 * @ctx: 传感器上下文指针（指向 foc_hall_t）
 *
 * Return: 成功返回 FOC_OK；上下文为空返回 FOC_ERR_INVALID_ARG
 */
static foc_err_t hall_ops_init(void *ctx)
{
	foc_hall_t *h = (foc_hall_t *)ctx;

	if (h == NULL)
		return FOC_ERR_INVALID_ARG;
	h->last_state = 0U;
	h->sector_angle = FOC_ZERO;
	h->interp_offset = FOC_ZERO;
	h->pll_angle = FOC_ZERO;
	h->pll_speed = FOC_ZERO;
	h->pll_locked = false;
	h->elec_angle = FOC_ZERO;
	h->elec_speed = FOC_ZERO;
	h->time_since_edge_s = FOC_ZERO;
	h->last_sector_dt = h->cfg.zero_timeout_s;
	hall_clear_period_ring(h);
	h->valid = true;
	return FOC_OK;
}

/**
 * hall_ops_reset() - 开关霍尔传感器接口重置回调，同步初始电角度并清空历史速度
 * @ctx: 传感器上下文指针（指向 foc_hall_t）
 * @init_elec_angle: 初始电角度（rad，内部自动归一化到 [0, 2*pi)）
 */
static void hall_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_hall_t *h = (foc_hall_t *)ctx;

	if (h == NULL)
		return;
	h->elec_angle = foc_wrap_2pi(init_elec_angle);
	h->pll_angle = foc_wrap_2pi(init_elec_angle + h->cfg.elec_offset);
	h->pll_speed = FOC_ZERO;
	h->pll_locked = false;
	h->elec_speed = FOC_ZERO;
	h->interp_offset = FOC_ZERO;
	h->time_since_edge_s = FOC_ZERO;
	h->last_sector_dt = h->cfg.zero_timeout_s;
	hall_clear_period_ring(h);
}

/**
 * hall_on_sector_edge() - 换相边沿到达时融合单扇区 M/T 速度与 6 扇区整周期均值速度
 * @h: 开关霍尔实例指针
 * @d_angle: 本次换相跨越的电角度增量（rad，已折叠到 [-pi, pi]）
 */
static void hall_on_sector_edge(foc_hall_t *h, foc_real_t d_angle)
{
	int8_t dir = (d_angle >= FOC_ZERO) ? 1 : -1;
	foc_real_t edge_dt = h->time_since_edge_s;
	foc_real_t spd_1, spd_est;

	/* 若底层提供微秒级硬件输入捕获间隔，优先采用以消除高速快环 dt 量化误差（快环零浮点） */
	if (h->cfg.hal.ops != NULL && h->cfg.hal.ops->read_hall_period_us != NULL) {
		uint32_t per_us = h->cfg.hal.ops->read_hall_period_us(h->cfg.hal.ctx);

		if (per_us > 0U) {
#if FOC_USE_FLOAT
			edge_dt = (foc_real_t)per_us * 1e-6f;
#else
			edge_dt = (foc_real_t)((((uint64_t)per_us) << FOC_FIXED_Q) / 1000000ULL);
#endif
		}
	}

	if (edge_dt < FOC_R(0.00005))
		return;

	/* 方向反转时清空 6 扇区历史并退出 PLL 锁定，确保换向首拍零滞后响应 */
	if (h->last_dir != 0 && dir != h->last_dir) {
		hall_clear_period_ring(h);
		h->pll_locked = false;
	}
	h->last_dir = dir;

	h->sector_dt[h->sector_idx] = edge_dt;
	h->sector_idx = (uint8_t)((h->sector_idx + 1U) % 6U);
	if (h->sector_count < 6U)
		h->sector_count++;
	h->last_sector_dt = edge_dt;

	spd_1 = foc_clamp(foc_div(d_angle, edge_dt), -h->cfg.max_elec_speed, h->cfg.max_elec_speed);
	spd_est = spd_1;

	/* 集齐 6 个同向扇区后按转速平滑切入 360 度整周期测速，消除安装偏差与高频量化抖动 */
	if (h->sector_count >= 6U) {
		foc_real_t sum_dt = FOC_ZERO;
		foc_real_t abs_s1 = foc_abs(spd_1);
		foc_real_t span = h->cfg.speed_blend_high - h->cfg.speed_blend_low;
		foc_real_t w6 = FOC_ZERO;
		uint8_t i;

		for (i = 0U; i < 6U; i++)
			sum_dt += h->sector_dt[i];

		if (sum_dt > FOC_R(0.0001)) {
			foc_real_t spd_6 = foc_div((dir > 0) ? FOC_TWO_PI : -FOC_TWO_PI, sum_dt);

			/* 用 6 扇区平均周期作为减速包络参考基准，避免安装不对称触发误钳位 */
			h->last_sector_dt = foc_mul(sum_dt, FOC_R(1.0 / 6.0));
			spd_6 = foc_clamp(spd_6, -h->cfg.max_elec_speed, h->cfg.max_elec_speed);
			if (span > FOC_R(0.01))
				w6 = foc_clamp(foc_div(abs_s1 - h->cfg.speed_blend_low, span),
					       FOC_ZERO, FOC_ONE);
			else if (abs_s1 >= h->cfg.speed_blend_low)
				w6 = FOC_ONE;

			spd_est = spd_1 + foc_mul(w6, spd_6 - spd_1);
		}
	}

	/* 低速直接采纳保证快响应，高速轻度平滑抑制单次边沿定时抖动 */
	if (h->sector_count <= 1U) {
		h->elec_speed = spd_est;
	} else {
		foc_real_t alpha =
		    (foc_abs(spd_est) < h->cfg.speed_blend_low) ? FOC_R(0.75) : FOC_R(0.35);

		h->elec_speed += foc_mul(alpha, spd_est - h->elec_speed);
	}
}

/**
 * hall_step_pll() - 执行扇区安全窗约束的自适应正交 PLL 锁相电角度解算（快环零浮点）
 * @h: 开关霍尔实例指针
 * @ref_angle: 扇区线性插值生成的参考电角度（rad，范围 [0, 2*pi)）
 * @dt: 快环采样周期（s）
 *
 * 消除 60 度换相边沿的相位跳变与安装不对称引起的电流纹波；融合 6 扇区 M/T
 * 稳态速度锚定，防止加减速及停机阶段 PLL 漂移；施加 +-35 度扇区窗口钳位与
 * >90 度失锁重同步，确保全工况不丢步。
 *
 * Return: 锁相跟踪后的电角度（rad，范围 [0, 2*pi)）；未满足锁相条件时直接返回 ref_angle
 */
static foc_real_t hall_step_pll(foc_hall_t *h, foc_real_t ref_angle, foc_real_t dt)
{
	foc_real_t abs_spd = foc_abs(h->elec_speed);
	foc_real_t d_err, q_err, span, spd_ratio, bw_hz, wn, lam, lam_err, sec_dev;

	if (!h->cfg.enable_pll || h->sector_count == 0U || abs_spd < h->cfg.pll_enable_speed) {
		h->pll_angle = ref_angle;
		h->pll_speed = h->elec_speed;
		h->pll_locked = false;
		return ref_angle;
	}

	/* 首次切入锁相区时无扰同步当前参考相位与速度 */
	if (!h->pll_locked) {
		h->pll_angle = ref_angle;
		h->pll_speed = h->elec_speed;
		h->pll_locked = true;
		return h->pll_angle;
	}

	d_err = foc_wrap_pi(ref_angle - h->pll_angle);
	if (foc_abs(d_err) > FOC_HALF_PI) {
		/* 飞车或突变失锁立即重同步 */
		h->pll_angle = ref_angle;
		h->pll_speed = h->elec_speed;
		return h->pll_angle;
	}

	/* 正交鉴相 sin(theta_ref - theta_pll) 平滑抑制大相位误差冲击 */
	{
		foc_real_t c_unused;

		foc_sin_cos(d_err, &q_err, &c_unused);
	}

	span = h->cfg.speed_blend_high - h->cfg.speed_blend_low;
	if (span > FOC_R(0.01))
		spd_ratio =
		    foc_clamp(foc_div(abs_spd - h->cfg.speed_blend_low, span), FOC_ZERO, FOC_ONE);
	else
		spd_ratio = (abs_spd >= h->cfg.speed_blend_low) ? FOC_ONE : FOC_ZERO;

	bw_hz =
	    h->cfg.pll_bw_low_hz + foc_mul(spd_ratio, h->cfg.pll_bw_high_hz - h->cfg.pll_bw_low_hz);
	wn = foc_mul(FOC_TWO_PI, bw_hz);
	lam = foc_mul(wn, dt);
	if (lam > HALL_PLL_MAX_LAMBDA) {
		lam = HALL_PLL_MAX_LAMBDA;
		wn = foc_div(lam, dt);
	}
	lam_err = foc_mul(lam, q_err);

	/* 临界阻尼二阶 PLL 递推（zeta = 0.7071，拆分为 wn*(lam*err) 防 IQ20 溢出） */
	h->pll_speed = foc_clamp(h->pll_speed + foc_mul(wn, lam_err), -h->cfg.max_elec_speed,
				 h->cfg.max_elec_speed);
	/* 以 6 扇区整周期测速温和锚定 PLL 频率状态，消除减速拖尾 */
	h->pll_speed += foc_mul(lam, h->elec_speed - h->pll_speed);
	h->pll_angle =
	    foc_wrap_2pi(h->pll_angle + foc_mul(h->pll_speed, dt) + foc_mul(FOC_SQRT2, lam_err));

	/* 扇区安全窗钳位：约束 PLL 电角度不跑出当前物理霍尔扇区 (+-35 度) */
	sec_dev = foc_wrap_pi(h->pll_angle - h->sector_angle);
	if (sec_dev > HALL_PLL_WINDOW_RAD)
		h->pll_angle = foc_wrap_2pi(h->sector_angle + HALL_PLL_WINDOW_RAD);
	else if (sec_dev < -HALL_PLL_WINDOW_RAD)
		h->pll_angle = foc_wrap_2pi(h->sector_angle - HALL_PLL_WINDOW_RAD);

	return h->pll_angle;
}

/**
 * hall_ops_update_fast() - 开关霍尔快环更新回调，完成 6 扇区解码、换相测速、扇区内插值与 PLL 锁相
 * @ctx: 传感器上下文指针（指向 foc_hall_t）
 * @in: 观测器输入量指针（开关霍尔模式未使用）
 * @dt: 快环采样周期（s，须大于 0）
 */
static void hall_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_hall_t *h = (foc_hall_t *)ctx;
	uint8_t state = 0U;
	foc_real_t new_sector_angle, ref_angle, tracked_angle, lead;

	(void)in;
	if (h == NULL || dt <= FOC_ZERO)
		return;

	if (h->cfg.hal.ops != NULL && h->cfg.hal.ops->read_hall_state != NULL)
		state = h->cfg.hal.ops->read_hall_state(h->cfg.hal.ctx) & 0x07U;

	/* 状态 0b000 或 0b111 为非法霍尔组合（断线或短路） */
	if (state == 0U || state == 7U) {
		h->valid = false;
		return;
	}
	h->valid = true;
	h->time_since_edge_s += dt;
	if (h->time_since_edge_s > h->cfg.zero_timeout_s)
		h->time_since_edge_s = h->cfg.zero_timeout_s;

	new_sector_angle = h->cfg.sector_table[state];
	if (h->cfg.direction < 0)
		new_sector_angle = foc_wrap_2pi(-new_sector_angle);

	if (h->last_state == 0U) {
		h->last_state = state;
		h->sector_angle = new_sector_angle;
		h->interp_offset = FOC_ZERO;
		h->pll_angle = new_sector_angle;
		h->pll_speed = FOC_ZERO;
		h->pll_locked = false;
		h->time_since_edge_s = FOC_ZERO;
	} else if (state != h->last_state) {
		foc_real_t d_angle = foc_wrap_pi(new_sector_angle - h->sector_angle);

		hall_on_sector_edge(h, d_angle);
		h->last_state = state;
		h->sector_angle = new_sector_angle;
		/* 从新扇区前沿（距中心 -30 度）开始线性插值，作为 PLL 参考相位 */
		h->interp_offset = -foc_mul(foc_sign(d_angle), HALL_HALF_SECTOR_RAD);
		h->time_since_edge_s = FOC_ZERO;
	} else {
		/* 扇区内等待期间：超期归零，超过 1.25 倍平均扇区周期后平滑收窄减速上界 */
		if (h->time_since_edge_s >= h->cfg.zero_timeout_s) {
			h->elec_speed = FOC_ZERO;
			h->interp_offset = FOC_ZERO;
			h->pll_speed = FOC_ZERO;
			h->pll_locked = false;
			hall_clear_period_ring(h);
		} else {
			foc_real_t env_th = foc_mul(h->last_sector_dt, FOC_R(1.25));

			if (h->time_since_edge_s > env_th && h->time_since_edge_s > FOC_R(0.0001)) {
				foc_real_t max_spd = foc_div(foc_mul(HALL_SECTOR_RAD, FOC_R(1.25)),
							     h->time_since_edge_s);

				if (h->elec_speed > max_spd)
					h->elec_speed = max_spd;
				else if (h->elec_speed < -max_spd)
					h->elec_speed = -max_spd;
			}
			h->interp_offset += foc_mul(h->elec_speed, dt);
			h->interp_offset = foc_clamp(h->interp_offset, -HALL_HALF_SECTOR_RAD,
						     HALL_HALF_SECTOR_RAD);
		}
	}

	ref_angle = foc_wrap_2pi(h->sector_angle + h->interp_offset);
	tracked_angle = hall_step_pll(h, ref_angle, dt);
	lead = (h->cfg.phase_lead_s > FOC_ZERO) ? foc_mul(h->elec_speed, h->cfg.phase_lead_s)
						: FOC_ZERO;
	h->elec_angle = foc_wrap_2pi(tracked_angle - h->cfg.elec_offset + lead);
}

/**
 * hall_ops_get_elec_angle() - 获取开关霍尔解算与锁相后的当前电角度
 * @ctx: 传感器上下文指针（指向 foc_hall_t）
 *
 * Return: 电角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t hall_ops_get_elec_angle(const void *ctx)
{
	const foc_hall_t *h = (const foc_hall_t *)ctx;

	return (h != NULL) ? h->elec_angle : FOC_ZERO;
}

/**
 * hall_ops_get_elec_speed() - 获取开关霍尔估算的当前电角速度
 * @ctx: 传感器上下文指针（指向 foc_hall_t）
 *
 * Return: 电角速度（rad/s）；上下文为空返回 0
 */
static foc_real_t hall_ops_get_elec_speed(const void *ctx)
{
	const foc_hall_t *h = (const foc_hall_t *)ctx;

	return (h != NULL) ? h->elec_speed : FOC_ZERO;
}

/**
 * hall_ops_is_valid() - 查询开关霍尔当前电平状态组合是否合法
 * @ctx: 传感器上下文指针（指向 foc_hall_t）
 *
 * Return: 状态有效返回 true；上下文为空或出现 0b000/0b111 非法组合返回 false
 */
static bool hall_ops_is_valid(const void *ctx)
{
	const foc_hall_t *h = (const foc_hall_t *)ctx;

	return (h != NULL) ? h->valid : false;
}

static const foc_sensor_ops_t k_hall_ops = {.init = hall_ops_init,
					    .reset = hall_ops_reset,
					    .update_fast = hall_ops_update_fast,
					    .update_medium = NULL,
					    .get_elec_angle = hall_ops_get_elec_angle,
					    .get_elec_speed = hall_ops_get_elec_speed,
					    .get_mech_angle = NULL,
					    .get_mech_turns = NULL,
					    .is_valid = hall_ops_is_valid};

/**
 * foc_hall_default_cfg() - 填充三路开关霍尔默认配置参数与标准 120 度扇区映射表
 * @cfg: 待填充的配置结构体指针
 */
void foc_hall_default_cfg(foc_hall_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->pole_pairs = 7U;
	cfg->direction = 1;
	cfg->elec_offset = FOC_ZERO;
	/* 标准 120 度霍尔相序：5 -> 1 -> 3 -> 2 -> 6 -> 4 */
	cfg->sector_table[5] = FOC_R(0.52359878); /* 30 度 */
	cfg->sector_table[1] = FOC_R(1.57079633); /* 90 度 */
	cfg->sector_table[3] = FOC_R(2.61799388); /* 150 度 */
	cfg->sector_table[2] = FOC_R(3.66519143); /* 210 度 */
	cfg->sector_table[6] = FOC_R(4.71238898); /* 270 度 */
	cfg->sector_table[4] = FOC_R(5.75958653); /* 330 度 */
	cfg->speed_blend_low = FOC_R(30.0);
	cfg->speed_blend_high = FOC_R(120.0);
	cfg->zero_timeout_s = FOC_R(0.15);
	cfg->max_elec_speed = FOC_R(1500.0);
	cfg->enable_pll = true;
	cfg->pll_bw_low_hz = FOC_R(25.0);
	cfg->pll_bw_high_hz = FOC_R(120.0);
	cfg->pll_enable_speed = FOC_R(15.0);
	cfg->phase_lead_s = FOC_ZERO;
}

/**
 * foc_hall_init() - 初始化开关霍尔实例并校验超时、转速及 PLL 带宽参数边界
 * @hall: 开关霍尔实例指针
 * @cfg: 配置参数指针
 *
 * Return: 成功返回 FOC_OK；参数为空返回 FOC_ERR_INVALID_ARG
 */
foc_err_t foc_hall_init(foc_hall_t *hall, const foc_hall_cfg_t *cfg)
{
	if (hall == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(hall, 0, sizeof(*hall));
	hall->cfg = *cfg;
	if (hall->cfg.zero_timeout_s <= FOC_ZERO)
		hall->cfg.zero_timeout_s = FOC_R(0.15);
	if (hall->cfg.max_elec_speed <= FOC_ZERO)
		hall->cfg.max_elec_speed = FOC_R(1500.0);
	if (hall->cfg.pll_bw_low_hz <= FOC_ZERO)
		hall->cfg.pll_bw_low_hz = FOC_R(25.0);
	if (hall->cfg.pll_bw_high_hz < hall->cfg.pll_bw_low_hz)
		hall->cfg.pll_bw_high_hz = hall->cfg.pll_bw_low_hz;
	if (hall->cfg.pll_enable_speed < FOC_ZERO)
		hall->cfg.pll_enable_speed = FOC_ZERO;
	return hall_ops_init(hall);
}

/**
 * foc_hall_as_sensor() - 将开关霍尔实例封装为统一传感器接口
 * @hall: 开关霍尔实例指针
 *
 * Return: 绑定了开关霍尔操作表的传感器接口结构体
 */
foc_sensor_if_t foc_hall_as_sensor(foc_hall_t *hall)
{
	foc_sensor_if_t iface = {.ctx = hall, .ops = &k_hall_ops};

	return iface;
}

#endif /* FOC_ENABLE_HALL */
