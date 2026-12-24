/*
 * speed_est.c - 低/中/高速全覆盖自适应速度解算器实现（快环零浮点，兼容 IQ20 定点）
 */

#include "observer/speed_est.h"
#include <string.h>

/* 离散稳定性上限：限制 wn * dt <= 0.15，确保三阶前向欧拉观测器在各采样率下绝对稳定 */
#define SPEED_EST_MAX_LAMBDA FOC_R(0.15)
/* 缩放加速度状态限幅（单位：rad/s per ms，对应 +-500,000 rad/s^2） */
#define SPEED_EST_MAX_ACCEL_MS FOC_R(500.0)

/**
 * foc_speed_est_default_cfg() - 填充自适应速度解算器默认配置参数
 * @cfg: 待填充的配置结构体指针
 */
void foc_speed_est_default_cfg(foc_speed_est_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->bw_low_hz = FOC_R(15.0);
	cfg->bw_high_hz = FOC_R(120.0);
	cfg->speed_low_th = FOC_R(5.0);
	cfg->speed_high_th = FOC_R(50.0);
	cfg->err_boost_th = FOC_R(0.015);
	cfg->err_boost_span = FOC_R(0.15);
	cfg->mt_min_angle = FOC_R(0.002);
	cfg->zero_timeout_s = FOC_R(0.05);
	cfg->max_speed = FOC_R(1500.0);
	cfg->enable_accel_state = true;
}

/**
 * foc_speed_est_init() - 初始化自适应速度解算器实例并校验关键参数边界
 * @est: 速度解算器实例指针
 * @cfg: 配置参数指针（为 NULL 时自动使用默认配置）
 */
void foc_speed_est_init(foc_speed_est_t *est, const foc_speed_est_cfg_t *cfg)
{
	if (est == NULL)
		return;
	memset(est, 0, sizeof(*est));
	if (cfg != NULL)
		est->cfg = *cfg;
	else
		foc_speed_est_default_cfg(&est->cfg);

	if (est->cfg.bw_low_hz <= FOC_ZERO)
		est->cfg.bw_low_hz = FOC_R(15.0);
	if (est->cfg.bw_high_hz < est->cfg.bw_low_hz)
		est->cfg.bw_high_hz = est->cfg.bw_low_hz;
	if (est->cfg.zero_timeout_s <= FOC_ZERO)
		est->cfg.zero_timeout_s = FOC_R(0.05);
	if (est->cfg.max_speed <= FOC_ZERO)
		est->cfg.max_speed = FOC_R(1500.0);

	est->bw_eff_hz = est->cfg.bw_low_hz;
	est->mt_last_period = est->cfg.zero_timeout_s;
}

/**
 * foc_speed_est_reset() - 重置速度解算器内部状态并同步初始角度与转速
 * @est: 速度解算器实例指针
 * @init_angle: 初始角度（rad，内部自动归一化到 [0, 2*pi)）
 * @init_speed: 初始角速度（rad/s，内部按 [-max_speed, max_speed] 限幅）
 */
void foc_speed_est_reset(foc_speed_est_t *est, foc_real_t init_angle, foc_real_t init_speed)
{
	foc_real_t ang, spd;

	if (est == NULL)
		return;
	ang = foc_wrap_2pi(init_angle);
	spd = foc_clamp(init_speed, -est->cfg.max_speed, est->cfg.max_speed);
	est->prev_meas = ang;
	est->est_angle = ang;
	est->obs_speed = spd;
	est->accel_ms = FOC_ZERO;
	est->mt_speed = spd;
	est->mt_dtheta_acc = FOC_ZERO;
	est->mt_dt_acc = FOC_ZERO;
	est->mt_last_period = est->cfg.zero_timeout_s;
	est->bw_eff_hz = est->cfg.bw_low_hz;
	est->speed = spd;
	est->initialized = true;
}

/**
 * update_mt_tracker() - 更新有符号 M/T 测速窗口，并在无位移期间按连续包络上界衰减至零
 * @est: 速度解算器实例指针
 * @d_meas: 本周期测量角位移增量（rad，已折叠到 [-pi, pi]）
 * @dt: 采样周期（s）
 */
static void update_mt_tracker(foc_speed_est_t *est, foc_real_t d_meas, foc_real_t dt)
{
	const foc_speed_est_cfg_t *c = &est->cfg;

	if (c->mt_min_angle <= FOC_ZERO) {
		est->mt_speed = est->obs_speed;
		return;
	}

	est->mt_dt_acc += dt;
	est->mt_dtheta_acc += d_meas;

	if (foc_abs(est->mt_dtheta_acc) >= c->mt_min_angle) {
		foc_real_t raw_mt = foc_div(est->mt_dtheta_acc, est->mt_dt_acc);

		est->mt_speed = foc_clamp(raw_mt, -c->max_speed, c->max_speed);
		est->mt_last_period = est->mt_dt_acc;
		est->mt_dt_acc = FOC_ZERO;
		est->mt_dtheta_acc = FOC_ZERO;
		return;
	}

	if (est->mt_dt_acc >= c->zero_timeout_s) {
		est->mt_dt_acc = c->zero_timeout_s;
		est->mt_speed = FOC_ZERO;
		return;
	}

	/* 减速或停机期间，未出现新位移时按 theta_min / t_elapsed 连续收窄速度包络 */
	if (est->mt_dt_acc > est->mt_last_period && est->mt_dt_acc > FOC_R(0.0001)) {
		foc_real_t bound = foc_div(c->mt_min_angle, est->mt_dt_acc);

		if (est->mt_speed > bound)
			est->mt_speed = bound;
		else if (est->mt_speed < -bound)
			est->mt_speed = -bound;
	}
}

/**
 * update_adaptive_bandwidth() - 基于转速与相位误差双触发计算当前自适应带宽（快起缓降）
 * @est: 速度解算器实例指针
 * @abs_err: 当前观测器相位跟踪误差绝对值（rad）
 * @dt: 采样周期（s）
 *
 * Return: 相位误差激活度 err_ratio（归一化范围 [0, 1]）
 */
static foc_real_t update_adaptive_bandwidth(foc_speed_est_t *est, foc_real_t abs_err, foc_real_t dt)
{
	const foc_speed_est_cfg_t *c = &est->cfg;
	foc_real_t ref_spd = foc_abs(est->obs_speed);
	foc_real_t mt_abs = foc_abs(est->mt_speed);
	foc_real_t spd_span = c->speed_high_th - c->speed_low_th;
	foc_real_t spd_ratio = FOC_ZERO;
	foc_real_t err_ratio = FOC_ZERO;
	foc_real_t activity, bw_target, alpha_bw;

	if (mt_abs > ref_spd)
		ref_spd = mt_abs;

	if (spd_span > FOC_R(0.01)) {
		spd_ratio =
		    foc_clamp(foc_div(ref_spd - c->speed_low_th, spd_span), FOC_ZERO, FOC_ONE);
	} else if (ref_spd >= c->speed_low_th) {
		spd_ratio = FOC_ONE;
	}

	if (c->err_boost_span > FOC_R(0.001)) {
		err_ratio = foc_clamp(foc_div(abs_err - c->err_boost_th, c->err_boost_span),
				      FOC_ZERO, FOC_ONE);
	}

	activity = (spd_ratio > err_ratio) ? spd_ratio : err_ratio;
	bw_target = c->bw_low_hz + foc_mul(activity, c->bw_high_hz - c->bw_low_hz);

	/* 带宽快升缓降：突发加减速毫秒级抬升带宽，回落低速时平滑降带宽抑制抖动 */
	if (bw_target > est->bw_eff_hz)
		alpha_bw = foc_clamp(foc_mul(FOC_R(200.0), dt), FOC_R(0.05), FOC_ONE);
	else
		alpha_bw = foc_clamp(foc_mul(FOC_R(15.0), dt), FOC_R(0.001), FOC_R(0.2));

	est->bw_eff_hz += foc_mul(alpha_bw, bw_target - est->bw_eff_hz);
	return err_ratio;
}

/**
 * step_tracking_observer() - 执行自适应带宽三阶 ESO（或二阶 PLL）离散更新（全运算防 IQ20 溢出）
 * @est: 速度解算器实例指针
 * @err: 当前相位跟踪误差（rad，已折叠到 [-pi, pi]）
 * @dt: 采样周期（s）
 */
static void step_tracking_observer(foc_speed_est_t *est, foc_real_t err, foc_real_t dt)
{
	const foc_speed_est_cfg_t *c = &est->cfg;
	foc_real_t wn = foc_mul(FOC_TWO_PI, est->bw_eff_hz);
	foc_real_t lam = foc_mul(wn, dt);
	foc_real_t lam_err;

	if (lam > SPEED_EST_MAX_LAMBDA) {
		lam = SPEED_EST_MAX_LAMBDA;
		wn = foc_div(lam, dt);
	}
	lam_err = foc_mul(lam, err);

	if (c->enable_accel_state) {
		/*
		 * 三阶临界阻尼扩张状态观测器（三重极点 -wn）：
		 *  beta1 = 3*wn, beta2 = 3*wn^2, beta3 = wn^3
		 *  加速度状态按 1e-3 缩放到 rad/s per ms，消除高加速度下 IQ20 溢出。
		 */
		foc_real_t wn_lam_err = foc_mul(wn, lam_err);
		foc_real_t dt_ms = foc_mul(FOC_R(1000.0), dt);
		foc_real_t wn_ms = foc_mul(FOC_R(0.001), wn);
		foc_real_t next_spd;

		est->est_angle = foc_wrap_2pi(est->est_angle + foc_mul(est->obs_speed, dt) +
					      foc_mul(FOC_R(3.0), lam_err));
		next_spd = est->obs_speed + foc_mul(est->accel_ms, dt_ms) +
			   foc_mul(FOC_R(3.0), wn_lam_err);

		/* 速度限幅与加速度积分抗饱和 */
		if (next_spd > c->max_speed) {
			est->obs_speed = c->max_speed;
			if (est->accel_ms > FOC_ZERO)
				est->accel_ms = FOC_ZERO;
		} else if (next_spd < -c->max_speed) {
			est->obs_speed = -c->max_speed;
			if (est->accel_ms < FOC_ZERO)
				est->accel_ms = FOC_ZERO;
		} else {
			est->obs_speed = next_spd;
			est->accel_ms = foc_clamp(est->accel_ms + foc_mul(wn_ms, wn_lam_err),
						  -SPEED_EST_MAX_ACCEL_MS, SPEED_EST_MAX_ACCEL_MS);
		}

		/* 确认静止时温和衰减残留加速度状态，消除停机零漂 */
		if (c->mt_min_angle > FOC_ZERO && est->mt_speed == FOC_ZERO &&
		    est->mt_dt_acc >= c->zero_timeout_s) {
			est->accel_ms -= foc_mul(est->accel_ms, lam);
		}
	} else {
		/* 二阶临界阻尼 PLL（zeta = 0.7071） */
		est->est_angle = foc_wrap_2pi(est->est_angle + foc_mul(est->obs_speed, dt) +
					      foc_mul(FOC_SQRT2, lam_err));
		est->obs_speed =
		    foc_clamp(est->obs_speed + foc_mul(wn, lam_err), -c->max_speed, c->max_speed);
		est->accel_ms = FOC_ZERO;
	}
}

/**
 * foc_speed_est_step() - 单步推进自适应速度解算器并输出低/中/高速融合角速度
 * @est: 速度解算器实例指针
 * @meas_angle: 当前测量角度（rad，内部自动归一化到 [0, 2*pi)）
 * @dt: 采样周期（s，须大于 0）
 *
 * Return: 融合限幅后的估算角速度（rad/s，范围 [-max_speed, max_speed]）；无效输入或首拍返回 0
 */
foc_real_t foc_speed_est_step(foc_speed_est_t *est, foc_real_t meas_angle, foc_real_t dt)
{
	foc_real_t ang, d_meas, err, err_ratio, w_obs;

	if (est == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;

	ang = foc_wrap_2pi(meas_angle);
	if (!est->initialized) {
		foc_speed_est_reset(est, ang, FOC_ZERO);
		return FOC_ZERO;
	}

	d_meas = foc_wrap_pi(ang - est->prev_meas);
	est->prev_meas = ang;

	/* 1. 更新有符号 M/T 事件测速器与低速衰减包络 */
	update_mt_tracker(est, d_meas, dt);

	/* 2. 计算相位误差与高速飞车/失锁重同步保护 */
	err = foc_wrap_pi(ang - est->est_angle);
	if (foc_abs(err) > FOC_HALF_PI) {
		est->est_angle = ang;
		est->obs_speed = est->mt_speed;
		est->accel_ms = FOC_ZERO;
		est->bw_eff_hz = est->cfg.bw_high_hz;
		err = FOC_ZERO;
	}

	/* 3. 自适应带宽更新与三阶 ESO / 二阶 PLL 递推 */
	err_ratio = update_adaptive_bandwidth(est, foc_abs(err), dt);
	step_tracking_observer(est, err, dt);

	/* 4. 低速 M/T 与中高速 ESO 无缝融合 */
	if (est->cfg.mt_min_angle <= FOC_ZERO || est->cfg.speed_low_th <= FOC_ZERO) {
		w_obs = FOC_ONE;
	} else {
		foc_real_t ref_spd = foc_abs(est->obs_speed);
		foc_real_t mt_abs = foc_abs(est->mt_speed);
		foc_real_t w_spd;

		if (mt_abs > ref_spd)
			ref_spd = mt_abs;
		w_spd = foc_clamp(foc_div(ref_spd, est->cfg.speed_low_th), FOC_ZERO, FOC_ONE);
		w_obs = (w_spd > err_ratio) ? w_spd : err_ratio;
	}

	est->speed = est->mt_speed + foc_mul(w_obs, est->obs_speed - est->mt_speed);
	est->speed = foc_clamp(est->speed, -est->cfg.max_speed, est->cfg.max_speed);
	return est->speed;
}
