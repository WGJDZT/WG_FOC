/*
 * encoder.c - 编码器角度解算、多圈计数与全速域自适应测速实现（快环零浮点）
 */

#include "observer/encoder.h"
#include <string.h>

#if FOC_ENABLE_ENCODER

/**
 * configure_encoder_speed_est() - 根据编码器极对数与 CPR 配置内部机械速度解算器
 * @enc: 编码器实例指针
 */
static void configure_encoder_speed_est(foc_encoder_t *enc)
{
	foc_speed_est_cfg_t scfg = enc->cfg.speed_cfg;
	foc_real_t pp = (enc->cfg.pole_pairs > 0U) ? FOC_FROM_INT(enc->cfg.pole_pairs) : FOC_ONE;
	foc_real_t max_mech_spd = foc_div(enc->cfg.max_elec_speed, pp);

	if (max_mech_spd > FOC_ZERO)
		scfg.max_speed = max_mech_spd;

	/* 未手工指定 M/T 最小角位移时，自动按编码器 CPR 推导 2 LSB 死区（下限 0.0015 rad） */
	if (scfg.mt_min_angle <= FOC_ZERO && enc->cpr > 0U) {
		float two_lsb = 2.0f * (6.2831853f / (float)enc->cpr);

		if (two_lsb < 0.0015f)
			two_lsb = 0.0015f;
		scfg.mt_min_angle = FOC_FROM_FLOAT(two_lsb);
	}
	foc_speed_est_init(&enc->speed_est, &scfg);
}

/**
 * enc_ops_init() - 编码器传感器接口初始化回调，初始化底层 HAL 并读取 CPR
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 *
 * Return: 成功返回 FOC_OK；参数无效或底层 HAL 初始化失败返回对应错误码
 */
static foc_err_t enc_ops_init(void *ctx)
{
	foc_encoder_t *enc = (foc_encoder_t *)ctx;

	if (enc == NULL)
		return FOC_ERR_INVALID_ARG;
	if (enc->cfg.hal.ops != NULL && enc->cfg.hal.ops->init != NULL) {
		foc_err_t err = enc->cfg.hal.ops->init(enc->cfg.hal.ctx);

		if (err != FOC_OK)
			return err;
	}
	if (enc->cfg.hal.ops != NULL && enc->cfg.hal.ops->get_cpr != NULL)
		enc->cpr = enc->cfg.hal.ops->get_cpr(enc->cfg.hal.ctx);
	if (enc->cpr == 0U)
		enc->cpr = 16384U;

	configure_encoder_speed_est(enc);
	enc->initialized = false;
	enc->valid = true;
	return FOC_OK;
}

/**
 * enc_ops_reset() - 编码器传感器接口重置回调，清零多圈计数与测速器状态
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 * @init_elec_angle: 初始电角度（rad，编码器由绝对机械角决定，此处未使用）
 */
static void enc_ops_reset(void *ctx, foc_real_t init_elec_angle)
{
	foc_encoder_t *enc = (foc_encoder_t *)ctx;

	(void)init_elec_angle;
	if (enc == NULL)
		return;
	enc->turns = 0;
	foc_speed_est_reset(&enc->speed_est, enc->mech_angle, FOC_ZERO);
	enc->elec_speed = FOC_ZERO;
}

#if FOC_ENABLE_ENC_INL
/**
 * encoder_eval_inl_corr() - 按机械单圈角线性插值计算磁编码器偏心/INL 角度修正量（快环零浮点）
 * @enc: 编码器实例指针
 * @raw_mech: 原始机械单圈角度（rad，范围 [0, 2*pi)）
 *
 * Return: INL 角度修正量（rad）；未启用或最大误差非正时返回 0
 */
static foc_real_t encoder_eval_inl_corr(const foc_encoder_t *enc, foc_real_t raw_mech)
{
	foc_real_t scaled, frac, v0, v1, interp, norm;
	uint32_t idx0, idx1;

	if (!enc->inl_enabled || enc->inl_max_err <= FOC_ZERO)
		return FOC_ZERO;

	scaled = foc_mul(raw_mech, FOC_R((double)FOC_ENC_INL_LUT_SIZE / 6.28318530717958647692));
	idx0 = (uint32_t)FOC_TO_INT(scaled);
	frac = scaled - FOC_FROM_INT((int32_t)idx0);
	idx0 &= (FOC_ENC_INL_LUT_SIZE - 1U);
	idx1 = (idx0 + 1U) & (FOC_ENC_INL_LUT_SIZE - 1U);

	v0 = FOC_FROM_INT((int32_t)enc->inl_lut[idx0]);
	v1 = FOC_FROM_INT((int32_t)enc->inl_lut[idx1]);
	interp = v0 + foc_mul(frac, v1 - v0);
	norm = foc_mul(interp, FOC_R(1.0 / 127.0));
	return foc_mul(norm, enc->inl_max_err);
}
#endif

/**
 * enc_ops_update_fast() - 编码器快环更新回调，读取原始计数值并解算机械角、多圈数、电速度与电角度
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 * @in: 观测器输入量指针（编码器模式未使用）
 * @dt: 快环采样周期（s，须大于 0）
 */
static void enc_ops_update_fast(void *ctx, const foc_obs_input_t *in, foc_real_t dt)
{
	foc_encoder_t *enc = (foc_encoder_t *)ctx;
	uint32_t raw = 0U;
	bool ok = false;
	foc_real_t raw_ratio, mech, mech_spd, pp, lead;

	(void)in;
	if (enc == NULL || dt <= FOC_ZERO)
		return;

	if (enc->cfg.hal.ops != NULL && enc->cfg.hal.ops->read_raw_count != NULL) {
		foc_err_t err = enc->cfg.hal.ops->read_raw_count(enc->cfg.hal.ctx, &raw, &ok);

		if (err != FOC_OK)
			ok = false;
	}
	enc->valid = ok;
	if (!ok)
		return;

	raw %= enc->cpr;

	/* 计算归一化角度比值（定点模式下使用纯整数移位除法，快环零浮点） */
#if FOC_USE_FLOAT
	raw_ratio = (foc_real_t)raw / (foc_real_t)enc->cpr;
#else
	raw_ratio = (foc_real_t)((((uint64_t)raw) << FOC_FIXED_Q) / (uint64_t)enc->cpr);
#endif
	mech = foc_mul(raw_ratio, FOC_TWO_PI);
	if (enc->cfg.direction < 0)
		mech = foc_wrap_2pi(-mech);
#if FOC_ENABLE_ENC_INL
	mech = foc_wrap_2pi(mech + encoder_eval_inl_corr(enc, mech));
#endif

	pp = (enc->cfg.pole_pairs > 0U) ? FOC_FROM_INT(enc->cfg.pole_pairs) : FOC_ONE;
	if (!enc->initialized) {
		enc->last_raw = raw;
		enc->mech_angle = mech;
		enc->turns = 0;
		foc_speed_est_reset(&enc->speed_est, mech, FOC_ZERO);
#if FOC_SPEED_EST_DIV > 1U
		enc->speed_div_cnt = 0U;
		enc->speed_dt_acc = FOC_ZERO;
#endif
		enc->elec_speed = FOC_ZERO;
		enc->initialized = true;
	} else {
		/* 跨 0/2pi 边界检测，更新多圈机械圈数 */
		foc_real_t diff = mech - enc->mech_angle;

		if (diff > FOC_PI)
			enc->turns--;
		else if (diff < -FOC_PI)
			enc->turns++;
		enc->last_raw = raw;
		enc->mech_angle = mech;
#if FOC_SPEED_EST_DIV > 1U
		enc->speed_dt_acc += dt;
		enc->speed_div_cnt++;
		if (enc->speed_div_cnt >= (uint8_t)FOC_SPEED_EST_DIV) {
			mech_spd = foc_speed_est_step(&enc->speed_est, mech, enc->speed_dt_acc);
			enc->elec_speed = foc_mul(mech_spd, pp);
			enc->speed_div_cnt = 0U;
			enc->speed_dt_acc = FOC_ZERO;
		}
#else
		mech_spd = foc_speed_est_step(&enc->speed_est, mech, dt);
		enc->elec_speed = foc_mul(mech_spd, pp);
#endif
	}

	lead = (enc->cfg.phase_lead_s > FOC_ZERO) ? foc_mul(enc->elec_speed, enc->cfg.phase_lead_s)
						  : FOC_ZERO;
	enc->elec_angle = foc_wrap_2pi(foc_mul(enc->mech_angle, pp) - enc->cfg.elec_offset + lead);
}

/**
 * enc_ops_get_elec_angle() - 获取编码器解算后的当前电角度
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 *
 * Return: 电角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t enc_ops_get_elec_angle(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->elec_angle : FOC_ZERO;
}

/**
 * enc_ops_get_elec_speed() - 获取编码器估算的当前电角速度
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 *
 * Return: 电角速度（rad/s）；上下文为空返回 0
 */
static foc_real_t enc_ops_get_elec_speed(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->elec_speed : FOC_ZERO;
}

/**
 * enc_ops_get_mech_angle() - 获取编码器当前的单圈机械角度
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 *
 * Return: 机械角度（rad，范围 [0, 2*pi)）；上下文为空返回 0
 */
static foc_real_t enc_ops_get_mech_angle(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->mech_angle : FOC_ZERO;
}

/**
 * enc_ops_get_mech_turns() - 获取编码器累计的多圈机械圈数
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 *
 * Return: 有符号累计机械圈数；上下文为空返回 0
 */
static int32_t enc_ops_get_mech_turns(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->turns : 0;
}

/**
 * enc_ops_is_valid() - 查询编码器当前读数与输出是否有效
 * @ctx: 传感器上下文指针（指向 foc_encoder_t）
 *
 * Return: 有效返回 true；上下文为空或通信/校验异常返回 false
 */
static bool enc_ops_is_valid(const void *ctx)
{
	const foc_encoder_t *enc = (const foc_encoder_t *)ctx;

	return (enc != NULL) ? enc->valid : false;
}

static const foc_sensor_ops_t k_encoder_ops = {.init = enc_ops_init,
					       .reset = enc_ops_reset,
					       .update_fast = enc_ops_update_fast,
					       .update_medium = NULL,
					       .get_elec_angle = enc_ops_get_elec_angle,
					       .get_elec_speed = enc_ops_get_elec_speed,
					       .get_mech_angle = enc_ops_get_mech_angle,
					       .get_mech_turns = enc_ops_get_mech_turns,
					       .is_valid = enc_ops_is_valid};

/**
 * foc_encoder_default_cfg() - 填充编码器默认配置参数
 * @cfg: 待填充的配置结构体指针
 */
void foc_encoder_default_cfg(foc_encoder_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->pole_pairs = 7U;
	cfg->direction = 1;
	cfg->elec_offset = FOC_ZERO;
	cfg->max_elec_speed = FOC_R(1500.0);
	cfg->phase_lead_s = FOC_ZERO;
	foc_speed_est_default_cfg(&cfg->speed_cfg);
	cfg->speed_cfg.mt_min_angle = FOC_ZERO; /* 0 表示初始化时按编码器 CPR 自动适配 */
}

/**
 * foc_encoder_init() - 初始化编码器实例、底层 HAL 及内部速度解算器
 * @enc: 编码器实例指针
 * @cfg: 配置参数指针
 *
 * Return: 成功返回 FOC_OK；参数无效或底层 HAL 初始化失败返回对应错误码
 */
foc_err_t foc_encoder_init(foc_encoder_t *enc, const foc_encoder_cfg_t *cfg)
{
	if (enc == NULL || cfg == NULL)
		return FOC_ERR_INVALID_ARG;
	memset(enc, 0, sizeof(*enc));
	enc->cfg = *cfg;
	if (enc->cfg.direction == 0)
		enc->cfg.direction = 1;
	return enc_ops_init(enc);
}

/**
 * foc_encoder_set_calibration() - 设置编码器旋转方向与电角度零点偏移标定值
 * @enc: 编码器实例指针
 * @direction: 旋转方向符号（< 0 为反向 -1，其余为正向 +1）
 * @elec_offset: 电角度零点偏移（rad，内部自动归一化到 [0, 2*pi)）
 */
void foc_encoder_set_calibration(foc_encoder_t *enc, int8_t direction, foc_real_t elec_offset)
{
	if (enc == NULL)
		return;
	enc->cfg.direction = (direction < 0) ? -1 : 1;
	enc->cfg.elec_offset = foc_wrap_2pi(elec_offset);
}

#if FOC_ENABLE_ENC_INL
/**
 * foc_encoder_set_inl_table() - 加载磁编码器非线性误差（INL）补偿查找表并计算 CRC 校验
 * @enc: 编码器实例指针
 * @table: 量化后的 INL 误差查找表指针（元素范围 [-127, 127]，可为 NULL 表示清零）
 * @len: 查找表长度（字节数，超出 FOC_ENC_INL_LUT_SIZE 部分截断）
 * @max_err_rad: 查找表满量程对应的最大机械角误差幅值（rad）
 * @enable: 是否启用 INL 实时补偿
 */
void foc_encoder_set_inl_table(foc_encoder_t *enc, const int8_t *table, size_t len,
			       foc_real_t max_err_rad, bool enable)
{
	size_t n;

	if (enc == NULL)
		return;
	memset(enc->inl_lut, 0, sizeof(enc->inl_lut));
	if (table != NULL && len > 0U) {
		n = (len < FOC_ENC_INL_LUT_SIZE) ? len : FOC_ENC_INL_LUT_SIZE;
		memcpy(enc->inl_lut, table, n);
	}
	enc->inl_max_err = (max_err_rad > FOC_ZERO) ? max_err_rad : FOC_ZERO;
	enc->inl_crc = foc_crc16_modbus((const uint8_t *)enc->inl_lut, sizeof(enc->inl_lut));
	enc->inl_enabled = enable && (enc->inl_max_err > FOC_ZERO);
}
#endif

/**
 * foc_encoder_as_sensor() - 将编码器实例封装为统一传感器接口
 * @enc: 编码器实例指针
 *
 * Return: 绑定了编码器操作表的传感器接口结构体
 */
foc_sensor_if_t foc_encoder_as_sensor(foc_encoder_t *enc)
{
	foc_sensor_if_t iface = {.ctx = enc, .ops = &k_encoder_ops};

	return iface;
}

#endif /* FOC_ENABLE_ENCODER */
