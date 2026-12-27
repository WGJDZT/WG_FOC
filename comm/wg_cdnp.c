/*
 * wg_cdnp.c - WG-CDNP v2 协议扩展层实现（零 RAM 稀疏 SI
 * 寄存器映射、能力自发现、RPC、BLOB、DIAG、SYNC）
 */

#include "comm/wg_cdnp.h"
#include <string.h>
#include "core/math_util.h"

/* 64 帧二进制黑匣子单帧标准编码字节数：7*f32 + u32 = 32B */
#define WG_BB_WIRE_FRAME_SIZE (32U)

/* ==================== 编译期能力自发现与上下文初始化 ==================== */

/**
 * wg_cdnp_build_feature_bits() - 依据 foc_config.h 编译期开关合成 32 位能力特征位图
 *
 * Return: 逐位反映当前固件实际已编译模块的 uint32_t 能力掩码
 */
uint32_t wg_cdnp_build_feature_bits(void)
{
	uint32_t bits = 0UL;

#if FOC_USE_FLOAT
	bits |= WG_CAP_FLOAT;
#endif
#if FOC_ENABLE_CURRENT_LOOP
	bits |= WG_CAP_CURRENT_LOOP;
#endif
#if FOC_ENABLE_MOTOR_MODEL
	bits |= WG_CAP_MOTOR_MODEL;
#endif
#if FOC_ENABLE_DECOUPLING
	bits |= WG_CAP_DECOUPLING;
#endif
#if FOC_ENABLE_FIELD_WEAKENING
	bits |= WG_CAP_FIELD_WEAKENING;
#endif
#if FOC_ENABLE_NOTCH
	bits |= WG_CAP_NOTCH;
#endif
#if FOC_ENABLE_HARMONIC_PR
	bits |= WG_CAP_HARMONIC_PR;
#endif
#if FOC_ENABLE_MTPA
	bits |= WG_CAP_MTPA;
#endif
#if FOC_ENABLE_REGEN_LIMIT
	bits |= WG_CAP_REGEN_LIMIT;
#endif
#if FOC_ENABLE_THERMAL_DERATING
	bits |= WG_CAP_THERMAL_DERATING;
#endif
#if FOC_ENABLE_RS_TEMP_COMP
	bits |= WG_CAP_RS_TEMP_COMP;
#endif
#if FOC_ENABLE_COMP
	bits |= WG_CAP_COMP;
#endif
#if FOC_ENABLE_ENC_INL
	bits |= WG_CAP_ENC_INL;
#endif
#if FOC_ENABLE_NV_LUTS
	bits |= WG_CAP_NV_LUTS;
#endif
#if FOC_ENABLE_BLACKBOX
	bits |= WG_CAP_BLACKBOX;
#endif
#if FOC_ENABLE_SCOPE
	bits |= WG_CAP_SCOPE;
#endif
#if FOC_ENABLE_SINGLE_SHUNT
	bits |= WG_CAP_SINGLE_SHUNT;
#endif
#if FOC_ENABLE_CAN_MIT
	bits |= WG_CAP_CAN_MIT;
#endif
#if FOC_ENABLE_FLYING_START
	bits |= WG_CAP_FLYING_START;
#endif
#if FOC_ENABLE_ENCODER
	bits |= WG_CAP_ENCODER;
#endif
#if FOC_ENABLE_HALL
	bits |= WG_CAP_HALL;
#endif
#if FOC_ENABLE_LINEAR_HALL
	bits |= WG_CAP_LINEAR_HALL;
#endif
#if FOC_ENABLE_SMO
	bits |= WG_CAP_SMO;
#endif
#if FOC_ENABLE_FLUX_OBS
	bits |= WG_CAP_FLUX_OBS;
#endif
#if FOC_ENABLE_HFI
	bits |= WG_CAP_HFI;
#endif
	return bits;
}

/**
 * wg_cdnp_init() - 初始化 WG-CDNP v2 协议扩展上下文为默认物理配置
 * @ctx: WG-CDNP 扩展上下文指针（NULL 时直接返回）
 */
void wg_cdnp_init(wg_cdnp_ctx_t *ctx)
{
	if (ctx == NULL)
		return;
	memset(ctx, 0, sizeof(*ctx));
	ctx->fast_loop_hz = 20000UL;
	ctx->medium_loop_hz = 1000UL;
	ctx->elec_sensor_type = 0U;
	ctx->axis_count = (uint8_t)FOC_MOTOR_NUM;
	ctx->hw_rev = 0x0431U;
	ctx->curr_bw_hz = 600.0f;
	ctx->notch_f0[0] = 120.0f;
	ctx->notch_q[0] = 4.8f;
	ctx->notch_f0[1] = 240.0f;
	ctx->notch_q[1] = 5.0f;
	ctx->dt_ns = 500.0f;
	ctx->inertia_j = 1.6e-4f;
	ctx->damping_b = 2.5e-4f;
	/* 默认 4 通道动态波形信号：[Id, Iq, elec_angle, mech_speed] */
	ctx->scope_ch_sel =
	    ((uint32_t)WG_SCOPE_SIG_ID_MEAS) | ((uint32_t)WG_SCOPE_SIG_IQ_MEAS << 8U) |
	    ((uint32_t)WG_SCOPE_SIG_ELEC_ANGLE << 16U) | ((uint32_t)WG_SCOPE_SIG_MECH_SPEED << 24U);
	ctx->scope_decimation = 20U;
}

/**
 * wg_cdnp_record_isr_us() - 更新快环 ISR 执行耗时的一阶平滑均值与历史峰值
 * @ctx: WG-CDNP 扩展上下文指针
 * @elapsed_us: 本拍快环中断执行耗时（单位：us）
 */
void wg_cdnp_record_isr_us(wg_cdnp_ctx_t *ctx, uint16_t elapsed_us)
{
	uint32_t avg;

	if (ctx == NULL)
		return;
	if (ctx->isr_avg_us == 0U) {
		ctx->isr_avg_us = elapsed_us;
	} else {
		avg = ((uint32_t)ctx->isr_avg_us * 7U + (uint32_t)elapsed_us) >> 3U;
		ctx->isr_avg_us = (uint16_t)avg;
	}
	if (elapsed_us > ctx->isr_max_us)
		ctx->isr_max_us = elapsed_us;
}

/* ==================== 扩展零 RAM 稀疏 SI 寄存器 (0x0500..0x073F) ==================== */

/**
 * wg_reg_size_at() - 查询指定扩展寄存器起始偏移对应的字节宽度
 * @offset: 寄存器字节偏移（范围 0x0500..0x073F）
 *
 * Return: 合法寄存器返回其字节宽度（1/2/4），未定义地址返回 0
 */
static size_t wg_reg_size_at(uint16_t offset)
{
	switch (offset) {
	case WG_REG_POLE_PAIRS:
	case WG_REG_USE_VOLTAGE_MODEL:
	case WG_REG_ELEC_SENSOR_TYPE:
	case WG_REG_SVPWM_MODE:
	case WG_REG_NOTCH0_EN:
	case WG_REG_NOTCH1_EN:
	case WG_REG_HPR_EN:
	case WG_REG_HPR_ORDER:
	case WG_REG_DT_EN:
	case WG_REG_DT_USE_REF_CUR:
	case WG_REG_FRIC_EN:
	case WG_REG_ANTICOG_EN:
	case WG_REG_ENC_INL_EN:
		return 1U;
	case WG_REG_SCOPE_DECIMATION:
		return 2U;
	case WG_REG_RS_NOMINAL:
	case WG_REG_RS_TEMP_REF:
	case WG_REG_RS_EFFECTIVE:
	case WG_REG_LD_H:
	case WG_REG_LQ_H:
	case WG_REG_FLUX_WB:
	case WG_REG_I_MAX_A:
	case WG_REG_V_MAX_V:
	case WG_REG_SPEED_MAX_RAD_S:
	case WG_REG_INERTIA_J:
	case WG_REG_DAMPING_B:
	case WG_REG_CURR_BW_HZ:
	case WG_REG_LQR_POS_K_POS:
	case WG_REG_LQR_POS_K_VEL:
	case WG_REG_LQR_POS_K_INT:
	case WG_REG_LQR_POS_K_ACC_FF:
	case WG_REG_LQR_POS_INT_ZONE:
	case WG_REG_LQR_SPD_K_VEL:
	case WG_REG_LQR_SPD_K_INT:
	case WG_REG_ADRC_WC_HZ:
	case WG_REG_ADRC_WO_HZ:
	case WG_REG_ADRC_B0_MS:
	case WG_REG_NOTCH0_F0_HZ:
	case WG_REG_NOTCH0_Q:
	case WG_REG_NOTCH1_F0_HZ:
	case WG_REG_NOTCH1_Q:
	case WG_REG_HPR_KR:
	case WG_REG_HPR_WC_RAD_S:
	case WG_REG_HPR_OUT_LIMIT_V:
	case WG_REG_DT_NS:
	case WG_REG_DT_CUR_TH_A:
	case WG_REG_FRIC_I_STATIC:
	case WG_REG_FRIC_I_COULOMB:
	case WG_REG_FRIC_K_VISCOUS:
	case WG_REG_FRIC_SPEED_TH:
	case WG_REG_ANTICOG_MAX_IQ_A:
	case WG_REG_ENC_INL_MAX_ERR:
	case WG_REG_TRAJ_MAX_VEL:
	case WG_REG_TRAJ_MAX_ACCEL:
	case WG_REG_TRAJ_MAX_DECEL:
	case WG_REG_TRAJ_MAX_JERK:
	case WG_REG_SCOPE_CH_SEL:
	case WG_REG_TEL_ID_A:
	case WG_REG_TEL_IQ_A:
	case WG_REG_TEL_ID_REF_A:
	case WG_REG_TEL_IQ_REF_A:
	case WG_REG_TEL_UD_V:
	case WG_REG_TEL_UQ_V:
	case WG_REG_TEL_ELEC_ANGLE:
	case WG_REG_TEL_MECH_ANGLE:
	case WG_REG_TEL_MECH_TURNS:
	case WG_REG_TEL_MECH_SPEED:
	case WG_REG_TEL_VBUS_V:
	case WG_REG_TEL_IBUS_A:
	case WG_REG_TEL_TEMP_MOS:
	case WG_REG_TEL_TEMP_MOTOR:
	case WG_REG_TEL_FAULT_FLAGS:
	case WG_REG_TEL_ISR_US_MAX:
		return 4U;
	default:
		return 0U;
	}
}

/**
 * wg_read_one_default() - 填充单个扩展 SI 寄存器的出厂默认值（零 RAM 镜像表）
 * @offset: 寄存器字节偏移
 * @out: 输出缓冲区（大小等于 wg_reg_size_at(offset)）
 */
static void wg_read_one_default(uint16_t offset, uint8_t *out)
{
	switch (offset) {
	case WG_REG_POLE_PAIRS:
		out[0] = 7U;
		break;
	case WG_REG_DT_USE_REF_CUR:
		out[0] = 1U;
		break;
	case WG_REG_HPR_ORDER:
		out[0] = 6U;
		break;
	case WG_REG_SCOPE_DECIMATION:
		kpcd_wr_u16(out, 20U);
		break;
	case WG_REG_RS_NOMINAL:
	case WG_REG_RS_EFFECTIVE:
		kpcd_wr_f32(out, 0.24f);
		break;
	case WG_REG_RS_TEMP_REF:
	case WG_REG_TEL_TEMP_MOS:
	case WG_REG_TEL_TEMP_MOTOR:
		kpcd_wr_f32(out, 25.0f);
		break;
	case WG_REG_LD_H:
	case WG_REG_LQ_H:
		kpcd_wr_f32(out, 0.00022f);
		break;
	case WG_REG_FLUX_WB:
		kpcd_wr_f32(out, 0.012f);
		break;
	case WG_REG_I_MAX_A:
		kpcd_wr_f32(out, 10.0f);
		break;
	case WG_REG_SPEED_MAX_RAD_S:
		kpcd_wr_f32(out, 200.0f);
		break;
	case WG_REG_INERTIA_J:
		kpcd_wr_f32(out, 0.00016f);
		break;
	case WG_REG_DAMPING_B:
		kpcd_wr_f32(out, 0.00025f);
		break;
	case WG_REG_CURR_BW_HZ:
		kpcd_wr_f32(out, 600.0f);
		break;
	case WG_REG_LQR_POS_K_POS:
		kpcd_wr_f32(out, 6.5f);
		break;
	case WG_REG_LQR_POS_K_VEL:
		kpcd_wr_f32(out, 0.68f);
		break;
	case WG_REG_LQR_POS_K_INT:
		kpcd_wr_f32(out, 4.2f);
		break;
	case WG_REG_LQR_POS_K_ACC_FF:
		kpcd_wr_f32(out, 0.0012f);
		break;
	case WG_REG_LQR_POS_INT_ZONE:
		kpcd_wr_f32(out, 0.3f);
		break;
	case WG_REG_LQR_SPD_K_VEL:
		kpcd_wr_f32(out, 1.1f);
		break;
	case WG_REG_LQR_SPD_K_INT:
		kpcd_wr_f32(out, 5.0f);
		break;
	case WG_REG_ADRC_WC_HZ:
		kpcd_wr_f32(out, 20.0f);
		break;
	case WG_REG_ADRC_WO_HZ:
		kpcd_wr_f32(out, 80.0f);
		break;
	case WG_REG_ADRC_B0_MS:
		kpcd_wr_f32(out, 0.7875f);
		break;
	case WG_REG_NOTCH0_F0_HZ:
		kpcd_wr_f32(out, 120.0f);
		break;
	case WG_REG_NOTCH0_Q:
		kpcd_wr_f32(out, 4.8f);
		break;
	case WG_REG_NOTCH1_F0_HZ:
		kpcd_wr_f32(out, 240.0f);
		break;
	case WG_REG_NOTCH1_Q:
		kpcd_wr_f32(out, 5.0f);
		break;
	case WG_REG_HPR_KR:
		kpcd_wr_f32(out, 0.4f);
		break;
	case WG_REG_HPR_WC_RAD_S:
		kpcd_wr_f32(out, 30.0f);
		break;
	case WG_REG_HPR_OUT_LIMIT_V:
		kpcd_wr_f32(out, 2.0f);
		break;
	case WG_REG_DT_NS:
		kpcd_wr_f32(out, 500.0f);
		break;
	case WG_REG_DT_CUR_TH_A:
		kpcd_wr_f32(out, 0.15f);
		break;
	case WG_REG_FRIC_SPEED_TH:
		kpcd_wr_f32(out, 0.5f);
		break;
	case WG_REG_ANTICOG_MAX_IQ_A:
		kpcd_wr_f32(out, 0.22f);
		break;
	case WG_REG_ENC_INL_MAX_ERR:
		kpcd_wr_f32(out, 0.02f);
		break;
	case WG_REG_TRAJ_MAX_VEL:
		kpcd_wr_f32(out, 31.416f);
		break;
	case WG_REG_TRAJ_MAX_ACCEL:
	case WG_REG_TRAJ_MAX_DECEL:
		kpcd_wr_f32(out, 125.66f);
		break;
	case WG_REG_SCOPE_CH_SEL:
		kpcd_wr_u32(out, 0x03020100UL);
		break;
	case WG_REG_TEL_VBUS_V:
		kpcd_wr_f32(out, 24.0f);
		break;
	default:
		memset(out, 0, wg_reg_size_at(offset));
		break;
	}
}

/**
 * wg_read_one_live() - 从控制器与扩展上下文实时读取单个 SI 寄存器值
 * @rm: KPCD 寄存器映射表（提供 motor/encoder 句柄）
 * @ctx: WG-CDNP 扩展上下文指针
 * @tel: 已在临界区原子拷贝的实时遥测快照指针
 * @offset: 寄存器字节偏移
 * @out: 输出字节缓冲区指针
 */
static void wg_read_one_live(const kpcd_regmap_t *rm, const wg_cdnp_ctx_t *ctx,
			     const foc_telemetry_t *tel, uint16_t offset, uint8_t *out)
{
	const foc_motor_t *m = (rm != NULL) ? rm->motor : NULL;
	size_t sz = wg_reg_size_at(offset);

	if (m == NULL) {
		memset(out, 0, sz);
		return;
	}

	switch (offset) {
	/* ---- 电机物理模型 & 温补 ---- */
	case WG_REG_POLE_PAIRS:
		out[0] = m->param.pole_pairs;
		break;
	case WG_REG_USE_VOLTAGE_MODEL:
		out[0] = m->use_voltage_model ? 1U : 0U;
		break;
	case WG_REG_ELEC_SENSOR_TYPE:
		out[0] = ctx->elec_sensor_type;
		break;
	case WG_REG_SVPWM_MODE:
		out[0] = (uint8_t)m->svpwm_cfg.mode;
		break;
	case WG_REG_RS_NOMINAL:
#if FOC_ENABLE_RS_TEMP_COMP
		kpcd_wr_f32(out,
			    FOC_TO_FLOAT((m->rs_nominal > FOC_ZERO) ? m->rs_nominal : m->param.rs));
#else
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.rs));
#endif
		break;
	case WG_REG_RS_TEMP_REF:
#if FOC_ENABLE_RS_TEMP_COMP
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->rs_temp_ref));
#else
		kpcd_wr_f32(out, 25.0f);
#endif
		break;
	case WG_REG_RS_EFFECTIVE:
		kpcd_wr_f32(out, FOC_TO_FLOAT(foc_controller_get_rs_effective(m)));
		break;
	case WG_REG_LD_H:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.ld));
		break;
	case WG_REG_LQ_H:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.lq));
		break;
	case WG_REG_FLUX_WB:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.flux_linkage));
		break;
	case WG_REG_I_MAX_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.i_max));
		break;
	case WG_REG_V_MAX_V:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.v_max));
		break;
	case WG_REG_SPEED_MAX_RAD_S:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->param.speed_max));
		break;
	case WG_REG_INERTIA_J:
	case WG_REG_DAMPING_B: {
		float j_val = ctx->inertia_j;
		float b_val = ctx->damping_b;

		if (ctx->hooks.read_inertia != NULL)
			ctx->hooks.read_inertia(ctx->hooks.ctx, &j_val, &b_val);
		kpcd_wr_f32(out, (offset == WG_REG_INERTIA_J) ? j_val : b_val);
		break;
	}

	/* ---- 多路径专属增益 ---- */
	case WG_REG_CURR_BW_HZ:
		kpcd_wr_f32(out, ctx->curr_bw_hz);
		break;
	case WG_REG_LQR_POS_K_POS:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.pos_lqr.k_pos));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_LQR_POS_K_VEL:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.pos_lqr.k_vel));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_LQR_POS_K_INT:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.pos_lqr.k_int));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_LQR_POS_K_ACC_FF:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.pos_lqr.k_acc_ff));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_LQR_POS_INT_ZONE:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.pos_lqr.int_zone));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_LQR_SPD_K_VEL:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.speed_lqr.k_vel));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_LQR_SPD_K_INT:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.speed_lqr.k_int));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_ADRC_WC_HZ:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.speed_adrc.wc_hz));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_ADRC_WO_HZ:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.speed_adrc.wo_hz));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_ADRC_B0_MS:
#if FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->ctrl.speed_adrc.b0_ms));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;

	/* ---- 2 级机械谐振陷波 & 谐波准谐振 ---- */
	case WG_REG_NOTCH0_EN:
#if FOC_ENABLE_NOTCH
		out[0] = m->iq_notch[0].enabled ? 1U : 0U;
#else
		out[0] = 0U;
#endif
		break;
	case WG_REG_NOTCH0_F0_HZ:
		kpcd_wr_f32(out, ctx->notch_f0[0]);
		break;
	case WG_REG_NOTCH0_Q:
		kpcd_wr_f32(out, ctx->notch_q[0]);
		break;
	case WG_REG_NOTCH1_EN:
#if FOC_ENABLE_NOTCH
		out[0] = m->iq_notch[1].enabled ? 1U : 0U;
#else
		out[0] = 0U;
#endif
		break;
	case WG_REG_NOTCH1_F0_HZ:
		kpcd_wr_f32(out, ctx->notch_f0[1]);
		break;
	case WG_REG_NOTCH1_Q:
		kpcd_wr_f32(out, ctx->notch_q[1]);
		break;
	case WG_REG_HPR_EN:
#if FOC_ENABLE_HARMONIC_PR
		out[0] = m->hpr_q.enabled ? 1U : 0U;
#else
		out[0] = 0U;
#endif
		break;
	case WG_REG_HPR_ORDER:
#if FOC_ENABLE_HARMONIC_PR
		out[0] = m->hpr_q.harmonic_order;
#else
		out[0] = 6U;
#endif
		break;
	case WG_REG_HPR_KR:
#if FOC_ENABLE_HARMONIC_PR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->hpr_q.kr));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_HPR_WC_RAD_S:
#if FOC_ENABLE_HARMONIC_PR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->hpr_q.wc_rad_s));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;
	case WG_REG_HPR_OUT_LIMIT_V:
#if FOC_ENABLE_HARMONIC_PR
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->hpr_q.out_limit));
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;

	/* ---- 非线性补偿（死区 / 摩擦 / 齿槽 / INL） ---- */
	case WG_REG_DT_EN:
		out[0] = m->comp.deadtime.enabled ? 1U : 0U;
		break;
	case WG_REG_DT_USE_REF_CUR:
		out[0] = m->comp.deadtime.use_ref_current ? 1U : 0U;
		break;
	case WG_REG_DT_NS:
		kpcd_wr_f32(out, ctx->dt_ns);
		break;
	case WG_REG_DT_CUR_TH_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->comp.deadtime.current_th));
		break;
	case WG_REG_FRIC_EN:
		out[0] = m->comp.friction.enabled ? 1U : 0U;
		break;
	case WG_REG_FRIC_I_STATIC:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->comp.friction.i_static));
		break;
	case WG_REG_FRIC_I_COULOMB:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->comp.friction.i_coulomb));
		break;
	case WG_REG_FRIC_K_VISCOUS:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->comp.friction.k_viscous));
		break;
	case WG_REG_FRIC_SPEED_TH:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->comp.friction.speed_th));
		break;
	case WG_REG_ANTICOG_EN:
		out[0] = m->comp.anticog.enabled ? 1U : 0U;
		break;
	case WG_REG_ANTICOG_MAX_IQ_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(m->comp.anticog.max_iq));
		break;
	case WG_REG_ENC_INL_EN:
#if FOC_ENABLE_ENC_INL
		out[0] = (rm->encoder != NULL && rm->encoder->inl_enabled) ? 1U : 0U;
#else
		out[0] = 0U;
#endif
		break;
	case WG_REG_ENC_INL_MAX_ERR:
#if FOC_ENABLE_ENC_INL
		kpcd_wr_f32(out,
			    (rm->encoder != NULL) ? FOC_TO_FLOAT(rm->encoder->inl_max_err) : 0.0f);
#else
		kpcd_wr_f32(out, 0.0f);
#endif
		break;

	/* ---- S/T 轨迹规划 & 动态波形流配置 ---- */
	case WG_REG_TRAJ_MAX_VEL: {
		const foc_traj_t *tr = foc_ctrl_path_get_traj_const(&m->ctrl);

		kpcd_wr_f32(out, (tr != NULL) ? FOC_TO_FLOAT(tr->max_vel) : 0.0f);
		break;
	}
	case WG_REG_TRAJ_MAX_ACCEL: {
		const foc_traj_t *tr = foc_ctrl_path_get_traj_const(&m->ctrl);

		kpcd_wr_f32(out, (tr != NULL) ? FOC_TO_FLOAT(tr->max_accel) : 0.0f);
		break;
	}
	case WG_REG_TRAJ_MAX_DECEL: {
		const foc_traj_t *tr = foc_ctrl_path_get_traj_const(&m->ctrl);

		kpcd_wr_f32(out, (tr != NULL) ? FOC_TO_FLOAT(tr->max_decel) : 0.0f);
		break;
	}
	case WG_REG_TRAJ_MAX_JERK: {
		const foc_traj_t *tr = foc_ctrl_path_get_traj_const(&m->ctrl);

		kpcd_wr_f32(out, (tr != NULL) ? (FOC_TO_FLOAT(tr->max_jerk_ms) * 1000.0f) : 0.0f);
		break;
	}
	case WG_REG_SCOPE_CH_SEL:
		kpcd_wr_u32(out, ctx->scope_ch_sel);
		break;
	case WG_REG_SCOPE_DECIMATION:
		kpcd_wr_u16(out, ctx->scope_decimation);
		break;

	/* ---- 连续 64B 全 SI 高速遥测只读区 ---- */
	case WG_REG_TEL_ID_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->i_dq.d));
		break;
	case WG_REG_TEL_IQ_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->i_dq.q));
		break;
	case WG_REG_TEL_ID_REF_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->i_dq_ref.d));
		break;
	case WG_REG_TEL_IQ_REF_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->i_dq_ref.q));
		break;
	case WG_REG_TEL_UD_V:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->u_dq.d));
		break;
	case WG_REG_TEL_UQ_V:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->u_dq.q));
		break;
	case WG_REG_TEL_ELEC_ANGLE:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->elec_angle));
		break;
	case WG_REG_TEL_MECH_ANGLE:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->mech_angle));
		break;
	case WG_REG_TEL_MECH_TURNS:
		kpcd_wr_i32(out, tel->mech_turns);
		break;
	case WG_REG_TEL_MECH_SPEED:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->mech_speed));
		break;
	case WG_REG_TEL_VBUS_V:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->v_bus));
		break;
	case WG_REG_TEL_IBUS_A:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->i_bus_est));
		break;
	case WG_REG_TEL_TEMP_MOS:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->temp_mos));
		break;
	case WG_REG_TEL_TEMP_MOTOR:
		kpcd_wr_f32(out, FOC_TO_FLOAT(tel->temp_motor));
		break;
	case WG_REG_TEL_FAULT_FLAGS:
		kpcd_wr_u32(out, m->fault.latched_flags);
		break;
	case WG_REG_TEL_ISR_US_MAX:
		kpcd_wr_u32(out, (uint32_t)ctx->isr_max_us);
		break;
	default:
		memset(out, 0, sz);
		break;
	}
}

/**
 * wg_cdnp_reg_read() - 读取扩展 SI 寄存器区（支持单寄存器与跨地址区间批量连续读）
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @offset: 起始偏移（须在 [0x0500, 0x0740) 内）
 * @is_default: true 表示读取出厂默认值，false 表示读取控制器当前生效值
 * @out: 输出字节缓冲区指针
 * @len: 请求读取字节数
 *
 * Return: 0 表示成功，1 表示越界或无效地址
 */
uint8_t wg_cdnp_reg_read(const kpcd_regmap_t *rm, const wg_cdnp_ctx_t *ctx, uint16_t offset,
			 bool is_default, uint8_t *out, size_t len)
{
	foc_telemetry_t tel;
	size_t pos = 0U;

	if (rm == NULL || ctx == NULL || out == NULL || len == 0U)
		return 1U;
	if (offset < WG_CDNP_EXT_REG_BASE || (uint32_t)offset + (uint32_t)len > WG_CDNP_EXT_REG_END)
		return 1U;

	memset(&tel, 0, sizeof(tel));
	if (!is_default && rm->motor != NULL)
		foc_controller_get_telemetry(rm->motor, &tel);

	while (pos < len) {
		uint16_t cur = (uint16_t)(offset + pos);
		size_t rsz = wg_reg_size_at(cur);

		if (rsz == 0U) {
			/* 对齐空洞按 0 填充，便于主机一次连续批量读取整个区块 */
			out[pos++] = 0U;
			continue;
		}
		if (pos + rsz > len)
			return 1U;
		if (is_default)
			wg_read_one_default(cur, &out[pos]);
		else
			wg_read_one_live(rm, ctx, &tel, cur, &out[pos]);
		pos += rsz;
	}
	return 0U;
}

/**
 * wg_write_one_reg() - 将单个扩展 SI 寄存器写入值在临界区保护下生效到控制器
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @offset: 寄存器字节偏移
 * @data: 寄存器原始小端字节流指针
 *
 * Return: 0 表示成功，1 表示只读寄存器、越界或非法参数
 */
static uint8_t wg_write_one_reg(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, uint16_t offset,
				const uint8_t *data)
{
	foc_motor_t *m = rm->motor;
	uint32_t lock_key;

	if (m == NULL)
		return 1U;

	/* 只读遥测与只读只读状态寄存器拒绝写入 */
	if (offset >= WG_REG_TEL_ID_A || offset == WG_REG_ELEC_SENSOR_TYPE ||
	    offset == WG_REG_RS_EFFECTIVE)
		return 1U;

	switch (offset) {
	/* ---- 电机物理模型 & 温补 ---- */
	case WG_REG_POLE_PAIRS:
		if (data[0] == 0U)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.pole_pairs = data[0];
		foc_controller_unlock(m, lock_key);
		return 0U;

	case WG_REG_USE_VOLTAGE_MODEL:
		foc_controller_set_voltage_model(m, data[0] != 0U);
		return 0U;

	case WG_REG_SVPWM_MODE:
		lock_key = foc_controller_lock(m);
		m->svpwm_cfg.mode = (data[0] != 0U) ? FOC_SVPWM_5SEG : FOC_SVPWM_7SEG;
		foc_controller_unlock(m, lock_key);
		return 0U;

	case WG_REG_RS_NOMINAL: {
		float rs = kpcd_rd_f32(data);
		float tref = 25.0f;

		if (rs <= 0.0f)
			return 1U;
#if FOC_ENABLE_RS_TEMP_COMP
		tref = FOC_TO_FLOAT(m->rs_temp_ref);
#endif
		foc_controller_set_rs_nominal(m, FOC_FROM_FLOAT(rs), FOC_FROM_FLOAT(tref));
		return 0U;
	}

	case WG_REG_RS_TEMP_REF: {
		float tref = kpcd_rd_f32(data);
		foc_real_t rs0 = m->param.rs;

#if FOC_ENABLE_RS_TEMP_COMP
		if (m->rs_nominal > FOC_ZERO)
			rs0 = m->rs_nominal;
#endif
		foc_controller_set_rs_nominal(m, rs0, FOC_FROM_FLOAT(tref));
		return 0U;
	}

	case WG_REG_LD_H: {
		float v = kpcd_rd_f32(data);

		if (v <= 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.ld = FOC_FROM_FLOAT(v);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_LQ_H: {
		float v = kpcd_rd_f32(data);

		if (v <= 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.lq = FOC_FROM_FLOAT(v);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_FLUX_WB: {
		float v = kpcd_rd_f32(data);

		if (v <= 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.flux_linkage = FOC_FROM_FLOAT(v);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_I_MAX_A: {
		float v = kpcd_rd_f32(data);

		if (v <= 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.i_max = FOC_FROM_FLOAT(v);
		foc_ctrl_path_set_current_limits(&m->ctrl, -m->param.i_max, m->param.i_max);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_V_MAX_V: {
		float v = kpcd_rd_f32(data);

		if (v < 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.v_max = FOC_FROM_FLOAT(v);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_SPEED_MAX_RAD_S: {
		float v = kpcd_rd_f32(data);

		if (v <= 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->param.speed_max = FOC_FROM_FLOAT(v);
		foc_ctrl_path_set_pos_speed_limits(&m->ctrl, -m->param.speed_max,
						   m->param.speed_max);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_INERTIA_J:
		ctx->inertia_j = kpcd_rd_f32(data);
		if (ctx->hooks.write_inertia != NULL)
			ctx->hooks.write_inertia(ctx->hooks.ctx, ctx->inertia_j, ctx->damping_b);
		return 0U;

	case WG_REG_DAMPING_B:
		ctx->damping_b = kpcd_rd_f32(data);
		if (ctx->hooks.write_inertia != NULL)
			ctx->hooks.write_inertia(ctx->hooks.ctx, ctx->inertia_j, ctx->damping_b);
		return 0U;

	/* ---- 多路径专属增益 ---- */
	case WG_REG_CURR_BW_HZ: {
		float bw = kpcd_rd_f32(data);

		if (bw <= 1.0f)
			return 1U;
		ctx->curr_bw_hz = bw;
		lock_key = foc_controller_lock(m);
		foc_ctrl_path_auto_tune_current(&m->ctrl, &m->param, FOC_FROM_FLOAT(bw));
		foc_controller_unlock(m, lock_key);
		kpcd_regmap_sync_config_from_motor(rm);
		return 0U;
	}

	case WG_REG_LQR_POS_K_POS:
	case WG_REG_LQR_POS_K_VEL:
	case WG_REG_LQR_POS_K_INT:
	case WG_REG_LQR_POS_K_ACC_FF:
	case WG_REG_LQR_POS_INT_ZONE:
	case WG_REG_LQR_SPD_K_VEL:
	case WG_REG_LQR_SPD_K_INT: {
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		foc_real_t v = FOC_FROM_FLOAT(kpcd_rd_f32(data));

		lock_key = foc_controller_lock(m);
		if (offset == WG_REG_LQR_POS_K_POS)
			m->ctrl.pos_lqr.k_pos = v;
		else if (offset == WG_REG_LQR_POS_K_VEL)
			m->ctrl.pos_lqr.k_vel = v;
		else if (offset == WG_REG_LQR_POS_K_INT)
			m->ctrl.pos_lqr.k_int = v;
		else if (offset == WG_REG_LQR_POS_K_ACC_FF)
			m->ctrl.pos_lqr.k_acc_ff = v;
		else if (offset == WG_REG_LQR_POS_INT_ZONE)
			m->ctrl.pos_lqr.int_zone = v;
		else if (offset == WG_REG_LQR_SPD_K_VEL)
			m->ctrl.speed_lqr.k_vel = v;
		else
			m->ctrl.speed_lqr.k_int = v;
		foc_controller_unlock(m, lock_key);
		return 0U;
#else
		(void)data;
		return 1U;
#endif
	}

	case WG_REG_ADRC_WC_HZ:
	case WG_REG_ADRC_WO_HZ:
	case WG_REG_ADRC_B0_MS: {
#if FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
		foc_real_t wc = m->ctrl.speed_adrc.wc_hz;
		foc_real_t wo = m->ctrl.speed_adrc.wo_hz;
		foc_real_t b0 = m->ctrl.speed_adrc.b0_ms;
		foc_real_t v = FOC_FROM_FLOAT(kpcd_rd_f32(data));

		if (offset == WG_REG_ADRC_WC_HZ)
			wc = v;
		else if (offset == WG_REG_ADRC_WO_HZ)
			wo = v;
		else
			b0 = v;
		lock_key = foc_controller_lock(m);
		foc_path_adrc_set_speed_params(&m->ctrl, wc, wo, b0);
		foc_controller_unlock(m, lock_key);
		return 0U;
#else
		(void)data;
		return 1U;
#endif
	}

	/* ---- 2 级机械谐振陷波器 ---- */
	case WG_REG_NOTCH0_EN:
	case WG_REG_NOTCH0_F0_HZ:
	case WG_REG_NOTCH0_Q:
	case WG_REG_NOTCH1_EN:
	case WG_REG_NOTCH1_F0_HZ:
	case WG_REG_NOTCH1_Q: {
#if FOC_ENABLE_NOTCH
		uint8_t st = (offset >= WG_REG_NOTCH1_EN) ? 1U : 0U;
		bool en = m->iq_notch[st].enabled;

		if (offset == WG_REG_NOTCH0_EN || offset == WG_REG_NOTCH1_EN)
			en = (data[0] != 0U);
		else if (offset == WG_REG_NOTCH0_F0_HZ || offset == WG_REG_NOTCH1_F0_HZ)
			ctx->notch_f0[st] = kpcd_rd_f32(data);
		else
			ctx->notch_q[st] = kpcd_rd_f32(data);

		if (foc_controller_set_notch(m, st, en, ctx->notch_f0[st], ctx->notch_q[st],
					     (float)ctx->medium_loop_hz) != FOC_OK)
			return 1U;
		return 0U;
#else
		(void)data;
		return 1U;
#endif
	}

	/* ---- d/q 轴自适应谐波准谐振 (Quasi-PR) ---- */
	case WG_REG_HPR_EN:
	case WG_REG_HPR_ORDER:
	case WG_REG_HPR_KR:
	case WG_REG_HPR_WC_RAD_S:
	case WG_REG_HPR_OUT_LIMIT_V: {
#if FOC_ENABLE_HARMONIC_PR
		bool en = m->hpr_q.enabled;
		uint8_t order = m->hpr_q.harmonic_order;
		foc_real_t kr = m->hpr_q.kr;
		foc_real_t wc = m->hpr_q.wc_rad_s;
		foc_real_t lim = m->hpr_q.out_limit;

		if (offset == WG_REG_HPR_EN)
			en = (data[0] != 0U);
		else if (offset == WG_REG_HPR_ORDER)
			order = (data[0] > 0U) ? data[0] : 6U;
		else if (offset == WG_REG_HPR_KR)
			kr = FOC_FROM_FLOAT(kpcd_rd_f32(data));
		else if (offset == WG_REG_HPR_WC_RAD_S)
			wc = FOC_FROM_FLOAT(kpcd_rd_f32(data));
		else
			lim = FOC_FROM_FLOAT(kpcd_rd_f32(data));

		foc_controller_set_harmonic_pr(m, en, order, kr, wc, lim);
		return 0U;
#else
		(void)data;
		return 1U;
#endif
	}

	/* ---- 死区 / 摩擦 / 齿槽 / INL 非线性补偿 ---- */
	case WG_REG_DT_EN:
	case WG_REG_DT_NS:
	case WG_REG_DT_CUR_TH_A: {
		bool en = m->comp.deadtime.enabled;
		foc_real_t ith = m->comp.deadtime.current_th;

		if (offset == WG_REG_DT_EN)
			en = (data[0] != 0U);
		else if (offset == WG_REG_DT_NS)
			ctx->dt_ns = kpcd_rd_f32(data);
		else
			ith = FOC_FROM_FLOAT(kpcd_rd_f32(data));

		lock_key = foc_controller_lock(m);
		foc_comp_set_deadtime(&m->comp, &m->svpwm_cfg, en, ctx->dt_ns,
				      (float)ctx->fast_loop_hz, ith);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_DT_USE_REF_CUR:
		lock_key = foc_controller_lock(m);
		foc_comp_set_deadtime_ref_mode(&m->comp, data[0] != 0U);
		foc_controller_unlock(m, lock_key);
		return 0U;

	case WG_REG_FRIC_EN:
	case WG_REG_FRIC_I_STATIC:
	case WG_REG_FRIC_I_COULOMB:
	case WG_REG_FRIC_K_VISCOUS:
	case WG_REG_FRIC_SPEED_TH: {
		bool en = m->comp.friction.enabled;
		foc_real_t ist = m->comp.friction.i_static;
		foc_real_t ico = m->comp.friction.i_coulomb;
		foc_real_t kv = m->comp.friction.k_viscous;
		foc_real_t sth = m->comp.friction.speed_th;

		if (offset == WG_REG_FRIC_EN)
			en = (data[0] != 0U);
		else if (offset == WG_REG_FRIC_I_STATIC)
			ist = FOC_FROM_FLOAT(kpcd_rd_f32(data));
		else if (offset == WG_REG_FRIC_I_COULOMB)
			ico = FOC_FROM_FLOAT(kpcd_rd_f32(data));
		else if (offset == WG_REG_FRIC_K_VISCOUS)
			kv = FOC_FROM_FLOAT(kpcd_rd_f32(data));
		else
			sth = FOC_FROM_FLOAT(kpcd_rd_f32(data));

		lock_key = foc_controller_lock(m);
		foc_comp_set_friction(&m->comp, en, ist, ico, kv, sth);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_ANTICOG_EN:
		lock_key = foc_controller_lock(m);
		m->comp.anticog.enabled = (data[0] != 0U);
		foc_controller_unlock(m, lock_key);
		rm->mem[KPCD_REG_ANTICOG_EN] = data[0] ? 1U : 0U;
		return 0U;

	case WG_REG_ANTICOG_MAX_IQ_A: {
		float v = kpcd_rd_f32(data);

		if (v < 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		m->comp.anticog.max_iq = FOC_FROM_FLOAT(v);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_ENC_INL_EN:
	case WG_REG_ENC_INL_MAX_ERR: {
#if FOC_ENABLE_ENC_INL
		if (rm->encoder == NULL)
			return 1U;
		lock_key = foc_controller_lock(m);
		if (offset == WG_REG_ENC_INL_EN)
			rm->encoder->inl_enabled = (data[0] != 0U);
		else
			rm->encoder->inl_max_err = FOC_FROM_FLOAT(kpcd_rd_f32(data));
		foc_controller_unlock(m, lock_key);
		return 0U;
#else
		(void)data;
		return 1U;
#endif
	}

	/* ---- S 型 / T 型轨迹规划 & 动态波形配置 ---- */
	case WG_REG_TRAJ_MAX_VEL:
	case WG_REG_TRAJ_MAX_ACCEL:
	case WG_REG_TRAJ_MAX_DECEL:
	case WG_REG_TRAJ_MAX_JERK: {
		foc_traj_t *tr = foc_ctrl_path_get_traj(&m->ctrl);
		float v = kpcd_rd_f32(data);

		if (tr == NULL || v < 0.0f)
			return 1U;
		lock_key = foc_controller_lock(m);
		if (offset == WG_REG_TRAJ_MAX_VEL && v > 0.0f)
			tr->max_vel = FOC_FROM_FLOAT(v);
		else if (offset == WG_REG_TRAJ_MAX_ACCEL && v > 0.0f)
			tr->max_accel = FOC_FROM_FLOAT(v);
		else if (offset == WG_REG_TRAJ_MAX_DECEL && v > 0.0f)
			tr->max_decel = FOC_FROM_FLOAT(v);
		else if (offset == WG_REG_TRAJ_MAX_JERK)
			foc_traj_set_jerk(tr, v);
		foc_controller_unlock(m, lock_key);
		return 0U;
	}

	case WG_REG_SCOPE_CH_SEL:
		ctx->scope_ch_sel = kpcd_rd_u32(data);
		if (ctx->hooks.on_scope_cfg != NULL)
			ctx->hooks.on_scope_cfg(ctx->hooks.ctx, ctx->scope_ch_sel,
						ctx->scope_decimation);
		return 0U;

	case WG_REG_SCOPE_DECIMATION: {
		uint16_t div = kpcd_rd_u16(data);

		ctx->scope_decimation = (div > 0U) ? div : 1U;
		if (ctx->hooks.on_scope_cfg != NULL)
			ctx->hooks.on_scope_cfg(ctx->hooks.ctx, ctx->scope_ch_sel,
						ctx->scope_decimation);
		return 0U;
	}

	default:
		return 1U;
	}
}

/**
 * wg_cdnp_reg_write() - 写入扩展 SI 寄存器区（支持单寄存器或连续同区块多寄存器写入）
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @offset: 起始偏移（须在 [0x0500, 0x0740) 内）
 * @data: 写入小端字节流指针
 * @len: 写入字节长度
 *
 * Return: 0 表示全部写入成功，1 表示越界、只读或参数非法
 */
uint8_t wg_cdnp_reg_write(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, uint16_t offset,
			  const uint8_t *data, size_t len)
{
	size_t pos = 0U;

	if (rm == NULL || ctx == NULL || data == NULL || len == 0U)
		return 1U;
	if (offset < WG_CDNP_EXT_REG_BASE || (uint32_t)offset + (uint32_t)len > WG_CDNP_EXT_REG_END)
		return 1U;

	while (pos < len) {
		uint16_t cur = (uint16_t)(offset + pos);
		size_t rsz = wg_reg_size_at(cur);

		if (rsz == 0U || pos + rsz > len)
			return 1U;
		if (wg_write_one_reg(rm, ctx, cur, &data[pos]) != 0U)
			return 1U;
		pos += rsz;
	}
	return 0U;
}

/* ==================== 端口 0x10 能力自发现与端口 0x13 完整诊断 ==================== */

/**
 * wg_cdnp_encode_capability() - 编码 32 字节结构化设备能力自发现快照（端口 0x10）
 * @ctx: WG-CDNP 扩展上下文指针
 * @out: 输出缓冲区指针
 * @max_len: 输出缓冲区容量（须 >= 32 字节）
 *
 * Return: 写入的字节数（32），缓冲区不足时返回 0
 */
size_t wg_cdnp_encode_capability(const wg_cdnp_ctx_t *ctx, uint8_t *out, size_t max_len)
{
	if (ctx == NULL || out == NULL || max_len < WG_CDNP_CAPABILITY_LEN)
		return 0U;

	memset(out, 0, WG_CDNP_CAPABILITY_LEN);
	kpcd_wr_u16(&out[0], WG_CDNP_PROTO_VER);
	out[2] = (uint8_t)FOC_CTRL_PATH;
	out[3] = ctx->elec_sensor_type;
	kpcd_wr_u32(&out[4], wg_cdnp_build_feature_bits());
	kpcd_wr_u32(&out[8], WG_CDNP_SCHEMA_HASH);
	kpcd_wr_u32(&out[12], ctx->fast_loop_hz);
	kpcd_wr_u32(&out[16], ctx->medium_loop_hz);
	out[20] = ctx->axis_count;
	out[21] = (uint8_t)FOC_BLACKBOX_DEPTH;
	kpcd_wr_u16(&out[22], (uint16_t)FOC_ANTICOG_LUT_SIZE);
	kpcd_wr_u16(&out[24], (uint16_t)FOC_ENC_INL_LUT_SIZE);
	kpcd_wr_u16(&out[26], ctx->hw_rev);
	kpcd_wr_u32(&out[28],
		    ((uint32_t)WG_CDNP_EXT_REG_BASE << 16U) | (uint32_t)WG_CDNP_EXT_REG_END);
	return WG_CDNP_CAPABILITY_LEN;
}

/**
 * wg_cdnp_encode_diag() - 编码 32 字节实时故障、DRV8323RS SPI 与 ISR 耗时诊断快照（端口 0x13）
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @out: 输出缓冲区指针
 * @max_len: 输出缓冲区容量（须 >= 32 字节）
 *
 * Return: 写入的字节数（32），参数无效时返回 0
 */
size_t wg_cdnp_encode_diag(const kpcd_regmap_t *rm, const wg_cdnp_ctx_t *ctx, uint8_t *out,
			   size_t max_len)
{
	foc_telemetry_t tel;
	uint16_t drv_r0 = 0U, drv_r1 = 0U;
	uint32_t active_f = 0UL, latched_f = 0UL, warns = 0UL;
	uint8_t fsm_st = 0U, ctrl_md = 0U, bb_st = 0U, bb_cnt = 0U;
	uint16_t derate_q15 = 32768U;
	int16_t t_mos_d10 = 250, t_mot_d10 = 250;

	if (rm == NULL || ctx == NULL || out == NULL || max_len < WG_CDNP_DIAG_LEN)
		return 0U;

	memset(&tel, 0, sizeof(tel));
	if (rm->motor != NULL) {
		const foc_motor_t *m = rm->motor;
		float derate;

		foc_controller_get_telemetry(m, &tel);
		active_f = m->fault.active_flags;
		latched_f = m->fault.latched_flags;
		warns = (uint32_t)rm->mem[KPCD_REG_WARN_FLAG];
		fsm_st = (uint8_t)m->fsm.state;
		ctrl_md = (uint8_t)m->mode;
		derate = FOC_TO_FLOAT(m->monitor.thermal_derate_scale);
		if (derate < 0.0f)
			derate = 0.0f;
		if (derate > 1.0f)
			derate = 1.0f;
		derate_q15 = (uint16_t)(derate * 32768.0f + 0.5f);
		t_mos_d10 = (int16_t)(FOC_TO_FLOAT(tel.temp_mos) * 10.0f);
		t_mot_d10 = (int16_t)(FOC_TO_FLOAT(tel.temp_motor) * 10.0f);
#if FOC_ENABLE_BLACKBOX
		bb_st = (uint8_t)m->blackbox.state;
		bb_cnt = (uint8_t)m->blackbox.valid_count;
#endif
	}
	if (ctx->hooks.read_drv_status != NULL)
		ctx->hooks.read_drv_status(ctx->hooks.ctx, &drv_r0, &drv_r1);

	memset(out, 0, WG_CDNP_DIAG_LEN);
	kpcd_wr_u32(&out[0], active_f);
	kpcd_wr_u32(&out[4], latched_f);
	kpcd_wr_u32(&out[8], warns);
	kpcd_wr_u16(&out[12], drv_r0);
	kpcd_wr_u16(&out[14], drv_r1);
	out[16] = fsm_st;
	out[17] = ctrl_md;
	out[18] = bb_st;
	out[19] = bb_cnt;
	kpcd_wr_u16(&out[20], derate_q15);
	kpcd_wr_u16(&out[22], ctx->isr_avg_us);
	kpcd_wr_u16(&out[24], ctx->isr_max_us);
	kpcd_wr_i16(&out[26], t_mos_d10);
	kpcd_wr_i16(&out[28], t_mot_d10);
	out[30] = ctx->sync_armed ? 1U : 0U;
	out[31] = 0U;
	return WG_CDNP_DIAG_LEN;
}

/* ==================== 端口 0x11 统一异步校准/系统任务 RPC ==================== */

/**
 * wg_cdnp_handle_rpc() - 处理端口 0x11 异步校准、辨识与系统任务控制请求
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @payload: 请求载荷指针（[cmd, ...]）
 * @payload_len: 请求载荷长度
 * @resp: 应答载荷缓冲区指针
 * @resp_cap: 应答缓冲区容量
 *
 * Return: 写入 resp 的应答字节数
 */
size_t wg_cdnp_handle_rpc(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, const uint8_t *payload,
			  size_t payload_len, uint8_t *resp, size_t resp_cap)
{
	uint8_t cmd;

	if (rm == NULL || ctx == NULL || payload == NULL || payload_len == 0U || resp == NULL ||
	    resp_cap < 21U)
		return 0U;

	cmd = payload[0];
	if (cmd == WG_RPC_CMD_START && payload_len >= 2U) {
		uint8_t task_id = payload[1];
		foc_err_t err = FOC_ERR_UNSUPPORTED;

		if (task_id == WG_RPC_TASK_REARM_BB) {
#if FOC_ENABLE_BLACKBOX
			if (rm->motor != NULL) {
				foc_controller_rearm_blackbox(rm->motor);
				err = FOC_OK;
			}
#endif
		} else if (ctx->hooks.rpc_start != NULL) {
			err = ctx->hooks.rpc_start(ctx->hooks.ctx, task_id,
						   (payload_len > 2U) ? &payload[2] : NULL,
						   (payload_len > 2U) ? (payload_len - 2U) : 0U);
		}
		resp[0] = (err == FOC_OK) ? 0U : 1U;
		resp[1] = task_id;
		return 2U;
	}

	if (cmd == WG_RPC_CMD_STATUS) {
		wg_cdnp_rpc_status_t st;

		memset(&st, 0, sizeof(st));
		if (ctx->hooks.rpc_query != NULL)
			ctx->hooks.rpc_query(ctx->hooks.ctx, &st);
		resp[0] = 0U;
		resp[1] = st.task_id;
		resp[2] = st.state;
		resp[3] = st.progress_pct;
		resp[4] = st.err_code;
		kpcd_wr_f32(&resp[5], st.result[0]);
		kpcd_wr_f32(&resp[9], st.result[1]);
		kpcd_wr_f32(&resp[13], st.result[2]);
		kpcd_wr_f32(&resp[17], st.result[3]);
		return 21U;
	}

	if (cmd == WG_RPC_CMD_ABORT) {
		if (ctx->hooks.rpc_abort != NULL)
			ctx->hooks.rpc_abort(ctx->hooks.ctx);
		else if (rm->motor != NULL)
			foc_disable(rm->motor);
		resp[0] = 0U;
		return 1U;
	}

	resp[0] = 1U;
	return 1U;
}

/* ==================== 端口 0x12 分片大块二进制对象 (BLOB) ==================== */

#if FOC_ENABLE_BLACKBOX
/**
 * wg_blob_pack_blackbox_frame() - 将第 idx 帧黑匣子快照编码为标准 32 字节小端浮点线缆格式
 * @m: 电机控制器实例指针
 * @idx: 时间正序帧号 [0..valid_count-1]
 * @out32: 32 字节输出缓冲区
 *
 * Return: 帧有效返回 true，否则返回 false
 */
static bool wg_blob_pack_blackbox_frame(const foc_motor_t *m, uint16_t idx, uint8_t *out32)
{
	foc_blackbox_frame_t f;

	if (m == NULL || !foc_controller_read_blackbox(m, idx, &f))
		return false;
	kpcd_wr_f32(&out32[0], FOC_TO_FLOAT(f.id));
	kpcd_wr_f32(&out32[4], FOC_TO_FLOAT(f.iq));
	kpcd_wr_f32(&out32[8], FOC_TO_FLOAT(f.ud));
	kpcd_wr_f32(&out32[12], FOC_TO_FLOAT(f.uq));
	kpcd_wr_f32(&out32[16], FOC_TO_FLOAT(f.v_bus));
	kpcd_wr_f32(&out32[20], FOC_TO_FLOAT(f.elec_angle));
	kpcd_wr_f32(&out32[24], FOC_TO_FLOAT(f.mech_speed));
	kpcd_wr_u32(&out32[28], f.fault_flags);
	return true;
}
#endif

/**
 * wg_cdnp_handle_blob() - 处理端口 0x12 大对象元数据查询、分片读写与 CRC16 原子提交
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @payload: 请求载荷指针（[cmd, blob_id, ...]）
 * @payload_len: 请求载荷长度
 * @resp: 应答载荷缓冲区指针
 * @resp_cap: 应答缓冲区容量
 *
 * Return: 写入 resp 的应答字节数
 */
size_t wg_cdnp_handle_blob(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, const uint8_t *payload,
			   size_t payload_len, uint8_t *resp, size_t resp_cap)
{
	uint8_t cmd, blob_id;

	if (rm == NULL || ctx == NULL || payload == NULL || payload_len < 2U || resp == NULL ||
	    resp_cap < 16U)
		return 0U;

	cmd = payload[0];
	blob_id = payload[1];

	/* ---- 0x00 INFO: 返回总长度、CRC16 与附加元数据 ---- */
	if (cmd == WG_BLOB_CMD_INFO) {
		uint32_t total = 0UL;
		uint16_t crc = 0U;
		uint16_t extra = 0U;

		if (blob_id == WG_BLOB_ID_BLACKBOX && rm->motor != NULL) {
#if FOC_ENABLE_BLACKBOX
			uint16_t cnt = rm->motor->blackbox.valid_count;
			uint16_t i;
			uint8_t tmp[WG_BB_WIRE_FRAME_SIZE];

			total = (uint32_t)cnt * WG_BB_WIRE_FRAME_SIZE;
			crc = 0xFFFFU;
			for (i = 0U; i < cnt; i++) {
				if (wg_blob_pack_blackbox_frame(rm->motor, i, tmp))
					crc = foc_crc16_modbus_update(crc, tmp, sizeof(tmp));
			}
			extra = (uint16_t)rm->motor->blackbox.state;
#endif
		} else if (blob_id == WG_BLOB_ID_ANTICOG_LUT && rm->motor != NULL) {
			total = (uint32_t)FOC_ANTICOG_LUT_SIZE;
			crc = foc_crc16_modbus((const uint8_t *)rm->motor->comp.anticog.lut,
					       FOC_ANTICOG_LUT_SIZE);
			extra = rm->motor->comp.anticog.enabled ? 1U : 0U;
		} else if (blob_id == WG_BLOB_ID_ENC_INL_LUT && rm->encoder != NULL) {
#if FOC_ENABLE_ENC_INL
			total = (uint32_t)FOC_ENC_INL_LUT_SIZE;
			crc = foc_crc16_modbus((const uint8_t *)rm->encoder->inl_lut,
					       FOC_ENC_INL_LUT_SIZE);
			extra = rm->encoder->inl_enabled ? 1U : 0U;
#endif
		} else {
			resp[0] = 1U;
			return 1U;
		}

		resp[0] = 0U;
		resp[1] = blob_id;
		kpcd_wr_u32(&resp[2], total);
		kpcd_wr_u16(&resp[6], crc);
		kpcd_wr_u16(&resp[8], extra);
		return 10U;
	}

	/* ---- 0x01 READ: 分片读取 [cmd, blob_id, offset_u16, rlen_u8] ---- */
	if (cmd == WG_BLOB_CMD_READ && payload_len >= 5U) {
		uint16_t off = kpcd_rd_u16(&payload[2]);
		uint8_t rlen = payload[4];

		if (rlen == 0U || rlen > WG_CDNP_BLOB_MAX_CHUNK || (size_t)rlen + 3U > resp_cap) {
			resp[0] = 1U;
			return 1U;
		}

		if (blob_id == WG_BLOB_ID_BLACKBOX && rm->motor != NULL) {
#if FOC_ENABLE_BLACKBOX
			uint32_t total =
			    (uint32_t)rm->motor->blackbox.valid_count * WG_BB_WIRE_FRAME_SIZE;
			size_t copied = 0U;

			if ((uint32_t)off + (uint32_t)rlen > total) {
				resp[0] = 1U;
				return 1U;
			}
			while (copied < (size_t)rlen) {
				uint32_t byte_pos = (uint32_t)off + (uint32_t)copied;
				uint16_t f_idx = (uint16_t)(byte_pos / WG_BB_WIRE_FRAME_SIZE);
				size_t in_off = (size_t)(byte_pos % WG_BB_WIRE_FRAME_SIZE);
				size_t take = WG_BB_WIRE_FRAME_SIZE - in_off;
				uint8_t tmp[WG_BB_WIRE_FRAME_SIZE];

				if (take > (size_t)rlen - copied)
					take = (size_t)rlen - copied;
				if (!wg_blob_pack_blackbox_frame(rm->motor, f_idx, tmp)) {
					resp[0] = 1U;
					return 1U;
				}
				memcpy(&resp[3U + copied], &tmp[in_off], take);
				copied += take;
			}
			resp[0] = 0U;
			kpcd_wr_u16(&resp[1], off);
			return (size_t)rlen + 3U;
#else
			resp[0] = 1U;
			return 1U;
#endif
		} else if (blob_id == WG_BLOB_ID_ANTICOG_LUT && rm->motor != NULL) {
			if ((uint32_t)off + (uint32_t)rlen > (uint32_t)FOC_ANTICOG_LUT_SIZE) {
				resp[0] = 1U;
				return 1U;
			}
			resp[0] = 0U;
			kpcd_wr_u16(&resp[1], off);
			memcpy(&resp[3], &rm->motor->comp.anticog.lut[off], rlen);
			return (size_t)rlen + 3U;
		} else if (blob_id == WG_BLOB_ID_ENC_INL_LUT && rm->encoder != NULL) {
#if FOC_ENABLE_ENC_INL
			if ((uint32_t)off + (uint32_t)rlen > (uint32_t)FOC_ENC_INL_LUT_SIZE) {
				resp[0] = 1U;
				return 1U;
			}
			resp[0] = 0U;
			kpcd_wr_u16(&resp[1], off);
			memcpy(&resp[3], &rm->encoder->inl_lut[off], rlen);
			return (size_t)rlen + 3U;
#else
			resp[0] = 1U;
			return 1U;
#endif
		}
		resp[0] = 1U;
		return 1U;
	}

	/* ---- 0x02 WRITE: 分片写入暂存区 [cmd, blob_id, offset_u16, data...] ---- */
	if (cmd == WG_BLOB_CMD_WRITE && payload_len > 4U) {
		uint16_t off = kpcd_rd_u16(&payload[2]);
		size_t wlen = payload_len - 4U;
		size_t limit =
		    (blob_id == WG_BLOB_ID_ANTICOG_LUT)
			? (size_t)FOC_ANTICOG_LUT_SIZE
			: ((blob_id == WG_BLOB_ID_ENC_INL_LUT) ? (size_t)FOC_ENC_INL_LUT_SIZE : 0U);

		if (limit == 0U || limit > sizeof(ctx->blob_stage) ||
		    (uint32_t)off + (uint32_t)wlen > (uint32_t)limit) {
			resp[0] = 1U;
			return 1U;
		}
		if (ctx->blob_stage_id != blob_id) {
			memset(ctx->blob_stage, 0, sizeof(ctx->blob_stage));
			ctx->blob_stage_id = blob_id;
			ctx->blob_stage_len = 0U;
		}
		memcpy(&ctx->blob_stage[off], &payload[4], wlen);
		if ((uint16_t)(off + wlen) > ctx->blob_stage_len)
			ctx->blob_stage_len = (uint16_t)(off + wlen);
		resp[0] = 0U;
		kpcd_wr_u16(&resp[1], off);
		kpcd_wr_u16(&resp[3], (uint16_t)wlen);
		return 5U;
	}

	/* ---- 0x03 COMMIT: 校验 CRC16 并原子装填至运行态查找表 ---- */
	if (cmd == WG_BLOB_CMD_COMMIT && payload_len >= 4U) {
		uint16_t exp_crc = kpcd_rd_u16(&payload[2]);
		uint16_t act_crc;
		uint32_t lock_key;

		if (ctx->blob_stage_id != blob_id || rm->motor == NULL) {
			resp[0] = 1U;
			kpcd_wr_u16(&resp[1], 0U);
			return 3U;
		}
		if (blob_id == WG_BLOB_ID_ANTICOG_LUT) {
			foc_real_t max_iq = rm->motor->comp.anticog.max_iq;

			if (payload_len >= 8U)
				max_iq = FOC_FROM_FLOAT(kpcd_rd_f32(&payload[4]));
			act_crc = foc_crc16_modbus(ctx->blob_stage, FOC_ANTICOG_LUT_SIZE);
			if (act_crc != exp_crc) {
				resp[0] = 2U; /* CRC 不一致 */
				kpcd_wr_u16(&resp[1], act_crc);
				return 3U;
			}
			lock_key = foc_controller_lock(rm->motor);
			foc_comp_anticog_set_table(&rm->motor->comp.anticog,
						   (const int8_t *)ctx->blob_stage,
						   FOC_ANTICOG_LUT_SIZE, max_iq);
			foc_controller_unlock(rm->motor, lock_key);
			kpcd_wr_u16(&rm->mem[KPCD_REG_ANTICOG_CRC], act_crc);
			resp[0] = 0U;
			kpcd_wr_u16(&resp[1], act_crc);
			return 3U;
		}
		if (blob_id == WG_BLOB_ID_ENC_INL_LUT && rm->encoder != NULL) {
#if FOC_ENABLE_ENC_INL
			foc_real_t max_err = rm->encoder->inl_max_err;

			if (payload_len >= 8U)
				max_err = FOC_FROM_FLOAT(kpcd_rd_f32(&payload[4]));
			act_crc = foc_crc16_modbus(ctx->blob_stage, FOC_ENC_INL_LUT_SIZE);
			if (act_crc != exp_crc) {
				resp[0] = 2U;
				kpcd_wr_u16(&resp[1], act_crc);
				return 3U;
			}
			lock_key = foc_controller_lock(rm->motor);
			foc_encoder_set_inl_table(rm->encoder, (const int8_t *)ctx->blob_stage,
						  FOC_ENC_INL_LUT_SIZE, max_err,
						  rm->encoder->inl_enabled);
			foc_controller_unlock(rm->motor, lock_key);
			resp[0] = 0U;
			kpcd_wr_u16(&resp[1], act_crc);
			return 3U;
#endif
		}
		resp[0] = 1U;
		kpcd_wr_u16(&resp[1], 0U);
		return 3U;
	}

	resp[0] = 1U;
	return 1U;
}

/* ==================== 端口 0x14 多轴目标预装与广播同步触发 ==================== */

/**
 * wg_apply_sync_target() - 在临界区保护下将预装模式与 SI 目标值立即生效至控制器
 * @rm: KPCD 寄存器映射表指针
 * @state: 目标 KPCD 运行状态 (0..6)
 * @target: 主目标 SI 物理量（A / rad/s / rad / V）
 * @aux: 辅助前馈 SI 物理量（阻抗模式 Iq_ff）
 */
static void wg_apply_sync_target(kpcd_regmap_t *rm, uint8_t state, float target, float aux)
{
	foc_motor_t *m = rm->motor;

	if (m == NULL)
		return;

	rm->mem[KPCD_REG_STATE] = state;
	if (state == KPCD_STATE_IDLE) {
		foc_disable(m);
		return;
	}

	if (state == KPCD_STATE_OPENLOOP_V) {
		(void)foc_set_mode(m, FOC_MODE_VOLTAGE_DQ);
		foc_set_target_voltage_dq(m, FOC_ZERO, FOC_FROM_FLOAT(target));
	} else if (state == KPCD_STATE_CURRENT) {
		(void)foc_set_mode(m, FOC_MODE_TORQUE_IQ);
		foc_set_target_iq(m, FOC_FROM_FLOAT(target));
	} else if (state == KPCD_STATE_SPEED) {
		(void)foc_set_mode(m, FOC_MODE_SPEED);
		foc_set_target_speed(m, FOC_FROM_FLOAT(target));
	} else if (state == KPCD_STATE_POSITION || state == KPCD_STATE_TP_PROFILE) {
		foc_traj_t *tr = foc_ctrl_path_get_traj(&m->ctrl);

		if (tr != NULL)
			tr->enabled = (state == KPCD_STATE_TP_PROFILE);
		(void)foc_set_mode(m, FOC_MODE_POSITION);
		foc_set_target_pos(m, FOC_FROM_FLOAT(target));
	} else if (state == KPCD_STATE_IMPEDANCE) {
		(void)foc_set_mode(m, FOC_MODE_IMPEDANCE);
		foc_set_target_pos(m, FOC_FROM_FLOAT(target));
		foc_set_impedance(m, m->imp_kp, m->imp_kd, FOC_FROM_FLOAT(aux));
	}
	(void)foc_enable(m);
}

/**
 * wg_cdnp_handle_sync() - 处理端口 0x14 多轴预装目标与广播同步触发请求
 * @rm: KPCD 寄存器映射表指针
 * @ctx: WG-CDNP 扩展上下文指针
 * @is_broadcast: true 表示本帧以广播地址 0xFF 送达（广播帧静默执行避免 RS-485 冲突）
 * @payload: 请求载荷指针
 * @payload_len: 请求载荷长度
 * @resp: 应答载荷缓冲区指针
 * @resp_cap: 应答缓冲区容量
 *
 * Return: 写入 resp 的应答字节数（广播帧恒返回 0）
 */
size_t wg_cdnp_handle_sync(kpcd_regmap_t *rm, wg_cdnp_ctx_t *ctx, bool is_broadcast,
			   const uint8_t *payload, size_t payload_len, uint8_t *resp,
			   size_t resp_cap)
{
	uint8_t cmd;

	if (rm == NULL || ctx == NULL || payload == NULL || payload_len == 0U || resp == NULL ||
	    resp_cap < 4U)
		return 0U;

	cmd = payload[0];
	if (cmd == WG_SYNC_CMD_ARM_TARGET && payload_len >= 6U) {
		ctx->sync_state = payload[1];
		ctx->sync_target = kpcd_rd_f32(&payload[2]);
		ctx->sync_aux = (payload_len >= 10U) ? kpcd_rd_f32(&payload[6]) : 0.0f;
		ctx->sync_armed = true;
		if (is_broadcast)
			return 0U;
		resp[0] = 0U;
		resp[1] = 1U;
		return 2U;
	}

	if (cmd == WG_SYNC_CMD_EXEC_SYNC) {
		uint16_t seq = (payload_len >= 3U) ? kpcd_rd_u16(&payload[1]) : 0U;
		uint8_t executed = 0U;

		if (ctx->sync_armed) {
			ctx->sync_armed = false;
			ctx->sync_last_seq = seq;
			wg_apply_sync_target(rm, ctx->sync_state, ctx->sync_target, ctx->sync_aux);
			executed = 1U;
		}
		if (is_broadcast)
			return 0U;
		resp[0] = 0U;
		resp[1] = executed;
		kpcd_wr_u16(&resp[2], seq);
		return 4U;
	}

	if (cmd == WG_SYNC_CMD_DISARM) {
		ctx->sync_armed = false;
		if (is_broadcast)
			return 0U;
		resp[0] = 0U;
		return 1U;
	}

	if (is_broadcast)
		return 0U;
	resp[0] = 1U;
	return 1U;
}

/* ==================== 动态高速波形信号采样器（快环零浮点） ==================== */

/**
 * wg_cdnp_sample_signal() - 按动态信号 ID 从快环遥测结构体提取对应物理量（快环零浮点）
 * @m: 电机控制器只读实例指针
 * @sig_id: 信号编号（WG_SCOPE_SIG_*，范围 0..15）
 *
 * Return: 对应通道的 foc_real_t 瞬时值（未知 ID 返回 FOC_ZERO）
 */
foc_real_t wg_cdnp_sample_signal(const foc_motor_t *m, uint8_t sig_id)
{
	if (m == NULL)
		return FOC_ZERO;

	switch (sig_id) {
	case WG_SCOPE_SIG_ID_MEAS:
		return m->tel.i_dq.d;
	case WG_SCOPE_SIG_IQ_MEAS:
		return m->tel.i_dq.q;
	case WG_SCOPE_SIG_ELEC_ANGLE:
		return m->tel.elec_angle;
	case WG_SCOPE_SIG_MECH_SPEED:
		return m->tel.mech_speed;
	case WG_SCOPE_SIG_ID_REF:
		return m->tel.i_dq_ref.d;
	case WG_SCOPE_SIG_IQ_REF:
		return m->tel.i_dq_ref.q;
	case WG_SCOPE_SIG_UD_OUT:
		return m->tel.u_dq.d;
	case WG_SCOPE_SIG_UQ_OUT:
		return m->tel.u_dq.q;
	case WG_SCOPE_SIG_MECH_ANGLE:
		return m->tel.mech_angle;
	case WG_SCOPE_SIG_VBUS:
		return m->tel.v_bus;
	case WG_SCOPE_SIG_IBUS_EST:
		return m->tel.i_bus_est;
	case WG_SCOPE_SIG_TEMP_MOTOR:
		return m->tel.temp_motor;
	case WG_SCOPE_SIG_IA_MEAS:
		return m->tel.i_abc.a;
	case WG_SCOPE_SIG_IB_MEAS:
		return m->tel.i_abc.b;
	case WG_SCOPE_SIG_IC_MEAS:
		return m->tel.i_abc.c;
	case WG_SCOPE_SIG_POS_ERR:
		return foc_ctrl_path_get_pos_err(&m->ctrl);
	default:
		return FOC_ZERO;
	}
}
