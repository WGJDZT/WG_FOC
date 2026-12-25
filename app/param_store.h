/*
 * param_store.h - 带 CRC32 校验的非易失参数表与掉电存储抽象接口
 */

#ifndef WG_FOC_PARAM_STORE_H
#define WG_FOC_PARAM_STORE_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PARAM_MAGIC (0x57474643UL) /* 魔数 "WGFC" */
#define FOC_PARAM_VERSION (4U)

typedef struct {
	uint32_t magic;
	uint16_t version;
	uint8_t ctrl_path_id; /* 保存时的控制路径 ID（FOC_CTRL_PATH），跨路径刷机时防误加载 */
	uint8_t reserved;

	/* 电机与校准参数统一以 float 持久化，保证浮点/定点版本固件二进制兼容 */
	uint8_t pole_pairs;
	int8_t encoder_dir;
	uint8_t pad[2];
	float rs;
	float rs_temp_ref; /* 标称电阻 rs 对应的参考绕组温度 (deg C，默认 25.0) */
	float ld;
	float lq;
	float flux_linkage;
	float elec_offset;
	float adc_offset_a;
	float adc_offset_b;
	float adc_offset_c;

	/* 通用控制环路增益 */
	float curr_bw_hz;
	float speed_kp;
	float speed_ki;
	float pos_kp;
	float pos_ki;

	/* 混用 LQR 与 ADRC 路径专属参数 */
	float lqr_pos_k_vel;
	float lqr_pos_k_acc_ff;
	float lqr_pos_int_zone;
	float adrc_b0_ms; /* ADRC 缩放控制增益 b0 * 1e-3 (rad/(s*ms*A)，默认 1.0) */

	/* 摩擦前馈补偿参数（全零表示未启用） */
	float fric_i_static;
	float fric_i_coulomb;
	float fric_k_viscous;

#if FOC_ENABLE_NV_LUTS
	/* 256 点齿槽转矩前馈表与 64 点编码器单圈非线性（INL）补偿表持久化 */
	uint8_t anticog_enabled;
	uint8_t enc_inl_enabled;
	uint8_t lut_pad[2];
	float anticog_max_iq;
	float enc_inl_max_err;
	int8_t anticog_lut[FOC_ANTICOG_LUT_SIZE];
	int8_t enc_inl_lut[FOC_ENC_INL_LUT_SIZE];
#endif

	uint32_t crc32;
} foc_nv_params_t;

typedef struct {
	foc_err_t (*read)(void *ctx, uint8_t *buf, size_t len);
	foc_err_t (*write)(void *ctx, const uint8_t *buf, size_t len);
} foc_nv_storage_ops_t;

typedef struct {
	void *ctx;
	const foc_nv_storage_ops_t *ops;
} foc_nv_storage_t;

void foc_param_set_defaults(foc_nv_params_t *p);
uint32_t foc_param_calc_crc32(const foc_nv_params_t *p);
foc_err_t foc_param_load(const foc_nv_storage_t *storage, foc_nv_params_t *out);
foc_err_t foc_param_save(const foc_nv_storage_t *storage, foc_nv_params_t *p);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PARAM_STORE_H */
