/*
 * foc_param_store.h - 带 CRC32 校验的非易失参数表与掉电存储抽象接口
 */

#ifndef WG_FOC_PARAM_STORE_H
#define WG_FOC_PARAM_STORE_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FOC_PARAM_MAGIC (0x57474643UL) /* 魔数 "WGFC" */
#define FOC_PARAM_VERSION (1U)

typedef struct {
	uint32_t magic;
	uint16_t version;
	uint16_t reserved;

	/* 电机与校准参数统一以 float 持久化，保证浮点/定点版本固件二进制兼容 */
	uint8_t pole_pairs;
	int8_t encoder_dir;
	uint8_t pad[2];
	float rs;
	float ld;
	float lq;
	float flux_linkage;
	float elec_offset;
	float adc_offset_a;
	float adc_offset_b;
	float adc_offset_c;

	/* 控制环路增益 */
	float curr_bw_hz;
	float speed_kp;
	float speed_ki;
	float pos_kp;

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
