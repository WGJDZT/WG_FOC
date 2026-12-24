/*
 * param_store.c - 非易失参数表默认值与 CRC32 存取实现
 */

#include "app/param_store.h"
#include <stddef.h>
#include <string.h>

static uint32_t crc32_compute(const uint8_t *data, size_t len)
{
	uint32_t crc = 0xFFFFFFFFUL;
	size_t i;

	for (i = 0U; i < len; i++) {
		uint8_t b;

		crc ^= (uint32_t)data[i];
		for (b = 0U; b < 8U; b++) {
			uint32_t mask = (uint32_t)(-(int32_t)(crc & 1UL));

			crc = (crc >> 1U) ^ (0xEDB88320UL & mask);
		}
	}
	return ~crc;
}

void foc_param_set_defaults(foc_nv_params_t *p)
{
	if (p == NULL)
		return;
	memset(p, 0, sizeof(*p));
	p->magic = FOC_PARAM_MAGIC;
	p->version = FOC_PARAM_VERSION;
	p->ctrl_path_id = (uint8_t)FOC_CTRL_PATH;
	p->pole_pairs = 7U;
	p->encoder_dir = 1;
	p->rs = 0.2f;
	p->ld = 0.0002f;
	p->lq = 0.0002f;
	p->flux_linkage = 0.01f;
	p->elec_offset = 0.0f;
	p->adc_offset_a = 2048.0f;
	p->adc_offset_b = 2048.0f;
	p->adc_offset_c = 2048.0f;
	p->curr_bw_hz = 500.0f;
	p->speed_kp = 0.15f;
	p->speed_ki = 2.0f;
	p->pos_kp = 15.0f;
	p->pos_ki = 0.0f;
	p->lqr_pos_k_vel = 0.22f;
	p->lqr_pos_k_acc_ff = 0.0f;
	p->lqr_pos_int_zone = 0.5f;
	p->fric_i_static = 0.0f;
	p->fric_i_coulomb = 0.0f;
	p->fric_k_viscous = 0.0f;
	p->crc32 = foc_param_calc_crc32(p);
}

uint32_t foc_param_calc_crc32(const foc_nv_params_t *p)
{
	if (p == NULL)
		return 0UL;
	return crc32_compute((const uint8_t *)p, offsetof(foc_nv_params_t, crc32));
}

foc_err_t foc_param_load(const foc_nv_storage_t *storage, foc_nv_params_t *out)
{
	foc_err_t err;

	if (storage == NULL || storage->ops == NULL || storage->ops->read == NULL || out == NULL)
		return FOC_ERR_INVALID_ARG;
	err = storage->ops->read(storage->ctx, (uint8_t *)out, sizeof(*out));
	if (err != FOC_OK)
		return err;
	if (out->magic != FOC_PARAM_MAGIC || out->version != FOC_PARAM_VERSION)
		return FOC_ERR_CRC;
	if (out->crc32 != foc_param_calc_crc32(out))
		return FOC_ERR_CRC;
	return FOC_OK;
}

foc_err_t foc_param_save(const foc_nv_storage_t *storage, foc_nv_params_t *p)
{
	if (storage == NULL || storage->ops == NULL || storage->ops->write == NULL || p == NULL)
		return FOC_ERR_INVALID_ARG;
	p->magic = FOC_PARAM_MAGIC;
	p->version = FOC_PARAM_VERSION;
	p->crc32 = foc_param_calc_crc32(p);
	return storage->ops->write(storage->ctx, (const uint8_t *)p, sizeof(*p));
}
