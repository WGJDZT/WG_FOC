/*
 * hall.h - 三路霍尔传感器 6 扇区解码与线性角度插值模块
 */

#ifndef WG_FOC_HALL_H
#define WG_FOC_HALL_H

#include "hal/hal_encoder.h"
#include "core/math_util.h"
#include "observer/sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_hal_encoder_t hal;
	uint8_t pole_pairs;
	int8_t direction;
	foc_real_t elec_offset;
	foc_real_t sector_table[8]; /* 霍尔状态 1..6 对应的扇区中心电角度 (rad) */
} foc_hall_cfg_t;

typedef struct {
	foc_hall_cfg_t cfg;
	uint8_t last_state;
	foc_real_t sector_angle;
	foc_real_t interp_offset;
	foc_real_t elec_angle;
	foc_real_t elec_speed;
	foc_real_t time_since_edge_s;
	foc_lpf_t speed_lpf;
	bool valid;
} foc_hall_t;

void foc_hall_default_cfg(foc_hall_cfg_t *cfg);
foc_err_t foc_hall_init(foc_hall_t *hall, const foc_hall_cfg_t *cfg);
foc_sensor_if_t foc_hall_as_sensor(foc_hall_t *hall);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HALL_H */
