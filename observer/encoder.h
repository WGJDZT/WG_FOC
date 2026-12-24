/*
 * encoder.h - 磁编码器 (SPI/I2C) 与正交编码器 (ABZ) 角度/转速解算模块
 */

#ifndef WG_FOC_ENCODER_H
#define WG_FOC_ENCODER_H

#include "hal/hal_encoder.h"
#include "core/math_util.h"
#include "observer/sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_hal_encoder_t hal;
	uint8_t pole_pairs;	   /* 电机极对数 */
	int8_t direction;	   /* 编码器安装方向：+1 或 -1 */
	foc_real_t elec_offset;	   /* 电角度零点偏移 (rad) */
	foc_real_t pll_bw_hz;	   /* 测速 PLL 带宽 (Hz)，典型值 80 Hz */
	foc_real_t max_elec_speed; /* PLL 电角速度限幅 (rad/s) */
} foc_encoder_cfg_t;

typedef struct {
	foc_encoder_cfg_t cfg;
	uint32_t cpr;	       /* 单圈分辨率 */
	uint32_t last_raw;     /* 上次原始计数值 */
	foc_real_t mech_angle; /* 单圈机械角 [0, 2*pi) (rad) */
	foc_real_t elec_angle; /* 电角度 [0, 2*pi) (rad) */
	foc_real_t elec_speed; /* 电角速度 (rad/s) */
	int32_t turns;	       /* 多圈累计机械圈数 */
	foc_pll_t speed_pll;   /* 跟踪机械角的低噪声测速 PLL */
	bool initialized;
	bool valid;
} foc_encoder_t;

void foc_encoder_default_cfg(foc_encoder_cfg_t *cfg);
foc_err_t foc_encoder_init(foc_encoder_t *enc, const foc_encoder_cfg_t *cfg);
void foc_encoder_set_calibration(foc_encoder_t *enc, int8_t direction, foc_real_t elec_offset);

/* 将编码器实例封装为统一的 foc_sensor_if_t 接口句柄 */
foc_sensor_if_t foc_encoder_as_sensor(foc_encoder_t *enc);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_ENCODER_H */
