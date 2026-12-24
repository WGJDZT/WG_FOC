/*
 * encoder.h - 磁编码器 (SPI/I2C) 与正交编码器 (ABZ) 角度与全速域转速解算模块
 */

#ifndef WG_FOC_ENCODER_H
#define WG_FOC_ENCODER_H

#include "core/math_util.h"
#include "hal/hal_encoder.h"
#include "observer/sensor_if.h"
#include "observer/speed_est.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_hal_encoder_t hal;
	uint8_t pole_pairs;	   /* 电机极对数 */
	int8_t direction;	   /* 编码器安装方向：+1 或 -1 */
	foc_real_t elec_offset;	   /* 电角度零点偏移 (rad) */
	foc_real_t max_elec_speed; /* 电角速度限幅 (rad/s) */
	foc_real_t phase_lead_s; /* 可选高速采样/PWM 延迟超前补偿时间 (s)，默认 0 */
	foc_speed_est_cfg_t
	    speed_cfg; /* 全速域自适应速度解算器配置（mt_min_angle=0 时按 CPR 自动推导） */
} foc_encoder_cfg_t;

typedef struct {
	foc_encoder_cfg_t cfg;
	uint32_t cpr;		   /* 单圈分辨率 */
	uint32_t last_raw;	   /* 上次原始计数值 */
	foc_real_t mech_angle;	   /* 单圈机械角 [0, 2*pi) (rad) */
	foc_real_t elec_angle;	   /* 电角度 [0, 2*pi) (rad) */
	foc_real_t elec_speed;	   /* 全速域估算电角速度 (rad/s) */
	int32_t turns;		   /* 多圈累计机械圈数 */
	foc_speed_est_t speed_est; /* 低/中/高速自适应速度解算器（跟踪机械角） */
#if FOC_ENABLE_ENC_INL
	bool inl_enabled;	/* 是否启用磁编单圈非线性误差查表补偿 */
	foc_real_t inl_max_err; /* INL 表满量程对应的最大机械角修正幅值 (rad) */
	int8_t inl_lut[FOC_ENC_INL_LUT_SIZE]; /* 归一化单圈偏心/INL 修正表 [-127, 127] */
	uint16_t inl_crc;		      /* INL 查表数据 Modbus CRC16 校验值 */
#endif
#if FOC_SPEED_EST_DIV > 1U
	uint8_t speed_div_cnt;	 /* 快环测速分频计数器 */
	foc_real_t speed_dt_acc; /* 分频区间累计时间步长 (s) */
#endif
	bool initialized;
	bool valid;
} foc_encoder_t;

void foc_encoder_default_cfg(foc_encoder_cfg_t *cfg);
foc_err_t foc_encoder_init(foc_encoder_t *enc, const foc_encoder_cfg_t *cfg);
void foc_encoder_set_calibration(foc_encoder_t *enc, int8_t direction, foc_real_t elec_offset);

#if FOC_ENABLE_ENC_INL
/* 加载磁编码器单圈非线性（INL/偏心）归一化修正表并计算 CRC16 校验 */
void foc_encoder_set_inl_table(foc_encoder_t *enc, const int8_t *table, size_t len,
			       foc_real_t max_err_rad, bool enable);
#endif

/* 将编码器实例封装为统一的 foc_sensor_if_t 接口句柄 */
foc_sensor_if_t foc_encoder_as_sensor(foc_encoder_t *enc);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_ENCODER_H */
