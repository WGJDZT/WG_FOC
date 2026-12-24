/*
 * hall.h - 三路开关霍尔 6 扇区解码、线性插值与全速域测速模块
 *
 * 测速策略：
 *  - 低速段 / 换向首拍：采用单扇区 M/T 测速，零滞后响应；
 *  - 中高速段：平滑融合 6 扇区（完整 360 度电周期）滑动周期均值，抵消霍尔 60
 * 度安装偏差与高频定时量化误差；
 *  - 减速/停机期间：扇区内连续按 (pi/3) / t_elapsed 包络衰减速度，消除固定超时导致的停机拖尾。
 */

#ifndef WG_FOC_HALL_H
#define WG_FOC_HALL_H

#include "core/math_util.h"
#include "hal/hal_encoder.h"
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
	foc_real_t speed_blend_low; /* 开始切入 6 扇区整周期均值的电角速度 (rad/s)，默认 30 */
	foc_real_t speed_blend_high; /* 完全使用 6 扇区整周期均值的电角速度 (rad/s)，默认 120 */
	foc_real_t zero_timeout_s; /* 静止判零超时 (s)，默认 0.15 s */
	foc_real_t max_elec_speed; /* 电角速度限幅 (rad/s)，默认 1500 rad/s */
} foc_hall_cfg_t;

typedef struct {
	foc_hall_cfg_t cfg;
	uint8_t last_state;
	int8_t last_dir; /* 上次有效换相方向：+1 / -1 / 0 */
	foc_real_t sector_angle;
	foc_real_t interp_offset;
	foc_real_t elec_angle;
	foc_real_t elec_speed;
	foc_real_t time_since_edge_s;
	foc_real_t last_sector_dt; /* 最近一次扇区持续时间 (s)，用于减速包络判定 */
	foc_real_t sector_dt[6]; /* 最近 6 个同向扇区历时环形缓冲（抵消安装不对称） */
	uint8_t sector_idx;
	uint8_t sector_count;
	bool valid;
} foc_hall_t;

void foc_hall_default_cfg(foc_hall_cfg_t *cfg);
foc_err_t foc_hall_init(foc_hall_t *hall, const foc_hall_cfg_t *cfg);
foc_sensor_if_t foc_hall_as_sensor(foc_hall_t *hall);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_HALL_H */
