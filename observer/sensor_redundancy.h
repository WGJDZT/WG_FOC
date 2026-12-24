/*
 * sensor_redundancy.h - 双模传感器热备容错聚合器（有感为主 + 无感/备用热备无缝切换）
 *
 * 设计思路：
 *  - 自身实现标准 foc_sensor_if_t 接口，可直接无缝挂入 foc_controller_cfg_t.sensor；
 *  - 快环同步推进主传感器（如磁编码器/线性霍尔）与备用观测器（如磁链观测器/SMO/开关霍尔）；
 *  - 主传感器连续失效超过 fail_debounce 拍时，自动平滑混合切至备用观测器进入容错跛行模式；
 *  - 可选开启 auto_recover：主传感器恢复稳定后平滑切回主源，全路径零浮点。
 */

#ifndef WG_FOC_SENSOR_REDUNDANCY_H
#define WG_FOC_SENSOR_REDUNDANCY_H

#include "observer/sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_SENSOR_SRC_PRIMARY = 0, /* 当前由主传感器输出 */
	FOC_SENSOR_SRC_BACKUP = 1   /* 当前已切至备用观测器（容错跛行） */
} foc_sensor_src_t;

typedef struct {
	foc_sensor_if_t primary; /* 主传感器（如磁编码器 / 线性霍尔） */
	foc_sensor_if_t backup;	 /* 热备观测器（如磁链观测器 / SMO / 开关霍尔） */
	uint16_t fail_debounce;	 /* 主源连续失效切换防抖拍数（默认 5） */
	uint16_t recover_debounce; /* 主源恢复切回防抖拍数（默认 20） */
	foc_real_t blend_time_s;   /* 主/备切换相位平滑过渡时长 (s)，默认 0.01 s */
	bool auto_recover; /* 主源恢复后是否自动切回（默认 false，需人工确认更安全） */
} foc_sensor_red_cfg_t;

typedef struct {
	foc_sensor_red_cfg_t cfg;
	foc_sensor_src_t active_src;
	uint16_t fail_cnt;
	uint16_t recover_cnt;
	foc_real_t blend_alpha; /* 0 = 主源，1 = 备源，用于平滑过渡防转矩冲击 */
	foc_real_t elec_angle;
	foc_real_t elec_speed;
	foc_real_t mech_angle;
	int32_t mech_turns;
	bool fallback_latched; /* 是否曾触发过主源失效切备（供应用层上报告警） */
	bool valid;
} foc_sensor_red_t;

void foc_sensor_red_default_cfg(foc_sensor_red_cfg_t *cfg);
foc_err_t foc_sensor_red_init(foc_sensor_red_t *red, const foc_sensor_red_cfg_t *cfg);
void foc_sensor_red_clear_fallback(foc_sensor_red_t *red);

/* 封装为统一 foc_sensor_if_t 接口，直接挂载到控制器 */
foc_sensor_if_t foc_sensor_red_as_sensor(foc_sensor_red_t *red);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SENSOR_REDUNDANCY_H */
