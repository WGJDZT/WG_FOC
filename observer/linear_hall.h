/*
 * linear_hall.h - 线性霍尔电角度与全速域转速解算模块（支持三路 120 度与两路 90 度方案）
 */

#ifndef WG_FOC_LINEAR_HALL_H
#define WG_FOC_LINEAR_HALL_H

#include "core/math_util.h"
#include "hal/hal_encoder.h"
#include "observer/sensor_if.h"
#include "observer/speed_est.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 线性霍尔布局类型 */
typedef enum {
	FOC_LHALL_3CH_120DEG = 0, /* 三路 120 度对称线性霍尔 (Hall A/B/C) */
	FOC_LHALL_2CH_90DEG = 1	  /* 两路 90 度正交线性霍尔 (Hall A=cos, Hall B=sin) */
} foc_lhall_mode_t;

typedef struct {
	foc_hal_encoder_t hal;
	foc_lhall_mode_t mode;
	uint8_t pole_pairs;	   /* 电机极对数 */
	int8_t direction;	   /* 方向：+1 或 -1 */
	foc_real_t elec_offset;	   /* 电角度零偏 (rad) */
	foc_real_t max_elec_speed; /* 电角速度限幅 (rad/s) */
	foc_real_t phase_lead_s; /* 可选高速 ADC/PWM 延迟超前补偿时间 (s)，默认 0 */
	bool
	    enable_angle_pll; /* 是否启用独立正交 PLL 锁相电角度输出（默认 true，抑制噪声与谐波） */
	foc_real_t angle_pll_bw_hz; /* 电角度锁相环带宽 (Hz)，默认 120 Hz（与测速带宽独立解耦） */
	foc_speed_est_cfg_t speed_cfg; /* 全速域自适应速度解算器配置（电角度尺度） */
	uint16_t range_a[2];	       /* Hall A 标定范围 [min, max] */
	uint16_t range_b[2];	       /* Hall B 标定范围 [min, max] */
	uint16_t range_c[2];	       /* Hall C 标定范围 [min, max] */
	foc_real_t mag_min;	       /* 合成矢量幅值下限（断线/丢磁检测） */
	foc_real_t mag_max;	       /* 合成矢量幅值上限 */
} foc_linear_hall_cfg_t;

typedef struct {
	foc_linear_hall_cfg_t cfg;

	/* 最新采样原始值与解算角度 */
	uint16_t raw_a;
	uint16_t raw_b;
	uint16_t raw_c;
	foc_real_t hall_angle; /* 未加零偏的原始磁角度 [0, 2*pi) (rad) */
	foc_real_t raw_elec_angle; /* 未加超前补偿的原始电角度（用于无抖动跨圈计数） */
	foc_real_t elec_angle; /* 补偿方向、零偏、锁相与超前后的最终电角度 [0, 2*pi) (rad) */
	foc_real_t elec_speed; /* 全速域估算电角速度 (rad/s) */
	foc_real_t mech_angle; /* 累计换算的机械单圈角 [0, 2*pi) (rad) */
	int32_t mech_turns;    /* 累计机械圈数 */
	int32_t elec_turns;    /* 累计电周期数 */
	foc_pll_t angle_pll; /* 独立高速正交锁相环（专用电角度平滑跟踪，与测速解耦） */
	foc_speed_est_t speed_est; /* 低/中/高速自适应速度解算器（跟踪电角度） */

	/* 在线量程自动标定状态（对应 KPCD hall_cali） */
	bool cali_active;
	uint16_t cali_min[3];
	uint16_t cali_max[3];

#if FOC_SPEED_EST_DIV > 1U
	uint8_t speed_div_cnt;	 /* 快环测速分频计数器 */
	foc_real_t speed_dt_acc; /* 分频区间累计时间步长 (s) */
#endif
	bool initialized;
	bool valid;
} foc_linear_hall_t;

void foc_linear_hall_default_cfg(foc_linear_hall_cfg_t *cfg);
foc_err_t foc_linear_hall_init(foc_linear_hall_t *lh, const foc_linear_hall_cfg_t *cfg);

/* 更新三路线性霍尔标定范围 [min, max] */
void foc_linear_hall_set_ranges(foc_linear_hall_t *lh, const uint16_t range_a[2],
				const uint16_t range_b[2], const uint16_t range_c[2]);

/* 设置电角度方向与零偏 */
void foc_linear_hall_set_calibration(foc_linear_hall_t *lh, int8_t direction,
				     foc_real_t elec_offset);

/* 开启/结束在线量程标定（结束时若幅值有效则自动写入 cfg.range_*） */
void foc_linear_hall_cali_start(foc_linear_hall_t *lh);
bool foc_linear_hall_cali_stop(foc_linear_hall_t *lh);

/* 封装为统一的 foc_sensor_if_t 接口句柄 */
foc_sensor_if_t foc_linear_hall_as_sensor(foc_linear_hall_t *lh);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_LINEAR_HALL_H */
