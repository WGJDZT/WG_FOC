/*
 * hall.h - 三路开关霍尔 6 扇区解码、自适应 PLL 锁相电角度解算与全速域测速模块
 *
 * 角度与测速策略：
 *  - 速度解算：低速/换向首拍采用单扇区 M/T 测速（支持可选硬件微秒捕获），中高速平滑融合
 *    6 扇区（360 度完整电周期）滑动周期均值抵消安装不对称，减速/停机期间按包络连续衰减归零；
 *  - 电角度解算（支持编译/运行期开关，默认启用 PLL）：
 *    1) 零速/极低速启动段：输出扇区插值角并同步 PLL 状态，保证起步与换向零滞后；
 *    2) 中高速运行段：运行二阶临界阻尼自适应带宽 PLL 连续锁相跟踪（以 6 扇区稳态转速为前馈、
 *       正交鉴相 sin(theta_ref - theta_pll) 消除 60 度换相边沿相位跳变），并施加扇区安全窗钳位
 *       与飞车失锁重同步保护，兼顾平滑度与动态抗失锁能力；
 *    3) 可选 phase_lead_s 相位超前补偿，抵消高速 ADC 采样与 PWM 更新延迟。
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

	/* 自适应 PLL 锁相电角度解算配置 */
	bool enable_pll; /* 是否启用霍尔 PLL 锁相电角度解算（默认 true） */
	foc_real_t pll_bw_low_hz;  /* 低速锁相带宽 (Hz)，默认 25 Hz */
	foc_real_t pll_bw_high_hz; /* 高速锁相带宽 (Hz)，默认 120 Hz */
	foc_real_t pll_enable_speed; /* 切入 PLL 连续锁相的最低电角速度 (rad/s)，默认 15 */
	foc_real_t phase_lead_s; /* 可选高速采样/PWM 延迟超前补偿时间 (s)，默认 0 */
} foc_hall_cfg_t;

typedef struct {
	foc_hall_cfg_t cfg;
	uint8_t last_state;
	int8_t last_dir; /* 上次有效换相方向：+1 / -1 / 0 */
	foc_real_t sector_angle;
	foc_real_t interp_offset;
	foc_real_t pll_angle;  /* PLL 锁相跟踪的连续电角度（未减 elec_offset） */
	foc_real_t pll_speed;  /* PLL 内部锁相角速度状态 (rad/s) */
	bool pll_locked;       /* PLL 是否已进入连续锁相状态 */
	foc_real_t elec_angle; /* 补偿零偏与超前后的最终输出电角度 [0, 2*pi) (rad) */
	foc_real_t elec_speed; /* 全速域解算电角速度 (rad/s) */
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
