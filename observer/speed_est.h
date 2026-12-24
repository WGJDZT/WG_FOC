/*
 * speed_est.h - 低/中/高速全覆盖自适应速度解算器（M/T 混合 + 自适应带宽三阶扩张状态观测器）
 *
 * 设计要点：
 *  1. 低速/零速段：采用带角位移死区的有符号 M/T 事件测速与连续减速包络衰减，
 *     彻底抑制编码器量化脉冲与线性霍尔采样抖动，制动停机快速归零无振铃；
 *  2. 强动态/加减速段：由转速与跟踪相位误差双触发动态抬升带宽（快起缓降），
 *     配合三阶加速度扩张状态（缩放为 rad/s per ms 防 IQ20 溢出），消除匀加速稳态滞后；
 *  3. 中/高速段：自动平滑切换至高带宽观测器并内置离散稳定性钳位与飞车重同步保护，
 *     全路径在定点模式下零浮点指令。
 */

#ifndef WG_FOC_SPEED_EST_H
#define WG_FOC_SPEED_EST_H

#include "core/math_util.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t bw_low_hz; /* 低速段观测器带宽 (Hz)，抑制量化与采样噪声，默认 15 Hz */
	foc_real_t bw_high_hz; /* 高速/强动态段观测器带宽 (Hz)，降低相位滞后，默认 120 Hz */
	foc_real_t speed_low_th; /* 低速 M/T 融合过渡上限角速度 (rad/s)，默认 5 rad/s */
	foc_real_t speed_high_th; /* 带宽升至满载的角速度阈值 (rad/s)，默认 50 rad/s */
	foc_real_t err_boost_th; /* 触发动态带宽抬升的相位误差死区 (rad)，默认 0.015 rad */
	foc_real_t err_boost_span; /* 动态带宽满抬升相位误差跨度 (rad)，默认 0.15 rad */
	foc_real_t mt_min_angle; /* M/T 窗口最小有效角位移 (rad, <=0 关闭 M/T 融合) */
	foc_real_t zero_timeout_s; /* 静止判零超时 (s)，默认 0.05 s */
	foc_real_t max_speed;	   /* 估计角速度限幅 (rad/s)，默认 1500 rad/s */
	bool enable_accel_state;   /* 是否启用三阶加速度观测状态，默认 true */
} foc_speed_est_cfg_t;

typedef struct {
	foc_speed_est_cfg_t cfg;
	foc_real_t prev_meas;	   /* 上一拍原始测量角 [0, 2*pi) (rad) */
	foc_real_t est_angle;	   /* 观测器跟踪角 [0, 2*pi) (rad) */
	foc_real_t obs_speed;	   /* 观测器内部角速度状态 (rad/s) */
	foc_real_t accel_ms;	   /* 缩放角加速度状态 (rad/s per ms = 1e-3 * alpha) */
	foc_real_t mt_speed;	   /* M/T 事件测速结果 (rad/s) */
	foc_real_t mt_dtheta_acc;  /* M/T 窗口内有符号累计角位移 (rad) */
	foc_real_t mt_dt_acc;	   /* M/T 窗口内累计时间 (s) */
	foc_real_t mt_last_period; /* 上次有效角位移事件历时 (s) */
	foc_real_t bw_eff_hz;	   /* 当前自适应有效带宽 (Hz) */
	foc_real_t speed;	   /* 融合输出的全速域角速度 (rad/s) */
	bool initialized;
} foc_speed_est_t;

/* 填充面向高分辨率磁编/正交编码器的默认配置（机械角尺度） */
void foc_speed_est_default_cfg(foc_speed_est_cfg_t *cfg);

/* 初始化速度解算器 */
void foc_speed_est_init(foc_speed_est_t *est, const foc_speed_est_cfg_t *cfg);

/* 重置内部跟踪状态（如切环、飞车启动或故障恢复时调用） */
void foc_speed_est_reset(foc_speed_est_t *est, foc_real_t init_angle, foc_real_t init_speed);

/* 快环周期推进（零浮点指令），输入测量角 [0, 2*pi) (rad) 与步长 dt (s)，返回估计角速度 (rad/s) */
foc_real_t foc_speed_est_step(foc_speed_est_t *est, foc_real_t meas_angle, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SPEED_EST_H */
