/*
 * lqr.h - 独立 LQR / LQI（线性二次调节器/积分器）状态空间控制器积木
 *
 * 支持两种用法：
 *  1. 直接配置状态反馈增益 K（K_pos, K_vel, K_int, K_acc_ff）；
 *  2. 基于物理对象参数（转动惯量 J、粘滞阻尼 B、转矩常数 Kt）与权重矩阵 (Q, R)，
 *     在初始化阶段离线求解精确离散代数黎卡提方程（DARE）自动生成最优反馈增益 K；
 *  3. 运行期在线步进全路径仅使用 foc_real_t 原语，定点模式下零浮点指令。
 */

#ifndef WG_FOC_LQR_H
#define WG_FOC_LQR_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 电机机械轴一阶动力学物理参数：J * d(w)/dt + B * w = Kt * iq */
typedef struct {
	float inertia_j; /* 折算到电机轴的转动惯量 J (kg*m^2) */
	float damping_b; /* 粘滞阻尼系数 B (N*m*s/rad，可为 0) */
	float kt;	 /* 转矩常数 Kt = 1.5 * pole_pairs * flux_linkage (N*m/A) */
} foc_lqr_plant_t;

/* 位置环三态 LQI 权重：状态 x = [e_pos, e_vel, int(e_pos)]^T，控制 u = iq */
typedef struct {
	float q_pos; /* 位置误差权重 (> 0) */
	float q_vel; /* 速度误差权重 (>= 0) */
	float q_int; /* 位置积分权重 (>= 0，为 0 退化为纯 PD-LQR) */
	float r_iq;  /* 控制能量（q 轴电流）惩罚权重 (> 0) */
} foc_lqr_pos_weights_t;

/* 速度环二态 LQI 权重：状态 x = [e_vel, int(e_vel)]^T，控制 u = iq */
typedef struct {
	float q_vel; /* 速度误差权重 (> 0) */
	float q_int; /* 速度积分权重 (>= 0，消除恒定负载静差) */
	float r_iq;  /* 控制能量惩罚权重 (> 0) */
} foc_lqr_speed_weights_t;

/* 三态位置 LQI 状态反馈控制器 */
typedef struct {
	foc_real_t k_pos;     /* 位置误差反馈增益 K_theta (A/rad) */
	foc_real_t k_vel;     /* 速度误差反馈增益 K_omega (A/(rad/s)) */
	foc_real_t k_int;     /* 位置积分反馈增益 K_i (A/(rad*s)) */
	foc_real_t k_acc_ff;  /* 轨迹加速度前馈增益 J/Kt (A/(rad/s^2)) */
	foc_real_t out_min;   /* 输出电流下限 (A) */
	foc_real_t out_max;   /* 输出电流上限 (A) */
	foc_real_t speed_max; /* 位置阶跃进给速度软限幅 (rad/s) */
	foc_real_t int_zone; /* 积分分离窗口 (rad, >0 时仅在 |e_pos|<=int_zone 内积分以消超调) */
	foc_real_t int_iq;   /* 积分项等效电流状态 (A，防 IQ20 溢出) */
	foc_real_t last_out; /* 上一次输出电流 (A) */
} foc_lqr_pos_t;

/* 二态速度 LQI 状态反馈控制器 */
typedef struct {
	foc_real_t k_vel;    /* 速度误差反馈增益 K_omega (A/(rad/s)) */
	foc_real_t k_int;    /* 速度积分反馈增益 K_i (A/rad) */
	foc_real_t out_min;  /* 输出电流下限 (A) */
	foc_real_t out_max;  /* 输出电流上限 (A) */
	foc_real_t int_iq;   /* 积分项等效电流状态 (A) */
	foc_real_t last_out; /* 上一次输出电流 (A) */
} foc_lqr_speed_t;

/* 初始化与重置 */
void foc_lqr_pos_init(foc_lqr_pos_t *lqr, foc_real_t k_pos, foc_real_t k_vel, foc_real_t k_int,
		      foc_real_t out_min, foc_real_t out_max, foc_real_t speed_max);
void foc_lqr_pos_reset(foc_lqr_pos_t *lqr);
void foc_lqr_pos_set_gains(foc_lqr_pos_t *lqr, foc_real_t k_pos, foc_real_t k_vel, foc_real_t k_int,
			   foc_real_t k_acc_ff);
void foc_lqr_pos_set_limits(foc_lqr_pos_t *lqr, foc_real_t out_min, foc_real_t out_max);

void foc_lqr_speed_init(foc_lqr_speed_t *lqr, foc_real_t k_vel, foc_real_t k_int,
			foc_real_t out_min, foc_real_t out_max);
void foc_lqr_speed_reset(foc_lqr_speed_t *lqr);
void foc_lqr_speed_set_gains(foc_lqr_speed_t *lqr, foc_real_t k_vel, foc_real_t k_int);
void foc_lqr_speed_set_limits(foc_lqr_speed_t *lqr, foc_real_t out_min, foc_real_t out_max);

/*
 * 离线离散代数黎卡提方程（DARE）最优增益自整定（仅初始化/调参时调用，不进入 ISR）：
 *  - 根据机械惯量 J、阻尼 B、转矩常数 Kt 与二次型权重 (Q, R) 在采样周期 dt_s 下精确离散化并求解 K
 */
foc_err_t foc_lqr_design_pos_dare(foc_lqr_pos_t *lqr, const foc_lqr_plant_t *plant,
				  const foc_lqr_pos_weights_t *weights, float dt_s);
foc_err_t foc_lqr_design_speed_dare(foc_lqr_speed_t *lqr, const foc_lqr_plant_t *plant,
				    const foc_lqr_speed_weights_t *weights, float dt_s);

/* 在线步进计算（快/中环零浮点指令），返回最优 q 轴目标电流 Iq_ref (A) */
foc_real_t foc_lqr_pos_step(foc_lqr_pos_t *lqr, foc_real_t pos_err, foc_real_t vel_ref,
			    foc_real_t vel_fbk, foc_real_t acc_ref, foc_real_t iq_ff,
			    foc_real_t dt);
foc_real_t foc_lqr_speed_step(foc_lqr_speed_t *lqr, foc_real_t vel_ref, foc_real_t vel_fbk,
			      foc_real_t iq_ff, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_LQR_H */
