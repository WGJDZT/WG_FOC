/*
 * path_hybrid_lqr.h - 控制路径 2：混用 LQR 路径（外环全状态反馈 LQI/LQR + 内环 FOC 电流环）
 *
 * 特点：
 *  - 内环保留高速 d/q 电流闭环（极零点自整定 + 解耦前馈 +
 * 圆形电压限幅），保障过流硬保护与补偿链路；
 *  - 外环由状态空间 LQI 控制器统一协调位置误差、速度阻尼、积分抗扰与轨迹加速度前馈，
 *    突破传统位置->速度串级双环带宽受限瓶颈，支持基于物理惯量/阻尼/转矩常数的 DARE 最优自整定。
 */

#ifndef WG_FOC_PATH_HYBRID_LQR_H
#define WG_FOC_PATH_HYBRID_LQR_H

#include "control/current_loop.h"
#include "control/lqr.h"
#include "core/math_util.h"
#include "core/traj.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_current_loop_t current_loop; /* 内环：d/q 轴 FOC 电流闭环 */
	foc_lqr_speed_t speed_lqr; /* 速度模式：二态 LQI（速度误差 + 速度积分） */
	foc_lqr_pos_t pos_lqr; /* 位置模式：三态 LQI（位置 + 速度阻尼 + 积分 + 加速度前馈） */
	foc_ramp_t speed_ramp; /* 速度模式斜坡限幅器 */
	foc_lpf_t speed_lpf;   /* 反馈机械角速度一阶低通滤波器 */
	foc_traj_t traj;    /* 公共无溢出多圈梯形轨迹规划器（含加速度输出） */
	foc_real_t pos_err; /* 最新有界位置跟踪误差 (rad) */
} foc_path_hybrid_lqr_t;

/* 混用 LQR 路径专属接口：基于电机机械参数与二次型权重离线 DARE 最优整定位置/速度状态反馈矩阵 K */
foc_err_t foc_path_lqr_design_pos(foc_path_hybrid_lqr_t *path, const foc_lqr_plant_t *plant,
				  const foc_lqr_pos_weights_t *weights, float dt_s);
foc_err_t foc_path_lqr_design_speed(foc_path_hybrid_lqr_t *path, const foc_lqr_plant_t *plant,
				    const foc_lqr_speed_weights_t *weights, float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PATH_HYBRID_LQR_H */
