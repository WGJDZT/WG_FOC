/*
 * ctrl_path.h - 编译期可选控制算法路径统一契约头文件
 *
 * 架构说明：
 *  - 不同控制策略分文件独立实现（如 path_cascade_pid.c、path_hybrid_lqr.c，
 *    后续可扩展 path_adrc.c、path_mpc.c 等），由编译系统与 FOC_CTRL_PATH 宏择一链接；
 *  - 未选中的控制路径不进入 Flash、不占用 foc_motor_t RAM，且快/中环零虚函数调用开销；
 *  - 上层总控（core/controller.c）、KPCD 协议与电机应用层仅依赖本契约，与具体控制算法解耦。
 */

#ifndef WG_FOC_CTRL_PATH_H
#define WG_FOC_CTRL_PATH_H

#include "core/traj.h"
#include "core/types.h"

#if FOC_CTRL_PATH == FOC_CTRL_PATH_CASCADE_PID
#include "control/path_cascade_pid.h"
typedef foc_path_cascade_pid_t foc_ctrl_path_t;
#elif FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
#include "control/path_hybrid_lqr.h"
typedef foc_path_hybrid_lqr_t foc_ctrl_path_t;
#elif FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
#include "control/path_adrc.h"
typedef foc_path_adrc_t foc_ctrl_path_t;
#else
#error "不支持的 FOC_CTRL_PATH 配置，请选择 CASCADE_PID、HYBRID_LQR 或 ADRC"
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* 返回当前编译选中的控制路径标识名（如 "cascade_pid" / "hybrid_lqr"） */
const char *foc_ctrl_path_name(void);

/* 1. 生命周期管理 */
void foc_ctrl_path_init(foc_ctrl_path_t *path, const foc_motor_param_t *param);
void foc_ctrl_path_reset(foc_ctrl_path_t *path, const foc_pos_t *cur_pos, foc_real_t cur_speed);
void foc_ctrl_path_reset_outer(foc_ctrl_path_t *path, const foc_pos_t *cur_pos,
			       foc_real_t cur_speed);
void foc_ctrl_path_preload_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				   foc_real_t elec_speed);

/* 2. 内环（快环 20 kHz）：d/q 电流控制与极零点自整定 */
void foc_ctrl_path_auto_tune_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				     foc_real_t bandwidth_hz);
void foc_ctrl_path_step_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				const foc_dq_t *i_dq_ref, const foc_dq_t *i_dq_fbk,
				foc_real_t elec_speed, foc_real_t v_bus, foc_real_t dt,
				foc_dq_t *u_dq_out);

/* 3. 外环（中环 1~4 kHz）：速度、多圈位置与阻抗（MIT）控制（输出 q 轴目标电流 Iq_ref） */
foc_real_t foc_ctrl_path_step_speed(foc_ctrl_path_t *path, foc_real_t speed_ref,
				    foc_real_t speed_fbk, foc_real_t dt);
foc_real_t foc_ctrl_path_step_pos(foc_ctrl_path_t *path, const foc_pos_t *pos_ref,
				  const foc_pos_t *pos_fbk, foc_real_t speed_fbk, bool use_traj,
				  foc_real_t dt);
foc_real_t foc_ctrl_path_step_impedance(foc_ctrl_path_t *path, const foc_pos_t *pos_ref,
					const foc_pos_t *pos_fbk, foc_real_t speed_ref,
					foc_real_t speed_fbk, foc_real_t kp, foc_real_t kd,
					foc_real_t iq_ff);

/* 4. 轨迹规划器与跟随误差统一访问接口 */
foc_traj_t *foc_ctrl_path_get_traj(foc_ctrl_path_t *path);
const foc_traj_t *foc_ctrl_path_get_traj_const(const foc_ctrl_path_t *path);
foc_real_t foc_ctrl_path_get_pos_err(const foc_ctrl_path_t *path);

/* 5. 路径无关的通用调参与限幅适配接口（供 KPCD 协议寄存器与掉电参数表复用） */
void foc_ctrl_path_set_current_gains(foc_ctrl_path_t *path, bool is_q_axis, foc_real_t kp,
				     foc_real_t ki);
void foc_ctrl_path_get_current_gains(const foc_ctrl_path_t *path, bool is_q_axis, foc_real_t *kp,
				     foc_real_t *ki);
void foc_ctrl_path_set_current_vlimit(foc_ctrl_path_t *path, foc_real_t v_abs_limit);
void foc_ctrl_path_set_speed_gains(foc_ctrl_path_t *path, foc_real_t kp, foc_real_t ki);
void foc_ctrl_path_get_speed_gains(const foc_ctrl_path_t *path, foc_real_t *kp, foc_real_t *ki);
void foc_ctrl_path_set_current_limits(foc_ctrl_path_t *path, foc_real_t i_min, foc_real_t i_max);
void foc_ctrl_path_set_pos_gains(foc_ctrl_path_t *path, foc_real_t kp, foc_real_t ki);
void foc_ctrl_path_get_pos_gains(const foc_ctrl_path_t *path, foc_real_t *kp, foc_real_t *ki);
void foc_ctrl_path_set_pos_speed_limits(foc_ctrl_path_t *path, foc_real_t spd_min,
					foc_real_t spd_max);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CTRL_PATH_H */
