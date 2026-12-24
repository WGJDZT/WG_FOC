/*
 * path_hybrid_lqr.c - 混用 LQR 控制路径实现（外环全状态反馈 LQI + 内环 FOC 电流环）
 *                     仅在 FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR 时编译生效
 */

#include "control/ctrl_path.h"
#include <string.h>

#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR

/**
 * foc_ctrl_path_name() - 返回当前混用 LQR 控制路径的标识名
 *
 * Return: 指向静态字符串 "hybrid_lqr" 的只读指针
 */
const char *foc_ctrl_path_name(void)
{
	return "hybrid_lqr";
}

/**
 * foc_ctrl_path_init() - 初始化混用 LQR 控制路径的内环电流控制器与外环 LQI 控制器
 * @path: 控制路径实例指针
 * @param: 电机参数指针（用于自动整定电流环及设置电流/速度/电压限幅，可为 NULL）
 */
void foc_ctrl_path_init(foc_ctrl_path_t *path, const foc_motor_param_t *param)
{
	foc_real_t im, sm;

	if (path == NULL)
		return;
	memset(path, 0, sizeof(*path));

	im = (param != NULL && param->i_max > FOC_ZERO) ? param->i_max : FOC_R(10.0);
	sm = (param != NULL && param->speed_max > FOC_ZERO) ? param->speed_max : FOC_R(200.0);

	/* 内环保留高速 FOC d/q 电流闭环 */
	foc_current_loop_init(&path->current_loop);
	if (param != NULL) {
		foc_current_loop_auto_tune(&path->current_loop, param, FOC_R(500.0));
		if (param->v_max > FOC_ZERO)
			path->current_loop.v_abs_limit = param->v_max;
	}

	/* 外环初始化默认保守稳定的 LQI 增益，支持后续调用 foc_path_lqr_design_* 按实机惯量 DARE
	 * 精确整定 */
	foc_lqr_speed_init(&path->speed_lqr, FOC_R(0.18), FOC_R(2.5), -im, im);
	foc_lqr_pos_init(&path->pos_lqr, FOC_R(4.0), FOC_R(0.22), FOC_R(1.5), -im, im, sm);

	foc_ramp_init(&path->speed_ramp, FOC_ZERO, FOC_ZERO);
	foc_lpf_init(&path->speed_lpf, FOC_R(120.0), FOC_R(0.001));
	foc_traj_init(&path->traj, sm, foc_mul(sm, FOC_R(4.0)), foc_mul(sm, FOC_R(4.0)));
	path->pos_err = FOC_ZERO;
}

/**
 * foc_ctrl_path_reset_outer() - 按当前位置与转速无冲击复位外环速度/位置 LQI、斜坡、滤波与轨迹状态
 * @path: 控制路径实例指针
 * @cur_pos: 当前多圈机械位置指针
 * @cur_speed: 当前机械角速度（单位：rad/s）
 */
void foc_ctrl_path_reset_outer(foc_ctrl_path_t *path, const foc_pos_t *cur_pos,
			       foc_real_t cur_speed)
{
	if (path == NULL)
		return;
	foc_lqr_speed_reset(&path->speed_lqr);
	foc_lqr_pos_reset(&path->pos_lqr);
	path->speed_ramp.current = cur_speed;
	foc_lpf_reset(&path->speed_lpf, cur_speed);
	foc_traj_reset(&path->traj, cur_pos, cur_speed);
	path->pos_err = FOC_ZERO;
}

/**
 * foc_ctrl_path_reset() - 复位控制路径的全部内环电流控制器与外环 LQI 状态
 * @path: 控制路径实例指针
 * @cur_pos: 当前多圈机械位置指针
 * @cur_speed: 当前机械角速度（单位：rad/s）
 */
void foc_ctrl_path_reset(foc_ctrl_path_t *path, const foc_pos_t *cur_pos, foc_real_t cur_speed)
{
	if (path == NULL)
		return;
	foc_current_loop_reset(&path->current_loop);
	foc_ctrl_path_reset_outer(path, cur_pos, cur_speed);
}

/**
 * foc_ctrl_path_preload_current() - 飞车切环时预加载电流环反电势积分状态
 * @path: 控制路径实例指针
 * @param: 电机电气参数指针
 * @elec_speed: 当前捕获电角速度（单位：rad/s）
 */
void foc_ctrl_path_preload_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				   foc_real_t elec_speed)
{
	if (path == NULL)
		return;
	foc_current_loop_preload_bemf(&path->current_loop, param, elec_speed);
}

/**
 * foc_ctrl_path_auto_tune_current() - 按极零点对消法自整定内环 d/q 轴电流控制器增益
 * @path: 控制路径实例指针
 * @param: 电机电气参数指针
 * @bandwidth_hz: 目标电流环带宽（单位：Hz，需 > 0）
 */
void foc_ctrl_path_auto_tune_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				     foc_real_t bandwidth_hz)
{
	if (path == NULL)
		return;
	foc_current_loop_auto_tune(&path->current_loop, param, bandwidth_hz);
}

/**
 * foc_ctrl_path_step_current() - 执行单步快环 d/q 轴电流闭环计算
 * @path: 控制路径实例指针
 * @param: 电机参数指针（用于解耦前馈，可为 NULL）
 * @i_dq_ref: 目标 d/q 轴电流参考值指针（单位：A）
 * @i_dq_fbk: 实际 d/q 轴电流反馈值指针（单位：A）
 * @elec_speed: 当前电角速度（单位：rad/s）
 * @v_bus: 当前母线电压（单位：V）
 * @dt: 快环采样周期（单位：s，需 > 0）
 * @u_dq_out: 输出 d/q 轴电压矢量指令指针（单位：V）
 */
void foc_ctrl_path_step_current(foc_ctrl_path_t *path, const foc_motor_param_t *param,
				const foc_dq_t *i_dq_ref, const foc_dq_t *i_dq_fbk,
				foc_real_t elec_speed, foc_real_t v_bus, foc_real_t dt,
				foc_dq_t *u_dq_out)
{
	if (path == NULL)
		return;
	foc_current_loop_step(&path->current_loop, param, i_dq_ref, i_dq_fbk, elec_speed, v_bus, dt,
			      u_dq_out);
}

/**
 * foc_ctrl_path_step_speed() - 执行单步外环二态速度 LQI 闭环控制（含斜坡给定与反馈滤波）
 * @path: 控制路径实例指针
 * @speed_ref: 目标机械角速度参考值（单位：rad/s）
 * @speed_fbk: 实际机械角速度反馈值（单位：rad/s）
 * @dt: 中环采样周期（单位：s，需 > 0）
 *
 * Return: 目标 q 轴电流指令 Iq_ref（单位：A）；参数无效时返回 0
 */
foc_real_t foc_ctrl_path_step_speed(foc_ctrl_path_t *path, foc_real_t speed_ref,
				    foc_real_t speed_fbk, foc_real_t dt)
{
	foc_real_t ramped_ref, filt_fbk;

	if (path == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;
	path->pos_err = FOC_ZERO;
	ramped_ref = foc_ramp_step(&path->speed_ramp, speed_ref, dt);
	filt_fbk = foc_lpf_step(&path->speed_lpf, speed_fbk);
	return foc_lqr_speed_step(&path->speed_lqr, ramped_ref, filt_fbk, FOC_ZERO, dt);
}

/**
 * foc_ctrl_path_step_pos() - 执行单步外环多圈三态位置 LQI 全状态反馈控制
 * @path: 控制路径实例指针
 * @pos_ref: 目标多圈机械位置指针
 * @pos_fbk: 实际多圈机械位置反馈指针
 * @speed_fbk: 实际机械角速度反馈值（单位：rad/s）
 * @use_traj: 是否启用内部轨迹规划器并提供速度与加速度前馈参考
 * @dt: 中环采样周期（单位：s，需 > 0）
 *
 * Return: 目标 q 轴电流指令 Iq_ref（单位：A）；参数无效时返回 0
 */
foc_real_t foc_ctrl_path_step_pos(foc_ctrl_path_t *path, const foc_pos_t *pos_ref,
				  const foc_pos_t *pos_fbk, foc_real_t speed_fbk, bool use_traj,
				  foc_real_t dt)
{
	const foc_pos_t *active_ref = pos_ref;
	foc_real_t vel_ref = FOC_ZERO;
	foc_real_t acc_ref = FOC_ZERO;
	foc_real_t filt_fbk;

	if (path == NULL || pos_ref == NULL || pos_fbk == NULL || dt <= FOC_ZERO)
		return FOC_ZERO;

	if (use_traj && path->traj.enabled) {
		foc_traj_step(&path->traj, pos_ref, dt);
		active_ref = &path->traj.pos;
		vel_ref = path->traj.vel;
		acc_ref = path->traj.accel;
	}

	path->pos_err = foc_pos_diff_rad(active_ref, pos_fbk, FOC_POS_ERR_CLAMP);
	filt_fbk = foc_lpf_step(&path->speed_lpf, speed_fbk);
	return foc_lqr_pos_step(&path->pos_lqr, path->pos_err, vel_ref, filt_fbk, acc_ref, FOC_ZERO,
				dt);
}

/**
 * foc_ctrl_path_step_impedance() - 执行单步 MIT 风格位置/速度阻抗控制
 * @path: 控制路径实例指针
 * @pos_ref: 目标多圈机械位置指针
 * @pos_fbk: 实际多圈机械位置反馈指针
 * @speed_ref: 目标机械角速度参考值（单位：rad/s）
 * @speed_fbk: 实际机械角速度反馈值（单位：rad/s）
 * @kp: 虚拟刚度系数（单位：A/rad）
 * @kd: 虚拟阻尼系数（单位：A/(rad/s)）
 * @iq_ff: 前馈 q 轴电流偏置（单位：A）
 *
 * Return: 经位置 LQI 电流限幅后的目标 q 轴电流指令 Iq_ref（单位：A）；参数无效时返回 0
 */
foc_real_t foc_ctrl_path_step_impedance(foc_ctrl_path_t *path, const foc_pos_t *pos_ref,
					const foc_pos_t *pos_fbk, foc_real_t speed_ref,
					foc_real_t speed_fbk, foc_real_t kp, foc_real_t kd,
					foc_real_t iq_ff)
{
	foc_real_t filt_fbk, iq_cmd;

	if (path == NULL || pos_ref == NULL || pos_fbk == NULL)
		return FOC_ZERO;
	path->pos_err = foc_pos_diff_rad(pos_ref, pos_fbk, FOC_POS_ERR_CLAMP);
	filt_fbk = foc_lpf_step(&path->speed_lpf, speed_fbk);
	iq_cmd = iq_ff + foc_mul(kp, path->pos_err) + foc_mul(kd, speed_ref - filt_fbk);
	return foc_clamp(iq_cmd, path->pos_lqr.out_min, path->pos_lqr.out_max);
}

/**
 * foc_ctrl_path_get_traj() - 获取控制路径内置轨迹规划器的可写指针
 * @path: 控制路径实例指针
 *
 * Return: 轨迹规划器实例指针；path 为 NULL 时返回 NULL
 */
foc_traj_t *foc_ctrl_path_get_traj(foc_ctrl_path_t *path)
{
	return (path != NULL) ? &path->traj : NULL;
}

/**
 * foc_ctrl_path_get_traj_const() - 获取控制路径内置轨迹规划器的只读指针
 * @path: 控制路径实例指针
 *
 * Return: 轨迹规划器常量指针；path 为 NULL 时返回 NULL
 */
const foc_traj_t *foc_ctrl_path_get_traj_const(const foc_ctrl_path_t *path)
{
	return (path != NULL) ? &path->traj : NULL;
}

/**
 * foc_ctrl_path_get_pos_err() - 获取最近一次外环计算缓存的位置跟随误差
 * @path: 控制路径实例指针
 *
 * Return: 有界位置跟随误差（单位：rad）；path 为 NULL 时返回 0
 */
foc_real_t foc_ctrl_path_get_pos_err(const foc_ctrl_path_t *path)
{
	return (path != NULL) ? path->pos_err : FOC_ZERO;
}

/**
 * foc_ctrl_path_set_current_gains() - 设置内环 d 轴或 q 轴电流 PI 控制器增益
 * @path: 控制路径实例指针
 * @is_q_axis: true 设置 q 轴电流环增益，false 设置 d 轴电流环增益
 * @kp: 比例增益（单位：V/A）
 * @ki: 积分增益（单位：V/(A*s)）
 */
void foc_ctrl_path_set_current_gains(foc_ctrl_path_t *path, bool is_q_axis, foc_real_t kp,
				     foc_real_t ki)
{
	if (path == NULL)
		return;
	if (is_q_axis)
		foc_pid_set_gains(&path->current_loop.pid_iq, kp, ki, FOC_ZERO);
	else
		foc_pid_set_gains(&path->current_loop.pid_id, kp, ki, FOC_ZERO);
}

/**
 * foc_ctrl_path_get_current_gains() - 读取内环 d 轴或 q 轴电流 PI 控制器增益
 * @path: 控制路径实例指针
 * @is_q_axis: true 读取 q 轴电流环增益，false 读取 d 轴电流环增益
 * @kp: 输出比例增益指针（可为 NULL）
 * @ki: 输出积分增益指针（可为 NULL）
 */
void foc_ctrl_path_get_current_gains(const foc_ctrl_path_t *path, bool is_q_axis, foc_real_t *kp,
				     foc_real_t *ki)
{
	const foc_pid_t *pid;

	if (path == NULL)
		return;
	pid = is_q_axis ? &path->current_loop.pid_iq : &path->current_loop.pid_id;
	if (kp != NULL)
		*kp = pid->kp;
	if (ki != NULL)
		*ki = pid->ki;
}

/**
 * foc_ctrl_path_set_current_vlimit() - 设置内环电流控制器的绝对输出电压上限
 * @path: 控制路径实例指针
 * @v_abs_limit: 绝对电压上限（单位：V，0 表示仅受母线电压圆约束）
 */
void foc_ctrl_path_set_current_vlimit(foc_ctrl_path_t *path, foc_real_t v_abs_limit)
{
	if (path == NULL)
		return;
	path->current_loop.v_abs_limit = v_abs_limit;
}

/**
 * foc_ctrl_path_set_speed_gains() - 设置速度 LQI 反馈增益（通用调参接口适配）
 * @path: 控制路径实例指针
 * @kp: 映射为速度误差反馈增益 K_vel（单位：A/(rad/s)）
 * @ki: 映射为速度积分反馈增益 K_int（单位：A/rad）
 */
void foc_ctrl_path_set_speed_gains(foc_ctrl_path_t *path, foc_real_t kp, foc_real_t ki)
{
	if (path == NULL)
		return;
	/* 通用调参适配：仅更新速度 LQI 反馈矩阵 [K_vel, K_int]，避免误覆写已整定的位置阻尼 */
	foc_lqr_speed_set_gains(&path->speed_lqr, kp, ki);
}

/**
 * foc_ctrl_path_get_speed_gains() - 读取速度 LQI 反馈增益（通用调参接口适配）
 * @path: 控制路径实例指针
 * @kp: 输出速度误差反馈增益 K_vel 指针（可为 NULL）
 * @ki: 输出速度积分反馈增益 K_int 指针（可为 NULL）
 */
void foc_ctrl_path_get_speed_gains(const foc_ctrl_path_t *path, foc_real_t *kp, foc_real_t *ki)
{
	if (path == NULL)
		return;
	if (kp != NULL)
		*kp = path->speed_lqr.k_vel;
	if (ki != NULL)
		*ki = path->speed_lqr.k_int;
}

/**
 * foc_ctrl_path_set_current_limits() - 同步设置速度与位置 LQI 控制器的输出电流上下限
 * @path: 控制路径实例指针
 * @i_min: 目标电流下限（单位：A，需小于 i_max）
 * @i_max: 目标电流上限（单位：A）
 */
void foc_ctrl_path_set_current_limits(foc_ctrl_path_t *path, foc_real_t i_min, foc_real_t i_max)
{
	if (path == NULL || i_min >= i_max)
		return;
	foc_lqr_speed_set_limits(&path->speed_lqr, i_min, i_max);
	foc_lqr_pos_set_limits(&path->pos_lqr, i_min, i_max);
}

/**
 * foc_ctrl_path_set_pos_gains() - 设置位置 LQI 的刚度与积分增益（通用调参接口适配）
 * @path: 控制路径实例指针
 * @kp: 映射为位置误差反馈增益 K_pos（单位：A/rad）
 * @ki: 映射为位置积分反馈增益 K_int（单位：A/(rad*s)）
 */
void foc_ctrl_path_set_pos_gains(foc_ctrl_path_t *path, foc_real_t kp, foc_real_t ki)
{
	if (path == NULL)
		return;
	/* 通用调参适配：映射位置 LQI 的刚度增益 K_pos 与积分增益 K_int */
	path->pos_lqr.k_pos = kp;
	path->pos_lqr.k_int = ki;
}

/**
 * foc_ctrl_path_get_pos_gains() - 读取位置 LQI 的刚度与积分增益（通用调参接口适配）
 * @path: 控制路径实例指针
 * @kp: 输出位置误差反馈增益 K_pos 指针（可为 NULL）
 * @ki: 输出位置积分反馈增益 K_int 指针（可为 NULL）
 */
void foc_ctrl_path_get_pos_gains(const foc_ctrl_path_t *path, foc_real_t *kp, foc_real_t *ki)
{
	if (path == NULL)
		return;
	if (kp != NULL)
		*kp = path->pos_lqr.k_pos;
	if (ki != NULL)
		*ki = path->pos_lqr.k_int;
}

/**
 * foc_ctrl_path_set_pos_speed_limits() - 设置位置 LQI 阶跃进给速度软限幅
 * @path: 控制路径实例指针
 * @spd_min: 最小角速度限幅（单位：rad/s，需小于 spd_max）
 * @spd_max: 最大角速度限幅（单位：rad/s，取 |spd_min| 与 |spd_max| 较大值）
 */
void foc_ctrl_path_set_pos_speed_limits(foc_ctrl_path_t *path, foc_real_t spd_min,
					foc_real_t spd_max)
{
	foc_real_t abs_min, abs_max;

	if (path == NULL || spd_min >= spd_max)
		return;
	abs_min = foc_abs(spd_min);
	abs_max = foc_abs(spd_max);
	path->pos_lqr.speed_max = (abs_max > abs_min) ? abs_max : abs_min;
}

/**
 * foc_path_lqr_design_pos() - 基于物理参数与二次型权重为路径位置 LQI 离线求解 DARE 增益
 * @path: 混用 LQR 控制路径实例指针
 * @plant: 机械轴物理参数指针
 * @weights: 位置环 LQI 二次型权重指针
 * @dt_s: 位置环采样周期（单位：s，需 > 0）
 *
 * Return: 成功返回 FOC_OK；参数无效返回 FOC_ERR_INVALID_ARG；未收敛返回 FOC_ERR_TIMEOUT
 */
foc_err_t foc_path_lqr_design_pos(foc_path_hybrid_lqr_t *path, const foc_lqr_plant_t *plant,
				  const foc_lqr_pos_weights_t *weights, float dt_s)
{
	if (path == NULL)
		return FOC_ERR_INVALID_ARG;
	return foc_lqr_design_pos_dare(&path->pos_lqr, plant, weights, dt_s);
}

/**
 * foc_path_lqr_design_speed() - 基于物理参数与二次型权重为路径速度 LQI 离线求解 DARE 增益
 * @path: 混用 LQR 控制路径实例指针
 * @plant: 机械轴物理参数指针
 * @weights: 速度环 LQI 二次型权重指针
 * @dt_s: 速度环采样周期（单位：s，需 > 0）
 *
 * Return: 成功返回 FOC_OK；参数无效返回 FOC_ERR_INVALID_ARG；未收敛返回 FOC_ERR_TIMEOUT
 */
foc_err_t foc_path_lqr_design_speed(foc_path_hybrid_lqr_t *path, const foc_lqr_plant_t *plant,
				    const foc_lqr_speed_weights_t *weights, float dt_s)
{
	if (path == NULL)
		return FOC_ERR_INVALID_ARG;
	return foc_lqr_design_speed_dare(&path->speed_lqr, plant, weights, dt_s);
}

#else
typedef int foc_path_hybrid_lqr_disabled_t;
#endif /* FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR */
