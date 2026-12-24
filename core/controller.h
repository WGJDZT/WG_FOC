/*
 * controller.h - 单轴 FOC 顶层总控对象，聚合三环、补偿、状态机、保护与 HAL 接口
 */

#ifndef WG_FOC_CONTROLLER_H
#define WG_FOC_CONTROLLER_H

#include "control/ctrl_path.h"
#include "control/harmonic_pr.h"
#include "control/notch.h"
#include "core/comp.h"
#include "core/fsm.h"
#include "core/svpwm.h"
#include "core/types.h"
#include "hal/hal_adc.h"
#include "hal/hal_pwm.h"
#include "hal/hal_time.h"
#include "observer/sensor_if.h"
#include "protection/blackbox.h"
#include "protection/fault.h"
#include "protection/monitor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 快环校准钩子：在 ADC 零偏 / 电机辨识 / 编码器对齐状态下接管电压矢量输出 */
typedef void (*foc_calib_fast_hook_t)(void *calib_ctx, foc_state_t state,
				      const foc_telemetry_t *tel, foc_ab_t *u_ab_override,
				      bool *use_override, foc_real_t dt);

/* 中环校准钩子：在齿槽转矩扫描标定等位置闭环校准状态下推进目标位置 */
typedef void (*foc_calib_medium_hook_t)(void *calib_ctx, foc_state_t state,
					const foc_telemetry_t *tel, foc_pos_t *pos_override,
					bool *use_pos_override, foc_real_t dt);

/* 单轴控制器初始化参数包 */
typedef struct {
	foc_motor_param_t motor_param;
	foc_svpwm_cfg_t svpwm_cfg;
	foc_fsm_cfg_t fsm_cfg;
	foc_monitor_cfg_t monitor_cfg;
	foc_hal_pwm_t hal_pwm;
	foc_hal_adc_t hal_adc;
	foc_hal_time_t hal_time; /* 可选临界区锁接口（跨中断原子读写遥测/目标值） */
	foc_sensor_if_t sensor;
} foc_controller_cfg_t;

/* 单轴 FOC 运行时上下文对象 */
typedef struct {
	foc_motor_param_t param;
	foc_hal_pwm_t hal_pwm;
	foc_hal_adc_t hal_adc;
	foc_hal_time_t hal_time;
	foc_sensor_if_t sensor;

	foc_svpwm_cfg_t svpwm_cfg;
	foc_comp_t comp; /* 死区/静摩擦/齿槽转矩补偿上下文 */
	foc_ctrl_path_t ctrl; /* 编译期选定的控制算法路径实例（默认串级 PID，或混用 LQR 等） */
#if FOC_ENABLE_NOTCH
	foc_notch_t iq_notch[2]; /* 2 级级联机械谐振二阶陷波器（作用于外环输出 Iq_ref） */
#endif
#if FOC_ENABLE_HARMONIC_PR
	foc_harmonic_pr_t hpr_d; /* d 轴自适应频率谐波准谐振抑制器（默认关闭按需开启） */
	foc_harmonic_pr_t hpr_q; /* q 轴自适应频率谐波准谐振抑制器（默认关闭按需开启） */
#endif
	foc_fsm_t fsm;
	foc_fault_mgr_t fault;
	foc_monitor_t monitor;
#if FOC_ENABLE_BLACKBOX
	foc_blackbox_t blackbox; /* 故障黑匣子循环录波器（致命故障自动前 75%+后 25% 冻结） */
#endif

	/* 控制模式与目标值 */
	foc_ctrl_mode_t mode;
	foc_dq_t target_u_dq;
	foc_dq_t target_i_dq;
	foc_real_t target_speed; /* 目标机械角速度 (rad/s) */
	foc_pos_t target_pos;	 /* 目标多圈机械位置（圈数 + 单圈角，无溢出） */
	foc_real_t target_iq_ff; /* 阻抗模式前馈电流 Iq (A) */
	foc_real_t imp_kp;	 /* 阻抗模式刚度 (A/rad) */
	foc_real_t imp_kd;	 /* 阻抗模式阻尼 (A/(rad/s)) */
	foc_real_t openloop_v_mag;	/* 开环电压幅值 (V) */
	foc_real_t openloop_elec_speed; /* 开环电角速度 (rad/s) */
	foc_real_t openloop_angle;	/* 开环积分电角度 (rad) */

	/* 可选快/中环校准钩子 */
	foc_calib_fast_hook_t calib_hook;
	foc_calib_medium_hook_t calib_med_hook;
	void *calib_ctx;

	/* 运行态标志与遥测快照 */
	bool pwm_enabled;
	bool mode_changed; /* 运行态切换模式标记，触发中环无扰切换 */
	bool use_voltage_model; /* true=旁路电流 PI 环，使用电机稳态电压模型前馈直驱 */
#if FOC_ENABLE_RS_TEMP_COMP
	foc_real_t rs_nominal;	/* 标称参考温度下的定子相电阻 Rs0 (Ohm) */
	foc_real_t rs_temp_ref; /* Rs0 标定参考温度 (deg C，默认 25.0) */
	foc_real_t rs_effective; /* 经绕组温度在线补偿后的当前等效相电阻 Rs(T) (Ohm) */
#endif
	foc_telemetry_t tel;
} foc_motor_t;

void foc_controller_default_cfg(foc_controller_cfg_t *cfg);
foc_err_t foc_controller_init(foc_motor_t *m, const foc_controller_cfg_t *cfg);
void foc_controller_set_rs_nominal(foc_motor_t *m, foc_real_t rs_ohm, foc_real_t ref_temp_c);
foc_real_t foc_controller_get_rs_effective(const foc_motor_t *m);
/* 运行期切换电流 PI 闭环（false）或无电流环电机稳态电压模型前馈模式（true） */
void foc_controller_set_voltage_model(foc_motor_t *m, bool enable);

/* 临界区进入/退出（供慢环协议/应用层原子修改共享控制参数，未挂载 hal_time 时退化为空操作） */
uint32_t foc_controller_lock(const foc_motor_t *m);
void foc_controller_unlock(const foc_motor_t *m, uint32_t key);

/* 注册快/中环校准钩子 */
void foc_controller_set_calib_hook(foc_motor_t *m, foc_calib_fast_hook_t hook, void *ctx);
void foc_controller_set_calib_medium_hook(foc_motor_t *m, foc_calib_medium_hook_t hook, void *ctx);

/* 临界区原子读取实时遥测快照（防止慢环读取 mech_turns/mech_angle 时被快环撕裂） */
void foc_controller_get_telemetry(const foc_motor_t *m, foc_telemetry_t *out);

/* 快环调度入口（挂载到 PWM/ADC 注入中断，如 20 kHz） */
void foc_controller_fast_tick(foc_motor_t *m, foc_real_t dt);

/* 中环调度入口（挂载到 1 kHz ~ 4 kHz 定时器中断） */
void foc_controller_medium_tick(foc_motor_t *m, foc_real_t dt);

/* 用户控制 API（内置临界区保护） */
foc_err_t foc_enable(foc_motor_t *m);
void foc_disable(foc_motor_t *m);
foc_err_t foc_clear_fault(foc_motor_t *m);
foc_err_t foc_set_mode(foc_motor_t *m, foc_ctrl_mode_t mode);
void foc_set_target_voltage_dq(foc_motor_t *m, foc_real_t ud, foc_real_t uq);
void foc_set_target_iq(foc_motor_t *m, foc_real_t iq);
void foc_set_target_idq(foc_motor_t *m, foc_real_t id, foc_real_t iq);
void foc_set_target_speed(foc_motor_t *m, foc_real_t mech_rad_s);
void foc_set_target_pos(foc_motor_t *m, foc_real_t mech_rad);
void foc_set_target_pos_mt(foc_motor_t *m, const foc_pos_t *pos);
void foc_set_impedance(foc_motor_t *m, foc_real_t kp, foc_real_t kd, foc_real_t iq_ff);
void foc_set_openloop_voltage(foc_motor_t *m, foc_real_t v_mag, foc_real_t elec_rad_s);
#if FOC_ENABLE_NOTCH
/* 配置第 stage (0/1) 级机械谐振二阶陷波滤波器（内置临界区保护） */
foc_err_t foc_controller_set_notch(foc_motor_t *m, uint8_t stage, bool enable, float center_hz,
				   float q_factor, float sample_hz);
#endif
#if FOC_ENABLE_HARMONIC_PR
/* 配置 d/q 轴自适应频率谐波准谐振（Quasi-PR）电流抑制器（内置临界区保护） */
void foc_controller_set_harmonic_pr(foc_motor_t *m, bool enable, uint8_t harmonic_order,
				    foc_real_t kr, foc_real_t wc_rad_s, foc_real_t out_limit);
#endif
#if FOC_ENABLE_BLACKBOX
/* 重装故障黑匣子录波器（解除故障冻结并重新进入待命循环录波） */
void foc_controller_rearm_blackbox(foc_motor_t *m);
/* 按时间正序（0 为最早帧）读取故障黑匣子录波帧（内置临界区保护） */
bool foc_controller_read_blackbox(const foc_motor_t *m, uint16_t chronological_idx,
				  foc_blackbox_frame_t *out);
#endif

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_CONTROLLER_H */
