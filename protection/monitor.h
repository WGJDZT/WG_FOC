/*
 * monitor.h - 实时安全监测（快/慢过流、过压临时抑止、欠压、过温、堵转与跟随超差）
 */

#ifndef WG_FOC_MONITOR_H
#define WG_FOC_MONITOR_H

#include "protection/fault.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t i_over_limit;  /* 快速瞬时相电流过流阈值 (A, 0 关闭) */
	uint16_t i_over_debounce; /* 连续超限快环次数后触发快速过流 */
	foc_real_t i_slow_limit;  /* 慢速持续矢量过流阈值 (A, 0 关闭) */
	foc_real_t i_slow_time_s; /* 慢速过流持续触发时长 (s) */
	foc_real_t v_bus_max;	  /* 母线过压阈值 (V, 0 关闭) */
	foc_real_t
	    v_bus_regen_start; /* 再生制动限流起始母线电压 (V, 0 表示自动取 v_bus_max - 2V) */
	foc_real_t v_bus_min;	   /* 母线欠压阈值 (V, 0 关闭) */
	foc_real_t voltage_time_s; /* 母线过/欠压保护触发时长 (s) */
	foc_real_t temp_mos_max;   /* 功率管过温阈值 (deg C, 0 关闭) */
	foc_real_t temp_motor_max; /* 电机绕组过温阈值 (deg C, 0 关闭) */
	foc_real_t temp_derate_span; /* 温升软降额带宽 (deg C，默认 15 C，<=0 关闭软降额) */
	foc_real_t stall_current_th; /* 堵转判定电流阈值 (A) */
	foc_real_t stall_speed_th;   /* 堵转判定低速阈值 (rad/s) */
	foc_real_t stall_time_s;     /* 连续堵转触发时长 (s, 0 关闭) */
	foc_real_t tp_max_err;	     /* 规划位置最大跟随误差阈值 (rad, 0 关闭) */
	foc_real_t phase_unbal_limit; /* 三相电流零序和 |ia+ib+ic| 不平衡阈值 (A, 0 关闭) */
	foc_real_t phase_loss_time_s; /* 三相不平衡/断相持续触发时长 (s, 0 关闭) */
} foc_monitor_cfg_t;

typedef struct {
	foc_monitor_cfg_t cfg;
	uint16_t oc_count;
	foc_real_t ocp_slow_timer_s;
	foc_real_t ov_timer_s;
	foc_real_t uv_timer_s;
	foc_real_t stall_timer_s;
	foc_real_t phase_loss_timer_s;	 /* 三相不平衡/断相去抖计时器 (s) */
	foc_real_t thermal_derate_scale; /* 当前热降额电流缩放系数 [0.2, 1.0] */
	bool ov_temp_inhibit; /* 超压未达 voltage_time_s 前的临时关断/限能标志 */
} foc_monitor_t;

void foc_monitor_default_cfg(foc_monitor_cfg_t *cfg);
void foc_monitor_init(foc_monitor_t *mon, const foc_monitor_cfg_t *cfg);
void foc_monitor_reset(foc_monitor_t *mon);

/* 快环监测：三相瞬时过流去抖检测 */
void foc_monitor_fast_check(foc_monitor_t *mon, foc_fault_mgr_t *fault, const foc_abc_t *i_abc);

/* 中环监测：母线过/欠压、慢速过流、过温、堵转、跟踪超差与传感器有效性检查 */
void foc_monitor_medium_check(foc_monitor_t *mon, foc_fault_mgr_t *fault,
			      const foc_telemetry_t *tel, foc_real_t pos_follow_err,
			      bool sensor_valid, bool is_running, foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_MONITOR_H */
