/*
 * foc_monitor.h - 实时安全监测（过流、过压/欠压、过温、堵转与传感器健康）
 */

#ifndef WG_FOC_MONITOR_H
#define WG_FOC_MONITOR_H

#include "foc_fault.h"
#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t i_over_limit;     /* 瞬时相电流过流阈值 (A, 0 关闭) */
	uint16_t i_over_debounce;    /* 连续超限快环次数后触发保护 */
	foc_real_t v_bus_max;	     /* 母线过压阈值 (V, 0 关闭) */
	foc_real_t v_bus_min;	     /* 母线欠压阈值 (V, 0 关闭) */
	foc_real_t temp_mos_max;     /* 功率管过温阈值 (deg C, 0 关闭) */
	foc_real_t temp_motor_max;   /* 电机绕组过温阈值 (deg C, 0 关闭) */
	foc_real_t stall_current_th; /* 堵转判定电流阈值 (A) */
	foc_real_t stall_speed_th;   /* 堵转判定低速阈值 (rad/s) */
	foc_real_t stall_time_s;     /* 连续堵转触发时长 (s, 0 关闭) */
} foc_monitor_cfg_t;

typedef struct {
	foc_monitor_cfg_t cfg;
	uint16_t oc_count;
	uint16_t ov_count;
	uint16_t uv_count;
	foc_real_t stall_timer_s;
} foc_monitor_t;

void foc_monitor_default_cfg(foc_monitor_cfg_t *cfg);
void foc_monitor_init(foc_monitor_t *mon, const foc_monitor_cfg_t *cfg);
void foc_monitor_reset(foc_monitor_t *mon);

/* 快环监测：三相瞬时过流去抖检测 */
void foc_monitor_fast_check(foc_monitor_t *mon, foc_fault_mgr_t *fault, const foc_abc_t *i_abc);

/* 中环监测：母线过/欠压、过温、堵转及传感器有效性检查 */
void foc_monitor_medium_check(foc_monitor_t *mon, foc_fault_mgr_t *fault,
			      const foc_telemetry_t *tel, bool sensor_valid, bool is_running,
			      foc_real_t dt);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_MONITOR_H */
