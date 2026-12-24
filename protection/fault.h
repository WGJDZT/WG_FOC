/*
 * fault.h - 故障位图管理、锁存与复位策略
 */

#ifndef WG_FOC_FAULT_H
#define WG_FOC_FAULT_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 故障标志位定义 */
#define FOC_FAULT_NONE (0x00000000UL)
#define FOC_FAULT_OVER_CURRENT (1UL << 0)	/* 快速瞬时过流保护 */
#define FOC_FAULT_HW_BREAK (1UL << 1)		/* 硬件刹车触发 */
#define FOC_FAULT_OVER_VOLTAGE (1UL << 2)	/* 母线过压保护 */
#define FOC_FAULT_UNDER_VOLTAGE (1UL << 3)	/* 母线欠压保护 */
#define FOC_FAULT_OVER_TEMP_MOS (1UL << 4)	/* 功率管过温 */
#define FOC_FAULT_OVER_TEMP_MOTOR (1UL << 5)	/* 电机过温 */
#define FOC_FAULT_STALL (1UL << 6)		/* 堵转保护 */
#define FOC_FAULT_SENSOR_INVALID (1UL << 7)	/* 传感器异常/掉线 */
#define FOC_FAULT_OBSERVER_LOST (1UL << 8)	/* 无感观测器失步 */
#define FOC_FAULT_ADC_OFFSET (1UL << 9)		/* ADC 零偏异常 */
#define FOC_FAULT_CALIB_FAILED (1UL << 10)	/* 自校准失败 */
#define FOC_FAULT_DRV_FAULT (1UL << 11)		/* 预驱芯片报错 */
#define FOC_FAULT_OVER_CURRENT_SLOW (1UL << 12) /* 慢速持续过流保护 */
#define FOC_FAULT_FOLLOW_ERR (1UL << 13)	/* 位置规划跟随超差 */
#define FOC_FAULT_PHASE_LOSS (1UL << 14)	/* 三相电流不平衡/断相保护 */

typedef uint32_t foc_fault_flags_t;

typedef struct {
	foc_fault_flags_t active_flags;	 /* 当前实时有效故障位 */
	foc_fault_flags_t latched_flags; /* 锁存故障位（需显式清除） */
	foc_fault_flags_t fatal_mask;	 /* 立即封锁 PWM 输出的致命故障掩码 */
} foc_fault_mgr_t;

void foc_fault_init(foc_fault_mgr_t *mgr);
void foc_fault_raise(foc_fault_mgr_t *mgr, foc_fault_flags_t flag);
void foc_fault_clear_active(foc_fault_mgr_t *mgr, foc_fault_flags_t flag);
void foc_fault_clear_all(foc_fault_mgr_t *mgr);
bool foc_fault_has_fatal(const foc_fault_mgr_t *mgr);
foc_fault_flags_t foc_fault_get_latched(const foc_fault_mgr_t *mgr);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_FAULT_H */
