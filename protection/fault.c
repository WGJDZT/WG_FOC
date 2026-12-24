/*
 * fault.c - 故障位图管理器实现
 */

#include "protection/fault.h"

/**
 * foc_fault_init() - 初始化故障位图管理器并设置默认致命故障掩码
 * @mgr: 故障管理器结构体指针（NULL 时直接返回）
 */
void foc_fault_init(foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return;
	mgr->active_flags = FOC_FAULT_NONE;
	mgr->latched_flags = FOC_FAULT_NONE;
	mgr->fatal_mask = FOC_FAULT_OVER_CURRENT | FOC_FAULT_OVER_CURRENT_SLOW |
			  FOC_FAULT_HW_BREAK | FOC_FAULT_OVER_VOLTAGE | FOC_FAULT_UNDER_VOLTAGE |
			  FOC_FAULT_OVER_TEMP_MOS | FOC_FAULT_OVER_TEMP_MOTOR | FOC_FAULT_STALL |
			  FOC_FAULT_SENSOR_INVALID | FOC_FAULT_OBSERVER_LOST |
			  FOC_FAULT_ADC_OFFSET | FOC_FAULT_DRV_FAULT | FOC_FAULT_FOLLOW_ERR |
			  FOC_FAULT_PHASE_LOSS;
}

/**
 * foc_fault_raise() - 触发指定故障标志并同步锁存到历史故障位图
 * @mgr: 故障管理器结构体指针（NULL 时直接返回）
 * @flag: 待置位的故障标志位掩码
 */
void foc_fault_raise(foc_fault_mgr_t *mgr, foc_fault_flags_t flag)
{
	if (mgr == NULL)
		return;
	mgr->active_flags |= flag;
	mgr->latched_flags |= flag;
}

/**
 * foc_fault_clear_active() - 清除指定的当前活跃故障位（保留锁存故障位）
 * @mgr: 故障管理器结构体指针（NULL 时直接返回）
 * @flag: 待清除的活跃故障标志位掩码
 */
void foc_fault_clear_active(foc_fault_mgr_t *mgr, foc_fault_flags_t flag)
{
	if (mgr == NULL)
		return;
	mgr->active_flags &= ~flag;
}

/**
 * foc_fault_clear_all() - 清除所有当前活跃故障位与锁存故障位
 * @mgr: 故障管理器结构体指针（NULL 时直接返回）
 */
void foc_fault_clear_all(foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return;
	mgr->active_flags = FOC_FAULT_NONE;
	mgr->latched_flags = FOC_FAULT_NONE;
}

/**
 * foc_fault_has_fatal() - 查询故障管理器中是否存在已锁存的致命故障
 * @mgr: 故障管理器结构体指针
 *
 * Return: 存在命中 fatal_mask 的锁存故障时返回 true，否则（或 mgr 为 NULL 时）返回 false
 */
bool foc_fault_has_fatal(const foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return false;
	return ((mgr->latched_flags & mgr->fatal_mask) != FOC_FAULT_NONE);
}

/**
 * foc_fault_get_latched() - 获取当前所有已锁存的故障位图
 * @mgr: 故障管理器结构体指针
 *
 * Return: 已锁存的故障标志位图，mgr 为 NULL 时返回 FOC_FAULT_NONE
 */
foc_fault_flags_t foc_fault_get_latched(const foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return FOC_FAULT_NONE;
	return mgr->latched_flags;
}
