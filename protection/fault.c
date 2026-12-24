/*
 * fault.c - 故障位图管理器实现
 */

#include "protection/fault.h"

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
			  FOC_FAULT_ADC_OFFSET | FOC_FAULT_DRV_FAULT | FOC_FAULT_FOLLOW_ERR;
}

void foc_fault_raise(foc_fault_mgr_t *mgr, foc_fault_flags_t flag)
{
	if (mgr == NULL)
		return;
	mgr->active_flags |= flag;
	mgr->latched_flags |= flag;
}

void foc_fault_clear_active(foc_fault_mgr_t *mgr, foc_fault_flags_t flag)
{
	if (mgr == NULL)
		return;
	mgr->active_flags &= ~flag;
}

void foc_fault_clear_all(foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return;
	mgr->active_flags = FOC_FAULT_NONE;
	mgr->latched_flags = FOC_FAULT_NONE;
}

bool foc_fault_has_fatal(const foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return false;
	return ((mgr->latched_flags & mgr->fatal_mask) != FOC_FAULT_NONE);
}

foc_fault_flags_t foc_fault_get_latched(const foc_fault_mgr_t *mgr)
{
	if (mgr == NULL)
		return FOC_FAULT_NONE;
	return mgr->latched_flags;
}
