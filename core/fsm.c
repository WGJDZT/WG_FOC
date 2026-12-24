/*
 * fsm.c - FOC 电机运行状态机实现（兼容浮点与定点）
 */

#include "core/fsm.h"
#include "core/math_util.h"

void foc_fsm_default_cfg(foc_fsm_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->align_voltage = FOC_R(1.5);
	cfg->align_time_s = FOC_R(0.25);
	cfg->openloop_iq = FOC_R(2.0);
	cfg->openloop_accel_elec = FOC_R(120.0);
	cfg->handover_elec_speed = FOC_R(60.0);
	cfg->use_sensorless_startup = false;
}

void foc_fsm_init(foc_fsm_t *fsm, const foc_fsm_cfg_t *cfg)
{
	if (fsm == NULL)
		return;
	if (cfg != NULL)
		fsm->cfg = *cfg;
	else
		foc_fsm_default_cfg(&fsm->cfg);
	fsm->state = FOC_STATE_IDLE;
	fsm->requested_state = FOC_STATE_IDLE;
	fsm->state_timer_s = FOC_ZERO;
	fsm->openloop_angle = FOC_ZERO;
	fsm->openloop_speed = FOC_ZERO;
	fsm->calib_done = false;
	fsm->calib_failed = false;
}

foc_err_t foc_fsm_request_state(foc_fsm_t *fsm, foc_state_t target)
{
	if (fsm == NULL)
		return FOC_ERR_INVALID_ARG;
	if (fsm->state == FOC_STATE_FAULT && target != FOC_STATE_IDLE)
		return FOC_ERR_FAULT;
	fsm->requested_state = target;
	return FOC_OK;
}

void foc_fsm_notify_calib_result(foc_fsm_t *fsm, bool ok)
{
	if (fsm == NULL)
		return;
	fsm->calib_done = true;
	fsm->calib_failed = !ok;
}

void foc_fsm_force_fault(foc_fsm_t *fsm)
{
	if (fsm == NULL)
		return;
	fsm->state = FOC_STATE_FAULT;
	fsm->requested_state = FOC_STATE_FAULT;
	fsm->state_timer_s = FOC_ZERO;
}

static void fsm_enter(foc_fsm_t *fsm, foc_state_t next)
{
	fsm->state = next;
	fsm->state_timer_s = FOC_ZERO;
	fsm->calib_done = false;
	fsm->calib_failed = false;
	if (next == FOC_STATE_ALIGN || next == FOC_STATE_OPENLOOP_START) {
		fsm->openloop_angle = FOC_ZERO;
		fsm->openloop_speed = FOC_ZERO;
	}
}

bool foc_fsm_step(foc_fsm_t *fsm, bool has_fatal_fault, bool sensor_valid, foc_real_t dt)
{
	foc_state_t prev;

	if (fsm == NULL || dt <= FOC_ZERO)
		return false;

	prev = fsm->state;

	/* 任何致命故障立即切入 FAULT 停机 */
	if (has_fatal_fault && fsm->state != FOC_STATE_FAULT) {
		fsm_enter(fsm, FOC_STATE_FAULT);
		fsm->requested_state = FOC_STATE_FAULT;
		return true;
	}

	fsm->state_timer_s += dt;

	switch (fsm->state) {
	case FOC_STATE_IDLE:
		if (fsm->requested_state == FOC_STATE_CALIB_OFFSET ||
		    fsm->requested_state == FOC_STATE_CALIB_MOTOR ||
		    fsm->requested_state == FOC_STATE_CALIB_ENCODER ||
		    fsm->requested_state == FOC_STATE_CALIB_ANTICOG ||
		    fsm->requested_state == FOC_STATE_ALIGN) {
			fsm_enter(fsm, fsm->requested_state);
		} else if (fsm->requested_state == FOC_STATE_RUNNING) {
			if (fsm->cfg.use_sensorless_startup)
				fsm_enter(fsm, FOC_STATE_ALIGN);
			else
				fsm_enter(fsm, FOC_STATE_RUNNING);
		}
		break;

	case FOC_STATE_CALIB_OFFSET:
	case FOC_STATE_CALIB_MOTOR:
	case FOC_STATE_CALIB_ENCODER:
	case FOC_STATE_CALIB_ANTICOG:
		if (fsm->requested_state == FOC_STATE_IDLE) {
			fsm_enter(fsm, FOC_STATE_IDLE);
		} else if (fsm->calib_done) {
			if (fsm->calib_failed) {
				fsm_enter(fsm, FOC_STATE_FAULT);
			} else {
				fsm->requested_state = FOC_STATE_IDLE;
				fsm_enter(fsm, FOC_STATE_IDLE);
			}
		}
		break;

	case FOC_STATE_ALIGN:
		if (fsm->requested_state == FOC_STATE_IDLE) {
			fsm_enter(fsm, FOC_STATE_IDLE);
		} else if (fsm->state_timer_s >= fsm->cfg.align_time_s) {
			if (fsm->requested_state == FOC_STATE_RUNNING &&
			    fsm->cfg.use_sensorless_startup) {
				fsm_enter(fsm, FOC_STATE_OPENLOOP_START);
			} else if (fsm->requested_state == FOC_STATE_RUNNING) {
				fsm_enter(fsm, FOC_STATE_RUNNING);
			} else {
				fsm->requested_state = FOC_STATE_IDLE;
				fsm_enter(fsm, FOC_STATE_IDLE);
			}
		}
		break;

	case FOC_STATE_OPENLOOP_START:
		if (fsm->requested_state == FOC_STATE_IDLE) {
			fsm_enter(fsm, FOC_STATE_IDLE);
		} else {
			fsm->openloop_speed += foc_mul(fsm->cfg.openloop_accel_elec, dt);
			if (fsm->openloop_speed >= fsm->cfg.handover_elec_speed && sensor_valid)
				fsm_enter(fsm, FOC_STATE_RUNNING);
		}
		break;

	case FOC_STATE_RUNNING:
		if (fsm->requested_state == FOC_STATE_IDLE)
			fsm_enter(fsm, FOC_STATE_IDLE);
		break;

	case FOC_STATE_FAULT:
		if (!has_fatal_fault && fsm->requested_state == FOC_STATE_IDLE)
			fsm_enter(fsm, FOC_STATE_IDLE);
		break;

	default:
		fsm_enter(fsm, FOC_STATE_FAULT);
		break;
	}

	return (fsm->state != prev);
}
