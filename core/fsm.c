/*
 * fsm.c - FOC 电机运行状态机实现（兼容浮点与定点）
 */

#include "core/fsm.h"
#include "core/math_util.h"

/**
 * foc_fsm_default_cfg() - 填充 FOC 状态机的默认对齐与无感开环启动配置
 * @cfg: 待初始化的状态机配置结构体指针
 */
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
	cfg->enable_flying_start = false;
	cfg->flying_start_time_s = FOC_R(0.02);
	cfg->flying_start_min_elec_speed = FOC_R(30.0);
}

/**
 * foc_fsm_init() - 初始化 FOC 运行状态机为 IDLE 状态并加载配置
 * @fsm: 待初始化的状态机实例指针
 * @cfg: 状态机配置指针（传 NULL 时使用默认配置）
 */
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

/**
 * foc_fsm_request_state() - 向状态机提交目标运行状态请求
 * @fsm: 状态机实例指针
 * @target: 请求切换的目标状态枚举值
 *
 * Return: FOC_OK 表示请求已接收，FOC_ERR_INVALID_ARG 表示指针为空，
 *         FOC_ERR_FAULT 表示当前处于故障态且目标非 IDLE
 */
foc_err_t foc_fsm_request_state(foc_fsm_t *fsm, foc_state_t target)
{
	if (fsm == NULL)
		return FOC_ERR_INVALID_ARG;
	if (fsm->state == FOC_STATE_FAULT && target != FOC_STATE_IDLE)
		return FOC_ERR_FAULT;
	fsm->requested_state = target;
	return FOC_OK;
}

/**
 * foc_fsm_notify_calib_result() - 通知状态机当前离线校准已完成及其结果
 * @fsm: 状态机实例指针
 * @ok: true 表示校准成功，false 表示校准失败（将触发切入 FAULT）
 */
void foc_fsm_notify_calib_result(foc_fsm_t *fsm, bool ok)
{
	if (fsm == NULL)
		return;
	fsm->calib_done = true;
	fsm->calib_failed = !ok;
}

/**
 * foc_fsm_force_fault() - 立即强制状态机进入 FAULT 故障停机态
 * @fsm: 状态机实例指针
 */
void foc_fsm_force_fault(foc_fsm_t *fsm)
{
	if (fsm == NULL)
		return;
	fsm->state = FOC_STATE_FAULT;
	fsm->requested_state = FOC_STATE_FAULT;
	fsm->state_timer_s = FOC_ZERO;
}

/**
 * fsm_enter() - 执行内部状态迁移并复位状态计时器、校准标志与开环状态
 * @fsm: 状态机实例指针
 * @next: 即将进入的下一状态枚举值
 */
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

/**
 * foc_fsm_step() - 单步推进 FOC 运行状态机并处理故障、校准与启动迁移
 * @fsm: 状态机实例指针
 * @has_fatal_fault: 当前是否存在致命故障标志
 * @sensor_valid: 角度传感器或无感观测器是否已收敛有效
 * @dt: 本步时间步长 (s)，需大于 0
 *
 * Return: true 表示本步发生了状态切换，false 表示状态保持不变或参数无效
 */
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
#if FOC_ENABLE_FLYING_START
			if (fsm->cfg.enable_flying_start)
				fsm_enter(fsm, FOC_STATE_FLYING_START);
			else
#endif
			    if (fsm->cfg.use_sensorless_startup)
				fsm_enter(fsm, FOC_STATE_ALIGN);
			else
				fsm_enter(fsm, FOC_STATE_RUNNING);
		}
		break;

#if FOC_ENABLE_FLYING_START
	case FOC_STATE_FLYING_START:
		if (fsm->requested_state == FOC_STATE_IDLE) {
			fsm_enter(fsm, FOC_STATE_IDLE);
		} else if (fsm->state_timer_s >= fsm->cfg.flying_start_time_s) {
			if (sensor_valid && foc_abs(fsm->coasting_elec_speed) >=
						fsm->cfg.flying_start_min_elec_speed) {
				/* 飞车转速捕捉成功，跳过预定位与开环强拖直接无冲击切入闭环 */
				fsm_enter(fsm, FOC_STATE_RUNNING);
			} else if (fsm->cfg.use_sensorless_startup) {
				fsm_enter(fsm, FOC_STATE_ALIGN);
			} else {
				fsm_enter(fsm, FOC_STATE_RUNNING);
			}
		}
		break;
#endif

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
