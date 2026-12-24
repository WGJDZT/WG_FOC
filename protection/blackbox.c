/*
 * blackbox.c - 故障黑匣子循环录波器实现（兼容浮点与 IQ20 定点，快环零浮点）
 */

#include "protection/blackbox.h"
#include <string.h>

#if FOC_ENABLE_BLACKBOX

/**
 * foc_blackbox_init() - 初始化故障黑匣子循环录波器并进入待命录波状态
 * @bb: 黑匣子录波器实例指针
 * @decimation: 快环录波降采样分频比（0 时默认按 1 处理）
 * @post_trigger_frames: 故障触发后继续录制的帧数（0 时默认取队列深度的 25%）
 */
void foc_blackbox_init(foc_blackbox_t *bb, uint16_t decimation, uint16_t post_trigger_frames)
{
	uint16_t default_post = (uint16_t)(FOC_BLACKBOX_DEPTH / 4U);

	if (bb == NULL)
		return;
	memset(bb, 0, sizeof(*bb));
	bb->decimation = (decimation > 0U) ? decimation : 1U;
	if (post_trigger_frames == 0U)
		bb->post_trigger_frames = (default_post > 0U) ? default_post : 1U;
	else if (post_trigger_frames >= (uint16_t)FOC_BLACKBOX_DEPTH)
		bb->post_trigger_frames = (uint16_t)(FOC_BLACKBOX_DEPTH - 1U);
	else
		bb->post_trigger_frames = post_trigger_frames;
	bb->state = FOC_BB_ARMED;
}

/**
 * foc_blackbox_rearm() - 解除冻结状态、清空历史缓存并重新进入待命循环录波
 * @bb: 黑匣子录波器实例指针
 */
void foc_blackbox_rearm(foc_blackbox_t *bb)
{
	if (bb == NULL)
		return;
	bb->state = FOC_BB_ARMED;
	bb->tick_cnt = 0U;
	bb->wr_idx = 0U;
	bb->valid_count = 0U;
	bb->post_remain = 0U;
	bb->trigger_fault = FOC_FAULT_NONE;
}

/**
 * foc_blackbox_record() - 在快环中录制一帧遥测快照并在致命故障时启动后置窗口冻结
 * @bb: 黑匣子录波器实例指针
 * @tel: 当前电机实时遥测结构体指针
 * @fault_flags: 当前锁存故障位图
 * @has_fatal_fault: 当前是否已触发致命故障标志
 */
void foc_blackbox_record(foc_blackbox_t *bb, const foc_telemetry_t *tel,
			 foc_fault_flags_t fault_flags, bool has_fatal_fault)
{
	foc_blackbox_frame_t *slot;

	if (bb == NULL || tel == NULL || bb->state == FOC_BB_FROZEN)
		return;

	/* 致命故障首拍立即进入触发态，不受降采样分频跳过影响，确保精准捕获故障沿 */
	if (bb->state == FOC_BB_ARMED && has_fatal_fault) {
		bb->state = FOC_BB_TRIGGERED;
		bb->trigger_fault = fault_flags;
		bb->post_remain = bb->post_trigger_frames;
		bb->tick_cnt = 0U;
	} else {
		bb->tick_cnt++;
		if (bb->tick_cnt < bb->decimation)
			return;
		bb->tick_cnt = 0U;
	}

	slot = &bb->ring[bb->wr_idx];
	slot->id = tel->i_dq.d;
	slot->iq = tel->i_dq.q;
	slot->ud = tel->u_dq.d;
	slot->uq = tel->u_dq.q;
	slot->v_bus = tel->v_bus;
	slot->elec_angle = tel->elec_angle;
	slot->mech_speed = tel->mech_speed;
	slot->fault_flags = fault_flags;

	bb->wr_idx = (uint16_t)((bb->wr_idx + 1U) % (uint16_t)FOC_BLACKBOX_DEPTH);
	if (bb->valid_count < (uint16_t)FOC_BLACKBOX_DEPTH)
		bb->valid_count++;

	if (bb->state == FOC_BB_TRIGGERED) {
		if (bb->post_remain > 0U)
			bb->post_remain--;
		if (bb->post_remain == 0U)
			bb->state = FOC_BB_FROZEN;
	}
}

/**
 * foc_blackbox_read() - 按时间正序读取黑匣子录波缓冲区中的指定帧
 * @bb: 黑匣子录波器只读实例指针
 * @chronological_idx: 时间正序索引（0 表示最早一帧，valid_count - 1 表示最新一帧）
 * @out: 输出帧结构体指针
 *
 * Return: true 表示索引有效并成功拷贝，false 表示越界或参数无效
 */
bool foc_blackbox_read(const foc_blackbox_t *bb, uint16_t chronological_idx,
		       foc_blackbox_frame_t *out)
{
	uint16_t start_idx, phys_idx;

	if (bb == NULL || out == NULL || chronological_idx >= bb->valid_count)
		return false;

	if (bb->valid_count < (uint16_t)FOC_BLACKBOX_DEPTH)
		start_idx = 0U;
	else
		start_idx = bb->wr_idx;

	phys_idx = (uint16_t)((start_idx + chronological_idx) % (uint16_t)FOC_BLACKBOX_DEPTH);
	*out = bb->ring[phys_idx];
	return true;
}

#else
typedef int foc_blackbox_disabled_t;
#endif /* FOC_ENABLE_BLACKBOX */
