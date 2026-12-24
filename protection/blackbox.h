/*
 * blackbox.h - 故障黑匣子循环录波器（快环零浮点录制，致命故障前 75% + 后 25% 自动冻结）
 *
 * 工程用途：
 *  在脱机或未接上位机现场偶发过流、过压、断相或无感失步时，持续在环形缓冲区中保留故障前后的
 *  关键电气与机械状态快照；触发致命故障后自动完成余量后置采样并冻结，供事后通过串口/KPCD 导出
 *  按时间正序排列的完整“案发现场”波形。
 */

#ifndef WG_FOC_BLACKBOX_H
#define WG_FOC_BLACKBOX_H

#include "core/types.h"
#include "protection/fault.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	FOC_BB_ARMED = 0, /* 正常循环录波待命态 */
	FOC_BB_TRIGGERED, /* 已捕获致命故障，正在录完故障后余量帧 */
	FOC_BB_FROZEN	  /* 录波已冻结，等待上位机读取并手动重装待命 */
} foc_blackbox_state_t;

/* 单帧黑匣子快环快照（零浮点原样存储，32 字节对齐） */
typedef struct {
	foc_real_t id;
	foc_real_t iq;
	foc_real_t ud;
	foc_real_t uq;
	foc_real_t v_bus;
	foc_real_t elec_angle;
	foc_real_t mech_speed;
	foc_fault_flags_t fault_flags;
} foc_blackbox_frame_t;

typedef struct {
	foc_blackbox_frame_t ring[FOC_BLACKBOX_DEPTH];
	foc_blackbox_state_t state;
	uint16_t decimation;  /* 录波降采样分频（每 N 拍快环录 1 帧，默认 1） */
	uint16_t tick_cnt;    /* 分频计数器 */
	uint16_t wr_idx;      /* 下一写入槽位索引 */
	uint16_t valid_count; /* 当前缓冲区内有效帧数 [0, FOC_BLACKBOX_DEPTH] */
	uint16_t post_trigger_frames; /* 故障触发后继续录制的帧数（默认 25% 深度） */
	uint16_t post_remain;	      /* 触发后剩余待录帧数 */
	foc_fault_flags_t trigger_fault; /* 触发冻结时的故障位图快照 */
} foc_blackbox_t;

void foc_blackbox_init(foc_blackbox_t *bb, uint16_t decimation, uint16_t post_trigger_frames);
void foc_blackbox_rearm(foc_blackbox_t *bb);

/* 快环录波入口（零浮点、零阻塞）：故障触发后自动续录 post_trigger_frames 帧并冻结 */
void foc_blackbox_record(foc_blackbox_t *bb, const foc_telemetry_t *tel,
			 foc_fault_flags_t fault_flags, bool has_fatal_fault);

/* 按时间正序（0 为最早帧）读取录波快照，返回 true 表示读取有效 */
bool foc_blackbox_read(const foc_blackbox_t *bb, uint16_t chronological_idx,
		       foc_blackbox_frame_t *out);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BLACKBOX_H */
