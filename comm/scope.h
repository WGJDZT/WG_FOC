/*
 * scope.h - 兼容 VOFA+ JustFloat 格式的高速实时波形上报模块（快环零浮点）
 */

#ifndef WG_FOC_SCOPE_H
#define WG_FOC_SCOPE_H

#include "comm/comm_if.h"
#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_comm_if_t comm;
	uint16_t decimation; /* 降采样分频比：每 N 次快环采集 1 帧 */
	uint16_t tick_cnt;
	/* 无锁单生产者（快环）-单消费者（慢环）环形队列，快环零浮点不阻塞 */
	foc_real_t ring[FOC_SCOPE_RING_DEPTH][FOC_SCOPE_MAX_CHANNELS];
	uint8_t ring_ch[FOC_SCOPE_RING_DEPTH];
	volatile uint32_t wr_idx; /* 快环写游标（仅生产者修改） */
	volatile uint32_t rd_idx; /* 慢环读游标（仅消费者修改） */
	uint32_t dropped_frames;  /* 队列满丢帧诊断计数 */
} foc_scope_t;

void foc_scope_init(foc_scope_t *scope, foc_comm_if_t comm, uint16_t decimation);

/* 在快环中写入一帧原始通道快照（无锁、无阻塞、零浮点、零 I/O） */
void foc_scope_capture(foc_scope_t *scope, const foc_real_t *values, uint8_t count);

/* 在慢环主循环中批量出队、转为 IEEE-754 float 并发送 VOFA+ JustFloat 帧 */
void foc_scope_flush(foc_scope_t *scope);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SCOPE_H */
