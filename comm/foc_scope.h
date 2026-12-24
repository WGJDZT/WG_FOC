/*
 * foc_scope.h - 兼容 VOFA+ JustFloat 格式的高速实时波形上报模块（快环零浮点）
 */

#ifndef WG_FOC_SCOPE_H
#define WG_FOC_SCOPE_H

#include "foc_comm_if.h"
#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_comm_if_t comm;
	uint16_t decimation; /* 降采样分频比：每 N 次快环采集 1 帧 */
	uint16_t tick_cnt;
	uint8_t num_channels;
	foc_real_t snapshot[FOC_SCOPE_MAX_CHANNELS]; /* 原始定/浮点快照，快环不作浮点转换 */
	volatile bool frame_ready;
} foc_scope_t;

void foc_scope_init(foc_scope_t *scope, foc_comm_if_t comm, uint16_t decimation);

/* 在快环中抓取通道原始快照（无阻塞、零浮点、零 I/O） */
void foc_scope_capture(foc_scope_t *scope, const foc_real_t *values, uint8_t count);

/* 在慢环主循环中转为 IEEE-754 float 并发送 VOFA+ JustFloat 帧 */
void foc_scope_flush(foc_scope_t *scope);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SCOPE_H */
