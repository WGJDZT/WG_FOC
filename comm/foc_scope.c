/*
 * foc_scope.c - VOFA+ JustFloat 波形上报实现（浮点转换延迟至慢环）
 */

#include "foc_scope.h"
#include <string.h>

#if FOC_ENABLE_SCOPE

/* VOFA+ JustFloat 固定帧尾标识：{0x00, 0x00, 0x80, 0x7F} */
static const uint8_t k_vofa_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

void foc_scope_init(foc_scope_t *scope, foc_comm_if_t comm, uint16_t decimation)
{
	if (scope == NULL)
		return;
	memset(scope, 0, sizeof(*scope));
	scope->comm = comm;
	scope->decimation = (decimation > 0U) ? decimation : 10U;
}

void foc_scope_capture(foc_scope_t *scope, const foc_real_t *values, uint8_t count)
{
	uint8_t n, i;

	if (scope == NULL || values == NULL || count == 0U)
		return;
	scope->tick_cnt++;
	if (scope->tick_cnt < scope->decimation)
		return;
	scope->tick_cnt = 0U;

	/* 若上一帧尚未由慢环发送完成则丢弃本帧，避免数据撕裂 */
	if (scope->frame_ready)
		return;

	n = (count > FOC_SCOPE_MAX_CHANNELS) ? FOC_SCOPE_MAX_CHANNELS : count;
	for (i = 0U; i < n; i++)
		scope->snapshot[i] = values[i];
	scope->num_channels = n;
	scope->frame_ready = true;
}

void foc_scope_flush(foc_scope_t *scope)
{
	if (scope == NULL || !scope->frame_ready)
		return;
	if (scope->comm.ops != NULL && scope->comm.ops->send != NULL) {
		uint8_t pkt[FOC_SCOPE_MAX_CHANNELS * sizeof(float) + sizeof(k_vofa_tail)];
		uint8_t i;
		size_t offset = 0U;

		for (i = 0U; i < scope->num_channels; i++) {
			float fval = FOC_TO_FLOAT(scope->snapshot[i]);

			memcpy(&pkt[offset], &fval, sizeof(fval));
			offset += sizeof(fval);
		}
		memcpy(&pkt[offset], k_vofa_tail, sizeof(k_vofa_tail));
		(void)scope->comm.ops->send(scope->comm.ctx, pkt, offset + sizeof(k_vofa_tail));
	}
	scope->frame_ready = false;
}

#else
typedef int foc_scope_disabled_t;
#endif /* FOC_ENABLE_SCOPE */
