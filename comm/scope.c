/*
 * scope.c - VOFA+ JustFloat 波形上报实现（浮点转换延迟至慢环）
 */

#include "comm/scope.h"
#include <string.h>

#if FOC_ENABLE_SCOPE

#define SCOPE_RING_MASK (FOC_SCOPE_RING_DEPTH - 1U)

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
	uint32_t wr, rd, slot;
	uint8_t n, i;

	if (scope == NULL || values == NULL || count == 0U)
		return;
	scope->tick_cnt++;
	if (scope->tick_cnt < scope->decimation)
		return;
	scope->tick_cnt = 0U;

	wr = scope->wr_idx;
	rd = scope->rd_idx;
	if ((wr - rd) >= FOC_SCOPE_RING_DEPTH) {
		scope->dropped_frames++;
		return;
	}

	slot = wr & SCOPE_RING_MASK;
	n = (count > FOC_SCOPE_MAX_CHANNELS) ? FOC_SCOPE_MAX_CHANNELS : count;
	for (i = 0U; i < n; i++)
		scope->ring[slot][i] = values[i];
	scope->ring_ch[slot] = n;
	scope->wr_idx = wr + 1U;
}

void foc_scope_flush(foc_scope_t *scope)
{
	uint32_t budget = FOC_SCOPE_RING_DEPTH;

	if (scope == NULL)
		return;

	while (budget > 0U && scope->rd_idx != scope->wr_idx) {
		uint32_t rd = scope->rd_idx;
		uint32_t slot = rd & SCOPE_RING_MASK;
		uint8_t n = scope->ring_ch[slot];

		if (scope->comm.ops != NULL && scope->comm.ops->send != NULL && n > 0U) {
			uint8_t pkt[FOC_SCOPE_MAX_CHANNELS * sizeof(float) + sizeof(k_vofa_tail)];
			uint8_t i;
			size_t offset = 0U;

			if (n > FOC_SCOPE_MAX_CHANNELS)
				n = FOC_SCOPE_MAX_CHANNELS;
			for (i = 0U; i < n; i++) {
				float fval = FOC_TO_FLOAT(scope->ring[slot][i]);

				memcpy(&pkt[offset], &fval, sizeof(fval));
				offset += sizeof(fval);
			}
			memcpy(&pkt[offset], k_vofa_tail, sizeof(k_vofa_tail));
			(void)scope->comm.ops->send(scope->comm.ctx, pkt,
						    offset + sizeof(k_vofa_tail));
		}
		scope->rd_idx = rd + 1U;
		budget--;
	}
}

#else
typedef int foc_scope_disabled_t;
#endif /* FOC_ENABLE_SCOPE */
