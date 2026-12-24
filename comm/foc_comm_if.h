/*
 * foc_comm_if.h - 与传输介质解耦的通信底层抽象接口（UART DMA / USB CDC / CAN）
 */

#ifndef WG_FOC_COMM_IF_H
#define WG_FOC_COMM_IF_H

#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	/* 非阻塞发送字节流，返回已入队字节数 */
	size_t (*send)(void *ctx, const uint8_t *data, size_t len);
	/* 非阻塞接收字节流，返回实际读取字节数 */
	size_t (*recv)(void *ctx, uint8_t *buf, size_t max_len);
} foc_comm_ops_t;

typedef struct {
	void *ctx;
	const foc_comm_ops_t *ops;
} foc_comm_if_t;

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_COMM_IF_H */
