/*
 * kpcd_protocol.c - KPCD Rev4.4 串口协议帧解析与端口路由实现
 */

#include "comm/kpcd_protocol.h"
#include <string.h>
#include "core/math_util.h"

/**
 * kpcd_crc16() - 计算 KPCD 协议帧使用的 Modbus CRC16 校验值
 * @data: 待校验的字节数据指针
 * @len: 待校验的数据字节长度
 *
 * Return: 计算得到的 16 位 Modbus CRC 校验码
 */
uint16_t kpcd_crc16(const uint8_t *data, size_t len)
{
	return foc_crc16_modbus(data, len);
}

/**
 * kpcd_send_frame() - 组帧添加帧头与 Modbus CRC16 后通过底层通信接口发送 KPCD 帧
 * @p: 协议实例结构体指针
 * @dst_mac: 目标节点 MAC 地址（单播/组播/广播）
 * @src_port: 源端口号（有效低 7 位）
 * @dst_port: 目标端口号（有效低 7 位）
 * @payload: 有效载荷缓冲区指针（payload_len 为 0 时可为 NULL）
 * @payload_len: 有效载荷字节数（最大不超过 KPCD_MAX_PAYLOAD_LEN）
 */
static void kpcd_send_frame(foc_protocol_t *p, uint8_t dst_mac, uint8_t src_port, uint8_t dst_port,
			    const uint8_t *payload, size_t payload_len)
{
	uint8_t frame[KPCD_MAX_FRAME_LEN];
	size_t body_len;
	uint16_t crc;

	if (p == NULL || p->comm.ops == NULL || p->comm.ops->send == NULL)
		return;
	if (payload_len > KPCD_MAX_PAYLOAD_LEN)
		return;

	frame[0] = p->mac;
	frame[1] = dst_mac;
	frame[2] = (uint8_t)(payload_len + 2U);
	frame[3] = (uint8_t)(src_port & 0x7FU);
	frame[4] = (uint8_t)(dst_port & 0x7FU);
	if (payload != NULL && payload_len > 0U)
		memcpy(&frame[5], payload, payload_len);

	body_len = 5U + payload_len;
	crc = foc_crc16_modbus(frame, body_len);
	kpcd_wr_u16(&frame[body_len], crc);
	(void)p->comm.ops->send(p->comm.ctx, frame, body_len + 2U);
}

/**
 * kpcd_build_ret8() - 拼装寄存器读写应答的 8 位状态字节（含错误/告警高位标志）
 * @p: 协议实例结构体指针
 * @err_code: 低 4 位操作错误码（0 表示成功）
 *
 * Return: 合成后的 ret8 状态字节（bit7=故障标志，bit6=告警标志，bit3..0=错误码）
 */
static uint8_t kpcd_build_ret8(const foc_protocol_t *p, uint8_t err_code)
{
	uint8_t ret = (uint8_t)(err_code & 0x0FU);

	if (p->regmap.mem[KPCD_REG_ERROR_FLAG] != 0U || p->regmap.mem[KPCD_REG_ERROR_FLAG2] != 0U)
		ret |= 0x80U;
	if (p->regmap.mem[KPCD_REG_WARN_FLAG] != 0U)
		ret |= 0x40U;
	return ret;
}

/* ==================== 各功能端口处理函数 ==================== */

/**
 * handle_port_info() - 处理端口 0x01 基础信息查询与 0x10 条件查找（支持随机延时错峰回复）
 * @p: 协议实例结构体指针
 * @src_mac: 请求方源 MAC 地址
 * @src_port: 请求方源端口号
 * @payload: 请求载荷数据指针
 * @payload_len: 请求载荷字节长度
 */
static void handle_port_info(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			     const uint8_t *payload, size_t payload_len)
{
	if (payload_len == 0U) {
		p->port05_muted = false;
		p->search_reply_pending = false;
		kpcd_send_frame(p, src_mac, KPCD_PORT_INFO, src_port, (const uint8_t *)p->info_str,
				strlen(p->info_str));
		return;
	}

	if (payload[0] == 0x10U && payload_len >= 5U) {
		/* 格式：[0x10, max_time_16, mac_start, mac_end, "string"] */
		uint16_t max_time_ms = kpcd_rd_u16(&payload[1]);
		uint8_t mac_start = payload[3];
		uint8_t mac_end = payload[4];
		size_t str_len = payload_len - 5U;
		bool mac_match = (p->mac >= mac_start) && (p->mac <= mac_end);
		bool str_match = true;

		if (str_len > 0U) {
			char needle[64];
			size_t copy_len =
			    (str_len < sizeof(needle) - 1U) ? str_len : (sizeof(needle) - 1U);

			memcpy(needle, &payload[5], copy_len);
			needle[copy_len] = '\0';
			str_match = (strstr(p->info_str, needle) != NULL);
		}

		if (mac_match && str_match) {
			p->port05_muted = false;
			if (max_time_ms == 0U) {
				kpcd_send_frame(p, src_mac, KPCD_PORT_INFO, src_port,
						(const uint8_t *)p->info_str, strlen(p->info_str));
			} else {
				/* 基于设备唯一信息串哈希生成确定性伪随机延时，错开同地址冲突 */
				uint16_t hash = foc_crc16_modbus((const uint8_t *)p->info_str,
								 strlen(p->info_str));

				p->search_reply_mac = src_mac;
				p->search_reply_port = src_port;
				p->search_delay_ms = (uint32_t)(hash % max_time_ms);
				p->search_reply_pending = true;
			}
		} else {
			p->port05_muted = true;
			p->search_reply_pending = false;
		}
	}
}

/**
 * handle_port_reg() - 处理端口 0x05 寄存器读、读默认值、写与无回复写请求
 * @p: 协议实例结构体指针
 * @src_mac: 请求方源 MAC 地址
 * @src_port: 请求方源端口号
 * @payload: 请求载荷数据指针
 * @payload_len: 请求载荷字节长度
 */
static void handle_port_reg(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			    const uint8_t *payload, size_t payload_len)
{
	uint8_t subcmd;
	uint16_t offset;
	uint8_t resp[KPCD_MAX_PAYLOAD_LEN];

	if (p->port05_muted || payload_len < 3U)
		return;

	subcmd = payload[0];
	offset = kpcd_rd_u16(&payload[1]);
	kpcd_regmap_sync_from_motor(&p->regmap);

	if (subcmd == KPCD_REG_CMD_READ || subcmd == KPCD_REG_CMD_READ_DFT) {
		uint8_t rlen;

		if (payload_len < 4U)
			return;
		rlen = payload[3];
		if ((size_t)rlen + 1U > sizeof(resp)) {
			resp[0] = kpcd_build_ret8(p, 1U);
			kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, 1U);
			return;
		}
		if (offset >= WG_CDNP_EXT_REG_BASE) {
			uint8_t err =
			    wg_cdnp_reg_read(&p->regmap, &p->cdnp, offset,
					     subcmd == KPCD_REG_CMD_READ_DFT, &resp[1], rlen);

			resp[0] = kpcd_build_ret8(p, err);
			kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp,
					(err == 0U) ? ((size_t)rlen + 1U) : 1U);
			return;
		}
		if ((uint32_t)offset + (uint32_t)rlen > KPCD_REG_MEM_SIZE) {
			resp[0] = kpcd_build_ret8(p, 1U);
			kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, 1U);
			return;
		}
		resp[0] = kpcd_build_ret8(p, 0U);
		if (subcmd == KPCD_REG_CMD_READ)
			memcpy(&resp[1], &p->regmap.mem[offset], rlen);
		else
			kpcd_regmap_read_default(offset, &resp[1], rlen);
		kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, (size_t)rlen + 1U);
	} else if (subcmd == KPCD_REG_CMD_WRITE || subcmd == KPCD_REG_CMD_WRITE_NR) {
		size_t wlen = payload_len - 3U;
		uint8_t err = 0U;

		if (offset >= WG_CDNP_EXT_REG_BASE) {
			err = wg_cdnp_reg_write(&p->regmap, &p->cdnp, offset, &payload[3], wlen);
			if (subcmd == KPCD_REG_CMD_WRITE) {
				resp[0] = kpcd_build_ret8(p, err);
				kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, 1U);
			}
			return;
		}
		p->regmap.defer_post_ack = (subcmd == KPCD_REG_CMD_WRITE);
		if ((uint32_t)offset + wlen > KPCD_REG_MEM_SIZE) {
			err = 1U;
		} else if (wlen > 0U) {
			memcpy(&p->regmap.mem[offset], &payload[3], wlen);
			kpcd_regmap_apply_write(&p->regmap, offset, wlen);
		}
		if (subcmd == KPCD_REG_CMD_WRITE) {
			resp[0] = kpcd_build_ret8(p, err);
			kpcd_send_frame(p, src_mac, KPCD_PORT_REG, src_port, resp, 1U);
		}
		/* 应答发出后再切换新单播地址并生效硬件波特率/软复位，避免改参或重启吞掉 ACK */
		p->mac = p->regmap.mem[KPCD_REG_MAC];
		p->regmap.defer_post_ack = false;
		kpcd_regmap_flush_deferred(&p->regmap);
	}
}

/**
 * handle_port_qxchg() - 处理端口 0x06 单轴与多轴寄存器快速交换（qxchg）请求
 * @p: 协议实例结构体指针
 * @src_mac: 请求方源 MAC 地址
 * @src_port: 请求方源端口号（bit4 表示多轴模式，bit3 表示无回复标志）
 * @payload: 请求载荷数据指针
 * @payload_len: 请求载荷字节长度
 */
static void handle_port_qxchg(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			      const uint8_t *payload, size_t payload_len)
{
	bool is_multi = ((src_port & 0x10U) != 0U);
	bool no_reply = ((src_port & 0x08U) != 0U);
	const uint8_t *in_ptr = payload;
	size_t in_rem = payload_len;
	uint8_t resp[KPCD_MAX_PAYLOAD_LEN];
	size_t resp_len = 0U;
	uint8_t i;

	if (is_multi) {
		uint16_t m_off = kpcd_rd_u16(&p->regmap.mem[KPCD_REG_QXCHG_MCAST]);
		uint8_t m_len = p->regmap.mem[KPCD_REG_QXCHG_MCAST + 2U];

		if (m_len == 0U || (size_t)m_off + (size_t)m_len > payload_len) {
			if (!no_reply)
				kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, NULL, 0U);
			return;
		}
		in_ptr = &payload[m_off];
		in_rem = m_len;
	}

	/* 按 qxchg_set[4] 定义依次写入（支持部分写入） */
	for (i = 0U; i < 4U && in_rem > 0U; i++) {
		const uint8_t *entry = &p->regmap.mem[KPCD_REG_QXCHG_SET + (size_t)i * 4U];
		uint16_t reg_off = kpcd_rd_u16(entry);
		uint16_t reg_len = kpcd_rd_u16(entry + 2U);
		size_t chunk;

		if (reg_len == 0U)
			break;
		chunk = (in_rem < reg_len) ? in_rem : reg_len;
		if ((uint32_t)reg_off + chunk > KPCD_REG_MEM_SIZE) {
			if (!no_reply)
				kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, NULL, 0U);
			return;
		}
		memcpy(&p->regmap.mem[reg_off], in_ptr, chunk);
		kpcd_regmap_apply_write(&p->regmap, reg_off, chunk);
		in_ptr += chunk;
		in_rem -= chunk;
	}

	if (no_reply)
		return;

	kpcd_regmap_sync_from_motor(&p->regmap);

	/* 按 qxchg_ret[5] 定义依次拼装返回遥测数据 */
	for (i = 0U; i < 5U; i++) {
		const uint8_t *entry = &p->regmap.mem[KPCD_REG_QXCHG_RET + (size_t)i * 4U];
		uint16_t reg_off = kpcd_rd_u16(entry);
		uint16_t reg_len = kpcd_rd_u16(entry + 2U);

		if (reg_len == 0U)
			break;
		if ((uint32_t)reg_off + (uint32_t)reg_len > KPCD_REG_MEM_SIZE ||
		    resp_len + (size_t)reg_len > sizeof(resp)) {
			kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, NULL, 0U);
			return;
		}
		memcpy(&resp[resp_len], &p->regmap.mem[reg_off], reg_len);
		resp_len += reg_len;
	}
	kpcd_send_frame(p, src_mac, KPCD_PORT_QXCHG, src_port, resp, resp_len);
}

/**
 * handle_port_iap() - 处理端口 0x08 IAP Flash 擦除、写入、读取与流式 CRC16 校验请求
 * @p: 协议实例结构体指针
 * @src_mac: 请求方源 MAC 地址
 * @src_port: 请求方源端口号
 * @payload: 请求载荷数据指针
 * @payload_len: 请求载荷字节长度
 */
static void handle_port_iap(foc_protocol_t *p, uint8_t src_mac, uint8_t src_port,
			    const uint8_t *payload, size_t payload_len)
{
	uint8_t subcmd;
	uint32_t addr;
	uint8_t resp[KPCD_MAX_PAYLOAD_LEN];

	if (payload_len < 5U)
		return;
	subcmd = payload[0];
	addr = kpcd_rd_u32(&payload[1]);

	if (subcmd == KPCD_IAP_CMD_ERASE && payload_len >= 9U) {
		uint32_t elen = kpcd_rd_u32(&payload[5]);
		foc_err_t err = (p->hooks.flash_erase != NULL)
				    ? p->hooks.flash_erase(p->hooks.ctx, addr, elen)
				    : FOC_ERR_UNSUPPORTED;

		resp[0] = (err == FOC_OK) ? 0U : 1U;
		kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
	} else if (subcmd == KPCD_IAP_CMD_WRITE || subcmd == KPCD_IAP_CMD_WRITE_NR) {
		size_t wlen = payload_len - 5U;
		foc_err_t err = (p->hooks.flash_write != NULL)
				    ? p->hooks.flash_write(p->hooks.ctx, addr, &payload[5], wlen)
				    : FOC_ERR_UNSUPPORTED;

		if (subcmd == KPCD_IAP_CMD_WRITE) {
			resp[0] = (err == FOC_OK) ? 0U : 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
		}
	} else if (subcmd == KPCD_IAP_CMD_READ && payload_len >= 6U) {
		uint8_t rlen = payload[5];
		foc_err_t err;

		if ((size_t)rlen + 1U > sizeof(resp) || p->hooks.flash_read == NULL) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
			return;
		}
		err = p->hooks.flash_read(p->hooks.ctx, addr, &resp[1], rlen);
		if (err != FOC_OK) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
		} else {
			resp[0] = 0U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp,
					(size_t)rlen + 1U);
		}
	} else if (subcmd == KPCD_IAP_CMD_CAL_CRC && payload_len >= 9U) {
		uint32_t rem = kpcd_rd_u32(&payload[5]);
		uint32_t cur = addr;
		uint16_t crc = 0xFFFFU;
		uint8_t chunk[64];

		if (p->hooks.flash_read == NULL) {
			resp[0] = 1U;
			kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
			return;
		}
		while (rem > 0U) {
			size_t n = (rem > sizeof(chunk)) ? sizeof(chunk) : (size_t)rem;

			if (p->hooks.flash_read(p->hooks.ctx, cur, chunk, n) != FOC_OK) {
				resp[0] = 1U;
				kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 1U);
				return;
			}
			crc = foc_crc16_modbus_update(crc, chunk, n);
			cur += (uint32_t)n;
			rem -= (uint32_t)n;
		}
		resp[0] = 0U;
		kpcd_wr_u16(&resp[1], crc);
		kpcd_send_frame(p, src_mac, KPCD_PORT_IAP, src_port, resp, 3U);
	}
}

/* ==================== 帧分发与流式重组 ==================== */

/**
 * dispatch_frame() - 校验已通过 CRC 的完整帧地址与端口规则并路由至对应端口处理函数
 * @p: 协议实例结构体指针
 * @frame: 完整 KPCD 协议帧字节缓冲区指针
 */
static void dispatch_frame(foc_protocol_t *p, const uint8_t *frame)
{
	uint8_t src_mac = frame[0];
	uint8_t dst_mac = frame[1];
	uint8_t len = frame[2];
	uint8_t src_port = frame[3];
	uint8_t dst_port = frame[4];
	const uint8_t *payload = &frame[5];
	size_t payload_len = (size_t)len - 2U;
	bool addr_ok;

	addr_ok = (dst_mac == p->mac) || (dst_mac == KPCD_MAC_BROADCAST) ||
		  (p->multicast_mac != KPCD_MAC_BROADCAST && dst_mac == p->multicast_mac);
	if (!addr_ok)
		return;

	/* CDNET L0 端口规则：最高位保留为 0，源端口 >= 0x40，目标功能端口 < 0x40 */
	if ((src_port & 0x80U) != 0U || (dst_port & 0x80U) != 0U || src_port < 0x40U ||
	    dst_port >= 0x40U)
		return;

	p->host_mac = src_mac;
	p->comm_idle_ms = 0U;

	switch (dst_port) {
	case KPCD_PORT_INFO:
		handle_port_info(p, src_mac, src_port, payload, payload_len);
		break;
	case KPCD_PORT_REG:
		handle_port_reg(p, src_mac, src_port, payload, payload_len);
		break;
	case KPCD_PORT_QXCHG:
		handle_port_qxchg(p, src_mac, src_port, payload, payload_len);
		break;
	case KPCD_PORT_IAP:
		handle_port_iap(p, src_mac, src_port, payload, payload_len);
		break;
	case WG_CDNP_PORT_CAPABILITY: {
		uint8_t resp[WG_CDNP_CAPABILITY_LEN];
		size_t n = wg_cdnp_encode_capability(&p->cdnp, resp, sizeof(resp));

		if (n > 0U)
			kpcd_send_frame(p, src_mac, WG_CDNP_PORT_CAPABILITY, src_port, resp, n);
		break;
	}
	case WG_CDNP_PORT_RPC: {
		uint8_t resp[32];
		size_t n = wg_cdnp_handle_rpc(&p->regmap, &p->cdnp, payload, payload_len, resp,
					      sizeof(resp));

		if (n > 0U)
			kpcd_send_frame(p, src_mac, WG_CDNP_PORT_RPC, src_port, resp, n);
		break;
	}
	case WG_CDNP_PORT_BLOB: {
		uint8_t resp[KPCD_MAX_PAYLOAD_LEN];
		size_t n = wg_cdnp_handle_blob(&p->regmap, &p->cdnp, payload, payload_len, resp,
					       sizeof(resp));

		if (n > 0U)
			kpcd_send_frame(p, src_mac, WG_CDNP_PORT_BLOB, src_port, resp, n);
		break;
	}
	case WG_CDNP_PORT_DIAG: {
		uint8_t resp[WG_CDNP_DIAG_LEN];
		size_t n;

		kpcd_regmap_sync_from_motor(&p->regmap);
		n = wg_cdnp_encode_diag(&p->regmap, &p->cdnp, resp, sizeof(resp));
		if (n > 0U)
			kpcd_send_frame(p, src_mac, WG_CDNP_PORT_DIAG, src_port, resp, n);
		break;
	}
	case WG_CDNP_PORT_SYNC: {
		uint8_t resp[8];
		bool is_bcast = (dst_mac == KPCD_MAC_BROADCAST);
		size_t n = wg_cdnp_handle_sync(&p->regmap, &p->cdnp, is_bcast, payload, payload_len,
					       resp, sizeof(resp));

		if (n > 0U)
			kpcd_send_frame(p, src_mac, WG_CDNP_PORT_SYNC, src_port, resp, n);
		break;
	}
	default:
		break;
	}
}

/**
 * try_parse_rx_buffer() - 滑动解析接收缓冲区中的字节流，校验 CRC16 并分发完整帧
 * @p: 协议实例结构体指针
 */
static void try_parse_rx_buffer(foc_protocol_t *p)
{
	while (p->rx_len >= 7U) {
		uint8_t len = p->rx_buf[2];
		size_t total;
		uint16_t calc_crc, recv_crc;

		if (len < 2U || len > 253U) {
			memmove(p->rx_buf, &p->rx_buf[1], p->rx_len - 1U);
			p->rx_len--;
			continue;
		}
		total = (size_t)len + 5U;
		if (p->rx_len < total)
			break;

		calc_crc = foc_crc16_modbus(p->rx_buf, total - 2U);
		recv_crc = kpcd_rd_u16(&p->rx_buf[total - 2U]);
		if (calc_crc == recv_crc) {
			size_t rem = p->rx_len - total;

			dispatch_frame(p, p->rx_buf);
			if (rem > 0U)
				memmove(p->rx_buf, &p->rx_buf[total], rem);
			p->rx_len = rem;
		} else {
			memmove(p->rx_buf, &p->rx_buf[1], p->rx_len - 1U);
			p->rx_len--;
		}
	}
}

/* ==================== 公共 API ==================== */

/**
 * foc_protocol_init() - 初始化 KPCD Rev4.4 + WG-CDNP v2 协议栈实例、默认节点地址与寄存器表
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @comm: 底层通信收发接口句柄
 * @motor: 绑定的电机控制器实例指针
 */
void foc_protocol_init(foc_protocol_t *proto, foc_comm_if_t comm, foc_motor_t *motor)
{
	if (proto == NULL)
		return;
	memset(proto, 0, sizeof(*proto));
	proto->comm = comm;
	proto->mac = KPCD_MAC_SLAVE_DEFAULT;
	proto->multicast_mac = KPCD_MAC_BROADCAST;
	proto->host_mac = KPCD_MAC_HOST_DEFAULT;
	(void)strncpy(proto->info_str, "M: wgfoc; S: 00000001; HW: v1.0; BL: v1.0; SW: v2.0",
		      sizeof(proto->info_str) - 1U);
	kpcd_regmap_init(&proto->regmap, motor, &proto->hooks);
	wg_cdnp_init(&proto->cdnp);
}

/**
 * foc_protocol_set_encoder() - 为协议寄存器表绑定磁编码器传感器实例
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @enc: 磁编码器实例指针
 */
void foc_protocol_set_encoder(foc_protocol_t *proto, foc_encoder_t *enc)
{
	if (proto == NULL)
		return;
	proto->regmap.encoder = enc;
}

/**
 * foc_protocol_set_linear_hall() - 绑定线性霍尔传感器实例并同步三通道量程至寄存器表
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @lh: 线性霍尔传感器实例指针
 */
void foc_protocol_set_linear_hall(foc_protocol_t *proto, foc_linear_hall_t *lh)
{
	if (proto == NULL)
		return;
	proto->regmap.linear_hall = lh;
	if (lh != NULL) {
		kpcd_wr_u16(&proto->regmap.mem[KPCD_REG_HALL_A_RANGE], lh->cfg.range_a[0]);
		kpcd_wr_u16(&proto->regmap.mem[KPCD_REG_HALL_A_RANGE + 2U], lh->cfg.range_a[1]);
		kpcd_wr_u16(&proto->regmap.mem[KPCD_REG_HALL_B_RANGE], lh->cfg.range_b[0]);
		kpcd_wr_u16(&proto->regmap.mem[KPCD_REG_HALL_B_RANGE + 2U], lh->cfg.range_b[1]);
		kpcd_wr_u16(&proto->regmap.mem[KPCD_REG_HALL_C_RANGE], lh->cfg.range_c[0]);
		kpcd_wr_u16(&proto->regmap.mem[KPCD_REG_HALL_C_RANGE + 2U], lh->cfg.range_c[1]);
	}
}

/**
 * foc_protocol_set_info() - 设置端口 0x01 应答使用的设备型号与版本描述字符串
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @info_str: 以空字符结尾的设备信息字符串指针（NULL 时直接返回）
 */
void foc_protocol_set_info(foc_protocol_t *proto, const char *info_str)
{
	if (proto == NULL || info_str == NULL)
		return;
	(void)strncpy(proto->info_str, info_str, sizeof(proto->info_str) - 1U);
	proto->info_str[sizeof(proto->info_str) - 1U] = '\0';
}

/**
 * foc_protocol_set_hooks() - 注册协议层系统控制与 IAP Flash 操作回调钩子集
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @hooks: 回调钩子结构体指针（NULL 时直接返回）
 */
void foc_protocol_set_hooks(foc_protocol_t *proto, const kpcd_hooks_t *hooks)
{
	if (proto == NULL || hooks == NULL)
		return;
	proto->hooks = *hooks;
}

/**
 * foc_protocol_set_cdnp_hooks() - 注册 WG-CDNP v2 异步校准 RPC、DRV8323 SPI 与波形配置回调
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @hooks: WG-CDNP 扩展回调钩子结构体指针（NULL 时直接返回）
 */
void foc_protocol_set_cdnp_hooks(foc_protocol_t *proto, const wg_cdnp_hooks_t *hooks)
{
	if (proto == NULL || hooks == NULL)
		return;
	proto->cdnp.hooks = *hooks;
}

/**
 * foc_protocol_set_loop_meta() - 设置环路频率、电角度源类型与硬件版本号供能力自发现上报
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @fast_hz: 快环电流环执行频率 (Hz)
 * @medium_hz: 中环速度/位置环执行频率 (Hz)
 * @elec_sensor_type: 电角度源类型 (0=磁编, 1=线性霍尔)
 * @hw_rev: 硬件版本号（如 0x0431）
 */
void foc_protocol_set_loop_meta(foc_protocol_t *proto, uint32_t fast_hz, uint32_t medium_hz,
				uint8_t elec_sensor_type, uint16_t hw_rev)
{
	if (proto == NULL)
		return;
	if (fast_hz > 0UL)
		proto->cdnp.fast_loop_hz = fast_hz;
	if (medium_hz > 0UL)
		proto->cdnp.medium_loop_hz = medium_hz;
	proto->cdnp.elec_sensor_type = elec_sensor_type;
	proto->cdnp.hw_rev = hw_rev;
}

/**
 * foc_protocol_record_isr_us() - 记录快环中断耗时统计，供端口 0x13 DIAG 与 0x073C 上报
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 * @elapsed_us: 本拍快环 ISR 执行耗时 (us)
 */
void foc_protocol_record_isr_us(foc_protocol_t *proto, uint16_t elapsed_us)
{
	if (proto == NULL)
		return;
	wg_cdnp_record_isr_us(&proto->cdnp, elapsed_us);
}

/**
 * foc_protocol_feed_bytes() - 向协议栈接收缓冲区注入串口字节流并即时触发帧解析
 * @proto: 协议实例结构体指针
 * @data: 新接收到的字节数组指针
 * @len: 注入字节长度（0 时直接返回）
 */
void foc_protocol_feed_bytes(foc_protocol_t *proto, const uint8_t *data, size_t len)
{
	size_t idx = 0U;

	if (proto == NULL || data == NULL || len == 0U)
		return;
	while (idx < len) {
		size_t space = sizeof(proto->rx_buf) - proto->rx_len;
		size_t take;

		if (space == 0U) {
			proto->rx_len = 0U;
			space = sizeof(proto->rx_buf);
		}
		take = ((len - idx) < space) ? (len - idx) : space;
		memcpy(&proto->rx_buf[proto->rx_len], &data[idx], take);
		proto->rx_len += take;
		idx += take;
		try_parse_rx_buffer(proto);
	}
}

/**
 * foc_protocol_poll() - 在慢环轮询同步遥测寄存器、发送到期延时回包并拉取底层接收数据
 * @proto: 协议实例结构体指针（NULL 时直接返回）
 */
void foc_protocol_poll(foc_protocol_t *proto)
{
	uint8_t tmp[64];
	size_t n;

	if (proto == NULL)
		return;
	kpcd_regmap_sync_from_motor(&proto->regmap);

	/* 条件查找随机延时到期后在慢环主循环统一发送，避免在定时中断内操作串口 */
	if (proto->search_reply_pending && proto->search_delay_ms == 0U) {
		proto->search_reply_pending = false;
		kpcd_send_frame(proto, proto->search_reply_mac, KPCD_PORT_INFO,
				proto->search_reply_port, (const uint8_t *)proto->info_str,
				strlen(proto->info_str));
	}

	if (proto->comm.ops == NULL || proto->comm.ops->recv == NULL)
		return;
	{
		uint8_t rounds;

		for (rounds = 0U; rounds < 8U; rounds++) {
			n = proto->comm.ops->recv(proto->comm.ctx, tmp, sizeof(tmp));
			if (n == 0U)
				break;
			foc_protocol_feed_bytes(proto, tmp, n);
			if (n < sizeof(tmp))
				break;
		}
	}
}

/**
 * foc_protocol_tick_ms() - 推进协议毫秒时基（条件查找延时倒计时与通讯超时看门狗）
 * @proto: 协议实例结构体指针
 * @elapsed_ms: 本次流逝时间（单位：ms，0 时直接返回）
 */
void foc_protocol_tick_ms(foc_protocol_t *proto, uint32_t elapsed_ms)
{
	uint16_t tmo;

	if (proto == NULL || elapsed_ms == 0U)
		return;

	/* 仅推进端口 01 条件查找随机延时倒计时，实际回包由慢环 foc_protocol_poll 发出 */
	if (proto->search_reply_pending && proto->search_delay_ms > 0U) {
		if (proto->search_delay_ms <= elapsed_ms)
			proto->search_delay_ms = 0U;
		else
			proto->search_delay_ms -= elapsed_ms;
	}

	/* 推进通讯超时看门狗 */
	tmo = kpcd_rd_u16(&proto->regmap.mem[KPCD_REG_COMM_TMO]);
	if (tmo == 0U) {
		proto->comm_idle_ms = 0U;
		return;
	}
	proto->comm_idle_ms += elapsed_ms;
	if (proto->comm_idle_ms >= (uint32_t)tmo) {
		proto->regmap.mem[KPCD_REG_ERROR_FLAG2] |= (1U << 4);
		proto->regmap.mem[KPCD_REG_STATE] = KPCD_STATE_IDLE;
		if (proto->regmap.motor != NULL)
			foc_disable(proto->regmap.motor);
	}
}

/**
 * kpcd_send_debug_print() - 通过调试打印端口向主机上报文本日志（受 dbg_en 开关控制）
 * @proto: 协议实例结构体指针
 * @text: 以空字符结尾的调试文本字符串指针（超长按 KPCD_MAX_PAYLOAD_LEN 截断）
 */
void kpcd_send_debug_print(foc_protocol_t *proto, const char *text)
{
	size_t n;

	if (proto == NULL || text == NULL || proto->regmap.mem[KPCD_REG_DBG_EN] == 0U)
		return;
	n = strlen(text);
	if (n > KPCD_MAX_PAYLOAD_LEN)
		n = KPCD_MAX_PAYLOAD_LEN;
	kpcd_send_frame(proto, proto->host_mac, 0x40U, KPCD_PORT_DBG_PRINT, (const uint8_t *)text,
			n);
}

/**
 * kpcd_send_waveform() - 通过原始波形端口向主机上报指定通道组的二进制波形载荷
 * @proto: 协议实例结构体指针
 * @wave_index: 波形通道组索引（低 4 位有效，范围 0~15）
 * @payload: 波形数据载荷指针
 * @payload_len: 载荷字节长度（0 时直接返回）
 */
void kpcd_send_waveform(foc_protocol_t *proto, uint8_t wave_index, const uint8_t *payload,
			size_t payload_len)
{
	uint8_t src_port;

	if (proto == NULL || payload == NULL || payload_len == 0U ||
	    proto->regmap.mem[KPCD_REG_DBG_RAW_EN] == 0U)
		return;
	src_port = (uint8_t)(0x40U | (wave_index & 0x0FU));
	kpcd_send_frame(proto, proto->host_mac, src_port, KPCD_PORT_DBG_WAVE, payload, payload_len);
}
