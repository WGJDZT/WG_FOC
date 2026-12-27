/*
 * kpcd_protocol.h - KPCD Rev4.4 串口协议帧层与端口路由接口（基于 CDBUS/CDNET L0）
 *
 * 模块分工：
 *  - kpcd_protocol.h/.c：帧收发重组、Modbus CRC-16、端口 0x01/0x05/0x06/0x08/0x09/0x0A 路由、
 *                        条件查找随机延时回复与通讯超时看门狗
 *  - kpcd_regmap.h/.c  ：FOC Servo 寄存器表定义、只读稀疏默认表与电机双向同步
 */

#ifndef WG_FOC_PROTOCOL_H
#define WG_FOC_PROTOCOL_H

#include "comm/comm_if.h"
#include "comm/kpcd_regmap.h"
#include "comm/wg_cdnp.h"

#ifdef __cplusplus
extern "C" {
#endif

/* KPCD 帧长限制与常用地址/端口号 */
#define KPCD_MAX_PAYLOAD_LEN (251U)
#define KPCD_MAX_FRAME_LEN (258U)
#define KPCD_MAC_HOST_DEFAULT (0x00U)
#define KPCD_MAC_SLAVE_DEFAULT (0xFEU)
#define KPCD_MAC_BROADCAST (0xFFU)

#define KPCD_PORT_INFO (0x01U)
#define KPCD_PORT_REG (0x05U)
#define KPCD_PORT_QXCHG (0x06U)
#define KPCD_PORT_IAP (0x08U)
#define KPCD_PORT_DBG_PRINT (0x09U)
#define KPCD_PORT_DBG_WAVE (0x0AU)

/* 端口 0x05 寄存器读写子命令 */
#define KPCD_REG_CMD_READ (0x00U)
#define KPCD_REG_CMD_READ_DFT (0x01U)
#define KPCD_REG_CMD_WRITE (0x20U)
#define KPCD_REG_CMD_WRITE_NR (0xA0U)

/* 端口 0x08 IAP 子命令 */
#define KPCD_IAP_CMD_READ (0x00U)
#define KPCD_IAP_CMD_CAL_CRC (0x10U)
#define KPCD_IAP_CMD_WRITE (0x20U)
#define KPCD_IAP_CMD_ERASE (0x2FU)
#define KPCD_IAP_CMD_WRITE_NR (0xA0U)

typedef struct {
	foc_comm_if_t comm;
	kpcd_hooks_t hooks;
	kpcd_regmap_t regmap;
	wg_cdnp_ctx_t cdnp; /* WG-CDNP v2 协议扩展上下文（0x10..0x14 端口与 0x0500+ SI 寄存器） */

	uint8_t mac;	       /* 本机单播地址（默认 0xFE） */
	uint8_t multicast_mac; /* 可选组播地址（0xFF 表示未启用） */
	uint8_t host_mac;      /* 最近一次通信的主机地址（默认 0x00） */
	bool port05_muted;     /* 端口 01 条件查找未命中时静音端口 05 */
	char info_str[96];     /* 端口 01 返回的设备身份信息字符串 */

	/* 端口 01 条件查找（0x10）随机延时回复状态（中环仅倒计时，慢环发包，零中断发送） */
	volatile bool search_reply_pending;
	uint8_t search_reply_mac;
	uint8_t search_reply_port;
	volatile uint32_t search_delay_ms;

	/* 接收流帧重组缓冲区 */
	uint8_t rx_buf[FOC_COMM_RX_BUF_SIZE];
	size_t rx_len;

	/* 通讯超时看门狗计数 (ms) */
	volatile uint32_t comm_idle_ms;
} foc_protocol_t;

/* 计算 Modbus CRC-16（委托公共 foc_crc16_modbus） */
uint16_t kpcd_crc16(const uint8_t *data, size_t len);

/* 初始化 KPCD Rev4.4 + WG-CDNP v2 协议栈与默认 FOC Servo 寄存器表 */
void foc_protocol_init(foc_protocol_t *proto, foc_comm_if_t comm, foc_motor_t *motor);

/* 绑定可选磁编/线性霍尔实例，使能 bias_encoder 与 hall_* 寄存器联动 */
void foc_protocol_set_encoder(foc_protocol_t *proto, foc_encoder_t *enc);
void foc_protocol_set_linear_hall(foc_protocol_t *proto, foc_linear_hall_t *lh);

/* 设置端口 01 返回的设备信息字符串 */
void foc_protocol_set_info(foc_protocol_t *proto, const char *info_str);

/* 绑定 IAP Flash、保存配置、重启与校准回调 */
void foc_protocol_set_hooks(foc_protocol_t *proto, const kpcd_hooks_t *hooks);

/* 绑定 WG-CDNP v2 扩展钩子（异步校准 RPC、DRV8323 SPI 诊断与动态波形配置） */
void foc_protocol_set_cdnp_hooks(foc_protocol_t *proto, const wg_cdnp_hooks_t *hooks);

/* 设置快/中环频率与传感器类型元数据，供端口 0x10 能力自发现与陷波/死区换算使用 */
void foc_protocol_set_loop_meta(foc_protocol_t *proto, uint32_t fast_hz, uint32_t medium_hz,
				uint8_t elec_sensor_type, uint16_t hw_rev);

/* 记录快环 ISR 实际执行耗时 (us)，实时上报至端口 0x13 DIAG 与 0x073C */
void foc_protocol_record_isr_us(foc_protocol_t *proto, uint16_t elapsed_us);

/* 直接喂入接收字节流（适用于 DMA 环形缓冲或单元测试） */
void foc_protocol_feed_bytes(foc_protocol_t *proto, const uint8_t *data, size_t len);

/* 慢环轮询：同步实时遥测寄存器并处理收到的 KPCD / WG-CDNP 帧 */
void foc_protocol_poll(foc_protocol_t *proto);

/* 推进延时回复与通讯超时看门狗计时（建议在 1 kHz 中环调用） */
void foc_protocol_tick_ms(foc_protocol_t *proto, uint32_t elapsed_ms);

/* 端口 0x09：向主机上报调试打印文本（dbg_en != 0 时生效） */
void kpcd_send_debug_print(foc_protocol_t *proto, const char *text);

/* 端口 0x0A：向主机上报波形调试数据包（dbg_raw_en != 0 时生效） */
void kpcd_send_waveform(foc_protocol_t *proto, uint8_t wave_index, const uint8_t *payload,
			size_t payload_len);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_PROTOCOL_H */
