/*
 * bsp_wg_dual_r5_comm.h - WG Dual FOC R5 通信驱动与双轴共享总线 MAC 路由器接口
 *
 * 物理通信链路支持：
 *  1. USB-C (J5, CH343P -> USART6: PA11=TX MUX8, PA12=RX MUX8)
 *     最适合开箱即用连接 WG_FOC_Studio / 串口终端执行一键有感参数辨识与波形调试；
 *  2. RS-485 CDCTL01A (J1/J10 默认装贴 U6 @ SPI2: PB10/14/15, PB11=CD_CS, PC5=IRQ, 16 MHz Y2)
 *     通过 REG_FILTER=mac_a、REG_FILTER_M0=mac_b 使单颗 CDCTL01A 硬件同时接收双轴单播与 0xFF
 * 广播帧； 默认 115200 bps 直通 16 MHz 晶振，波特率 > 500 kbps 时自动启用片内 PLL 合成 100..150
 * MHz；
 *  3. RS-485 USART3 备选直连（去 U6 焊 R80-R82: PB10=TX MUX7, PB11=RX MUX7, PB15=DE）；
 *  4. 自定义 foc_comm_if_t 传输层（供 PC 单元测试或外挂无线/CAN-FD 透明通道使用）。
 *
 * 双轴单物理口无碰撞路由架构（bsp_wg_r5_bus_router_t）：
 *  - 在单一物理链路（USB-C 或 RS-485）上按 KPCD/WG-CDNP 帧头 dst_mac 自动分流：
 *    * dst_mac == mac[0] (默认 0x01) -> 投递至轴 A 协议栈；
 *    * dst_mac == mac[1] (默认 0x02) -> 投递至轴 B 协议栈；
 *    * dst_mac == 0xFF (全局广播)    -> 同时投递至轴 A 与轴 B（支持扫描发现、0x14 SYNC
 * 同步触发与急停）；
 *  - 两轴上行应答帧由路由器串行写入共享物理链路，避免字节交错。
 */

#ifndef WG_FOC_BSP_WG_DUAL_R5_COMM_H
#define WG_FOC_BSP_WG_DUAL_R5_COMM_H

#include "comm/comm_if.h"
#include "comm/kpcd_protocol.h"
#include "core/types.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* R5 物理总线选择 */
typedef enum {
	BSP_WG_R5_BUS_USB_USART6 = 0,	/* USB-C CH343P (USART6 PA11/PA12) */
	BSP_WG_R5_BUS_RS485_CDCTL = 1,	/* RS-485 CDCTL01A (SPI2 + 16 MHz Y2) */
	BSP_WG_R5_BUS_RS485_USART3 = 2, /* RS-485 USART3 备选直连 (R80-R82) */
	BSP_WG_R5_BUS_CUSTOM = 3	/* 外部自定义 foc_comm_if_t（如 PC 环回测试） */
} bsp_wg_r5_bus_mode_t;

/* CDCTL01A 16 MHz 晶振常量与默认双轴 MAC */
#define BSP_WG_R5_CDCTL_OSC_HZ (16000000UL)
#define BSP_WG_R5_CDCTL_CHIP_VER (0x10U)
#define BSP_WG_R5_DEFAULT_MAC_A (0x01U)
#define BSP_WG_R5_DEFAULT_MAC_B (0x02U)
#define BSP_WG_R5_DEFAULT_BAUD (115200UL)

/* 单轴虚拟 RX 环形缓冲容量（须容纳多帧连续请求） */
#ifndef BSP_WG_R5_ROUTER_RX_CAP
#define BSP_WG_R5_ROUTER_RX_CAP (512U)
#endif

/* CDCTL01A PLL 16 MHz 晶振分频计算结果 */
typedef struct {
	uint8_t n;     /* 输入预分频（实际 / (n + 2)） */
	uint16_t m;    /* VCO 倍频（实际 * (m + 2)） */
	uint8_t d;     /* 输出分频编码 (0->/1, 1->/2, 3->/4) */
	uint32_t freq; /* 实际系统时钟频率 (Hz) */
} bsp_wg_r5_cdctl_pll_t;

/* 总线路由器初始化配置 */
typedef struct {
	bsp_wg_r5_bus_mode_t mode;
	uint8_t mac_a;		  /* 轴 A 单播 MAC 地址（默认 0x01） */
	uint8_t mac_b;		  /* 轴 B 单播 MAC 地址（默认 0x02） */
	uint32_t baud_l;	  /* 仲裁段/串口波特率 (bps，默认 115200) */
	uint32_t baud_h;	  /* CDCTL01A 高速数据段波特率 (bps，默认 115200) */
	foc_comm_if_t custom_phy; /* mode == BSP_WG_R5_BUS_CUSTOM 时生效 */
} bsp_wg_r5_comm_cfg_t;

/* 单轴虚拟通信口上下文 */
struct bsp_wg_r5_bus_router;

typedef struct {
	struct bsp_wg_r5_bus_router *router;
	uint8_t axis_id;
	uint8_t rx_ring[BSP_WG_R5_ROUTER_RX_CAP];
	uint16_t rx_head;
	uint16_t rx_tail;
	uint32_t rx_frames;
	uint32_t tx_frames;
	uint32_t rx_drop_bytes;
} bsp_wg_r5_virt_port_t;

/* 双轴共享总线路由器运行时上下文 */
typedef struct bsp_wg_r5_bus_router {
	bsp_wg_r5_comm_cfg_t cfg;
	foc_comm_if_t phy;
	bsp_wg_r5_virt_port_t vport[2];
	uint8_t parse_buf[KPCD_MAX_FRAME_LEN + 16U];
	size_t parse_len;
	uint32_t phy_rx_frames;
	uint32_t phy_crc_errors;
	uint32_t phy_tx_bytes;
	uint32_t cdctl_sysclk_hz;
	bool cdctl_ready;
	volatile bool cdctl_irq_pending;
} bsp_wg_r5_bus_router_t;

/* 填充默认通信配置（默认 USB-C USART6 @ 115200, MAC_A=0x01, MAC_B=0x02） */
void bsp_wg_r5_comm_default_cfg(bsp_wg_r5_comm_cfg_t *cfg);

/* 按 16 MHz 晶振计算 CDCTL01A 最优系统时钟与 PLL 参数（用于 >= 500 kbps 高速 RS-485） */
uint32_t bsp_wg_r5_cdctl_sys_cal(uint32_t target_baud);
bsp_wg_r5_cdctl_pll_t bsp_wg_r5_cdctl_pll_cal(uint32_t input_hz, uint32_t target_hz);

/* 初始化底层物理外设与双轴共享总线路由器 */
foc_err_t bsp_wg_r5_router_init(bsp_wg_r5_bus_router_t *r, const bsp_wg_r5_comm_cfg_t *cfg);

/* 动态更新双轴单播 MAC（同步刷新 CDCTL01A 硬件 REG_FILTER 与 REG_FILTER_M0） */
foc_err_t bsp_wg_r5_router_set_macs(bsp_wg_r5_bus_router_t *r, uint8_t mac_a, uint8_t mac_b);

/* 导出挂接至 axis_app[0/1].proto 的虚拟 foc_comm_if_t 句柄 */
foc_comm_if_t bsp_wg_r5_router_axis_comm(bsp_wg_r5_bus_router_t *r, uint8_t axis);

/* 慢环轮询：从物理链路收包、校验 CRC16 并按 dst_mac 精准分发至轴 A / 轴 B / 广播双轴 */
size_t bsp_wg_r5_router_poll(bsp_wg_r5_bus_router_t *r);

/* 向物理链路发送纯文本报告（适用于 USB-C USART6 参数辨识摘要打印，CDCTL 模式下自动静默） */
size_t bsp_wg_r5_router_send_text(bsp_wg_r5_bus_router_t *r, const char *text);

/* 供 PC5 (CD_INT) 下降沿外部中断或 USART6/3 RXNE 中断调用的非阻塞通知入口 */
void bsp_wg_r5_comm_on_cdctl_irq(bsp_wg_r5_bus_router_t *r);
void bsp_wg_r5_comm_usart6_rx_byte(uint8_t byte);
void bsp_wg_r5_comm_usart3_rx_byte(uint8_t byte);

/* 导出裸物理 USART6 (USB-C) 句柄（可用于独立的 VOFA+ / 黑匣子 / 辨识报告输出） */
foc_comm_if_t bsp_wg_r5_usb_uart_comm(void);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_WG_DUAL_R5_COMM_H */
