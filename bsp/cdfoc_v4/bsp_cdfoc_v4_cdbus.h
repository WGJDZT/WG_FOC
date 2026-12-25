/*
 * bsp_cdfoc_v4_cdbus.h - CDFOC v4.3.1 板载 CDCTL01A (CDBUS RS-485) SPI2 驱动接口
 *
 * 参考 DUKELEC 官方 dukelec/cdnet (dev/cdctl_regs.h, cdctl.c, cdctl_pll_cal.c) 与
 * dukelec/cdfoc 实现，按 Linux 内核 C99 风格适配至 WG_FOC 的 foc_comm_if_t 抽象层：
 *  - 硬件接口 : SPI2 (Mode 0: CPOL=0, CPHA=0, 8-bit)
 *               PB12=CD_CS, PB13=SCK, PB14=MISO, PB15=MOSI, PC6=CD_INT (低电平中断)
 *  - 外部晶振 : 12 MHz (CDCTL_OSC_CLK)，芯片内部 PLL 倍频至 100 ~ 150 MHz 系统时钟
 *  - 硬件校验 : 默认启用 CDCTL01A 硬件 Modbus CRC-16、地址滤波与 RS-485 DE/RE 自动控制；
 *               foc_comm_if_t 桥接层自动在收包时补回 2 字节 CRC、发包时剥离 2 字节 CRC，
 *               与 WG_FOC 内置 kpcd_protocol 无缝对接。
 */

#ifndef WG_FOC_BSP_CDFOC_V4_CDBUS_H
#define WG_FOC_BSP_CDFOC_V4_CDBUS_H

#include "comm/comm_if.h"
#include "core/types.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== 1. CDCTL01A 硬件与默认总线参数 ==================== */
#define CDFOC_CDCTL_OSC_CLK_HZ (12000000UL) /* CDCTL01A 外部晶振频率 (12 MHz) */
#define CDFOC_CDCTL_CHIP_VER (0x10U)	    /* CDCTL01A 芯片版本号寄存器预期值 */
#define CDFOC_CDCTL_MAX_PAYLOAD (253U)	    /* CDBUS 单帧最大载荷字节数 */
#define CDFOC_CDCTL_DEFAULT_MAC (0xFEU) /* 默认从站地址（与 KPCD_MAC_SLAVE_DEFAULT 一致） */
#define CDFOC_CDCTL_DEFAULT_BAUD_L (115200UL)
#define CDFOC_CDCTL_DEFAULT_BAUD_H (115200UL)

/* CDBUS 通信模式（对应 dukelec/cdnet init->mode） */
#define CDFOC_CDCTL_MODE_TRADITIONAL (0U) /* 传统半双工模式 */
#define CDFOC_CDCTL_MODE_ARBITRATE (1U)	  /* 标准 CDBUS 仲裁模式（推荐默认） */
#define CDFOC_CDCTL_MODE_BREAK_SYNC (2U)  /* Break-Sync 高速模式 */
#define CDFOC_CDCTL_MODE_FULL_DUPLEX (3U) /* 全双工模式 */

/* ==================== 2. CDCTL01A 寄存器地址表 ==================== */
#define CDCTL_REG_VERSION (0x00U)
#define CDCTL_REG_CLK_CTRL (0x01U)
#define CDCTL_REG_SETTING (0x02U)
#define CDCTL_REG_IDLE_WAIT_LEN (0x04U)
#define CDCTL_REG_TX_PERMIT_LEN_L (0x05U)
#define CDCTL_REG_TX_PERMIT_LEN_H (0x06U)
#define CDCTL_REG_MAX_IDLE_LEN_L (0x07U)
#define CDCTL_REG_MAX_IDLE_LEN_H (0x08U)
#define CDCTL_REG_TX_PRE_LEN (0x09U)
#define CDCTL_REG_FILTER (0x0BU)
#define CDCTL_REG_DIV_LS_L (0x0CU)
#define CDCTL_REG_DIV_LS_H (0x0DU)
#define CDCTL_REG_DIV_HS_L (0x0EU)
#define CDCTL_REG_DIV_HS_H (0x0FU)
#define CDCTL_REG_INT_FLAG (0x10U)
#define CDCTL_REG_INT_MASK (0x11U)
#define CDCTL_REG_RX (0x14U)
#define CDCTL_REG_TX (0x15U)
#define CDCTL_REG_RX_CTRL (0x16U)
#define CDCTL_REG_TX_CTRL (0x17U)
#define CDCTL_REG_RX_ADDR (0x18U)
#define CDCTL_REG_RX_PAGE_FLAG (0x19U)
#define CDCTL_REG_FILTER_M0 (0x1AU)
#define CDCTL_REG_FILTER_M1 (0x1BU)
#define CDCTL_REG_PLL_ML (0x30U)
#define CDCTL_REG_PLL_OD_MH (0x31U)
#define CDCTL_REG_PLL_N (0x32U)
#define CDCTL_REG_PLL_CTRL (0x33U)
#define CDCTL_REG_PIN_INT_CTRL (0x34U)
#define CDCTL_REG_PIN_RE_CTRL (0x35U)
#define CDCTL_REG_CLK_STATUS (0x36U)

/* ==================== 3. CDCTL01A 寄存器位掩码 ==================== */
#define CDCTL_BIT_SETTING_TX_PUSH_PULL (1U << 0)
#define CDCTL_BIT_SETTING_TX_INVERT (1U << 1)
#define CDCTL_BIT_SETTING_USER_CRC (1U << 2)
#define CDCTL_BIT_SETTING_NO_DROP (1U << 3)
#define CDCTL_BIT_SETTING_ARBITRATE (1U << 4)
#define CDCTL_BIT_SETTING_BREAK_SYNC (1U << 5)
#define CDCTL_BIT_SETTING_FULL_DUPLEX (1U << 6)

#define CDCTL_BIT_FLAG_BUS_IDLE (1U << 0)
#define CDCTL_BIT_FLAG_RX_PENDING (1U << 1)
#define CDCTL_BIT_FLAG_RX_BREAK (1U << 2)
#define CDCTL_BIT_FLAG_RX_LOST (1U << 3)
#define CDCTL_BIT_FLAG_RX_ERROR (1U << 4)
#define CDCTL_BIT_FLAG_TX_BUF_CLEAN (1U << 5)
#define CDCTL_BIT_FLAG_TX_CD (1U << 6)
#define CDCTL_BIT_FLAG_TX_ERROR (1U << 7)

#define CDCTL_BIT_RX_RST_POINTER (1U << 0)
#define CDCTL_BIT_RX_CLR_PENDING (1U << 1)
#define CDCTL_BIT_RX_RST (1U << 4)
#define CDCTL_BIT_RX_RST_ALL (CDCTL_BIT_RX_RST | CDCTL_BIT_RX_RST_POINTER)

#define CDCTL_BIT_TX_RST_POINTER (1U << 0)
#define CDCTL_BIT_TX_START (1U << 1)
#define CDCTL_BIT_TX_ABORT (1U << 4)
#define CDCTL_BIT_TX_SEND_BREAK (1U << 5)

/* ==================== 4. 配置与统计结构体 ==================== */
typedef struct {
	uint8_t n;     /* PLL 输入预分频值 (0..31，实际分频 n + 2) */
	uint16_t m;    /* PLL VCO 倍频值 (0..511，实际倍频 m + 2) */
	uint8_t d;     /* PLL 输出分频编码 (0->/1, 1->/2, 3->/4) */
	uint32_t freq; /* 实际合成系统时钟频率 (Hz) */
} bsp_cdfoc_cdctl_pll_t;

typedef struct {
	uint8_t mac;		/* 本机单播 MAC 地址（默认 0xFE） */
	uint8_t filter_m[2];	/* 两个可选组播滤波地址（默认 0xFF 禁用） */
	uint8_t mode;		/* CDFOC_CDCTL_MODE_*（默认 ARBITRATE） */
	uint32_t baud_l;	/* 仲裁段低速波特率 (bps) */
	uint32_t baud_h;	/* 数据段高速波特率 (bps) */
	uint8_t idle_wait_len;	/* 总线空闲等待位宽（默认 10） */
	uint16_t tx_permit_len; /* 允许发送窗口位宽（默认 20） */
	uint16_t max_idle_len;	/* 最大空闲时间位宽（默认 200） */
	uint8_t tx_pre_len;	/* 发送前导码位宽（默认 1） */
} bsp_cdfoc_cdctl_cfg_t;

/* 多帧发送环形队列深度（必须为 2 的幂，默认 4 帧，防止突发电文丢帧） */
#ifndef CDFOC_CDBUS_TX_QUEUE_DEPTH
#define CDFOC_CDBUS_TX_QUEUE_DEPTH (4U)
#endif

typedef struct {
	uint32_t sysclk_hz;	 /* 当前 CDCTL01A 系统时钟 (Hz) */
	uint32_t rx_cnt;	 /* 成功接收帧计数 */
	uint32_t tx_cnt;	 /* 成功发送帧计数 */
	uint32_t tx_drop_cnt;	 /* TX 多帧发送环满溢出丢帧计数 */
	uint32_t rx_lost_cnt;	 /* RX FIFO 溢出丢帧计数 */
	uint32_t rx_error_cnt;	 /* RX 硬件 CRC/帧错误计数 */
	uint32_t rx_break_cnt;	 /* RX Break 字符计数 */
	uint32_t rx_len_err_cnt; /* RX 非法长度帧计数 */
	uint32_t tx_cd_cnt;	 /* TX 仲裁碰撞重传计数 */
	uint32_t tx_error_cnt;	 /* TX 发送错误计数 */
} bsp_cdfoc_cdctl_stats_t;

/* ==================== 5. 导出函数接口 ==================== */

/* 填充标准 CDBUS 仲裁模式默认配置 */
void bsp_cdfoc_cdctl_default_cfg(bsp_cdfoc_cdctl_cfg_t *cfg);

/* 按目标高速波特率计算最优系统时钟 (100 ~ 150 MHz) 与 PLL 分频参数 */
uint32_t bsp_cdfoc_cdctl_sys_cal(uint32_t target_baud);
bsp_cdfoc_cdctl_pll_t bsp_cdfoc_cdctl_pll_cal(uint32_t input_hz, uint32_t target_hz);

/* 初始化 CDCTL01A（软复位、版本校验、PLL 倍频、滤波器与波特率配置） */
foc_err_t bsp_cdfoc_cdctl_init(const bsp_cdfoc_cdctl_cfg_t *cfg);

/* 动态更新本机单播 MAC 滤波器、低速/高速波特率与等待 TX 空闲 */
foc_err_t bsp_cdfoc_cdctl_set_mac(uint8_t mac);
uint8_t bsp_cdfoc_cdctl_get_mac(void);
foc_err_t bsp_cdfoc_cdctl_set_baud(uint32_t baud_l, uint32_t baud_h);
void bsp_cdfoc_cdctl_get_baud(uint32_t *baud_l, uint32_t *baud_h);
foc_err_t bsp_cdfoc_cdctl_wait_tx_idle(uint32_t max_retry);

/* 慢环轮询或中断服务：收发 FIFO 搬运与状态统计更新 */
void bsp_cdfoc_cdctl_poll(void);

/* PC6 (CD_INT) 下降沿外部中断置位、挂起查询、待发帧数与可选 SPI2 DMA 完成回调 */
void bsp_cdfoc_cdctl_on_exti(void);
bool bsp_cdfoc_cdctl_is_irq_pending(void);
size_t bsp_cdfoc_cdctl_tx_pending_count(void);
void bsp_cdfoc_cdctl_on_spi_dma_cplt(void);

/* 读取 CDCTL01A 运行时钟与收发错误统计快照 */
void bsp_cdfoc_cdctl_get_stats(bsp_cdfoc_cdctl_stats_t *out);

/* 帧桥接工具（用于单元测试与硬件 FIFO 对接）：KPCD 含 CRC 帧 <-> CDCTL 无 CRC 载荷帧 */
size_t bsp_cdfoc_cdctl_pack_rx_with_crc(const uint8_t *cdbus_frame, size_t cdbus_len,
					uint8_t *out_kpcd, size_t out_cap);
size_t bsp_cdfoc_cdctl_strip_tx_crc(const uint8_t *kpcd_frame, size_t kpcd_len, uint8_t *out_cdbus,
				    size_t out_cap);

/* 导出对接 WG_FOC kpcd_protocol 的 foc_comm_if_t 通信抽象句柄 */
foc_comm_if_t bsp_cdfoc_v4_cdbus_comm(void);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_CDFOC_V4_CDBUS_H */
