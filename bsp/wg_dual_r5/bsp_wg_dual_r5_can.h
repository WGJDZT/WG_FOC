/*
 * bsp_wg_dual_r5_can.h - WG Dual FOC R5 CAN2 (PB12/PB13, TJA1051T/3) 双轴 MIT 关节协议驱动接口
 *
 * 硬件与安全约束（严格遵循 AT32F435 ES0003 勘误与 R5 功率级联锁）：
 *  - 引脚映射 : PB12 = CAN2_RX (MUX9), PB13 = CAN2_TX (MUX9), 外接 TJA1051T/3 收发器 (J11/J12)
 *  - ES0003   : 强制禁止自动重传 (prsf_enable=TRUE)、禁止自动退出 Bus-Off (aebo_enable=FALSE)，
 *               并开启 CAN2 状态/错误中断；一旦触发 CAN2_SE_IRQHandler，
 *               bsp_wg_r5_on_can2_error_irq() 会立即拉低双轴 EN 并将 board->can_locked 永久置
 * true， 此后本驱动停止一切收发直至物理断电重启。
 *  - 联锁门禁 : 收到 MIT 使能帧 (0xFF..0xFC) 时绝不绕过 R5 安全门禁，而是先通过
 *               bsp_wg_r5_grant_once(board, 1<<axis) 申请单次 PC9 ARM 授权，拒绝时返回故障反馈帧。
 *  - 双轴路由 : 单条 CAN2 总线默认按标准 11 位 ID 分流（轴 A=0x01，轴 B=0x02），
 *               每帧接收后自动回传 8 字节 MIT 反馈帧（std_id=master_id, Byte0=can_id）。
 */

#ifndef WG_FOC_BSP_WG_DUAL_R5_CAN_H
#define WG_FOC_BSP_WG_DUAL_R5_CAN_H

#include "bsp_wg_dual_r5_cfg.h"
#include "comm/can_mit.h"
#include "core/controller.h"
#include "core/types.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BSP_WG_R5_CAN_DEFAULT_ID_A (0x01U)	/* 轴 A 默认 CAN 标准节点 ID */
#define BSP_WG_R5_CAN_DEFAULT_ID_B (0x02U)	/* 轴 B 默认 CAN 标准节点 ID */
#define BSP_WG_R5_CAN_DEFAULT_MASTER_ID (0x00U) /* 主站反馈接收默认标准 ID */
#define BSP_WG_R5_CAN_DEFAULT_BAUD (1000000UL)	/* 默认 1 Mbps */
#define BSP_WG_R5_CAN_Q_LEN (16U)		/* 无锁环形收发队列深度 */

/* 标准 11 位数据帧描述结构 */
typedef struct {
	uint16_t std_id;
	uint8_t dlc;
	uint8_t data[8];
} bsp_wg_r5_can_frame_t;

/* CAN2 双轴 MIT 协议初始化配置 */
typedef struct {
	uint16_t can_id_a;	  /* 轴 A 标准 11 位接收 ID（默认 1） */
	uint16_t can_id_b;	  /* 轴 B 标准 11 位接收 ID（默认 2） */
	uint16_t master_id;	  /* 回传反馈帧使用的目标标准 ID（默认 0） */
	uint32_t baudrate;	  /* 波特率：支持 1000000 (1 Mbps) 或 500000 (500 kbps) */
	foc_can_mit_cfg_t mit[2]; /* 两轴各自 MIT 量程与转矩常数 Kt 配置 */
} bsp_wg_r5_can_cfg_t;

/* CAN2 运行时上下文（零动态分配，中断压队、慢环解包执行） */
typedef struct {
	bsp_wg_r5_can_cfg_t cfg;
	bool inited;
	float pos_zero_rad[BSP_WG_R5_AXIS_COUNT]; /* 0xFE 设零位记录的机械角基准偏置 (rad) */

	bsp_wg_r5_can_frame_t rx_q[BSP_WG_R5_CAN_Q_LEN];
	volatile uint8_t rx_head;
	volatile uint8_t rx_tail;

	uint32_t rx_frames; /* 累计处理的合法双轴 MIT 帧数 */
	uint32_t tx_frames; /* 累计发送的 8 字节 MIT 反馈帧数 */
	uint32_t rx_drops;  /* 队列满或 CAN 锁死丢弃的帧数 */
	uint32_t grant_denies; /* 因未完成零偏/对侧运行被 R5 联锁拒绝的 MIT 使能次数 */

#ifndef WG_FOC_USE_AT32F435_HAL
	bsp_wg_r5_can_frame_t sim_tx_q[BSP_WG_R5_CAN_Q_LEN];
	uint8_t sim_tx_head;
	uint8_t sim_tx_tail;
#endif
} bsp_wg_r5_can_t;

/* 填充默认 CAN2 双轴 MIT 配置（1 Mbps, ID A=1 / B=2, Master=0） */
void bsp_wg_r5_can_default_cfg(bsp_wg_r5_can_cfg_t *cfg);

/* 初始化 CAN2 (PB12/PB13 MUX9, ES0003 安全参数) 与双轴 MIT 上下文 */
foc_err_t bsp_wg_r5_can_init(bsp_wg_r5_can_t *can, const bsp_wg_r5_can_cfg_t *cfg);

/* 供 CAN2_RX0_IRQHandler 调用：从 AT32F435 CAN2 FIFO0 非阻塞读取全部待收帧入队 */
void bsp_wg_r5_can_on_rx_irq(bsp_wg_r5_can_t *can);

/* 向接收队列压入一帧标准 CAN 数据（可供外部中断或 PC 单元测试直接注入） */
bool bsp_wg_r5_can_push_rx(bsp_wg_r5_can_t *can, uint16_t std_id, const uint8_t data[8],
			   uint8_t dlc);

/* 慢环轮询：受 board->can_locked 与 R5 单次 ARM 门禁保护，执行双轴 MIT 指令并回发反馈帧 */
size_t bsp_wg_r5_can_poll(bsp_wg_r5_can_t *can, bsp_wg_r5_board_t *board, foc_motor_t *motor_a,
			  foc_motor_t *motor_b);

#ifndef WG_FOC_USE_AT32F435_HAL
/* 仅用于 PC 单元测试：弹出驱动发出的 8 字节 MIT 反馈帧 */
bool bsp_wg_r5_can_sim_pop_tx(bsp_wg_r5_can_t *can, bsp_wg_r5_can_frame_t *out);
#endif

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_BSP_WG_DUAL_R5_CAN_H */
