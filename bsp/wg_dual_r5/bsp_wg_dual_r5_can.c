/*
 * bsp_wg_dual_r5_can.c - WG Dual FOC R5 CAN2 (PB12/PB13) 双轴 MIT 关节协议驱动实现
 */

#include "bsp_wg_dual_r5_can.h"

#include <string.h>

#ifdef WG_FOC_USE_AT32F435_HAL
#include "at32f435_437.h"

#define R5_CAN_BIT(n) (1UL << (n))

/**
 * r5_can_gpio_cfg() - 配置 CAN2 引脚 PB12(RX)/PB13(TX) 为 MUX9 推挽高速复用
 * @port: GPIO 端口基址
 * @pin: 引脚号
 * @mux: 复用编号
 */
static void r5_can_gpio_cfg(gpio_type *port, uint32_t pin, uint32_t mux)
{
	uint32_t shift2 = 2U * pin;
	uint32_t shift4 = 4U * (pin & 7U);
	volatile uint32_t *mux_reg = (pin < 8U) ? &port->muxl : &port->muxh;

	port->omode &= ~R5_CAN_BIT(pin);
	port->odrvr = (port->odrvr & ~(3UL << shift2)) | (2UL << shift2);
	port->pull &= ~(3UL << shift2);
	*mux_reg = (*mux_reg & ~(15UL << shift4)) | ((mux & 15UL) << shift4);
	port->cfgr = (port->cfgr & ~(3UL << shift2)) | (2UL << shift2);
}
#endif /* WG_FOC_USE_AT32F435_HAL */

/**
 * r5_can_tx_frame() - 发送单帧 8 字节标准 CAN2 反馈帧（PC 模式下压入仿真发送队列）
 * @can: CAN2 上下文指针
 * @std_id: 目标标准 11 位 ID
 * @data: 8 字节载荷指针
 *
 * Return: 发送成功返回 true，失败返回 false
 */
static bool r5_can_tx_frame(bsp_wg_r5_can_t *can, uint16_t std_id, const uint8_t data[8])
{
	if (can == NULL || data == NULL)
		return false;

#ifdef WG_FOC_USE_AT32F435_HAL
	{
		can_tx_message_type tx;

		memset(&tx, 0, sizeof(tx));
		tx.standard_id = (uint32_t)(std_id & 0x07FFU);
		tx.extended_id = 0UL;
		tx.id_type = CAN_ID_STANDARD;
		tx.frame_type = CAN_TFT_DATA;
		tx.dlc = 8U;
		memcpy(tx.data, data, 8U);
		if (can_message_transmit(CAN2, &tx) == (uint8_t)CAN_TX_STATUS_NO_EMPTY)
			return false;
		can->tx_frames++;
		return true;
	}
#else
	{
		uint8_t next = (uint8_t)((can->sim_tx_head + 1U) % BSP_WG_R5_CAN_Q_LEN);

		if (next == can->sim_tx_tail)
			return false;
		can->sim_tx_q[can->sim_tx_head].std_id = (uint16_t)(std_id & 0x07FFU);
		can->sim_tx_q[can->sim_tx_head].dlc = 8U;
		memcpy(can->sim_tx_q[can->sim_tx_head].data, data, 8U);
		can->sim_tx_head = next;
		can->tx_frames++;
		return true;
	}
#endif
}

/**
 * bsp_wg_r5_can_default_cfg() - 填充 R5 CAN2 双轴 MIT 默认配置（1 Mbps, A=1, B=2, Master=0）
 * @cfg: 配置结构体指针
 */
void bsp_wg_r5_can_default_cfg(bsp_wg_r5_can_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->can_id_a = BSP_WG_R5_CAN_DEFAULT_ID_A;
	cfg->can_id_b = BSP_WG_R5_CAN_DEFAULT_ID_B;
	cfg->master_id = BSP_WG_R5_CAN_DEFAULT_MASTER_ID;
	cfg->baudrate = BSP_WG_R5_CAN_DEFAULT_BAUD;
#if FOC_ENABLE_CAN_MIT
	foc_can_mit_default_cfg(&cfg->mit[0], (uint8_t)cfg->can_id_a, 0.1f);
	foc_can_mit_default_cfg(&cfg->mit[1], (uint8_t)cfg->can_id_b, 0.1f);
#endif
}

/**
 * bsp_wg_r5_can_init() - 初始化 AT32F435 CAN2 (PB12/PB13, ES0003 安全参数) 与双轴 MIT 路由
 * @can: CAN2 上下文指针
 * @cfg: 配置结构体指针（为 NULL 时采用默认配置）
 *
 * Return: 初始化成功返回 FOC_OK，参数非法返回 FOC_ERR_INVALID_ARG
 */
foc_err_t bsp_wg_r5_can_init(bsp_wg_r5_can_t *can, const bsp_wg_r5_can_cfg_t *cfg)
{
	bsp_wg_r5_can_cfg_t local_cfg;

	if (can == NULL)
		return FOC_ERR_INVALID_ARG;

	if (cfg != NULL)
		local_cfg = *cfg;
	else
		bsp_wg_r5_can_default_cfg(&local_cfg);

	if (local_cfg.can_id_a == local_cfg.can_id_b || local_cfg.can_id_a > 0x07FFU ||
	    local_cfg.can_id_b > 0x07FFU)
		return FOC_ERR_INVALID_ARG;
	if (local_cfg.baudrate != 1000000UL && local_cfg.baudrate != 500000UL)
		return FOC_ERR_INVALID_ARG;

	memset(can, 0, sizeof(*can));
	can->cfg = local_cfg;
	can->cfg.mit[0].motor_id = (uint8_t)(local_cfg.can_id_a & 0xFFU);
	can->cfg.mit[1].motor_id = (uint8_t)(local_cfg.can_id_b & 0xFFU);

#ifdef WG_FOC_USE_AT32F435_HAL
	{
		can_base_type base;
		can_baudrate_type baud;
		can_filter_init_type filt;
		uint32_t apb1_hz = BSP_WG_R5_SYSCLK_HZ / 2UL;
		uint16_t div;

		/* AT32F435 CAN2 与 CAN1 共享滤波器组，必须同时使能 CAN1 与 CAN2 时钟 */
		crm_periph_clock_enable(CRM_CAN1_PERIPH_CLOCK, TRUE);
		crm_periph_clock_enable(CRM_CAN2_PERIPH_CLOCK, TRUE);
		r5_can_gpio_cfg(GPIOB, BSP_WG_R5_CAN_RX_PIN, BSP_WG_R5_CAN_MUX);
		r5_can_gpio_cfg(GPIOB, BSP_WG_R5_CAN_TX_PIN, BSP_WG_R5_CAN_MUX);

		can_reset(CAN2);
		can_default_para_init(&base);
		base.mode_selection = CAN_MODE_COMMUNICATE;
		base.ttc_enable = FALSE;
		base.aebo_enable = FALSE; /* ES0003: 严禁自动退出 Bus-Off */
		base.aed_enable = FALSE;
		base.prsf_enable = TRUE; /* ES0003: 严禁故障帧自动重传 */
		base.mdrsel_selection = FALSE;
		base.mmssr_selection = TRUE;
		can_base_init(CAN2, &base);

		/* 12 TQ (1 + 9 + 2, 采样点 83.3%): 144 MHz / 12 / 12 = 1 Mbps */
		div = (uint16_t)(apb1_hz / (12UL * local_cfg.baudrate));
		if (div == 0U)
			div = 1U;
		can_baudrate_default_para_init(&baud);
		baud.baudrate_div = div;
		baud.rsaw_size = CAN_RSAW_1TQ;
		baud.bts1_size = CAN_BTS1_9TQ;
		baud.bts2_size = CAN_BTS2_2TQ;
		can_baudrate_set(CAN2, &baud);

		can_filter_default_para_init(&filt);
		filt.filter_activate_enable = TRUE;
		filt.filter_mode = CAN_FILTER_MODE_ID_MASK;
		filt.filter_fifo = CAN_FILTER_FIFO0;
		filt.filter_number = 14U;
		filt.filter_bit = CAN_FILTER_32BIT;
		filt.filter_id_high = 0U;
		filt.filter_id_low = 0U;
		filt.filter_mask_high = 0U;
		filt.filter_mask_low = 0U;
		can_filter_init(CAN2, &filt);

		/* 使能 FIFO0 接收中断与全部 ES0003 总线异常中断 */
		can_interrupt_enable(CAN2,
				     CAN_RF0MIEN_INT | CAN_EAIEN_INT | CAN_EPIEN_INT |
					 CAN_BOIEN_INT | CAN_ETRIEN_INT | CAN_EOIEN_INT,
				     TRUE);
	}
#endif
	can->inited = true;
	return FOC_OK;
}

/**
 * bsp_wg_r5_can_push_rx() - 向 CAN2 无锁接收环形队列压入一帧标准数据帧
 * @can: CAN2 上下文指针
 * @std_id: 标准 11 位 CAN ID
 * @data: 数据字节数组指针
 * @dlc: 载荷字节数（MIT 协议要求 8 字节）
 *
 * Return: 入队成功返回 true，队列满或参数无效返回 false
 */
bool bsp_wg_r5_can_push_rx(bsp_wg_r5_can_t *can, uint16_t std_id, const uint8_t data[8],
			   uint8_t dlc)
{
	uint8_t next;

	if (can == NULL || !can->inited || data == NULL || dlc > 8U)
		return false;
	next = (uint8_t)((can->rx_head + 1U) % BSP_WG_R5_CAN_Q_LEN);
	if (next == can->rx_tail) {
		can->rx_drops++;
		return false;
	}
	can->rx_q[can->rx_head].std_id = (uint16_t)(std_id & 0x07FFU);
	can->rx_q[can->rx_head].dlc = dlc;
	memcpy(can->rx_q[can->rx_head].data, data, dlc);
	can->rx_head = next;
	return true;
}

/**
 * bsp_wg_r5_can_on_rx_irq() - 挂接 CAN2_RX0_IRQHandler：从硬件 FIFO0 排空全部新帧入队
 * @can: CAN2 上下文指针
 */
void bsp_wg_r5_can_on_rx_irq(bsp_wg_r5_can_t *can)
{
	if (can == NULL || !can->inited)
		return;
#ifdef WG_FOC_USE_AT32F435_HAL
	while (can_receive_message_pending_get(CAN2, CAN_RX_FIFO0) > 0U) {
		can_rx_message_type rx;

		memset(&rx, 0, sizeof(rx));
		can_message_receive(CAN2, CAN_RX_FIFO0, &rx);
		if (rx.id_type == CAN_ID_STANDARD && rx.frame_type == CAN_TFT_DATA && rx.dlc == 8U)
			(void)bsp_wg_r5_can_push_rx(can, (uint16_t)rx.standard_id, rx.data, rx.dlc);
	}
#endif
}

/**
 * bsp_wg_r5_can_poll() - 慢环轮询 CAN2 双轴 MIT 队列并执行安全门禁控制与状态反馈
 * @can: CAN2 上下文指针
 * @board: R5 整板安全联锁上下文（检查 can_locked 与执行 PC9 单次 ARM 授权）
 * @motor_a: 轴 A 控制器实例指针
 * @motor_b: 轴 B 控制器实例指针
 *
 * Return: 本次轮询处理并响应的 MIT 帧数量
 */
size_t bsp_wg_r5_can_poll(bsp_wg_r5_can_t *can, bsp_wg_r5_board_t *board, foc_motor_t *motor_a,
			  foc_motor_t *motor_b)
{
	size_t processed = 0U;

	if (can == NULL || !can->inited || board == NULL)
		return 0U;

	/* ES0003 永久锁死保护：一旦发生 CAN2 异常立即清空队列且不再发包 */
	if (board->can_locked) {
		while (can->rx_tail != can->rx_head) {
			can->rx_tail = (uint8_t)((can->rx_tail + 1U) % BSP_WG_R5_CAN_Q_LEN);
			can->rx_drops++;
		}
		return 0U;
	}

#if FOC_ENABLE_CAN_MIT
	while (can->rx_tail != can->rx_head) {
		bsp_wg_r5_can_frame_t f = can->rx_q[can->rx_tail];
		uint8_t axis;
		foc_motor_t *m;
		foc_can_mit_cfg_t *mcfg;
		foc_can_mit_cmd_t cmd;
		foc_can_mit_frame_type_t ftype;
		foc_telemetry_t tel;
		uint8_t tx_buf[8];
		float kt;
		float raw_pos_rad;
		float rel_pos_rad;
		float vel_rad_s;
		float torque_nm;
		uint8_t fault_byte;

		can->rx_tail = (uint8_t)((can->rx_tail + 1U) % BSP_WG_R5_CAN_Q_LEN);
		if (f.dlc != 8U)
			continue;

		if (f.std_id == can->cfg.can_id_a) {
			axis = BSP_WG_R5_AXIS_A;
			m = motor_a;
		} else if (f.std_id == can->cfg.can_id_b) {
			axis = BSP_WG_R5_AXIS_B;
			m = motor_b;
		} else {
			continue;
		}
		if (m == NULL)
			continue;

		mcfg = &can->cfg.mit[axis];
		kt = 1.5f * (float)m->param.pole_pairs * FOC_TO_FLOAT(m->param.flux_linkage);
		if (kt > 1e-4f)
			mcfg->kt = kt;

		ftype = foc_can_mit_unpack_cmd(mcfg, f.data, &cmd);
		if (ftype == FOC_CAN_MIT_FRAME_INVALID)
			continue;

		foc_controller_get_telemetry(m, &tel);
		raw_pos_rad = (float)tel.mech_turns * 6.2831853f + FOC_TO_FLOAT(tel.mech_angle);
		fault_byte = (uint8_t)(foc_fault_get_latched(&m->fault) & 0xFFUL);

		if (ftype == FOC_CAN_MIT_FRAME_ENABLE) {
			uint8_t mask = (uint8_t)(1U << axis);

			if (!board->axis[axis].running) {
				if (bsp_wg_r5_grant_once(board, mask)) {
					(void)foc_set_mode(m, FOC_MODE_IMPEDANCE);
					(void)foc_enable(m);
				} else {
					can->grant_denies++;
					if (fault_byte == 0U)
						fault_byte = (board->error != BSP_WG_R5_OK)
								 ? (uint8_t)board->error
								 : 0x80U;
				}
			}
		} else if (ftype == FOC_CAN_MIT_FRAME_DISABLE) {
			foc_disable(m);
		} else if (ftype == FOC_CAN_MIT_FRAME_SET_ZERO) {
			can->pos_zero_rad[axis] = raw_pos_rad;
		} else if (ftype == FOC_CAN_MIT_FRAME_CONTROL) {
			float inv_kt = (mcfg->kt > 1e-4f) ? (1.0f / mcfg->kt) : 10.0f;

			(void)foc_set_mode(m, FOC_MODE_IMPEDANCE);
			foc_set_target_pos(m,
					   FOC_FROM_FLOAT(cmd.pos_rad + can->pos_zero_rad[axis]));
			foc_set_target_speed(m, FOC_FROM_FLOAT(cmd.vel_rad_s));
			foc_set_impedance(m, FOC_FROM_FLOAT(cmd.kp_nm_rad * inv_kt),
					  FOC_FROM_FLOAT(cmd.kd_nm_s_rad * inv_kt),
					  FOC_FROM_FLOAT(cmd.torque_ff_nm * inv_kt));
		}

		/* 组装 8 字节 MIT 反馈帧（扣除 SET_ZERO 偏置并附带实测板温与故障码） */
		rel_pos_rad = raw_pos_rad - can->pos_zero_rad[axis];
		vel_rad_s = FOC_TO_FLOAT(tel.mech_speed);
		torque_nm = FOC_TO_FLOAT(tel.i_dq.q) * mcfg->kt;
		foc_can_mit_pack_feedback(mcfg, rel_pos_rad, vel_rad_s, torque_nm,
					  board->axis[axis].temperature, fault_byte, tx_buf);
		(void)r5_can_tx_frame(can, can->cfg.master_id, tx_buf);
		can->rx_frames++;
		processed++;
	}
#else
	(void)motor_a;
	(void)motor_b;
	(void)r5_can_tx_frame;
	while (can->rx_tail != can->rx_head) {
		can->rx_tail = (uint8_t)((can->rx_tail + 1U) % BSP_WG_R5_CAN_Q_LEN);
		can->rx_drops++;
	}
#endif
	return processed;
}

#ifndef WG_FOC_USE_AT32F435_HAL
/**
 * bsp_wg_r5_can_sim_pop_tx() - 从 PC 仿真发送队列弹出一帧 8 字节 MIT 反馈帧
 * @can: CAN2 上下文指针
 * @out: 帧输出结构体指针
 *
 * Return: 队列非空弹出成功返回 true，队列空返回 false
 */
bool bsp_wg_r5_can_sim_pop_tx(bsp_wg_r5_can_t *can, bsp_wg_r5_can_frame_t *out)
{
	if (can == NULL || out == NULL || can->sim_tx_tail == can->sim_tx_head)
		return false;
	*out = can->sim_tx_q[can->sim_tx_tail];
	can->sim_tx_tail = (uint8_t)((can->sim_tx_tail + 1U) % BSP_WG_R5_CAN_Q_LEN);
	return true;
}
#endif
