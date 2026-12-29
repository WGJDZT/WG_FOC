/*
 * bsp_wg_dual_r5_comm.c - WG Dual FOC R5 多总线驱动与双轴共享总线 MAC 路由器实现
 */

#include "bsp_wg_dual_r5_comm.h"
#include "bsp_wg_dual_r5_cfg.h"
#include "core/math_util.h"

#include <string.h>

#ifdef WG_FOC_USE_AT32F435_HAL
#include "at32f435_437.h"
#endif

/* ==================== 1. CDCTL01A 寄存器常量与 16 MHz PLL 计算 ==================== */
#define R5_CD_REG_VERSION (0x00U)
#define R5_CD_REG_CLK_CTRL (0x01U)
#define R5_CD_REG_SETTING (0x02U)
#define R5_CD_REG_FILTER (0x0BU)
#define R5_CD_REG_DIV_LS_L (0x0CU)
#define R5_CD_REG_DIV_LS_H (0x0DU)
#define R5_CD_REG_DIV_HS_L (0x0EU)
#define R5_CD_REG_DIV_HS_H (0x0FU)
#define R5_CD_REG_INT_FLAG (0x10U)
#define R5_CD_REG_INT_MASK (0x11U)
#define R5_CD_REG_RX (0x14U)
#define R5_CD_REG_TX (0x15U)
#define R5_CD_REG_RX_CTRL (0x16U)
#define R5_CD_REG_TX_CTRL (0x17U)
#define R5_CD_REG_FILTER_M0 (0x1AU)
#define R5_CD_REG_PLL_ML (0x30U)
#define R5_CD_REG_PLL_OD_MH (0x31U)
#define R5_CD_REG_PLL_N (0x32U)
#define R5_CD_REG_PLL_CTRL (0x33U)
#define R5_CD_REG_PIN_INT_CTRL (0x34U)
#define R5_CD_REG_PIN_RE_CTRL (0x35U)
#define R5_CD_REG_CLK_STATUS (0x36U)

#define R5_UART_RX_CAP (512U)

typedef struct {
	uint8_t buf[R5_UART_RX_CAP];
	volatile uint16_t head;
	volatile uint16_t tail;
} r5_uart_ring_t;

static r5_uart_ring_t s_usart6_rx;
static r5_uart_ring_t s_usart3_rx;

/**
 * r5_ring_push() - 向字节环形缓冲压入单字节（满时安全丢弃防覆盖）
 * @ring: 环形缓冲结构体指针
 * @b: 待压入字节
 */
static void r5_ring_push(r5_uart_ring_t *ring, uint8_t b)
{
	uint16_t next = (uint16_t)((ring->head + 1U) % R5_UART_RX_CAP);

	if (next != ring->tail) {
		ring->buf[ring->head] = b;
		ring->head = next;
	}
}

/**
 * r5_ring_pop() - 从字节环形缓冲批量弹出已接收字节
 * @ring: 环形缓冲结构体指针
 * @out: 目标输出缓冲区指针
 * @max_len: 最大读取字节数
 *
 * Return: 实际读出的字节数
 */
static size_t r5_ring_pop(r5_uart_ring_t *ring, uint8_t *out, size_t max_len)
{
	size_t n = 0U;

	while (n < max_len && ring->tail != ring->head) {
		out[n++] = ring->buf[ring->tail];
		ring->tail = (uint16_t)((ring->tail + 1U) % R5_UART_RX_CAP);
	}
	return n;
}

/**
 * bsp_wg_r5_comm_usart6_rx_byte() - 供 USART6 (USB-C) 接收中断投递单字节
 * @byte: 收到的 UART 字节
 */
void bsp_wg_r5_comm_usart6_rx_byte(uint8_t byte)
{
	r5_ring_push(&s_usart6_rx, byte);
}

/**
 * bsp_wg_r5_comm_usart3_rx_byte() - 供 USART3 (RS-485 备选直连) 接收中断投递单字节
 * @byte: 收到的 UART 字节
 */
void bsp_wg_r5_comm_usart3_rx_byte(uint8_t byte)
{
	r5_ring_push(&s_usart3_rx, byte);
}

/**
 * bsp_wg_r5_cdctl_sys_cal() - 为目标高速波特率选择最优的 CDCTL01A 100..150 MHz 系统时钟
 * @target_baud: 目标数据段波特率 (bps)
 *
 * Return: 最优系统时钟频率 (Hz)
 */
uint32_t bsp_wg_r5_cdctl_sys_cal(uint32_t target_baud)
{
	uint32_t best_clk = 120000000UL;
	uint32_t best_err = 0xFFFFFFFFUL;
	uint32_t clk;

	if (target_baud == 0UL)
		return BSP_WG_R5_CDCTL_OSC_HZ;
	if (target_baud <= 500000UL)
		return BSP_WG_R5_CDCTL_OSC_HZ; /* 低速直通 16 MHz 晶振，与 R5 bench 保持一致 */

	for (clk = 100000000UL; clk <= 150000000UL; clk += 1000000UL) {
		uint32_t div = (clk + target_baud / 2UL) / target_baud;
		uint32_t actual;
		uint32_t err;

		if (div < 2UL || div > 65535UL)
			continue;
		actual = clk / div;
		err = (actual > target_baud) ? (actual - target_baud) : (target_baud - actual);
		if (err < best_err) {
			best_err = err;
			best_clk = clk;
			if (err == 0UL)
				break;
		}
	}
	return best_clk;
}

/**
 * bsp_wg_r5_cdctl_pll_cal() - 针对 16 MHz 外部晶振求解 CDCTL01A PLL 分频寄存器参数
 * @input_hz: 外部晶振频率 (Hz，R5 为 16000000 Hz)
 * @target_hz: 目标系统时钟频率 (Hz，通常 100..150 MHz)
 *
 * Return: 误差最小的 PLL (n, m, d, freq) 参数结构体
 */
bsp_wg_r5_cdctl_pll_t bsp_wg_r5_cdctl_pll_cal(uint32_t input_hz, uint32_t target_hz)
{
	static const uint8_t k_od_code[3] = {0U, 1U, 3U};
	static const uint32_t k_od_div[3] = {1UL, 2UL, 4UL};
	bsp_wg_r5_cdctl_pll_t best;
	uint32_t best_err = 0xFFFFFFFFUL;
	uint32_t n;
	size_t di;

	memset(&best, 0, sizeof(best));
	if (input_hz == 0UL || target_hz == 0UL)
		return best;

	for (n = 0UL; n <= 31UL; n++) {
		uint32_t ref_hz = input_hz / (n + 2UL);

		if (ref_hz < 1000000UL || ref_hz > 10000000UL)
			continue;
		for (di = 0U; di < 3U; di++) {
			uint32_t vco_target = target_hz * k_od_div[di];
			uint32_t m_plus_2;
			uint32_t m;
			uint32_t vco_hz;
			uint32_t out_hz;
			uint32_t err;

			if (vco_target < 100000000UL || vco_target > 600000000UL)
				continue;
			m_plus_2 = (vco_target + ref_hz / 2UL) / ref_hz;
			if (m_plus_2 < 2UL || m_plus_2 > 513UL)
				continue;
			m = m_plus_2 - 2UL;
			vco_hz = ref_hz * m_plus_2;
			if (vco_hz < 100000000UL || vco_hz > 600000000UL)
				continue;
			out_hz = vco_hz / k_od_div[di];
			err = (out_hz > target_hz) ? (out_hz - target_hz) : (target_hz - out_hz);
			if (err < best_err) {
				best_err = err;
				best.n = (uint8_t)n;
				best.m = (uint16_t)m;
				best.d = k_od_code[di];
				best.freq = out_hz;
			}
		}
	}
	return best;
}

/* ==================== 2. 物理 UART / CDCTL01A 收发适配 ==================== */

#ifdef WG_FOC_USE_AT32F435_HAL

#define R5C_BIT(n) (1UL << (n))

/**
 * r5c_gpio_cfg() - 配置通信外设 GPIO 复用模式
 * @port: GPIO 端口基址
 * @pin: 引脚号
 * @mode: 0=输入, 1=输出, 2=复用
 * @mux: 复用编号
 */
static void r5c_gpio_cfg(gpio_type *port, uint32_t pin, uint32_t mode, uint32_t mux)
{
	uint32_t shift2 = 2U * pin;
	uint32_t shift4 = 4U * (pin & 7U);
	volatile uint32_t *mux_reg = (pin < 8U) ? &port->muxl : &port->muxh;

	port->omode &= ~R5C_BIT(pin);
	port->odrvr = (port->odrvr & ~(3UL << shift2)) | (2UL << shift2);
	port->pull &= ~(3UL << shift2);
	*mux_reg = (*mux_reg & ~(15UL << shift4)) | ((mux & 15UL) << shift4);
	port->cfgr = (port->cfgr & ~(3UL << shift2)) | ((mode & 3UL) << shift2);
}

/**
 * r5c_cdctl_shift() - 执行一次 CDCTL01A SPI2 事务并保证 tCSH >= 166 ns (48 NOPs @ 288 MHz)
 * @op: 操作字节（写操作需置 bit7=1）
 * @data: 读写字节数组指针
 * @count: 数据字节数
 *
 * Return: SPI2 无超时与溢出返回 true，否则返回 false
 */
static bool r5c_cdctl_shift(uint8_t op, uint8_t *data, size_t count)
{
	uint32_t timeout;
	uint8_t dummy;
	size_t i;

	GPIOB->clr = R5C_BIT(BSP_WG_R5_CD_CS_PIN);
	__DSB();

	timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
	while (!spi_i2s_flag_get(SPI2, SPI_I2S_TDBE_FLAG)) {
		if (--timeout == 0U)
			goto fail;
	}
	spi_i2s_data_transmit(SPI2, op);
	timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
	while (!spi_i2s_flag_get(SPI2, SPI_I2S_RDBF_FLAG)) {
		if (--timeout == 0U)
			goto fail;
	}
	dummy = (uint8_t)spi_i2s_data_receive(SPI2);
	(void)dummy;

	for (i = 0U; i < count; i++) {
		uint8_t tx_b = ((op & 0x80U) != 0U) ? data[i] : 0U;

		timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
		while (!spi_i2s_flag_get(SPI2, SPI_I2S_TDBE_FLAG)) {
			if (--timeout == 0U)
				goto fail;
		}
		spi_i2s_data_transmit(SPI2, tx_b);
		timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
		while (!spi_i2s_flag_get(SPI2, SPI_I2S_RDBF_FLAG)) {
			if (--timeout == 0U)
				goto fail;
		}
		dummy = (uint8_t)spi_i2s_data_receive(SPI2);
		if ((op & 0x80U) == 0U)
			data[i] = dummy;
	}

	timeout = BSP_WG_R5_SPI_POLL_TIMEOUT;
	while ((SPI2->sts & SPI_I2S_BF_FLAG) != 0U) {
		if (--timeout == 0U)
			goto fail;
	}
	/* 48 NOPs >= 166 ns @ 288 MHz，满足 CDCTL01A 16 MHz 晶振 tCSH >= 78.125 ns 要求 */
	for (i = 0U; i < 48U; i++)
		__NOP();
	GPIOB->scr = R5C_BIT(BSP_WG_R5_CD_CS_PIN);
	__DSB();
	return (SPI2->sts & (SPI_I2S_ROERR_FLAG | SPI_MMERR_FLAG | SPI_CCERR_FLAG)) == 0U;

fail:
	GPIOB->scr = R5C_BIT(BSP_WG_R5_CD_CS_PIN);
	__DSB();
	return false;
}

static bool r5c_cdctl_wr(uint8_t reg, uint8_t val)
{
	return r5c_cdctl_shift((uint8_t)(reg | 0x80U), &val, 1U);
}

static bool r5c_cdctl_rd(uint8_t reg, uint8_t *val)
{
	return r5c_cdctl_shift(reg, val, 1U);
}

#endif /* WG_FOC_USE_AT32F435_HAL */

/**
 * r5_usart6_send() - 通过 USB-C CH343P (USART6) 发送字节流
 * @ctx: 未使用
 * @data: 待发字节指针
 * @len: 字节长度
 *
 * Return: 已发送字节数
 */
static size_t r5_usart6_send(void *ctx, const uint8_t *data, size_t len)
{
	(void)ctx;
	if (data == NULL || len == 0U)
		return 0U;
#ifdef WG_FOC_USE_AT32F435_HAL
	{
		size_t i;

		for (i = 0U; i < len; i++) {
			uint32_t timeout = 20000U;

			while (!usart_flag_get(USART6, USART_TDBE_FLAG)) {
				if (--timeout == 0U)
					return i;
			}
			usart_data_transmit(USART6, (uint16_t)data[i]);
		}
		return len;
	}
#else
	return len;
#endif
}

/**
 * r5_usart6_recv() - 从 USB-C CH343P (USART6) 接收缓冲区非阻塞读取字节
 * @ctx: 未使用
 * @buf: 目标缓冲指针
 * @max_len: 最大读取长度
 *
 * Return: 实际读出字节数
 */
static size_t r5_usart6_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	(void)ctx;
	if (buf == NULL || max_len == 0U)
		return 0U;
#ifdef WG_FOC_USE_AT32F435_HAL
	while (usart_flag_get(USART6, USART_RDBF_FLAG))
		r5_ring_push(&s_usart6_rx, (uint8_t)usart_data_receive(USART6));
#endif
	return r5_ring_pop(&s_usart6_rx, buf, max_len);
}

/**
 * r5_usart3_send() - 通过 RS-485 USART3 备选直连发送字节流（自动控制 PB15 DE 方向脚）
 * @ctx: 未使用
 * @data: 待发字节指针
 * @len: 字节长度
 *
 * Return: 已发送字节数
 */
static size_t r5_usart3_send(void *ctx, const uint8_t *data, size_t len)
{
	(void)ctx;
	if (data == NULL || len == 0U)
		return 0U;
#ifdef WG_FOC_USE_AT32F435_HAL
	{
		size_t i;
		uint32_t timeout;

		GPIOB->scr = R5C_BIT(BSP_WG_R5_CD_MOSI_PIN); /* PB15=DE 拉高进入发送 */
		__DSB();
		for (i = 0U; i < 64U; i++)
			__NOP();
		for (i = 0U; i < len; i++) {
			timeout = 20000U;
			while (!usart_flag_get(USART3, USART_TDBE_FLAG)) {
				if (--timeout == 0U)
					break;
			}
			usart_data_transmit(USART3, (uint16_t)data[i]);
		}
		timeout = 40000U;
		while (!usart_flag_get(USART3, USART_TDC_FLAG)) {
			if (--timeout == 0U)
				break;
		}
		GPIOB->clr = R5C_BIT(BSP_WG_R5_CD_MOSI_PIN); /* 立刻释放 DE 回接收态 */
		__DSB();
		return len;
	}
#else
	return len;
#endif
}

/**
 * r5_usart3_recv() - 从 RS-485 USART3 备选直连接收缓冲非阻塞读取字节
 * @ctx: 未使用
 * @buf: 目标缓冲指针
 * @max_len: 最大读取字节数
 *
 * Return: 实际读出字节数
 */
static size_t r5_usart3_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	(void)ctx;
	if (buf == NULL || max_len == 0U)
		return 0U;
#ifdef WG_FOC_USE_AT32F435_HAL
	while (usart_flag_get(USART3, USART_RDBF_FLAG))
		r5_ring_push(&s_usart3_rx, (uint8_t)usart_data_receive(USART3));
#endif
	return r5_ring_pop(&s_usart3_rx, buf, max_len);
}

/**
 * r5_cdctl_send() - 剥离 KPCD 尾 2 字节 CRC 并经 CDCTL01A 硬件 CRC 发送完整 CDBUS 帧
 * @ctx: bsp_wg_r5_bus_router_t 指针
 * @data: 含 Modbus CRC16 的完整 KPCD 帧
 * @len: 帧总字节数（至少 5 字节）
 *
 * Return: 发送成功返回 len，否则返回 0
 */
static size_t r5_cdctl_send(void *ctx, const uint8_t *data, size_t len)
{
	bsp_wg_r5_bus_router_t *r = (bsp_wg_r5_bus_router_t *)ctx;

	if (r == NULL || data == NULL || len < 5U || len > KPCD_MAX_FRAME_LEN)
		return 0U;
#ifdef WG_FOC_USE_AT32F435_HAL
	{
		uint8_t flag = 0U;
		uint8_t tx_copy[KPCD_MAX_FRAME_LEN];
		size_t body_len = len - 2U; /* 剥离尾部 2 字节软件 CRC，由 CDCTL01A 硬件补齐 */

		if (!r->cdctl_ready || body_len < 3U)
			return 0U;
		if (!r5c_cdctl_rd(R5_CD_REG_INT_FLAG, &flag) || (flag & 0x20U) == 0U)
			return 0U;
		memcpy(tx_copy, data, body_len);
		if (!r5c_cdctl_shift((uint8_t)(R5_CD_REG_TX | 0x80U), tx_copy, body_len))
			return 0U;
		if (!r5c_cdctl_wr(R5_CD_REG_TX_CTRL, 0x03U))
			return 0U;
		return len;
	}
#else
	return len;
#endif
}

/**
 * r5_cdctl_recv() - 从 CDCTL01A RX FIFO 读出一帧并补回 2 字节 Modbus CRC16 供协议栈统一校验
 * @ctx: bsp_wg_r5_bus_router_t 指针
 * @buf: 输出缓冲指针
 * @max_len: 缓冲区最大容量
 *
 * Return: 实际写入字节数（0 表示无新帧）
 */
static size_t r5_cdctl_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	bsp_wg_r5_bus_router_t *r = (bsp_wg_r5_bus_router_t *)ctx;

	if (r == NULL || buf == NULL || max_len < 5U)
		return 0U;
#ifdef WG_FOC_USE_AT32F435_HAL
	{
		uint8_t flag = 0U;
		uint8_t hdr[3];
		size_t body_len;
		uint16_t crc;

		if (!r->cdctl_ready)
			return 0U;
		if (!r5c_cdctl_rd(R5_CD_REG_INT_FLAG, &flag) || (flag & 0x02U) == 0U)
			return 0U;
		r->cdctl_irq_pending = false;
		if (!r5c_cdctl_shift(R5_CD_REG_RX, hdr, 3U))
			return 0U;
		body_len = 3U + (size_t)hdr[2];
		if (body_len + 2U > max_len || hdr[2] > 253U) {
			(void)r5c_cdctl_wr(R5_CD_REG_RX_CTRL, 0x03U);
			return 0U;
		}
		memcpy(buf, hdr, 3U);
		if (hdr[2] > 0U && !r5c_cdctl_shift(R5_CD_REG_RX, &buf[3], hdr[2])) {
			(void)r5c_cdctl_wr(R5_CD_REG_RX_CTRL, 0x03U);
			return 0U;
		}
		(void)r5c_cdctl_wr(R5_CD_REG_RX_CTRL, 0x03U);
		crc = foc_crc16_modbus(buf, body_len);
		buf[body_len] = (uint8_t)(crc & 0xFFU);
		buf[body_len + 1U] = (uint8_t)((crc >> 8U) & 0xFFU);
		return body_len + 2U;
	}
#else
	return 0U;
#endif
}

static const foc_comm_ops_t k_r5_usart6_ops = {
    .send = r5_usart6_send,
    .recv = r5_usart6_recv,
};

static const foc_comm_ops_t k_r5_usart3_ops = {
    .send = r5_usart3_send,
    .recv = r5_usart3_recv,
};

static const foc_comm_ops_t k_r5_cdctl_ops = {
    .send = r5_cdctl_send,
    .recv = r5_cdctl_recv,
};

/* ==================== 3. 双轴虚拟通信口与帧级路由器实现 ==================== */

/**
 * r5_vport_push_frame() - 将一帧已校 CRC 的完整 KPCD 帧写入指定轴虚拟接收环
 * @vp: 单轴虚拟通信口指针
 * @frame: 完整帧字节指针
 * @len: 帧长度
 */
static void r5_vport_push_frame(bsp_wg_r5_virt_port_t *vp, const uint8_t *frame, size_t len)
{
	size_t used = (size_t)((vp->rx_head + BSP_WG_R5_ROUTER_RX_CAP - vp->rx_tail) %
			       BSP_WG_R5_ROUTER_RX_CAP);
	size_t free_space = BSP_WG_R5_ROUTER_RX_CAP - 1U - used;
	size_t i;

	if (len > free_space) {
		vp->rx_drop_bytes += (uint32_t)len;
		return;
	}
	for (i = 0U; i < len; i++) {
		vp->rx_ring[vp->rx_head] = frame[i];
		vp->rx_head = (uint16_t)((vp->rx_head + 1U) % BSP_WG_R5_ROUTER_RX_CAP);
	}
	vp->rx_frames++;
}

/**
 * r5_vport_send() - 轴协议栈发送回调：通过共享物理链路串行发送完整应答帧
 * @ctx: bsp_wg_r5_virt_port_t 指针
 * @data: 应答帧字节数组
 * @len: 帧字节数
 *
 * Return: 物理链路实际接收发送的字节数
 */
static size_t r5_vport_send(void *ctx, const uint8_t *data, size_t len)
{
	bsp_wg_r5_virt_port_t *vp = (bsp_wg_r5_virt_port_t *)ctx;
	size_t sent;

	if (vp == NULL || vp->router == NULL || data == NULL || len == 0U)
		return 0U;
	if (vp->router->phy.ops == NULL || vp->router->phy.ops->send == NULL)
		return 0U;

	sent = vp->router->phy.ops->send(vp->router->phy.ctx, data, len);
	if (sent > 0U) {
		vp->tx_frames++;
		vp->router->phy_tx_bytes += (uint32_t)sent;
	}
	return sent;
}

/**
 * r5_vport_recv() - 轴协议栈接收回调：从本轴虚拟接收环读出已分流帧字节
 * @ctx: bsp_wg_r5_virt_port_t 指针
 * @buf: 输出缓冲指针
 * @max_len: 最大读取长度
 *
 * Return: 实际读出字节数
 */
static size_t r5_vport_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	bsp_wg_r5_virt_port_t *vp = (bsp_wg_r5_virt_port_t *)ctx;
	size_t n = 0U;

	if (vp == NULL || buf == NULL || max_len == 0U)
		return 0U;
	while (n < max_len && vp->rx_tail != vp->rx_head) {
		buf[n++] = vp->rx_ring[vp->rx_tail];
		vp->rx_tail = (uint16_t)((vp->rx_tail + 1U) % BSP_WG_R5_ROUTER_RX_CAP);
	}
	return n;
}

static const foc_comm_ops_t k_r5_vport_ops = {
    .send = r5_vport_send,
    .recv = r5_vport_recv,
};

/**
 * bsp_wg_r5_comm_default_cfg() - 填充 R5 默认通信配置（USB-C USART6, 115200 bps, MAC 0x01/0x02）
 * @cfg: 通信配置结构体指针
 */
void bsp_wg_r5_comm_default_cfg(bsp_wg_r5_comm_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->mode = BSP_WG_R5_BUS_USB_USART6;
	cfg->mac_a = BSP_WG_R5_DEFAULT_MAC_A;
	cfg->mac_b = BSP_WG_R5_DEFAULT_MAC_B;
	cfg->baud_l = BSP_WG_R5_DEFAULT_BAUD;
	cfg->baud_h = BSP_WG_R5_DEFAULT_BAUD;
}

/**
 * bsp_wg_r5_router_init() - 初始化物理通信外设并装配双轴共享总线 MAC 路由器
 * @r: 路由器上下文指针
 * @cfg: 通信配置结构体指针（NULL 时使用默认 USB-C USART6 配置）
 *
 * Return: 初始化成功返回 FOC_OK，CDCTL01A 芯片校验失败或参数无效返回对应错误码
 */
foc_err_t bsp_wg_r5_router_init(bsp_wg_r5_bus_router_t *r, const bsp_wg_r5_comm_cfg_t *cfg)
{
	bsp_wg_r5_comm_cfg_t local_cfg;

	if (r == NULL)
		return FOC_ERR_INVALID_ARG;

	if (cfg != NULL)
		local_cfg = *cfg;
	else
		bsp_wg_r5_comm_default_cfg(&local_cfg);

	if (local_cfg.baud_l == 0UL)
		local_cfg.baud_l = BSP_WG_R5_DEFAULT_BAUD;
	if (local_cfg.baud_h == 0UL)
		local_cfg.baud_h = local_cfg.baud_l;

	memset(r, 0, sizeof(*r));
	r->cfg = local_cfg;
	r->vport[0].router = r;
	r->vport[0].axis_id = BSP_WG_R5_AXIS_A;
	r->vport[1].router = r;
	r->vport[1].axis_id = BSP_WG_R5_AXIS_B;

	switch (local_cfg.mode) {
	case BSP_WG_R5_BUS_USB_USART6:
		r->phy.ctx = r;
		r->phy.ops = &k_r5_usart6_ops;
#ifdef WG_FOC_USE_AT32F435_HAL
		crm_periph_clock_enable(CRM_USART6_PERIPH_CLOCK, TRUE);
		usart_init(USART6, local_cfg.baud_l, USART_DATA_8BITS, USART_STOP_1_BIT);
		usart_transmitter_enable(USART6, TRUE);
		usart_receiver_enable(USART6, TRUE);
		usart_interrupt_enable(USART6, USART_RDBF_INT, TRUE);
		usart_enable(USART6, TRUE);
		r5c_gpio_cfg(GPIOA, BSP_WG_R5_USB_TX_PIN, 2U, BSP_WG_R5_USB_UART_MUX);
		r5c_gpio_cfg(GPIOA, BSP_WG_R5_USB_RX_PIN, 2U, BSP_WG_R5_USB_UART_MUX);
#endif
		break;

	case BSP_WG_R5_BUS_RS485_USART3:
		r->phy.ctx = r;
		r->phy.ops = &k_r5_usart3_ops;
#ifdef WG_FOC_USE_AT32F435_HAL
		crm_periph_clock_enable(CRM_USART3_PERIPH_CLOCK, TRUE);
		GPIOB->clr = R5C_BIT(BSP_WG_R5_CD_MOSI_PIN);
		r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_MOSI_PIN, 1U, 0U); /* PB15=DE 输出低 */
		usart_init(USART3, local_cfg.baud_l, USART_DATA_8BITS, USART_STOP_1_BIT);
		usart_transmitter_enable(USART3, TRUE);
		usart_receiver_enable(USART3, TRUE);
		usart_interrupt_enable(USART3, USART_RDBF_INT, TRUE);
		usart_enable(USART3, TRUE);
		r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_SCK_PIN, 2U, BSP_WG_R5_RS485_UART_MUX);
		r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_CS_PIN, 2U, BSP_WG_R5_RS485_UART_MUX);
#endif
		break;

	case BSP_WG_R5_BUS_RS485_CDCTL:
		r->phy.ctx = r;
		r->phy.ops = &k_r5_cdctl_ops;
		r->cdctl_sysclk_hz = bsp_wg_r5_cdctl_sys_cal(local_cfg.baud_h);
#ifdef WG_FOC_USE_AT32F435_HAL
		{
			spi_init_type spi_cfg;
			uint8_t ver = 0U;
			uint32_t div_l;
			uint32_t div_h;

			crm_periph_clock_enable(CRM_SPI2_PERIPH_CLOCK, TRUE);
			GPIOB->scr = R5C_BIT(BSP_WG_R5_CD_CS_PIN);
			r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_CS_PIN, 1U, 0U);
			r5c_gpio_cfg(GPIOC, BSP_WG_R5_CD_IRQ_PIN, 0U, 0U);
			r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_SCK_PIN, 2U, BSP_WG_R5_CD_SPI_MUX);
			r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_MISO_PIN, 2U, BSP_WG_R5_CD_SPI_MUX);
			r5c_gpio_cfg(GPIOB, BSP_WG_R5_CD_MOSI_PIN, 2U, BSP_WG_R5_CD_SPI_MUX);

			spi_default_para_init(&spi_cfg);
			spi_cfg.transmission_mode = SPI_TRANSMIT_FULL_DUPLEX;
			spi_cfg.master_slave_mode = SPI_MODE_MASTER;
			spi_cfg.mclk_freq_division = SPI_MCLK_DIV_32;
			spi_cfg.first_bit_transmission = SPI_FIRST_BIT_MSB;
			spi_cfg.frame_bit_num = SPI_FRAME_8BIT;
			spi_cfg.clock_polarity = SPI_CLOCK_POLARITY_LOW;
			spi_cfg.clock_phase = SPI_CLOCK_PHASE_1EDGE;
			spi_cfg.cs_mode_selection = SPI_CS_SOFTWARE_MODE;
			spi_init(SPI2, &spi_cfg);
			spi_software_cs_internal_level_set(SPI2, SPI_SWCS_INTERNAL_LEVEL_HIGHT);
			spi_enable(SPI2, TRUE);

			if (!r5c_cdctl_rd(R5_CD_REG_VERSION, &ver) ||
			    ver != BSP_WG_R5_CDCTL_CHIP_VER)
				return FOC_ERR_FAULT;
			(void)r5c_cdctl_wr(R5_CD_REG_CLK_CTRL, 0x80U); /* 软复位 */

			if (r->cdctl_sysclk_hz > BSP_WG_R5_CDCTL_OSC_HZ) {
				bsp_wg_r5_cdctl_pll_t pll = bsp_wg_r5_cdctl_pll_cal(
				    BSP_WG_R5_CDCTL_OSC_HZ, r->cdctl_sysclk_hz);

				r->cdctl_sysclk_hz = pll.freq;
				(void)r5c_cdctl_wr(R5_CD_REG_PLL_N, pll.n);
				(void)r5c_cdctl_wr(R5_CD_REG_PLL_ML, (uint8_t)(pll.m & 0xFFU));
				(void)r5c_cdctl_wr(
				    R5_CD_REG_PLL_OD_MH,
				    (uint8_t)(((pll.d & 3U) << 4U) | ((pll.m >> 8U) & 1U)));
				(void)r5c_cdctl_wr(R5_CD_REG_PLL_CTRL, 0x10U);
				(void)r5c_cdctl_wr(R5_CD_REG_CLK_CTRL, 0x01U);
			}

			div_l = (r->cdctl_sysclk_hz + local_cfg.baud_l / 2UL) / local_cfg.baud_l;
			div_h = (r->cdctl_sysclk_hz + local_cfg.baud_h / 2UL) / local_cfg.baud_h;
			if (div_l > 0UL)
				div_l--;
			if (div_h > 0UL)
				div_h--;

			(void)r5c_cdctl_wr(R5_CD_REG_PIN_RE_CTRL, 0x10U); /* 硬件自动 /RE */
			(void)r5c_cdctl_wr(R5_CD_REG_FILTER, local_cfg.mac_a);
			(void)r5c_cdctl_wr(R5_CD_REG_FILTER_M0, local_cfg.mac_b);
			(void)r5c_cdctl_wr(R5_CD_REG_DIV_LS_L, (uint8_t)(div_l & 0xFFU));
			(void)r5c_cdctl_wr(R5_CD_REG_DIV_LS_H, (uint8_t)((div_l >> 8U) & 0xFFU));
			(void)r5c_cdctl_wr(R5_CD_REG_DIV_HS_L, (uint8_t)(div_h & 0xFFU));
			(void)r5c_cdctl_wr(R5_CD_REG_DIV_HS_H, (uint8_t)((div_h >> 8U) & 0xFFU));
			(void)r5c_cdctl_wr(R5_CD_REG_PIN_INT_CTRL, 0x00U);
			(void)r5c_cdctl_wr(R5_CD_REG_SETTING, 0x11U); /* 推挽 + CDBUS 仲裁 */
			(void)r5c_cdctl_wr(R5_CD_REG_INT_MASK, 0x02U);
			(void)r5c_cdctl_wr(R5_CD_REG_RX_CTRL, 0x11U);
			(void)r5c_cdctl_wr(R5_CD_REG_TX_CTRL, 0x11U);
		}
#endif
		r->cdctl_ready = true;
		break;

	case BSP_WG_R5_BUS_CUSTOM:
		r->phy = local_cfg.custom_phy;
		break;

	default:
		return FOC_ERR_INVALID_ARG;
	}

	return FOC_OK;
}

/**
 * bsp_wg_r5_router_set_macs() - 动态修改轴 A 与轴 B 单播 MAC 并同步刷新 CDCTL01A 滤波器
 * @r: 路由器上下文指针
 * @mac_a: 轴 A 新单播地址
 * @mac_b: 轴 B 新单播地址
 *
 * Return: 更新成功返回 FOC_OK，两轴地址冲突或为广播地址返回 FOC_ERR_INVALID_ARG
 */
foc_err_t bsp_wg_r5_router_set_macs(bsp_wg_r5_bus_router_t *r, uint8_t mac_a, uint8_t mac_b)
{
	if (r == NULL || mac_a == KPCD_MAC_BROADCAST || mac_b == KPCD_MAC_BROADCAST ||
	    mac_a == mac_b)
		return FOC_ERR_INVALID_ARG;

	r->cfg.mac_a = mac_a;
	r->cfg.mac_b = mac_b;
#ifdef WG_FOC_USE_AT32F435_HAL
	if (r->cfg.mode == BSP_WG_R5_BUS_RS485_CDCTL && r->cdctl_ready) {
		(void)r5c_cdctl_wr(R5_CD_REG_FILTER, mac_a);
		(void)r5c_cdctl_wr(R5_CD_REG_FILTER_M0, mac_b);
	}
#endif
	return FOC_OK;
}

/**
 * bsp_wg_r5_router_axis_comm() - 导出指定轴 (0=轴 A, 1=轴 B) 的虚拟 foc_comm_if_t 句柄
 * @r: 路由器上下文指针
 * @axis: 轴索引（0/1）
 *
 * Return: 绑定对应虚拟端口的通信接口句柄
 */
foc_comm_if_t bsp_wg_r5_router_axis_comm(bsp_wg_r5_bus_router_t *r, uint8_t axis)
{
	foc_comm_if_t comm = {.ctx = NULL, .ops = &k_r5_vport_ops};

	if (r != NULL && axis < BSP_WG_R5_AXIS_COUNT)
		comm.ctx = &r->vport[axis];
	return comm;
}

/**
 * bsp_wg_r5_router_poll() - 从物理链路拉取字节流、重组校 CRC 并按 dst_mac 精准分发至轴 A/B
 * @r: 路由器上下文指针
 *
 * Return: 本次轮询成功分发到至少一个轴的合法 KPCD/WG-CDNP 帧总数
 */
size_t bsp_wg_r5_router_poll(bsp_wg_r5_bus_router_t *r)
{
	uint8_t tmp[128];
	size_t dispatched = 0U;

	if (r == NULL || r->phy.ops == NULL || r->phy.ops->recv == NULL)
		return 0U;

	for (;;) {
		size_t got = r->phy.ops->recv(r->phy.ctx, tmp, sizeof(tmp));
		size_t i;

		if (got == 0U)
			break;
		for (i = 0U; i < got; i++) {
			if (r->parse_len >= sizeof(r->parse_buf)) {
				memmove(r->parse_buf, &r->parse_buf[1], sizeof(r->parse_buf) - 1U);
				r->parse_len = sizeof(r->parse_buf) - 1U;
			}
			r->parse_buf[r->parse_len++] = tmp[i];
		}

		while (r->parse_len >= 5U) {
			uint8_t data_len = r->parse_buf[2];
			size_t frame_len = (size_t)data_len + 5U;

			if (data_len < 2U || frame_len > KPCD_MAX_FRAME_LEN) {
				memmove(r->parse_buf, &r->parse_buf[1], r->parse_len - 1U);
				r->parse_len--;
				continue;
			}
			if (r->parse_len < frame_len)
				break;

			{
				uint16_t calc_crc = foc_crc16_modbus(r->parse_buf, frame_len - 2U);
				uint16_t rx_crc =
				    (uint16_t)r->parse_buf[frame_len - 2U] |
				    (uint16_t)((uint16_t)r->parse_buf[frame_len - 1U] << 8U);

				if (calc_crc != rx_crc) {
					r->phy_crc_errors++;
					memmove(r->parse_buf, &r->parse_buf[1], r->parse_len - 1U);
					r->parse_len--;
					continue;
				}
			}

			{
				uint8_t dst_mac = r->parse_buf[1];

				r->phy_rx_frames++;
				if (dst_mac == r->cfg.mac_a) {
					r5_vport_push_frame(&r->vport[0], r->parse_buf, frame_len);
					dispatched++;
				} else if (dst_mac == r->cfg.mac_b) {
					r5_vport_push_frame(&r->vport[1], r->parse_buf, frame_len);
					dispatched++;
				} else if (dst_mac == KPCD_MAC_BROADCAST) {
					r5_vport_push_frame(&r->vport[0], r->parse_buf, frame_len);
					r5_vport_push_frame(&r->vport[1], r->parse_buf, frame_len);
					dispatched++;
				}
			}

			if (r->parse_len > frame_len) {
				memmove(r->parse_buf, &r->parse_buf[frame_len],
					r->parse_len - frame_len);
				r->parse_len -= frame_len;
			} else {
				r->parse_len = 0U;
			}
		}
	}

	return dispatched;
}

/**
 * bsp_wg_r5_router_send_text() - 向调试串口发送 ASCII 文本（如参数辨识结果摘要）
 * @r: 路由器上下文指针
 * @text: 以 '\0' 结尾的 ASCII 字符串
 *
 * 在 RS-485 CDCTL01A 二进制总线上自动静默，防止干扰硬件帧格式；
 * 在 USB-C USART6 / CUSTOM 模式下直接输出文本。
 *
 * Return: 实际发送字节数
 */
size_t bsp_wg_r5_router_send_text(bsp_wg_r5_bus_router_t *r, const char *text)
{
	if (r == NULL || text == NULL)
		return 0U;
	if (r->cfg.mode == BSP_WG_R5_BUS_RS485_CDCTL)
		return 0U;
	if (r->phy.ops == NULL || r->phy.ops->send == NULL)
		return 0U;
	return r->phy.ops->send(r->phy.ctx, (const uint8_t *)text, strlen(text));
}

/**
 * bsp_wg_r5_comm_on_cdctl_irq() - PC5 (CD_INT) 下降沿外部中断置位回调
 * @r: 路由器上下文指针
 */
void bsp_wg_r5_comm_on_cdctl_irq(bsp_wg_r5_bus_router_t *r)
{
	if (r != NULL)
		r->cdctl_irq_pending = true;
}

/**
 * bsp_wg_r5_usb_uart_comm() - 导出裸 USB-C CH343P (USART6) 物理通信句柄
 *
 * Return: 指向 USART6 的 foc_comm_if_t 句柄
 */
foc_comm_if_t bsp_wg_r5_usb_uart_comm(void)
{
	foc_comm_if_t c = {.ctx = NULL, .ops = &k_r5_usart6_ops};

	return c;
}
