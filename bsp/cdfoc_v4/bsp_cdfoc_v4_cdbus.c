/*
 * bsp_cdfoc_v4_cdbus.c - CDFOC v4.3.1 板载 CDCTL01A (CDBUS RS-485) SPI2 驱动实现
 *
 * 参考 DUKELEC 官方 dukelec/cdnet (dev/cdctl.c, dev/cdctl_pll_cal.c) 与 dukelec/cdfoc 实现：
 *  1. 上电校验 CDREG_VERSION == 0x10，执行软复位并切至 12 MHz 晶振，计算最优 100~150 MHz PLL；
 *  2. 配置 RS-485 收发控制 (PIN_RE_CTRL=0x10)、推挽输出与仲裁模式、MAC/组播滤波器及双波特率；
 *  3. 通过内部字节流接收环与发送单帧暂存，桥接 CDCTL01A 硬件 CRC 帧与 WG_FOC kpcd_protocol
 *     字节流（foc_comm_if_t），使 foc_app_slow_loop() 自动完成 CDBUS/KPCD 帧收发。
 */

#include "bsp_cdfoc_v4_cdbus.h"
#include "core/math_util.h"

#include <string.h>

#ifdef WG_FOC_USE_STM32G4_HAL
#include "main.h"
extern SPI_HandleTypeDef hspi2; /* CDCTL01A (SPI2, Mode 0, 8-bit) */
#endif

/* 内部接收字节环与多帧发送环（单帧最大 3 字节头 + 253 载荷 = 256 B） */
#define CDFOC_CDBUS_RX_RING_SIZE (512U) /* 2 的幂，便于无分支掩码回绕 */
#define CDFOC_CDBUS_RX_RING_MASK (CDFOC_CDBUS_RX_RING_SIZE - 1U)
#define CDFOC_CDBUS_MAX_WIRE_FRAME (3U + CDFOC_CDCTL_MAX_PAYLOAD)
#define CDFOC_CDBUS_TX_QUEUE_MASK (CDFOC_CDBUS_TX_QUEUE_DEPTH - 1U)
#define CDFOC_CDBUS_MAX_BURST_RX (4U) /* 单次 poll 最多连续搬运帧数，防止高负载饿死主循环 */

typedef struct {
	uint8_t data[CDFOC_CDBUS_MAX_WIRE_FRAME];
	uint16_t len;
} cdfoc_cdbus_tx_slot_t;

static bsp_cdfoc_cdctl_stats_t s_stats;
static uint8_t s_active_mac = CDFOC_CDCTL_DEFAULT_MAC;
static uint32_t s_active_baud_l = CDFOC_CDCTL_DEFAULT_BAUD_L;
static uint32_t s_active_baud_h = CDFOC_CDCTL_DEFAULT_BAUD_H;
static volatile bool s_exti_pending = false;
static volatile bool s_spi_dma_busy = false;

static uint8_t s_rx_ring[CDFOC_CDBUS_RX_RING_SIZE];
static size_t s_rx_head = 0U;
static size_t s_rx_tail = 0U;

static cdfoc_cdbus_tx_slot_t s_tx_ring[CDFOC_CDBUS_TX_QUEUE_DEPTH];
static size_t s_tx_head = 0U;
static size_t s_tx_tail = 0U;

/* ==================== 1. 整数辅助与底层 SPI2 寄存器访问 ==================== */

/**
 * div_round_closest_u32() - 无符号 32 位四舍五入整数除法
 * @num: 被除数
 * @den: 除数（为 0 时安全返回 0）
 *
 * Return: 四舍五入后的商
 */
static uint32_t div_round_closest_u32(uint32_t num, uint32_t den)
{
	if (den == 0U)
		return 0U;
	return (num + (den >> 1)) / den;
}

/**
 * u32_abs_diff() - 计算两个无符号 32 位整数的绝对差值
 * @a: 第一个操作数
 * @b: 第二个操作数
 *
 * Return: |a - b|
 */
static uint32_t u32_abs_diff(uint32_t a, uint32_t b)
{
	return (a >= b) ? (a - b) : (b - a);
}

/**
 * cdctl_reg_read() - 通过 SPI2 读取 CDCTL01A 单字节寄存器
 * @addr: 寄存器地址（bit7 自动清零表示读操作）
 *
 * Return: 读取到的 8 位寄存器值（离线桩模式下版本寄存器返回 0x10，时钟状态返回就绪位）
 */
static uint8_t cdctl_reg_read(uint8_t addr)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	uint8_t tx[2];
	uint8_t rx[2] = {0U, 0U};

	tx[0] = (uint8_t)(addr & 0x7FU);
	tx[1] = 0x00U;
	HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_RESET);
	(void)HAL_SPI_TransmitReceive(&hspi2, tx, rx, 2U, 2U);
	HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_SET);
	return rx[1];
#else
	if (addr == CDCTL_REG_VERSION)
		return CDFOC_CDCTL_CHIP_VER;
	if (addr == CDCTL_REG_CLK_STATUS)
		return 0x04U;
	if (addr == CDCTL_REG_INT_FLAG)
		return CDCTL_BIT_FLAG_TX_BUF_CLEAN;
	return 0U;
#endif
}

/**
 * cdctl_reg_write() - 通过 SPI2 写入 CDCTL01A 单字节寄存器
 * @addr: 寄存器地址（自动置位 bit7=1 表示写操作）
 * @val: 待写入的 8 位寄存器值
 */
static void cdctl_reg_write(uint8_t addr, uint8_t val)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	uint8_t tx[2];

	tx[0] = (uint8_t)(addr | 0x80U);
	tx[1] = val;
	HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_RESET);
	(void)HAL_SPI_Transmit(&hspi2, tx, 2U, 2U);
	HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_SET);
#else
	(void)addr;
	(void)val;
#endif
}

/**
 * cdctl_fifo_read() - 从 CDCTL01A RX FIFO 突发读取指定字节数
 * @buf: 接收缓冲区指针
 * @len: 待读取字节数
 *
 * Return: FOC_OK 表示成功，FOC_ERR_TIMEOUT 表示底层 SPI 异常
 */
static foc_err_t cdctl_fifo_read(uint8_t *buf, size_t len)
{
	if (buf == NULL || len == 0U)
		return FOC_OK;
#ifdef WG_FOC_USE_STM32G4_HAL
	{
		uint8_t addr = CDCTL_REG_RX;
		HAL_StatusTypeDef st1, st2;

		HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_RESET);
		st1 = HAL_SPI_Transmit(&hspi2, &addr, 1U, 2U);
		st2 = HAL_SPI_Receive(&hspi2, buf, (uint16_t)len, 5U);
		HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_SET);
		return (st1 == HAL_OK && st2 == HAL_OK) ? FOC_OK : FOC_ERR_TIMEOUT;
	}
#else
	memset(buf, 0, len);
	return FOC_OK;
#endif
}

/**
 * cdctl_fifo_write() - 向 CDCTL01A TX FIFO 突发写入完整 CDBUS 帧（3 字节头 + 载荷）
 * @buf: 待发送帧缓冲区指针
 * @len: 帧总字节数（3 + payload_len）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_TIMEOUT 表示底层 SPI 异常
 */
static foc_err_t cdctl_fifo_write(const uint8_t *buf, size_t len)
{
	if (buf == NULL || len == 0U)
		return FOC_OK;
#ifdef WG_FOC_USE_STM32G4_HAL
	{
		uint8_t addr = (uint8_t)(CDCTL_REG_TX | 0x80U);
		HAL_StatusTypeDef st1, st2;

		HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_RESET);
		st1 = HAL_SPI_Transmit(&hspi2, &addr, 1U, 2U);
		/* STM32 HAL_SPI_Transmit 原型接受非 const uint8_t*，仅作只读发送 */
		st2 = HAL_SPI_Transmit(&hspi2, (uint8_t *)(uintptr_t)buf, (uint16_t)len, 5U);
		HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_SET);
		return (st1 == HAL_OK && st2 == HAL_OK) ? FOC_OK : FOC_ERR_TIMEOUT;
	}
#else
	(void)buf;
	(void)len;
	return FOC_OK;
#endif
}

/* ==================== 2. 内部字节环缓冲辅助 ==================== */

/**
 * rx_ring_push() - 将一帧组装好的 KPCD 字节流写入内部接收环形缓冲区
 * @data: 待入队字节指针
 * @len: 待入队字节数
 *
 * 若剩余空间不足以容纳整帧，则整帧丢弃并递增 rx_lost_cnt，避免半帧污染协议解析器。
 */
static void rx_ring_push(const uint8_t *data, size_t len)
{
	size_t used = (s_rx_head - s_rx_tail) & CDFOC_CDBUS_RX_RING_MASK;
	size_t free_space = (CDFOC_CDBUS_RX_RING_SIZE - 1U) - used;
	size_t i;

	if (len > free_space) {
		s_stats.rx_lost_cnt++;
		return;
	}
	for (i = 0U; i < len; i++) {
		s_rx_ring[s_rx_head] = data[i];
		s_rx_head = (s_rx_head + 1U) & CDFOC_CDBUS_RX_RING_MASK;
	}
}

/**
 * rx_ring_pop() - 从内部接收环形缓冲区弹出最多 max_len 字节
 * @buf: 输出缓冲区指针
 * @max_len: 最大读取字节数
 *
 * Return: 实际读出的字节数
 */
static size_t rx_ring_pop(uint8_t *buf, size_t max_len)
{
	size_t n = 0U;

	while (n < max_len && s_rx_tail != s_rx_head) {
		buf[n++] = s_rx_ring[s_rx_tail];
		s_rx_tail = (s_rx_tail + 1U) & CDFOC_CDBUS_RX_RING_MASK;
	}
	return n;
}

/* ==================== 3. PLL 与系统时钟计算（参考 dukelec/cdnet） ==================== */

/**
 * bsp_cdfoc_cdctl_default_cfg() - 填充标准 CDBUS 仲裁模式默认配置
 * @cfg: 输出配置结构体指针（不可为空）
 */
void bsp_cdfoc_cdctl_default_cfg(bsp_cdfoc_cdctl_cfg_t *cfg)
{
	if (cfg == NULL)
		return;

	memset(cfg, 0, sizeof(*cfg));
	cfg->mac = CDFOC_CDCTL_DEFAULT_MAC;
	cfg->filter_m[0] = 0xFFU;
	cfg->filter_m[1] = 0xFFU;
	cfg->mode = CDFOC_CDCTL_MODE_ARBITRATE;
	cfg->baud_l = CDFOC_CDCTL_DEFAULT_BAUD_L;
	cfg->baud_h = CDFOC_CDCTL_DEFAULT_BAUD_H;
	cfg->idle_wait_len = 10U;
	cfg->tx_permit_len = 20U;
	cfg->max_idle_len = 200U;
	cfg->tx_pre_len = 1U;
}

/**
 * bsp_cdfoc_cdctl_sys_cal() - 在 100~150 MHz 内搜索与目标波特率分频误差最小的系统时钟
 * @target_baud: 目标高速数据段波特率（单位：bps）
 *
 * Return: 最优系统时钟频率（单位：Hz）
 */
uint32_t bsp_cdfoc_cdctl_sys_cal(uint32_t target_baud)
{
	uint32_t best_clk = 150000000UL;
	uint32_t best_err = 0xFFFFFFFFUL;
	uint32_t c;

	if (target_baud == 0U)
		return best_clk;

	for (c = 150000000UL; c >= 100000000UL; c -= 200000UL) {
		uint32_t div = div_round_closest_u32(c, target_baud);
		uint32_t actual_baud;
		uint32_t err;

		if (div < 3U)
			div = 3U;
		if (div > 65535U)
			div = 65535U;
		actual_baud = div_round_closest_u32(c, div);
		err = u32_abs_diff(actual_baud, target_baud);
		if (err < best_err) {
			best_clk = c;
			best_err = err;
			if (err == 0U)
				break;
		}
	}
	return best_clk;
}

/**
 * bsp_cdfoc_cdctl_pll_cal() - 计算 CDCTL01A 内部 PLL 的最优 (N, M, OD) 分频参数
 * @input_hz: 外部晶振输入频率（CDFOC v4.3.1 为 12 MHz）
 * @target_hz: 目标系统时钟频率（单位：Hz，通常由 bsp_cdfoc_cdctl_sys_cal() 给出）
 *
 * 严格遵循 CDCTL01A 硬件约束：鉴相输入 1~15 MHz（优选 8 MHz）、VCO 100~500 MHz（优选 300 MHz），
 * 输出分频编码 d=2 映射为硬件寄存器值 3（/4）。
 *
 * Return: 最优 PLL 寄存器参数与实际合成频率
 */
bsp_cdfoc_cdctl_pll_t bsp_cdfoc_cdctl_pll_cal(uint32_t input_hz, uint32_t target_hz)
{
	bsp_cdfoc_cdctl_pll_t best = {0U, 0U, 0U, 0U};
	uint32_t best_err = 0xFFFFFFFFUL;
	uint32_t best_dev = 0xFFFFFFFFUL;
	uint32_t d;

	for (d = 0U; d <= 2U; d++) {
		uint32_t factor_d = 1UL << d;
		int n;

		for (n = 31; n >= 0; n--) {
			uint32_t div_freq = div_round_closest_u32(input_hz, (uint32_t)(n + 2));
			uint32_t m;

			if (div_freq < 1000000UL)
				continue;
			if (div_freq > 15000000UL)
				break;

			for (m = 0U; m < 512U; m++) {
				uint32_t vco_freq = div_freq * (m + 2U);
				uint32_t out_freq;
				uint32_t err;
				uint32_t dev;

				if (vco_freq < 100000000UL)
					continue;
				if (vco_freq > 500000000UL)
					break;

				out_freq = div_round_closest_u32(vco_freq, factor_d);
				err = u32_abs_diff(out_freq, target_hz);
				dev = u32_abs_diff(div_freq, 8000000UL) * 10UL +
				      u32_abs_diff(vco_freq, 300000000UL);

				if (err < best_err || (err == best_err && dev < best_dev)) {
					best.n = (uint8_t)n;
					best.m = (uint16_t)m;
					best.d = (uint8_t)d;
					best.freq = out_freq;
					best_err = err;
					best_dev = dev;
				}
			}
		}
	}

	if (best.d == 2U)
		best.d = 3U;
	return best;
}

/* ==================== 4. CDCTL01A 初始化与波特率设置 ==================== */

/**
 * cdctl_wait_clk_ready() - 轮询等待 CDCTL01A 时钟切换完成标志位（带超时保护）
 *
 * Return: FOC_OK 表示时钟切换锁定，FOC_ERR_TIMEOUT 表示超时未就绪
 */
static foc_err_t cdctl_wait_clk_ready(void)
{
	uint32_t retry;

	for (retry = 0U; retry < 100000U; retry++) {
		if ((cdctl_reg_read(CDCTL_REG_CLK_STATUS) & 0x04U) != 0U)
			return FOC_OK;
	}
	return FOC_ERR_TIMEOUT;
}

/**
 * bsp_cdfoc_cdctl_set_mac() - 动态更新 CDCTL01A 单播硬件地址滤波寄存器 (FILTER)
 * @mac: 新本机单播 MAC 地址（0x00 ~ 0xFE）
 *
 * Return: FOC_OK 表示写入成功
 */
foc_err_t bsp_cdfoc_cdctl_set_mac(uint8_t mac)
{
	s_active_mac = mac;
	cdctl_reg_write(CDCTL_REG_FILTER, mac);
	return FOC_OK;
}

/**
 * bsp_cdfoc_cdctl_get_mac() - 获取当前写入 CDCTL01A 硬件滤波器的单播 MAC 地址
 *
 * Return: 当前有效本机 MAC 地址
 */
uint8_t bsp_cdfoc_cdctl_get_mac(void)
{
	return s_active_mac;
}

/**
 * bsp_cdfoc_cdctl_set_baud() - 按当前 sysclk_hz 更新 CDCTL01A 低速与高速波特率分频寄存器
 * @baud_l: 仲裁段低速波特率（单位：bps）
 * @baud_h: 数据段高速波特率（单位：bps）
 *
 * Return: FOC_OK 表示写入成功，FOC_ERR_INVALID_ARG 表示波特率为 0 或时钟未初始化
 */
foc_err_t bsp_cdfoc_cdctl_set_baud(uint32_t baud_l, uint32_t baud_h)
{
	uint32_t div_l, div_h;

	if (s_stats.sysclk_hz == 0U || baud_l == 0U || baud_h == 0U)
		return FOC_ERR_INVALID_ARG;

	div_l = div_round_closest_u32(s_stats.sysclk_hz, baud_l);
	div_h = div_round_closest_u32(s_stats.sysclk_hz, baud_h);
	div_l = (div_l > 3U) ? (div_l - 1U) : 2U;
	div_h = (div_h > 3U) ? (div_h - 1U) : 2U;
	if (div_l > 65535U)
		div_l = 65535U;
	if (div_h > 65535U)
		div_h = 65535U;

	cdctl_reg_write(CDCTL_REG_DIV_LS_L, (uint8_t)(div_l & 0xFFU));
	cdctl_reg_write(CDCTL_REG_DIV_LS_H, (uint8_t)(div_l >> 8));
	cdctl_reg_write(CDCTL_REG_DIV_HS_L, (uint8_t)(div_h & 0xFFU));
	cdctl_reg_write(CDCTL_REG_DIV_HS_H, (uint8_t)(div_h >> 8));
	s_active_baud_l = baud_l;
	s_active_baud_h = baud_h;
	return FOC_OK;
}

/**
 * bsp_cdfoc_cdctl_get_baud() - 获取当前生效的 CDCTL01A 低速与高速波特率配置
 * @baud_l: 输出仲裁段低速波特率指针（可为 NULL）
 * @baud_h: 输出数据段高速波特率指针（可为 NULL）
 */
void bsp_cdfoc_cdctl_get_baud(uint32_t *baud_l, uint32_t *baud_h)
{
	if (baud_l != NULL)
		*baud_l = s_active_baud_l;
	if (baud_h != NULL)
		*baud_h = s_active_baud_h;
}

/**
 * bsp_cdfoc_cdctl_wait_tx_idle() - 排空发送环并有限次等待 CDCTL01A 硬件 TX 移位完成
 * @max_retry: 最大轮询次数上限（防止总线卡死导致死循环，0 时使用默认值 2000）
 *
 * 供动态切波特率或软复位前调用，确保最后一条 KPCD 写应答 ACK 完整发送至 RS-485 总线。
 *
 * Return: FOC_OK 表示发送已全部完成，FOC_ERR_TIMEOUT 表示等待超时
 */
foc_err_t bsp_cdfoc_cdctl_wait_tx_idle(uint32_t max_retry)
{
	uint32_t limit = (max_retry > 0U) ? max_retry : 2000U;
	uint32_t i;

	for (i = 0U; i < limit; i++) {
		if (s_tx_tail != s_tx_head)
			bsp_cdfoc_cdctl_poll();
		if (s_tx_tail == s_tx_head && !s_spi_dma_busy &&
		    (cdctl_reg_read(CDCTL_REG_INT_FLAG) & CDCTL_BIT_FLAG_TX_BUF_CLEAN) != 0U) {
			return FOC_OK;
		}
	}
	return FOC_ERR_TIMEOUT;
}

/**
 * bsp_cdfoc_cdctl_init() - 初始化板载 CDCTL01A CDBUS 控制器
 * @cfg: 总线配置结构体指针（为空时自动使用标准默认配置）
 *
 * 执行流程与 dukelec/cdnet 保持一致：
 *  1. 校验版本号 0x10，写入 CLK_CTRL=0x80 执行软复位；
 *  2. 切换至外部 12 MHz 晶振，计算并写入 PLL 寄存器，使能并切换至 PLL 系统时钟；
 *  3. 使能 RS-485 PHY 接收控制 (PIN_RE_CTRL=0x10)，配置推挽驱动、仲裁模式、MAC/组播滤波器；
 *  4. 写入总线时序参数、高低速波特率分频，清空 RX FIFO 并使能中断屏蔽位。
 *
 * Return: FOC_OK 表示初始化成功，FOC_ERR_TIMEOUT 表示版本不匹配或 PLL 未锁定
 */
foc_err_t bsp_cdfoc_cdctl_init(const bsp_cdfoc_cdctl_cfg_t *cfg)
{
	bsp_cdfoc_cdctl_cfg_t local_cfg;
	bsp_cdfoc_cdctl_pll_t pll;
	uint32_t target_sysclk;
	uint8_t ver;
	uint8_t setting;
	foc_err_t err;

	if (cfg != NULL)
		local_cfg = *cfg;
	else
		bsp_cdfoc_cdctl_default_cfg(&local_cfg);

	if (local_cfg.mode >= 4U)
		return FOC_ERR_INVALID_ARG;

	memset(&s_stats, 0, sizeof(s_stats));
	s_rx_head = 0U;
	s_rx_tail = 0U;
	s_tx_head = 0U;
	s_tx_tail = 0U;
	s_spi_dma_busy = false;
	s_exti_pending = false;

#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_SET);
#endif

	/* 1. 校验芯片版本号 0x10 */
	ver = cdctl_reg_read(CDCTL_REG_VERSION);
	if (ver != CDFOC_CDCTL_CHIP_VER)
		return FOC_ERR_TIMEOUT;

	/* 2. 软复位并切至外部 12 MHz 晶振，再配置内部 PLL */
	cdctl_reg_write(CDCTL_REG_CLK_CTRL, 0x80U);
	cdctl_reg_write(CDCTL_REG_CLK_CTRL, 0x00U);
	err = cdctl_wait_clk_ready();
	if (err != FOC_OK)
		return err;

	target_sysclk = bsp_cdfoc_cdctl_sys_cal(local_cfg.baud_h);
	pll = bsp_cdfoc_cdctl_pll_cal(CDFOC_CDCTL_OSC_CLK_HZ, target_sysclk);
	if (pll.freq == 0U)
		return FOC_ERR_TIMEOUT;
	s_stats.sysclk_hz = pll.freq;

	cdctl_reg_write(CDCTL_REG_PLL_N, pll.n);
	cdctl_reg_write(CDCTL_REG_PLL_ML, (uint8_t)(pll.m & 0xFFU));
	cdctl_reg_write(CDCTL_REG_PLL_OD_MH,
			(uint8_t)(((uint16_t)pll.d << 4) | ((pll.m >> 8) & 0x0FU)));
	cdctl_reg_write(CDCTL_REG_PLL_CTRL, 0x10U); /* 使能 PLL */
	cdctl_reg_write(CDCTL_REG_CLK_CTRL, 0x01U); /* 系统时钟切换至 PLL */
	err = cdctl_wait_clk_ready();
	if (err != FOC_OK)
		return err;

	/* 3. 使能板载 RS-485 收发器 RX 使能脚（SN65HVD75 RE） */
	cdctl_reg_write(CDCTL_REG_PIN_RE_CTRL, 0x10U);

	/* 4. 配置工作模式、推挽输出、MAC/组播滤波器与时序寄存器 */
	setting =
	    (uint8_t)((cdctl_reg_read(CDCTL_REG_SETTING) & 0x0FU) | CDCTL_BIT_SETTING_TX_PUSH_PULL);
	if (local_cfg.mode == CDFOC_CDCTL_MODE_ARBITRATE)
		setting |= CDCTL_BIT_SETTING_ARBITRATE;
	else if (local_cfg.mode == CDFOC_CDCTL_MODE_BREAK_SYNC)
		setting |= CDCTL_BIT_SETTING_BREAK_SYNC;
	else if (local_cfg.mode == CDFOC_CDCTL_MODE_FULL_DUPLEX)
		setting |= CDCTL_BIT_SETTING_FULL_DUPLEX;

	cdctl_reg_write(CDCTL_REG_SETTING, setting);
	(void)bsp_cdfoc_cdctl_set_mac(local_cfg.mac);
	cdctl_reg_write(CDCTL_REG_FILTER_M0, local_cfg.filter_m[0]);
	cdctl_reg_write(CDCTL_REG_FILTER_M1, local_cfg.filter_m[1]);
	cdctl_reg_write(CDCTL_REG_IDLE_WAIT_LEN, local_cfg.idle_wait_len);
	cdctl_reg_write(CDCTL_REG_TX_PERMIT_LEN_L, (uint8_t)(local_cfg.tx_permit_len & 0xFFU));
	cdctl_reg_write(CDCTL_REG_TX_PERMIT_LEN_H, (uint8_t)(local_cfg.tx_permit_len >> 8));
	cdctl_reg_write(CDCTL_REG_MAX_IDLE_LEN_L, (uint8_t)(local_cfg.max_idle_len & 0xFFU));
	cdctl_reg_write(CDCTL_REG_MAX_IDLE_LEN_H, (uint8_t)(local_cfg.max_idle_len >> 8));
	cdctl_reg_write(CDCTL_REG_TX_PRE_LEN, local_cfg.tx_pre_len);

	/* 5. 配置高低速波特率并清空 RX FIFO、开启接收与发送空闲中断屏蔽 */
	err = bsp_cdfoc_cdctl_set_baud(local_cfg.baud_l, local_cfg.baud_h);
	if (err != FOC_OK)
		return err;

	cdctl_reg_write(CDCTL_REG_RX_CTRL, CDCTL_BIT_RX_RST_ALL);
	cdctl_reg_write(CDCTL_REG_INT_MASK,
			(uint8_t)(CDCTL_BIT_FLAG_RX_PENDING | CDCTL_BIT_FLAG_RX_LOST |
				  CDCTL_BIT_FLAG_RX_ERROR | CDCTL_BIT_FLAG_TX_ERROR));
	return FOC_OK;
}

/* ==================== 5. 硬件 CRC 帧与 KPCD 字节流桥接 ==================== */

/**
 * bsp_cdfoc_cdctl_pack_rx_with_crc() - 为 CDCTL01A 硬件收包补回 2 字节 Modbus CRC-16
 * @cdbus_frame: CDCTL01A RX FIFO 读出的原始帧（[src, dst, len, payload...]）
 * @cdbus_len: 原始帧总字节数（必须等于 3 + payload_len）
 * @out_kpcd: 输出带 CRC-16 的 KPCD 帧缓冲区
 * @out_cap: 输出缓冲区容量（至少 cdbus_len + 2）
 *
 * Return: 输出 KPCD 帧总长度（cdbus_len + 2），参数非法返回 0
 */
size_t bsp_cdfoc_cdctl_pack_rx_with_crc(const uint8_t *cdbus_frame, size_t cdbus_len,
					uint8_t *out_kpcd, size_t out_cap)
{
	uint16_t crc;

	if (cdbus_frame == NULL || out_kpcd == NULL || cdbus_len < 3U)
		return 0U;
	if ((size_t)cdbus_frame[2] + 3U != cdbus_len)
		return 0U;
	if (out_cap < cdbus_len + 2U)
		return 0U;

	memcpy(out_kpcd, cdbus_frame, cdbus_len);
	crc = foc_crc16_modbus(cdbus_frame, cdbus_len);
	out_kpcd[cdbus_len] = (uint8_t)(crc & 0xFFU);
	out_kpcd[cdbus_len + 1U] = (uint8_t)(crc >> 8);
	return cdbus_len + 2U;
}

/**
 * bsp_cdfoc_cdctl_strip_tx_crc() - 剥离 KPCD 帧末尾 2 字节 CRC-16 以写入 CDCTL01A TX FIFO
 * @kpcd_frame: 上层 kpcd_protocol 输出的完整帧（[src, dst, len, payload..., crc_lo, crc_hi]）
 * @kpcd_len: 上层帧总字节数（必须等于 3 + payload_len + 2）
 * @out_cdbus: 输出无 CRC 的 CDCTL01A 载荷帧缓冲区
 * @out_cap: 输出缓冲区容量（至少 3 + payload_len）
 *
 * Return: 剥离 CRC 后的 CDCTL01A 帧长度（3 + payload_len），格式不匹配返回 0
 */
size_t bsp_cdfoc_cdctl_strip_tx_crc(const uint8_t *kpcd_frame, size_t kpcd_len, uint8_t *out_cdbus,
				    size_t out_cap)
{
	size_t wire_len;

	if (kpcd_frame == NULL || out_cdbus == NULL || kpcd_len < 5U)
		return 0U;
	if (kpcd_frame[2] > CDFOC_CDCTL_MAX_PAYLOAD)
		return 0U;

	wire_len = (size_t)kpcd_frame[2] + 3U;
	if (kpcd_len != wire_len + 2U || out_cap < wire_len)
		return 0U;

	memcpy(out_cdbus, kpcd_frame, wire_len);
	return wire_len;
}

/* ==================== 6. 多帧发送环、收发轮询与 foc_comm_if_t 适配 ==================== */

/**
 * tx_ring_count() - 计算当前待发送帧环形队列中的积压帧数
 *
 * Return: 积压帧数 [0, CDFOC_CDBUS_TX_QUEUE_DEPTH - 1]
 */
static size_t tx_ring_count(void)
{
	return (s_tx_head - s_tx_tail) & CDFOC_CDBUS_TX_QUEUE_MASK;
}

/**
 * tx_ring_push() - 将剥离 CRC 后的 CDBUS 载荷帧压入多帧发送环
 * @wire: 无 CRC 帧字节指针（3 字节头 + payload）
 * @wire_len: 帧总字节数
 *
 * Return: true 表示成功入队，false 表示发送环满（同时递增 tx_drop_cnt）
 */
static bool tx_ring_push(const uint8_t *wire, size_t wire_len)
{
	size_t next = (s_tx_head + 1U) & CDFOC_CDBUS_TX_QUEUE_MASK;

	if (next == s_tx_tail || wire_len > CDFOC_CDBUS_MAX_WIRE_FRAME) {
		s_stats.tx_drop_cnt++;
		return false;
	}
	memcpy(s_tx_ring[s_tx_head].data, wire, wire_len);
	s_tx_ring[s_tx_head].len = (uint16_t)wire_len;
	s_tx_head = next;
	return true;
}

/**
 * bsp_cdfoc_cdctl_on_exti() - 供 PC6 (CD_INT) 下降沿外部中断置位待处理标志
 */
void bsp_cdfoc_cdctl_on_exti(void)
{
	s_exti_pending = true;
}

/**
 * bsp_cdfoc_cdctl_is_irq_pending() - 查询是否存在未消费的 PC6 (CD_INT) 中断事件
 *
 * Return: true 表示有待处理中断事件
 */
bool bsp_cdfoc_cdctl_is_irq_pending(void)
{
	return s_exti_pending;
}

/**
 * bsp_cdfoc_cdctl_tx_pending_count() - 查询发送环形队列中尚未送入硬件的积压帧数
 *
 * Return: 积压帧数
 */
size_t bsp_cdfoc_cdctl_tx_pending_count(void)
{
	return tx_ring_count();
}

/**
 * bsp_cdfoc_cdctl_on_spi_dma_cplt() - SPI2 异步 DMA 传输完成回调，释放片选并清除忙标志
 */
void bsp_cdfoc_cdctl_on_spi_dma_cplt(void)
{
#ifdef WG_FOC_USE_STM32G4_HAL
	HAL_GPIO_WritePin(CD_CS_GPIO_Port, CD_CS_Pin, GPIO_PIN_SET);
#endif
	s_spi_dma_busy = false;
}

/**
 * bsp_cdfoc_cdctl_poll() - 轮询 CDCTL01A 状态标志，突发搬运 RX FIFO 与顺序派发多帧 TX 队列
 *
 * 建议在主循环 slow_loop 前调用；也可在检测到 bsp_cdfoc_cdctl_is_irq_pending() 为 true 时调用。
 */
void bsp_cdfoc_cdctl_poll(void)
{
	uint8_t flags;
	uint8_t burst;

	if (s_spi_dma_busy)
		return;

	s_exti_pending = false;

	/* 1. 突发搬运 RX FIFO（单次最多 CDFOC_CDBUS_MAX_BURST_RX 帧，兼顾 1~5 Mbps
	 * 吞吐与主循环实时性） */
	for (burst = 0U; burst < CDFOC_CDBUS_MAX_BURST_RX; burst++) {
		flags = cdctl_reg_read(CDCTL_REG_INT_FLAG);

		if (burst == 0U) {
			if ((flags & CDCTL_BIT_FLAG_RX_LOST) != 0U)
				s_stats.rx_lost_cnt++;
			if ((flags & CDCTL_BIT_FLAG_RX_ERROR) != 0U)
				s_stats.rx_error_cnt++;
			if ((flags & CDCTL_BIT_FLAG_RX_BREAK) != 0U)
				s_stats.rx_break_cnt++;
			if ((flags & CDCTL_BIT_FLAG_TX_CD) != 0U)
				s_stats.tx_cd_cnt++;
			if ((flags & CDCTL_BIT_FLAG_TX_ERROR) != 0U)
				s_stats.tx_error_cnt++;
		}

		if ((flags & CDCTL_BIT_FLAG_RX_PENDING) == 0U)
			break;

		{
			uint8_t raw[CDFOC_CDBUS_MAX_WIRE_FRAME];
			uint8_t kpcd[CDFOC_CDBUS_MAX_WIRE_FRAME + 2U];

			if (cdctl_fifo_read(raw, 3U) == FOC_OK &&
			    raw[2] <= CDFOC_CDCTL_MAX_PAYLOAD) {
				size_t body_len = (size_t)raw[2] + 3U;

				if (raw[2] == 0U || cdctl_fifo_read(raw + 3U, raw[2]) == FOC_OK) {
					size_t kpcd_len = bsp_cdfoc_cdctl_pack_rx_with_crc(
					    raw, body_len, kpcd, sizeof(kpcd));

					if (kpcd_len > 0U) {
						rx_ring_push(kpcd, kpcd_len);
						s_stats.rx_cnt++;
					}
				}
			} else {
				s_stats.rx_len_err_cnt++;
			}
			/* 释放当前 RX 页并复位读指针 */
			cdctl_reg_write(CDCTL_REG_RX_CTRL, (uint8_t)(CDCTL_BIT_RX_CLR_PENDING |
								     CDCTL_BIT_RX_RST_POINTER));
		}
	}

	/* 2. 若多帧发送环非空且硬件 TX 缓冲空闲，则弹出队首帧送入 TX FIFO 并启动发送 */
	if (s_tx_tail != s_tx_head) {
		flags = cdctl_reg_read(CDCTL_REG_INT_FLAG);
		if ((flags & CDCTL_BIT_FLAG_TX_BUF_CLEAN) != 0U) {
			const cdfoc_cdbus_tx_slot_t *slot = &s_tx_ring[s_tx_tail];

			if (cdctl_fifo_write(slot->data, slot->len) == FOC_OK) {
				cdctl_reg_write(
				    CDCTL_REG_TX_CTRL,
				    (uint8_t)(CDCTL_BIT_TX_START | CDCTL_BIT_TX_RST_POINTER));
				s_stats.tx_cnt++;
			}
			s_tx_tail = (s_tx_tail + 1U) & CDFOC_CDBUS_TX_QUEUE_MASK;
		}
	}
}

/**
 * bsp_cdfoc_cdctl_get_stats() - 导出 CDCTL01A 运行时钟与收发错误统计快照
 * @out: 输出统计结构体指针（不可为空）
 */
void bsp_cdfoc_cdctl_get_stats(bsp_cdfoc_cdctl_stats_t *out)
{
	if (out == NULL)
		return;
	*out = s_stats;
}

/**
 * cdbus_comm_send() - foc_comm_if_t 发送回调：剥离 KPCD 尾部 CRC 并压入多帧 TX 队列或直发
 * @ctx: 通信上下文指针（未使用，可为 NULL）
 * @data: 上层 kpcd_protocol 发送的完整帧字节指针
 * @len: 帧总字节数（3 + payload_len + 2）
 *
 * Return: 成功受理则返回 len，格式非法或发送环满则返回 0
 */
static size_t cdbus_comm_send(void *ctx, const uint8_t *data, size_t len)
{
	uint8_t wire[CDFOC_CDBUS_MAX_WIRE_FRAME];
	size_t wire_len;

	(void)ctx;
	wire_len = bsp_cdfoc_cdctl_strip_tx_crc(data, len, wire, sizeof(wire));
	if (wire_len == 0U)
		return 0U;

	/* 仅在发送环为空、无 DMA 占用且硬件 TX 空闲时直发；否则按 FIFO 顺序入队保序 */
	if (!s_spi_dma_busy && s_tx_tail == s_tx_head) {
		uint8_t flags = cdctl_reg_read(CDCTL_REG_INT_FLAG);

		if ((flags & CDCTL_BIT_FLAG_TX_BUF_CLEAN) != 0U) {
			if (cdctl_fifo_write(wire, wire_len) != FOC_OK)
				return 0U;
			cdctl_reg_write(CDCTL_REG_TX_CTRL,
					(uint8_t)(CDCTL_BIT_TX_START | CDCTL_BIT_TX_RST_POINTER));
			s_stats.tx_cnt++;
			return len;
		}
	}

	return tx_ring_push(wire, wire_len) ? len : 0U;
}

/**
 * cdbus_comm_recv() - foc_comm_if_t 接收回调：先推进一次 CDCTL 轮询再吐出接收字节流
 * @ctx: 通信上下文指针（未使用，可为 NULL）
 * @buf: 输出字节缓冲区指针
 * @max_len: 最大读取字节数
 *
 * Return: 实际读出的字节数
 */
static size_t cdbus_comm_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	(void)ctx;
	if (buf == NULL || max_len == 0U)
		return 0U;

	bsp_cdfoc_cdctl_poll();
	return rx_ring_pop(buf, max_len);
}

static const foc_comm_ops_t k_cdfoc_cdbus_ops = {
    .send = cdbus_comm_send,
    .recv = cdbus_comm_recv,
};

/**
 * bsp_cdfoc_v4_cdbus_comm() - 导出绑定 CDCTL01A (SPI2) 的 foc_comm_if_t 通信抽象句柄
 *
 * Return: 已绑定 CDBUS RS-485 收发操作表的 foc_comm_if_t 句柄
 */
foc_comm_if_t bsp_cdfoc_v4_cdbus_comm(void)
{
	foc_comm_if_t comm = {.ctx = NULL, .ops = &k_cdfoc_cdbus_ops};

	return comm;
}
