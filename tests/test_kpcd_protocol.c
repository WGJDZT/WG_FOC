/*
 * test_kpcd_protocol.c - KPCD Rev4.4 协议逐字节单元测试（对照官方协议文档报文示例）
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "core/controller.h"
#include "comm/kpcd_protocol.h"

static int g_failures = 0;

typedef struct {
	uint8_t tx_buf[512];
	size_t tx_len;
} mock_comm_t;

/**
 * mock_send() - 模拟串口发送回调，将协议回复字节追加至内存缓冲区
 * @ctx: mock_comm_t 模拟通信上下文指针
 * @data: 待发送字节数组指针
 * @len: 待发送字节长度（单位：byte）
 *
 * Return: 本次接收处理的字节数（固定返回 len）
 */
static size_t mock_send(void *ctx, const uint8_t *data, size_t len)
{
	mock_comm_t *c = (mock_comm_t *)ctx;

	if (c->tx_len + len <= sizeof(c->tx_buf)) {
		memcpy(&c->tx_buf[c->tx_len], data, len);
		c->tx_len += len;
	}
	return len;
}

/**
 * mock_recv() - 模拟串口接收空桩回调（本测试通过 feed_bytes 主动注入报文）
 * @ctx: mock_comm_t 模拟通信上下文指针（未使用）
 * @buf: 接收缓冲区指针（未使用）
 * @max_len: 缓冲区最大容量（单位：byte，未使用）
 *
 * Return: 恒返回 0 表示无异步接收数据
 */
static size_t mock_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	(void)ctx;
	(void)buf;
	(void)max_len;
	return 0U;
}

static const foc_comm_ops_t k_mock_comm_ops = {.send = mock_send, .recv = mock_recv};

/* 用于测试 IAP 端口 0x08 的内存模拟 Flash */
static uint8_t g_mock_flash[256];

/**
 * mock_flash_erase() - 模拟 IAP 端口 0x08 的 Flash 擦除操作（将目标区间置 0xFF）
 * @ctx: 钩子上下文指针（未使用）
 * @addr: 目标擦除起始地址（本桩忽略基址，从模拟区偏移 0 开始）
 * @len: 擦除长度（单位：byte，上限 256）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示长度超出模拟 Flash 容量
 */
static foc_err_t mock_flash_erase(void *ctx, uint32_t addr, uint32_t len)
{
	(void)ctx;
	(void)addr;
	if (len > sizeof(g_mock_flash))
		return FOC_ERR_INVALID_ARG;
	memset(g_mock_flash, 0xFF, len);
	return FOC_OK;
}

/**
 * mock_flash_write() - 模拟 IAP 端口 0x08 的 Flash 写入操作
 * @ctx: 钩子上下文指针（未使用）
 * @addr: 写入目标地址（取低 8 位映射到 256 字节模拟 Flash）
 * @data: 待写入源数据缓冲区指针
 * @len: 写入字节数（单位：byte）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示写入区间越界
 */
static foc_err_t mock_flash_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
	uint32_t off = addr & 0xFFU;

	(void)ctx;
	if (off + len > sizeof(g_mock_flash))
		return FOC_ERR_INVALID_ARG;
	memcpy(&g_mock_flash[off], data, len);
	return FOC_OK;
}

/**
 * mock_flash_read() - 模拟 IAP 端口 0x08 的 Flash 读取操作
 * @ctx: 钩子上下文指针（未使用）
 * @addr: 读取起始地址（取低 8 位映射到 256 字节模拟 Flash）
 * @data: 输出数据缓冲区指针
 * @len: 读取字节数（单位：byte）
 *
 * Return: FOC_OK 表示成功，FOC_ERR_INVALID_ARG 表示读取区间越界
 */
static foc_err_t mock_flash_read(void *ctx, uint32_t addr, uint8_t *data, size_t len)
{
	uint32_t off = addr & 0xFFU;

	(void)ctx;
	if (off + len > sizeof(g_mock_flash))
		return FOC_ERR_INVALID_ARG;
	memcpy(data, &g_mock_flash[off], len);
	return FOC_OK;
}

/**
 * check_bytes() - 逐字节比对协议回包与期望向量，不匹配时累计失败计数
 * @actual: 实际输出字节序列指针
 * @act_len: 实际输出字节长度（单位：byte）
 * @expected: 期望字节序列指针
 * @exp_len: 期望字节长度（单位：byte）
 * @msg: 断言失败时打印的用例描述字符串
 */
static void check_bytes(const uint8_t *actual, size_t act_len, const uint8_t *expected,
			size_t exp_len, const char *msg)
{
	if (act_len != exp_len || memcmp(actual, expected, exp_len) != 0) {
		fprintf(stderr, "FAIL: %s (act_len=%zu, exp_len=%zu)\n", msg, act_len, exp_len);
		g_failures++;
	}
}

typedef struct {
	mock_comm_t *comm;
	uint32_t bus_cb_cnt;
	uint8_t last_mac;
	uint32_t last_baud;
	size_t ack_len_at_bus_cb;
	uint32_t reboot_cb_cnt;
	uint8_t last_reboot_mode;
	size_t ack_len_at_reboot_cb;
} mock_sys_hook_ctx_t;

/**
 * mock_on_bus_cfg_changed() - 记录总线改参回调触发时刻已发出的应答字节数与新 MAC/波特率
 * @ctx: mock_sys_hook_ctx_t 结构体指针
 * @mac: 新单播 MAC 地址
 * @baud_rate: 新波特率（bps）
 */
static void mock_on_bus_cfg_changed(void *ctx, uint8_t mac, uint32_t baud_rate)
{
	mock_sys_hook_ctx_t *h = (mock_sys_hook_ctx_t *)ctx;

	h->bus_cb_cnt++;
	h->last_mac = mac;
	h->last_baud = baud_rate;
	h->ack_len_at_bus_cb = h->comm->tx_len;
}

/**
 * mock_on_reboot() - 记录软复位回调触发时刻已发出的应答字节数与重启模式
 * @ctx: mock_sys_hook_ctx_t 结构体指针
 * @mode: 重启模式（1=Bootloader, 2=APP）
 */
static void mock_on_reboot(void *ctx, uint8_t mode)
{
	mock_sys_hook_ctx_t *h = (mock_sys_hook_ctx_t *)ctx;

	h->reboot_cb_cnt++;
	h->last_reboot_mode = mode;
	h->ack_len_at_reboot_cb = h->comm->tx_len;
}

/**
 * main() - KPCD Rev4.4 协议逐字节单元测试入口，校验信息查询、寄存器、快通道、静音、IAP
 * 与总线改参/复位时序
 *
 * Return: 全部测试向量通过返回 EXIT_SUCCESS，存在失败返回 EXIT_FAILURE
 */
int main(void)
{
	mock_comm_t comm_ctx = {0};
	mock_sys_hook_ctx_t sys_ctx = {.comm = &comm_ctx};
	foc_comm_if_t comm = {.ctx = &comm_ctx, .ops = &k_mock_comm_ops};
	foc_motor_t motor;
	foc_controller_cfg_t mcfg;
	foc_protocol_t proto;
	kpcd_hooks_t hooks = {.ctx = &sys_ctx,
			      .flash_erase = mock_flash_erase,
			      .flash_write = mock_flash_write,
			      .flash_read = mock_flash_read,
			      .on_save_conf = NULL,
			      .on_reboot = mock_on_reboot,
			      .on_encoder_cali = NULL,
			      .on_bus_cfg_changed = mock_on_bus_cfg_changed};
	const uint8_t req_info[] = {0x00, 0xfe, 0x02, 0x40, 0x01, 0x44, 0x28};
	const uint8_t req_wr[] = {0x00, 0xfe, 0x09, 0x40, 0x05, 0x20, 0x24,
				  0x01, 0x04, 0x03, 0x02, 0x01, 0x59, 0x4c};
	const uint8_t exp_wr[] = {0xfe, 0x00, 0x03, 0x05, 0x40, 0x00, 0x34, 0x40};
	const uint8_t req_rd[] = {0x00, 0xfe, 0x06, 0x40, 0x05, 0x00, 0x24, 0x01, 0x04, 0x60, 0xa0};
	const uint8_t exp_rd[] = {0xfe, 0x00, 0x07, 0x05, 0x40, 0x00,
				  0x04, 0x03, 0x02, 0x01, 0x3f, 0x87};
	const uint8_t req_tp_en[] = {0x00, 0xfe, 0x06, 0x40, 0x05, 0x20,
				     0x00, 0x04, 0x05, 0xe9, 0xfb};
	const uint8_t req_90deg[] = {0x00, 0xfe, 0x09, 0x40, 0x05, 0x20, 0x50,
				     0x01, 0x00, 0x40, 0x00, 0x00, 0x63, 0xbc};
	const uint8_t req_qx[] = {0x00, 0xfe, 0x06, 0x40, 0x06, 0x00, 0x40, 0x00, 0x00, 0x65, 0x2c};
	uint8_t req_search[16] = {0x00, 0xff, 0x0b, 0x40, 0x01, 0x10, 0xf4, 0x01,
				  0x00, 0xff, 'N',  'O',  'P',	'E',  0x00, 0x00};
	const uint8_t req_iap_wr[] = {0x00, 0xfe, 0x0f, 0x40, 0x08, 0x20, 0x00, 0x60, 0x00, 0x08,
				      0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x4b, 0xdd};
	const uint8_t exp_iap_ok[] = {0xfe, 0x00, 0x03, 0x08, 0x40, 0x00, 0xa5, 0x83};
	const uint8_t req_iap_rd[] = {0x00, 0xfe, 0x08, 0x40, 0x08, 0x00, 0x00,
				      0x60, 0x00, 0x08, 0x08, 0x90, 0xe4};
	const uint8_t exp_iap_rd[] = {0xfe, 0x00, 0x0b, 0x08, 0x40, 0x00, 0x01, 0x02,
				      0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x69, 0x94};
	const uint8_t req_iap_crc[] = {0x00, 0xfe, 0x0b, 0x40, 0x08, 0x10, 0x00, 0x60,
				       0x00, 0x08, 0x08, 0x00, 0x00, 0x00, 0x82, 0xe9};
	const uint8_t exp_iap_crc[] = {0xfe, 0x00, 0x05, 0x08, 0x40, 0x00, 0xb0, 0xcf, 0x0f, 0x03};
	uint16_t scrc;

	foc_controller_default_cfg(&mcfg);
	(void)foc_controller_init(&motor, &mcfg);

	foc_protocol_init(&proto, comm, &motor);
	foc_protocol_set_hooks(&proto, &hooks);
	foc_protocol_set_info(
	    &proto, "M: kpfoc; S: 6f0089000350523250333420; HW: v4.3; BL: v5.0; SW: v5.1");

	/* 1. 协议 3.1 节：基础信息字符串查询 */
	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_info, sizeof(req_info));
	if (comm_ctx.tx_len != 74U || comm_ctx.tx_buf[0] != 0xfe || comm_ctx.tx_buf[1] != 0x00 ||
	    comm_ctx.tx_buf[2] != 0x45 || comm_ctx.tx_buf[72] != 0xd1 ||
	    comm_ctx.tx_buf[73] != 0xa0) {
		fprintf(stderr, "FAIL: 端口 01 信息查询回复不匹配 (len=%zu)\n", comm_ctx.tx_len);
		g_failures++;
	}

	/* 2. 协议 3.2.2 & 3.2.1 节：写入寄存器 0x0124 并回读 */
	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_wr, sizeof(req_wr));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_wr, sizeof(exp_wr),
		    "3.2.2 写寄存器 0x0124");

	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_rd, sizeof(req_rd));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_rd, sizeof(exp_rd),
		    "3.2.1 读寄存器 0x0124");

	/* 3. 协议 6.1 & 6.2 节：切入梯形规划模式并转动至 +90 度 */
	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_tp_en, sizeof(req_tp_en));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_wr, sizeof(exp_wr),
		    "6.1 进入梯形规划模式");
	if (motor.mode != FOC_MODE_POSITION ||
	    !foc_ctrl_path_get_traj_const(&motor.ctrl)->enabled) {
		fprintf(stderr, "FAIL: 电机未切入梯形规划位置模式\n");
		g_failures++;
	}

	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_90deg, sizeof(req_90deg));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_wr, sizeof(exp_wr),
		    "6.2 写入目标位置 +90 度");
	if (motor.target_pos.turns != 0 ||
	    fabsf(FOC_TO_FLOAT(motor.target_pos.angle) - 1.5707963f) > 1e-3f) {
		fprintf(stderr, "FAIL: target_pos 期望 (0, pi/2)，实际 (%ld, %.5f)\n",
			(long)motor.target_pos.turns, (double)FOC_TO_FLOAT(motor.target_pos.angle));
		g_failures++;
	}

	/* 4. 协议 6.3 节：端口 0x06 快速通道单轴部分写入 */
	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_qx, sizeof(req_qx));
	if (comm_ctx.tx_len != 12U || comm_ctx.tx_buf[3] != 0x06 || comm_ctx.tx_buf[4] != 0x40 ||
	    comm_ctx.tx_buf[5] != 0x00) {
		fprintf(stderr, "FAIL: 端口 06 快速读写回包异常 (len=%zu)\n", comm_ctx.tx_len);
		g_failures++;
	}

	/* 5. 协议 3.1.1 节：条件查找未命中时静音端口 05，基础查询后恢复 */
	scrc = kpcd_crc16(req_search, 14U);
	req_search[14] = (uint8_t)(scrc & 0xFFU);
	req_search[15] = (uint8_t)(scrc >> 8U);
	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_search, 16U);
	if (comm_ctx.tx_len != 0U || !proto.port05_muted) {
		fprintf(stderr, "FAIL: 条件查找未命中应不回复并静音端口 05\n");
		g_failures++;
	}
	foc_protocol_feed_bytes(&proto, req_rd, sizeof(req_rd));
	if (comm_ctx.tx_len != 0U) {
		fprintf(stderr, "FAIL: 端口 05 静音期间不应回复\n");
		g_failures++;
	}
	foc_protocol_feed_bytes(&proto, req_info, sizeof(req_info));
	if (proto.port05_muted) {
		fprintf(stderr, "FAIL: 基础查询后未解除端口 05 静音\n");
		g_failures++;
	}

	/* 6. 协议 3.4 节：IAP 写入、回读与 CRC 校验 (0xCFB0) */
	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_iap_wr, sizeof(req_iap_wr));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_iap_ok, sizeof(exp_iap_ok),
		    "3.4.2 IAP 写入");

	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_iap_rd, sizeof(req_iap_rd));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_iap_rd, sizeof(exp_iap_rd),
		    "3.4.3 IAP 回读");

	comm_ctx.tx_len = 0U;
	foc_protocol_feed_bytes(&proto, req_iap_crc, sizeof(req_iap_crc));
	check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_iap_crc, sizeof(exp_iap_crc),
		    "3.4.4 IAP CRC 校验");

	/* 7. 写 MAC (0x000F) + BAUD_RATE (0x0010..0x0013)：先以旧地址 0xFE 发 ACK，再触发改参回调
	 */
	{
		/* 连续写入 5 字节：MAC=0x12, BAUD_RATE=2000000 (0x001E8480 LE) */
		uint8_t req_bus[15] = {0x00, 0xfe, 0x0a, 0x40, 0x05, 0x20, 0x0f, 0x00,
				       0x12, 0x80, 0x84, 0x1e, 0x00, 0x00, 0x00};
		uint16_t bcrc = kpcd_crc16(req_bus, 13U);

		req_bus[13] = (uint8_t)(bcrc & 0xFFU);
		req_bus[14] = (uint8_t)(bcrc >> 8U);
		comm_ctx.tx_len = 0U;
		foc_protocol_feed_bytes(&proto, req_bus, sizeof(req_bus));
		check_bytes(comm_ctx.tx_buf, comm_ctx.tx_len, exp_wr, sizeof(exp_wr),
			    "写 MAC/BAUD 应先以旧地址返回 ACK");
		if (sys_ctx.bus_cb_cnt != 1UL || sys_ctx.last_mac != 0x12U ||
		    sys_ctx.last_baud != 2000000UL || sys_ctx.ack_len_at_bus_cb != sizeof(exp_wr) ||
		    proto.mac != 0x12U) {
			fprintf(stderr,
				"FAIL: on_bus_cfg_changed 触发时序或参数异常 (cnt=%lu, mac=0x%02x, "
				"baud=%lu, ack=%zu)\n",
				(unsigned long)sys_ctx.bus_cb_cnt, (unsigned)sys_ctx.last_mac,
				(unsigned long)sys_ctx.last_baud, sys_ctx.ack_len_at_bus_cb);
			g_failures++;
		}
	}

	/* 8. 新地址 0x12 下写 DO_REBOOT (0x0005)=2：须先发 ACK 再触发 on_reboot */
	{
		uint8_t req_rbt[11] = {0x00, 0x12, 0x06, 0x40, 0x05, 0x20,
				       0x05, 0x00, 0x02, 0x00, 0x00};
		uint16_t rcrc = kpcd_crc16(req_rbt, 9U);

		req_rbt[9] = (uint8_t)(rcrc & 0xFFU);
		req_rbt[10] = (uint8_t)(rcrc >> 8U);
		comm_ctx.tx_len = 0U;
		foc_protocol_feed_bytes(&proto, req_rbt, sizeof(req_rbt));
		if (comm_ctx.tx_len != 8U || comm_ctx.tx_buf[0] != 0x12U ||
		    sys_ctx.reboot_cb_cnt != 1UL || sys_ctx.last_reboot_mode != 2U ||
		    sys_ctx.ack_len_at_reboot_cb != 8U) {
			fprintf(stderr, "FAIL: on_reboot 应答后延迟触发验证失败\n");
			g_failures++;
		}
	}

	if (g_failures == 0) {
		printf("PASS: test_kpcd_protocol [FOC_USE_FLOAT=%d] (all PDF Rev4.4 vectors "
		       "matched)\n",
		       FOC_USE_FLOAT);
		return EXIT_SUCCESS;
	}
	fprintf(stderr, "FAILED: test_kpcd_protocol (%d failures)\n", g_failures);
	return EXIT_FAILURE;
}
