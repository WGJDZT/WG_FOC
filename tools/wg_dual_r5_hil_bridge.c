/*
 * wg_dual_r5_hil_bridge.c - WG Dual FOC R5 真 C 固件 ↔ Python 上位机跨语言 PTY 联调桥
 *
 * 工作原理：
 *  1. 直接链接真实编译的 WG_FOC 核心库、WG Dual FOC R5 整板 BSP/应用编排 (wg_dual_r5_app.c)
 *     以及两套连续物理方程 PMSM 仿真电机 (tests/sim_pmsm.c)：
 *       - 轴 A (MAC=0x01, SPI AS5047P 16384 CPR): 7 极对（初始故意配 5 极对以验证自动极对数发现）,
 *         Rs=0.50 Ohm, Ld=Lq=0.45 mH, psi_f=15 mWb, J=0.00035 kg*m^2, B=0.00025 N*m*s/rad
 *       - 轴 B (MAC=0x02, ABZ 4096 CPR): 4 极对,
 *         Rs=0.60 Ohm, Ld=Lq=0.50 mH, psi_f=18 mWb, J=0.00030 kg*m^2, B=0.00020 N*m*s/rad
 *  2. 通过 Linux POSIX 伪终端 (posix_openpt) 暴露标准串口设备路径（启动后在 stdout 输出
 *     "PTY=/dev/pts/N"），可供 WG_FOC_Studio GUI 或 wg-foc-cli 以真实串口方式直接接入。
 *  3. 完整运行真实 20 kHz 快环、1 kHz 中环与慢环协议/辨识/IAP/SYNC 逻辑，支持 --speedup <N>
 *     倍率加速（默认 25x，使整套有感参数辨识在 ~0.4 秒墙钟内完成全套 20 kHz 闭环物理求解）。
 */

#define _XOPEN_SOURCE 600

#include "bsp_wg_dual_r5_cfg.h"
#include "bsp_wg_dual_r5_flash.h"
#include "tests/sim_pmsm.h"
#include "wg_dual_r5_app.h"

#include <errno.h>
#include <fcntl.h>
#include <math.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>

#define HIL_TWO_PI (6.28318530717958647692)
#define HIL_VBUS_RAW_24V (1897U)
#define HIL_NTC_RAW_25C (2048U)

typedef struct {
	int master_fd;
	int slave_keepalive_fd;
} hil_pty_t;

static volatile sig_atomic_t g_stop = 0;

/**
 * hil_on_signal() - 捕获 SIGINT/SIGTERM 信号以优雅退出联调桥进程
 * @sig: 信号编号
 */
static void hil_on_signal(int sig)
{
	(void)sig;
	g_stop = 1;
}

/**
 * hil_configure_raw_tty() - 将伪终端描述符设为纯二进制原始透传模式（禁回显与行缓冲）
 * @fd: 终端文件描述符
 *
 * Return: 成功返回 true，失败返回 false
 */
static bool hil_configure_raw_tty(int fd)
{
	struct termios tio;

	if (tcgetattr(fd, &tio) != 0)
		return false;
	tio.c_iflag &=
	    (tcflag_t) ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON);
	tio.c_oflag &= (tcflag_t) ~(OPOST);
	tio.c_lflag &= (tcflag_t) ~(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
	tio.c_cflag &= (tcflag_t) ~(CSIZE | PARENB);
	tio.c_cflag |= CS8;
	tio.c_cc[VMIN] = 0;
	tio.c_cc[VTIME] = 0;
	return tcsetattr(fd, TCSANOW, &tio) == 0;
}

/**
 * hil_pty_open() - 创建并初始化 POSIX 伪终端主从设备对（保持从端哨兵防断连 EIO）
 * @pty: 伪终端上下文指针
 * @slave_path_out: 从端设备路径输出缓冲
 * @path_cap: 输出缓冲容量
 *
 * Return: 成功返回 true，失败返回 false
 */
static bool hil_pty_open(hil_pty_t *pty, char *slave_path_out, size_t path_cap)
{
	const char *sname;
	int flags;

	pty->master_fd = -1;
	pty->slave_keepalive_fd = -1;

	pty->master_fd = posix_openpt(O_RDWR | O_NOCTTY);
	if (pty->master_fd < 0)
		return false;
	if (grantpt(pty->master_fd) != 0 || unlockpt(pty->master_fd) != 0)
		return false;

	sname = ptsname(pty->master_fd);
	if (sname == NULL || strlen(sname) + 1U > path_cap)
		return false;
	memcpy(slave_path_out, sname, strlen(sname) + 1U);

	(void)hil_configure_raw_tty(pty->master_fd);
	/* 保持一个从端句柄打开，避免上位机短连接/CLI 退出后主端 read 出现 EIO */
	pty->slave_keepalive_fd = open(slave_path_out, O_RDWR | O_NOCTTY);
	if (pty->slave_keepalive_fd >= 0)
		(void)hil_configure_raw_tty(pty->slave_keepalive_fd);

	flags = fcntl(pty->master_fd, F_GETFL, 0);
	if (flags >= 0)
		(void)fcntl(pty->master_fd, F_SETFL, flags | O_NONBLOCK);
	return true;
}

/**
 * hil_pty_send() - foc_comm_if_t 发送回调：将真实 C 固件应答帧可靠写入 PTY 主端
 * @ctx: hil_pty_t 指针
 * @data: 待发送帧字节数组
 * @len: 字节数
 *
 * Return: 实际写入字节数
 */
static size_t hil_pty_send(void *ctx, const uint8_t *data, size_t len)
{
	hil_pty_t *pty = (hil_pty_t *)ctx;
	size_t written = 0U;
	int retries = 0;

	if (pty == NULL || pty->master_fd < 0 || data == NULL || len == 0U)
		return 0U;

	while (written < len && retries < 200) {
		ssize_t n = write(pty->master_fd, data + written, len - written);

		if (n > 0) {
			written += (size_t)n;
			retries = 0;
			continue;
		}
		if (n < 0 && (errno == EINTR))
			continue;
		if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
			fd_set wfds;
			struct timeval tv;

			FD_ZERO(&wfds);
			FD_SET(pty->master_fd, &wfds);
			tv.tv_sec = 0;
			tv.tv_usec = 1000;
			(void)select(pty->master_fd + 1, NULL, &wfds, NULL, &tv);
			retries++;
			continue;
		}
		break;
	}
	return written;
}

/**
 * hil_pty_recv() - foc_comm_if_t 非阻塞接收回调：从 PTY 主端读取上位机下发字节流
 * @ctx: hil_pty_t 指针
 * @buf: 输出缓冲指针
 * @max_len: 最大读取字节数
 *
 * Return: 实际读取字节数
 */
static size_t hil_pty_recv(void *ctx, uint8_t *buf, size_t max_len)
{
	hil_pty_t *pty = (hil_pty_t *)ctx;
	ssize_t n;

	if (pty == NULL || pty->master_fd < 0 || buf == NULL || max_len == 0U)
		return 0U;
	n = read(pty->master_fd, buf, max_len);
	if (n <= 0)
		return 0U;
	return (size_t)n;
}

static const foc_comm_ops_t k_hil_pty_ops = {
    .send = hil_pty_send,
    .recv = hil_pty_recv,
};

/**
 * hil_clamp_adc12() - 将仿真浮点 ADC 码限幅至 R5 合法 12 位线性窗口内
 * @code: 浮点码值
 *
 * Return: 12 位无符号 ADC 码
 */
static uint16_t hil_clamp_adc12(double code)
{
	if (code < (double)(BSP_WG_R5_ADC_CODE_MIN + 4U))
		return (uint16_t)(BSP_WG_R5_ADC_CODE_MIN + 4U);
	if (code > (double)(BSP_WG_R5_ADC_CODE_MAX - 4U))
		return (uint16_t)(BSP_WG_R5_ADC_CODE_MAX - 4U);
	return (uint16_t)(code + 0.5);
}

/**
 * hil_step_dual_ms() - 以真实 20 kHz (20 拍) + 1 kHz (1 拍) 推进双轴物理电机与 R5 固件
 * @app: R5 顶层双轴应用实例
 * @sim: 双轴 PMSM 连续物理仿真模型数组
 * @mech_off: 双轴传感器机械零偏 (rad)
 * @frame_idx: 双轴单调递增 ADC 帧计数器数组
 */
static void hil_step_dual_ms(wg_dual_r5_app_t *app, sim_pmsm_t sim[2], const double mech_off[2],
			     uint32_t frame_idx[2])
{
	const bsp_wg_r5_sim_hw_t *hw = bsp_wg_r5_sim_hw_state();
	const double dt = 1.0 / (double)BSP_WG_R5_PWM_FREQ_HZ;
	int sub;
	uint8_t axis;

	(void)bsp_wg_r5_housekeeping(&app->board, HIL_VBUS_RAW_24V, HIL_NTC_RAW_25C,
				     HIL_NTC_RAW_25C, 4095U, 4095U);

	for (sub = 0; sub < 20; sub++) {
		for (axis = 0U; axis < BSP_WG_R5_AXIS_COUNT; axis++) {
			foc_abc_t i_abc;
			bsp_wg_r5_frame_t frame;
			double inv_apc = 1.0 / (double)app->board.axis[axis].amp_per_count[0];
			double m_ang;
			uint32_t cpr = app->board.axis[axis].sensor.effective_cpr;
			uint32_t raw_enc;

			sim[axis].pwm_enabled = hw->en_state[axis];
			if (sim[axis].pwm_enabled) {
				/* staged_cc 按 R5 硬件顺序存储: [0]=W, [1]=V, [2]=U */
				sim[axis].duty.tc = FOC_FROM_FLOAT((float)hw->staged_cc[axis][0] /
								   (float)app->board.arr);
				sim[axis].duty.tb = FOC_FROM_FLOAT((float)hw->staged_cc[axis][1] /
								   (float)app->board.arr);
				sim[axis].duty.ta = FOC_FROM_FLOAT((float)hw->staged_cc[axis][2] /
								   (float)app->board.arr);
			} else {
				sim[axis].duty.ta = FOC_HALF;
				sim[axis].duty.tb = FOC_HALF;
				sim[axis].duty.tc = FOC_HALF;
			}
			sim_pmsm_step(&sim[axis], dt);
			sim_pmsm_get_phase_currents(&sim[axis], &i_abc);

			m_ang = fmod(sim[axis].mech_angle + mech_off[axis], HIL_TWO_PI);
			if (m_ang < 0.0)
				m_ang += HIL_TWO_PI;
			raw_enc = (uint32_t)((m_ang / HIL_TWO_PI) * (double)cpr) % cpr;
			bsp_wg_r5_sim_set_sensor_raw(&app->board, axis, raw_enc, true);

			frame_idx[axis]++;
			frame.index = frame_idx[axis];
			frame.u = hil_clamp_adc12(2048.0 + (double)FOC_TO_FLOAT(i_abc.a) * inv_apc);
			frame.v = hil_clamp_adc12(2048.0 + (double)FOC_TO_FLOAT(i_abc.b) * inv_apc);
			frame.w = hil_clamp_adc12(2048.0 + (double)FOC_TO_FLOAT(i_abc.c) * inv_apc);
			frame.valid = BSP_WG_R5_UVW_OK;
			(void)wg_dual_r5_app_fast_isr(app, axis, &frame);
		}
		bsp_wg_r5_sim_advance_us(50U);
	}

	wg_dual_r5_app_medium_isr(app);
	wg_dual_r5_app_slow_loop(app);
}

/**
 * main() - 启动 WG Dual FOC R5 真实 C 固件 + 双轴物理电机 POSIX PTY 联调桥
 * @argc: 命令行参数个数
 * @argv: 命令行参数列表（支持 --speedup <N>）
 *
 * Return: 正常退出返回 0，初始化失败返回 1
 */
int main(int argc, char **argv)
{
	hil_pty_t pty;
	char slave_path[128];
	wg_dual_r5_app_t app;
	wg_dual_r5_app_cfg_t cfg;
	sim_pmsm_cfg_t scfg[2];
	sim_pmsm_t sim[2];
	double mech_off[2] = {0.25, 0.0};
	uint32_t frame_idx[2] = {0U, 0U};
	int speedup = 25;
	int i;

	for (i = 1; i < argc; i++) {
		if (strcmp(argv[i], "--speedup") == 0 && i + 1 < argc) {
			int v = atoi(argv[++i]);

			if (v >= 1 && v <= 200)
				speedup = v;
		}
	}

	signal(SIGINT, hil_on_signal);
	signal(SIGTERM, hil_on_signal);

	if (!hil_pty_open(&pty, slave_path, sizeof(slave_path))) {
		fprintf(stderr, "Failed to open POSIX PTY for WG Dual R5 HIL bridge\n");
		return 1;
	}

	/* 轴 A: 7pp SPI AS5047P (初始故意填 5pp 验证全自动极对数发现); 轴 B: 4pp ABZ 4096 CPR */
	sim_pmsm_default_cfg(&scfg[0]);
	scfg[0].pole_pairs = 7U;
	scfg[0].rs = 0.50;
	scfg[0].ld = 0.00045;
	scfg[0].lq = 0.00045;
	scfg[0].flux_linkage = 0.015;
	scfg[0].inertia_j = 0.00035;
	scfg[0].friction_b = 0.00025;
	scfg[0].v_bus = 24.0;
	scfg[0].encoder_cpr = 16384U;
	sim_pmsm_init(&sim[0], &scfg[0]);

	sim_pmsm_default_cfg(&scfg[1]);
	scfg[1].pole_pairs = 4U;
	scfg[1].rs = 0.60;
	scfg[1].ld = 0.00050;
	scfg[1].lq = 0.00050;
	scfg[1].flux_linkage = 0.018;
	scfg[1].inertia_j = 0.00030;
	scfg[1].friction_b = 0.00020;
	scfg[1].v_bus = 24.0;
	scfg[1].encoder_cpr = 4096U;
	sim_pmsm_init(&sim[1], &scfg[1]);

	bsp_wg_r5_sim_hw_reset();
	bsp_wg_r5_flash_sim_reset();
	wg_dual_r5_app_default_cfg(&cfg);
	cfg.peak_guard_a = 6.0f;
	cfg.enable_flash = true;
	cfg.enable_can_mit = true;
	cfg.auto_grant_from_bus = true;
	cfg.init_pole_pairs[0] = 5U; /* 故意与真实 7pp 不同，验证一键辨识自动采纳极对数 */
	cfg.init_pole_pairs[1] = 4U;
	cfg.sensor[0].mode = BSP_WG_R5_FB_SPI_ENCODER;
	cfg.sensor[0].spi_type = BSP_WG_R5_ENC_AS5047P;
	cfg.sensor[1].mode = BSP_WG_R5_FB_ABZ;
	cfg.sensor[1].cpr = 4096U;
	cfg.comm.mode = BSP_WG_R5_BUS_CUSTOM;
	cfg.comm.custom_phy.ctx = &pty;
	cfg.comm.custom_phy.ops = &k_hil_pty_ops;

	if (wg_dual_r5_app_init(&app, &cfg) != FOC_OK) {
		fprintf(stderr, "wg_dual_r5_app_init failed\n");
		return 1;
	}

	/* 预跑 2 ms 建立健康母线/温度监视与空闲帧 */
	hil_step_dual_ms(&app, sim, mech_off, frame_idx);
	hil_step_dual_ms(&app, sim, mech_off, frame_idx);

	printf("PTY=%s\n", slave_path);
	fflush(stdout);

	while (!g_stop) {
		fd_set rfds;
		struct timeval tv;
		int s;

		FD_ZERO(&rfds);
		FD_SET(pty.master_fd, &rfds);
		tv.tv_sec = 0;
		tv.tv_usec = 1000; /* 1 ms 墙钟周期或串口有字节即刻唤醒 */
		(void)select(pty.master_fd + 1, &rfds, NULL, NULL, &tv);

		for (s = 0; s < speedup && !g_stop; s++)
			hil_step_dual_ms(&app, sim, mech_off, frame_idx);
	}

	if (pty.slave_keepalive_fd >= 0)
		close(pty.slave_keepalive_fd);
	if (pty.master_fd >= 0)
		close(pty.master_fd);
	return 0;
}
