/*
 * wg_dual_r5_app.c - WG Dual FOC R5 双轴顶层应用编排与一键有感参数辨识引擎实现
 */

#include "wg_dual_r5_app.h"
#include "core/math_util.h"

#include <math.h>
#include <string.h>

#ifdef WG_FOC_USE_AT32F435_HAL
#include "at32f435_437.h"
#endif

/* ==================== 1. 零 stdio 轻量化辨识报告文本格式化 ==================== */

/**
 * r5_fmt_str() - 向输出缓冲追加定长 ASCII 字符串（零 printf，极省 Flash）
 * @dst: 目标缓冲区指针
 * @pos: 当前游标指针
 * @cap: 缓冲区总容量
 * @s: 以 '\0' 结尾的源字符串
 */
static void r5_fmt_str(char *dst, size_t *pos, size_t cap, const char *s)
{
	while (*s != '\0' && *pos + 1U < cap)
		dst[(*pos)++] = *s++;
	dst[*pos] = '\0';
}

/**
 * r5_fmt_u32() - 向输出缓冲追加无符号十进制整数
 * @dst: 目标缓冲区指针
 * @pos: 当前游标指针
 * @cap: 缓冲区总容量
 * @val: 待格式化无符号整数
 */
static void r5_fmt_u32(char *dst, size_t *pos, size_t cap, uint32_t val)
{
	char tmp[12];
	size_t n = 0U;

	do {
		tmp[n++] = (char)('0' + (val % 10U));
		val /= 10U;
	} while (val != 0U && n < sizeof(tmp));

	while (n > 0U && *pos + 1U < cap)
		dst[(*pos)++] = tmp[--n];
	dst[*pos] = '\0';
}

/**
 * r5_fmt_fixed() - 向输出缓冲追加定小数位浮点数（支持 1..4 位小数）
 * @dst: 目标缓冲区指针
 * @pos: 当前游标指针
 * @cap: 缓冲区总容量
 * @val: 待格式化浮点值
 * @decimals: 小数位数 [1..4]
 */
static void r5_fmt_fixed(char *dst, size_t *pos, size_t cap, float val, uint8_t decimals)
{
	uint32_t scale = 1U;
	uint8_t d;
	uint32_t whole;
	uint32_t frac;
	uint32_t div_p;

	if (!isfinite(val)) {
		r5_fmt_str(dst, pos, cap, "NaN");
		return;
	}
	if (val < 0.0f) {
		r5_fmt_str(dst, pos, cap, "-");
		val = -val;
	}
	if (val > 200000.0f)
		val = 200000.0f;
	for (d = 0U; d < decimals && d < 4U; d++)
		scale *= 10U;

	{
		uint32_t scaled = (uint32_t)(val * (float)scale + 0.5f);

		whole = scaled / scale;
		frac = scaled % scale;
	}

	r5_fmt_u32(dst, pos, cap, whole);
	r5_fmt_str(dst, pos, cap, ".");
	div_p = scale / 10U;
	while (div_p > 1U && frac < div_p) {
		r5_fmt_str(dst, pos, cap, "0");
		div_p /= 10U;
	}
	r5_fmt_u32(dst, pos, cap, frac);
}

/**
 * wg_dual_r5_format_id_report() - 将电机参数辨识结果格式化为清晰可读的 ASCII 摘要文本
 * @res: 辨识结果结构体指针
 * @buf: 输出字符缓冲指针
 * @cap: 缓冲区字节容量（建议 >= 512）
 *
 * Return: 写入的字符长度（不含 '\0'）
 */
size_t wg_dual_r5_format_id_report(const wg_dual_r5_id_result_t *res, char *buf, size_t cap)
{
	size_t pos = 0U;

	if (res == NULL || buf == NULL || cap < 2U)
		return 0U;
	buf[0] = '\0';

	r5_fmt_str(buf, &pos, cap, "\r\n=== WG Dual FOC R5 Motor ID Report (Axis ");
	r5_fmt_str(buf, &pos, cap, (res->axis == BSP_WG_R5_AXIS_A) ? "A" : "B");
	r5_fmt_str(buf, &pos, cap, ") ===\r\nStatus   : ");
	r5_fmt_str(buf, &pos, cap, res->valid ? "PASS" : "FAIL (err=");
	if (!res->valid) {
		r5_fmt_u32(buf, &pos, cap, (uint32_t)res->fail_reason);
		r5_fmt_str(buf, &pos, cap, ")");
	}
	r5_fmt_str(buf, &pos, cap, "\r\nFeedback : ");
	if (res->fb_mode == BSP_WG_R5_FB_SPI_ENCODER)
		r5_fmt_str(buf, &pos, cap, "SPI_ENCODER");
	else if (res->fb_mode == BSP_WG_R5_FB_ABZ)
		r5_fmt_str(buf, &pos, cap, "ABZ_QUADRATURE");
	else
		r5_fmt_str(buf, &pos, cap, "DIGITAL_HALL_120");

	r5_fmt_str(buf, &pos, cap, "\r\nPolePairs: ");
	r5_fmt_u32(buf, &pos, cap, res->pole_pairs);
	r5_fmt_str(buf, &pos, cap, " (detected=");
	r5_fmt_u32(buf, &pos, cap, res->detected_pole_pairs);
	r5_fmt_str(buf, &pos, cap, ", dir=");
	r5_fmt_str(buf, &pos, cap, (res->sensor_dir >= 0) ? "+1" : "-1");
	r5_fmt_str(buf, &pos, cap, ", elec_off=");
	r5_fmt_fixed(buf, &pos, cap, res->elec_offset_rad, 4U);
	r5_fmt_str(buf, &pos, cap, " rad)\r\nRs       : ");
	r5_fmt_fixed(buf, &pos, cap, res->rs_ohm, 4U);
	r5_fmt_str(buf, &pos, cap, " Ohm\r\nLd / Lq  : ");
	r5_fmt_fixed(buf, &pos, cap, res->ld_h * 1000.0f, 3U);
	r5_fmt_str(buf, &pos, cap, " mH / ");
	r5_fmt_fixed(buf, &pos, cap, res->lq_h * 1000.0f, 3U);
	r5_fmt_str(buf, &pos, cap, " mH\r\nFlux     : ");
	r5_fmt_fixed(buf, &pos, cap, res->flux_linkage_wb * 1000.0f, 3U);
	r5_fmt_str(buf, &pos, cap, " mWb  (Kt=");
	r5_fmt_fixed(buf, &pos, cap, res->kt_nm_per_a, 4U);
	r5_fmt_str(buf, &pos, cap, " Nm/A, KV=");
	r5_fmt_fixed(buf, &pos, cap, res->kv_rpm_per_v, 1U);
	r5_fmt_str(buf, &pos, cap, " RPM/V)\r\nJ / B    : ");
	r5_fmt_fixed(buf, &pos, cap, res->inertia_j * 1000000.0f, 2U);
	r5_fmt_str(buf, &pos, cap, " ukg*m^2 / ");
	r5_fmt_fixed(buf, &pos, cap, res->damping_b * 1000.0f, 3U);
	r5_fmt_str(buf, &pos, cap, " mNm*s/rad\r\nADC Zero : U=");
	r5_fmt_fixed(buf, &pos, cap, res->adc_offset[0], 1U);
	r5_fmt_str(buf, &pos, cap, " V=");
	r5_fmt_fixed(buf, &pos, cap, res->adc_offset[1], 1U);
	r5_fmt_str(buf, &pos, cap, " W=");
	r5_fmt_fixed(buf, &pos, cap, res->adc_offset[2], 1U);
	r5_fmt_str(buf, &pos, cap, "\r\nVbus/Tmp : ");
	r5_fmt_fixed(buf, &pos, cap, res->vbus_v, 2U);
	r5_fmt_str(buf, &pos, cap, " V, Board=");
	r5_fmt_fixed(buf, &pos, cap, res->board_temp_c, 1U);
	r5_fmt_str(buf, &pos, cap, " C, Motor=");
	r5_fmt_fixed(buf, &pos, cap, res->motor_temp_c, 1U);
	r5_fmt_str(buf, &pos, cap, " C, Flash=");
	r5_fmt_str(buf, &pos, cap, res->saved_to_flash ? "SAVED" : "SKIP");
	r5_fmt_str(buf, &pos, cap, "\r\n========================================\r\n");
	return pos;
}

/* ==================== 2. 内部辅助与 WG-CDNP v2 协议钩子封装 ==================== */

typedef struct {
	wg_dual_r5_app_t *app;
	uint8_t axis;
} r5_axis_hook_ctx_t;

static r5_axis_hook_ctx_t s_axis_hook_ctx[2];

/**
 * r5_fb_name() - 返回有感反馈模式简短 ASCII 描述，用于端口 0x01 设备身份信息串
 * @mode: 有感反馈模式枚举
 *
 * Return: 简短静态字符串指针
 */
static const char *r5_fb_name(bsp_wg_r5_fb_mode_t mode)
{
	if (mode == BSP_WG_R5_FB_SPI_ENCODER)
		return "SPI-ENC";
	if (mode == BSP_WG_R5_FB_ABZ)
		return "ABZ";
	return "HALL120";
}

/**
 * r5_fb_to_cdnp_sensor_type() - 将 R5 板级反馈模式映射为 WG-CDNP v2 标准传感器枚举 ID
 * @mode: R5 有感反馈模式枚举
 *
 * 严格遵循 wg_cdnp_schema.json 定义：0=SPI 磁编, 1=线性霍尔, 2=ABZ 正交, 3=120° 开关霍尔。
 *
 * Return: WG-CDNP v2 协议标准 elec_sensor_type 数值
 */
static uint8_t r5_fb_to_cdnp_sensor_type(bsp_wg_r5_fb_mode_t mode)
{
	if (mode == BSP_WG_R5_FB_SPI_ENCODER)
		return (uint8_t)WG_SENSOR_TYPE_SPI_ENCODER;
	if (mode == BSP_WG_R5_FB_ABZ)
		return (uint8_t)WG_SENSOR_TYPE_ABZ_ENCODER;
	return (uint8_t)WG_SENSOR_TYPE_DIGITAL_HALL;
}

/**
 * r5_bus_name() - 返回物理通信链路简短 ASCII 描述
 * @mode: 总线模式枚举
 *
 * Return: 简短静态字符串指针
 */
static const char *r5_bus_name(bsp_wg_r5_bus_mode_t mode)
{
	if (mode == BSP_WG_R5_BUS_USB_USART6)
		return "USB-USART6";
	if (mode == BSP_WG_R5_BUS_RS485_CDCTL)
		return "CDCTL01A";
	if (mode == BSP_WG_R5_BUS_RS485_USART3)
		return "RS485-UART3";
	return "CUSTOM";
}

/**
 * r5_apply_safety_to_motor() - 将 R5 硬件安全 SVPWM 限幅与保护阈值写入已初始化电机控制器
 * @app: R5 顶层应用指针
 * @axis: 轴索引（0/1）
 */
static void r5_apply_safety_to_motor(wg_dual_r5_app_t *app, uint8_t axis)
{
	foc_motor_t *m = &app->axis_app[axis].motor;
	float guard = app->board.peak_guard;

	m->svpwm_cfg.mode = FOC_SVPWM_7SEG;
	m->svpwm_cfg.enable_overmodulation = false;
	m->svpwm_cfg.enable_deadtime_comp = false;
	m->svpwm_cfg.duty_min = FOC_FROM_FLOAT(BSP_WG_R5_DUTY_MIN);
	m->svpwm_cfg.duty_max = FOC_FROM_FLOAT(BSP_WG_R5_DUTY_MAX);
	m->svpwm_cfg.max_mod_index = FOC_R(0.45);
	m->param.i_max = FOC_FROM_FLOAT(guard * 0.75f);
	m->monitor.cfg.i_over_limit = FOC_FROM_FLOAT(guard * 0.92f);
	m->monitor.cfg.i_over_debounce = 2U;
	m->monitor.cfg.i_slow_limit = FOC_FROM_FLOAT(guard * 0.75f);
	m->monitor.cfg.i_slow_time_s = FOC_R(0.30);
	m->monitor.cfg.v_bus_min = FOC_FROM_FLOAT(BSP_WG_R5_VBUS_MIN_V);
	m->monitor.cfg.v_bus_max = FOC_FROM_FLOAT(BSP_WG_R5_VBUS_MAX_V);
	m->monitor.cfg.v_bus_regen_start = FOC_FROM_FLOAT(BSP_WG_R5_VBUS_REGEN_V);
	m->monitor.cfg.temp_mos_max = FOC_FROM_FLOAT(BSP_WG_R5_BOARD_TEMP_MAX_C);
	m->monitor.cfg.temp_motor_max = FOC_FROM_FLOAT(BSP_WG_R5_MOTOR_TEMP_MAX_C);
}

/**
 * r5_kpcd_on_bus_cfg_changed() - 响应 KPCD 动态改地址/波特率回调，同步更新路由器与 CDCTL 滤波器
 * @ctx: r5_axis_hook_ctx_t 指针
 * @new_mac: 新单播地址
 * @baud_rate: 新波特率 (bps，当前由硬件总线保持)
 */
static void r5_kpcd_on_bus_cfg_changed(void *ctx, uint8_t new_mac, uint32_t baud_rate)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	uint8_t ma, mb;

	(void)baud_rate;
	if (hc == NULL || hc->app == NULL)
		return;
	ma = (hc->axis == BSP_WG_R5_AXIS_A) ? new_mac : hc->app->router.cfg.mac_a;
	mb = (hc->axis == BSP_WG_R5_AXIS_B) ? new_mac : hc->app->router.cfg.mac_b;
	(void)bsp_wg_r5_router_set_macs(&hc->app->router, ma, mb);
}

/**
 * r5_kpcd_on_save_conf() - 响应 KPCD save_conf 寄存器，保存对应轴参数至独立 A/B Flash 槽位
 * @ctx: r5_axis_hook_ctx_t 指针
 */
static void r5_kpcd_on_save_conf(void *ctx)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;

	if (hc != NULL && hc->app != NULL)
		(void)foc_app_save_params(&hc->app->axis_app[hc->axis]);
}

/**
 * r5_kpcd_on_encoder_cali() - 响应 KPCD 传统编码器校准命令，自动执行 R5 授权并启动对齐
 * @ctx: r5_axis_hook_ctx_t 指针
 */
static void r5_kpcd_on_encoder_cali(void *ctx)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	uint8_t mask;

	if (hc == NULL || hc->app == NULL)
		return;
	mask = (uint8_t)(1U << hc->axis);
	if (bsp_wg_r5_grant_once(&hc->app->board, mask))
		(void)foc_app_start_encoder_calib(&hc->app->axis_app[hc->axis]);
}

/**
 * r5_iap_is_safe_to_modify() - 校验当前整板是否允许执行 0x08 IAP Flash 擦除或编程
 * @app: R5 顶层应用指针
 *
 * 严禁在任意轴运行、已获 ARM 授权或正在执行参数辨识期间擦写内部 Flash。
 *
 * Return: 双轴均处于安全停机态返回 true，否则返回 false
 */
static bool r5_iap_is_safe_to_modify(const wg_dual_r5_app_t *app)
{
	if (app == NULL)
		return false;
	if (app->board.axis[0].running || app->board.axis[1].running || app->board.requested != 0U)
		return false;
	if (app->id.stage != WG_R5_ID_IDLE && app->id.stage != WG_R5_ID_DONE &&
	    app->id.stage != WG_R5_ID_FAILED)
		return false;
	return true;
}

/**
 * r5_kpcd_flash_erase() - 端口 0x08 IAP Flash 擦除钩子（拒绝运行中擦除并保护 Boot/NV 区）
 * @ctx: r5_axis_hook_ctx_t 指针
 * @addr: 目标起始物理地址
 * @len: 擦除字节长度
 *
 * Return: 成功返回 FOC_OK，运行中返回 FOC_ERR_BUSY，地址越界返回 FOC_ERR_INVALID_ARG
 */
static foc_err_t r5_kpcd_flash_erase(void *ctx, uint32_t addr, uint32_t len)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;

	if (hc == NULL || hc->app == NULL)
		return FOC_ERR_INVALID_ARG;
	if (!r5_iap_is_safe_to_modify(hc->app))
		return FOC_ERR_BUSY;
	return bsp_wg_r5_iap_erase(addr, len);
}

/**
 * r5_kpcd_flash_write() - 端口 0x08 IAP Flash 编程钩子（拒绝运行中写入并回读校验）
 * @ctx: r5_axis_hook_ctx_t 指针
 * @addr: 目标起始物理地址
 * @data: 待写入固件字节指针
 * @len: 写入字节长度
 *
 * Return: 成功返回 FOC_OK，运行中返回 FOC_ERR_BUSY，其余为 Flash 错误码
 */
static foc_err_t r5_kpcd_flash_write(void *ctx, uint32_t addr, const uint8_t *data, size_t len)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;

	if (hc == NULL || hc->app == NULL)
		return FOC_ERR_INVALID_ARG;
	if (!r5_iap_is_safe_to_modify(hc->app))
		return FOC_ERR_BUSY;
	return bsp_wg_r5_iap_write(addr, data, len);
}

/**
 * r5_kpcd_flash_read() - 端口 0x08 IAP Flash 读取与流式 CRC16 校验钩子
 * @ctx: r5_axis_hook_ctx_t 指针
 * @addr: 目标起始物理地址
 * @data: 输出缓冲区指针
 * @len: 读取字节长度
 *
 * Return: 成功返回 FOC_OK，地址越界返回 FOC_ERR_INVALID_ARG
 */
static foc_err_t r5_kpcd_flash_read(void *ctx, uint32_t addr, uint8_t *data, size_t len)
{
	(void)ctx;
	return bsp_wg_r5_iap_read(addr, data, len);
}

/**
 * r5_kpcd_on_reboot() - 响应 KPCD DO_REBOOT 软复位回调：先安全关断双轴功率级再触发 MCU 复位
 * @ctx: r5_axis_hook_ctx_t 指针
 * @mode: 复位模式（1=进 Bootloader, 2=重进 APP）
 */
static void r5_kpcd_on_reboot(void *ctx, uint8_t mode)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	uint8_t i;

	if (hc == NULL || hc->app == NULL)
		return;
	wg_dual_r5_app_disable(hc->app, BSP_WG_R5_AXIS_MASK_BOTH);
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		foc_motor_t *m = &hc->app->axis_app[i].motor;

		if (m->hal_pwm.ops != NULL && m->hal_pwm.ops->enable_output != NULL)
			m->hal_pwm.ops->enable_output(m->hal_pwm.ctx, false);
	}
	hc->app->last_reboot_req = mode;
#ifdef WG_FOC_USE_AT32F435_HAL
	__DSB();
	NVIC_SystemReset();
#endif
}

/**
 * r5_cdnp_rpc_start() - 响应 WG-CDNP 端口 0x11 异步校准与一键全套辨识 RPC 启动命令
 * @ctx: r5_axis_hook_ctx_t 指针
 * @task_id: 任务编号（WG_RPC_TASK_* 或 WG_R5_RPC_TASK_FULL_ID）
 * @args: 可选参数载荷指针
 * @arg_len: 参数长度
 *
 * Return: 成功启动返回 FOC_OK，否则返回错误码
 */
static foc_err_t r5_cdnp_rpc_start(void *ctx, uint8_t task_id, const uint8_t *args, size_t arg_len)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	wg_dual_r5_app_t *app;
	foc_app_t *ax;
	uint8_t mask;
	foc_err_t err;

	(void)args;
	(void)arg_len;
	if (hc == NULL || hc->app == NULL)
		return FOC_ERR_INVALID_ARG;
	app = hc->app;
	ax = &app->axis_app[hc->axis];
	mask = (uint8_t)(1U << hc->axis);

	if (task_id == WG_R5_RPC_TASK_FULL_ID) {
		err = wg_dual_r5_id_start(app, hc->axis, NULL);
		if (err == FOC_OK)
			ax->rpc_active_task = task_id;
		return err;
	}
	if (task_id == WG_RPC_TASK_CALIB_OFFSET) {
		err = wg_dual_r5_app_start_zero_calib(app, hc->axis);
		if (err == FOC_OK)
			ax->rpc_active_task = task_id;
		return err;
	}
	if (task_id == WG_RPC_TASK_RECALC_LQR) {
#if FOC_CTRL_PATH == FOC_CTRL_PATH_HYBRID_LQR
		ax->lqr_design_pending = true;
		ax->rpc_active_task = task_id;
		return FOC_OK;
#else
		return FOC_ERR_UNSUPPORTED;
#endif
	}

	/* 其余带电标定任务均须先通过 R5 单次 PC9 ARM 授权 */
	if (!bsp_wg_r5_grant_once(&app->board, mask))
		return FOC_ERR_NOT_READY;

	switch (task_id) {
	case WG_RPC_TASK_CALIB_MOTOR:
		err = foc_app_start_motor_calib(ax);
		break;
	case WG_RPC_TASK_CALIB_ENC:
		err = foc_app_start_encoder_calib(ax);
		break;
	case WG_RPC_TASK_CALIB_FLUX:
		err = foc_app_start_flux_calib(ax, NULL);
		break;
	case WG_RPC_TASK_CALIB_INERTIA:
		err = foc_app_start_inertia_calib(ax, NULL);
		break;
	case WG_RPC_TASK_CALIB_COG:
		err = foc_app_start_anticog_calib(ax);
		break;
	default:
		err = FOC_ERR_UNSUPPORTED;
		break;
	}
	if (err == FOC_OK) {
		ax->rpc_active_task = task_id;
	} else {
		/* 启动失败时撤销未消费的授权，避免 grant_ticks 超时误跳闸 */
		app->board.requested = 0U;
		app->board.pending = 0U;
		app->board.axis[hc->axis].granted = false;
	}
	return err;
}

/**
 * r5_cdnp_rpc_abort() - 响应 WG-CDNP 端口 0x11 中止命令，立即关断本轴并中止一键辨识
 * @ctx: r5_axis_hook_ctx_t 指针
 */
static void r5_cdnp_rpc_abort(void *ctx)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;

	if (hc == NULL || hc->app == NULL)
		return;
	if (hc->app->id.stage != WG_R5_ID_IDLE && hc->app->id.axis == hc->axis)
		wg_dual_r5_id_abort(hc->app);
	hc->app->axis_app[hc->axis].cal_flux.stage = FOC_FCAL_IDLE;
	hc->app->axis_app[hc->axis].cal_inertia.stage = FOC_ICAL_IDLE;
	hc->app->axis_app[hc->axis].rpc_active_task = WG_RPC_TASK_NONE;
	foc_disable(&hc->app->axis_app[hc->axis].motor);
}

/**
 * r5_cdnp_rpc_query() - 响应 WG-CDNP 端口 0x11 进度与辨识结果查询（兼容一键全套辨识）
 * @ctx: r5_axis_hook_ctx_t 指针
 * @out: 异步状态输出结构体指针
 */
static void r5_cdnp_rpc_query(void *ctx, wg_cdnp_rpc_status_t *out)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	const wg_dual_r5_app_t *app;
	const foc_app_t *ax;

	if (hc == NULL || hc->app == NULL || out == NULL)
		return;
	app = hc->app;
	ax = &app->axis_app[hc->axis];
	memset(out, 0, sizeof(*out));
	out->task_id = ax->rpc_active_task;

	if (ax->rpc_active_task == WG_R5_RPC_TASK_FULL_ID) {
		if (app->id.axis == hc->axis) {
			uint8_t pct = 0U;
			wg_dual_r5_id_stage_t st = wg_dual_r5_id_get_stage(app, &pct);

			out->progress_pct = pct;
			if (st == WG_R5_ID_DONE) {
				out->state = WG_RPC_STATE_DONE;
				out->result[0] = app->last_id[hc->axis].rs_ohm;
				out->result[1] = app->last_id[hc->axis].ld_h;
				out->result[2] = app->last_id[hc->axis].flux_linkage_wb;
				out->result[3] = app->last_id[hc->axis].inertia_j;
			} else if (st == WG_R5_ID_FAILED) {
				out->state = WG_RPC_STATE_ERROR;
				out->err_code = (uint8_t)app->last_id[hc->axis].fail_reason;
			} else if (st == WG_R5_ID_IDLE) {
				out->state = WG_RPC_STATE_IDLE;
			} else {
				out->state = WG_RPC_STATE_RUNNING;
			}
		} else if (app->last_id[hc->axis].valid) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = app->last_id[hc->axis].rs_ohm;
			out->result[1] = app->last_id[hc->axis].ld_h;
			out->result[2] = app->last_id[hc->axis].flux_linkage_wb;
			out->result[3] = app->last_id[hc->axis].inertia_j;
		} else if (app->last_id[hc->axis].fail_reason != WG_R5_ID_ERR_NONE) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = (uint8_t)app->last_id[hc->axis].fail_reason;
		} else {
			out->state = WG_RPC_STATE_IDLE;
		}
		return;
	}

	/* 常规单步任务直接上报各对应校准子模块状态 */
	if (ax->rpc_active_task == WG_RPC_TASK_CALIB_OFFSET) {
		if (ax->motor.fsm.state == FOC_STATE_CALIB_OFFSET) {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 50U;
		} else {
			out->state = ax->cal_offset.passed ? WG_RPC_STATE_DONE : WG_RPC_STATE_ERROR;
			out->progress_pct = 100U;
			out->result[0] = ax->params.adc_offset_a;
			out->result[1] = ax->params.adc_offset_b;
			out->result[2] = ax->params.adc_offset_c;
		}
	} else if (ax->rpc_active_task == WG_RPC_TASK_CALIB_MOTOR) {
		if (ax->cal_motor.stage == FOC_MCAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = FOC_TO_FLOAT(ax->cal_motor.rs_est);
			out->result[1] = FOC_TO_FLOAT(ax->cal_motor.ls_est);
		} else if (ax->cal_motor.stage == FOC_MCAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		} else {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 50U;
		}
	} else if (ax->rpc_active_task == WG_RPC_TASK_CALIB_ENC) {
		if (ax->cal_encoder.stage == FOC_ECAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = (float)ax->cal_encoder.detected_dir;
			out->result[1] = FOC_TO_FLOAT(ax->cal_encoder.detected_elec_offset);
			out->result[2] = (float)ax->cal_encoder.detected_pole_pairs;
		} else if (ax->cal_encoder.stage == FOC_ECAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		} else {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 50U;
		}
	} else if (ax->rpc_active_task == WG_RPC_TASK_CALIB_FLUX) {
		if (ax->cal_flux.stage == FOC_FCAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = FOC_TO_FLOAT(ax->cal_flux.flux_est);
			out->result[1] = ax->cal_flux.kt_est;
		} else if (ax->cal_flux.stage == FOC_FCAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		} else {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 50U;
		}
	} else if (ax->rpc_active_task == WG_RPC_TASK_CALIB_INERTIA) {
		if (ax->cal_inertia.stage == FOC_ICAL_DONE) {
			out->state = WG_RPC_STATE_DONE;
			out->progress_pct = 100U;
			out->result[0] = ax->inertia_j_est;
			out->result[1] = ax->damping_b_est;
		} else if (ax->cal_inertia.stage == FOC_ICAL_FAILED) {
			out->state = WG_RPC_STATE_ERROR;
			out->err_code = 1U;
		} else {
			out->state = WG_RPC_STATE_RUNNING;
			out->progress_pct = 50U;
		}
	} else {
		out->state = WG_RPC_STATE_IDLE;
	}
}

/**
 * r5_cdnp_read_inertia() - 为 WG-CDNP v2 读取对应轴的转动惯量 J 与阻尼 B
 * @ctx: r5_axis_hook_ctx_t 指针
 * @j_out: 转动惯量 J 输出指针
 * @b_out: 粘滞阻尼 B 输出指针
 */
static void r5_cdnp_read_inertia(void *ctx, float *j_out, float *b_out)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	const foc_app_t *ax;

	if (hc == NULL || hc->app == NULL)
		return;
	ax = &hc->app->axis_app[hc->axis];
	if (j_out != NULL && ax->inertia_j_est > 0.0f)
		*j_out = ax->inertia_j_est;
	if (b_out != NULL && ax->damping_b_est >= 0.0f)
		*b_out = ax->damping_b_est;
}

/**
 * r5_cdnp_write_inertia() - 为 WG-CDNP v2 更新对应轴的转动惯量 J 与阻尼 B
 * @ctx: r5_axis_hook_ctx_t 指针
 * @j_val: 新转动惯量 J
 * @b_val: 新粘滞阻尼 B
 */
static void r5_cdnp_write_inertia(void *ctx, float j_val, float b_val)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	foc_app_t *ax;

	if (hc == NULL || hc->app == NULL)
		return;
	ax = &hc->app->axis_app[hc->axis];
	if (j_val > 0.0f)
		ax->inertia_j_est = j_val;
	if (b_val >= 0.0f)
		ax->damping_b_est = b_val;
}

/**
 * r5_cdnp_on_scope_cfg() - 同步 WG-CDNP 端口下发的示波器分频比至对应轴
 * @ctx: r5_axis_hook_ctx_t 指针
 * @ch_sel: 4 通道信号 ID 打包字
 * @decimation: 分频比
 */
static void r5_cdnp_on_scope_cfg(void *ctx, uint32_t ch_sel, uint16_t decimation)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;

	(void)ch_sel;
	if (hc == NULL || hc->app == NULL)
		return;
#if FOC_ENABLE_SCOPE
	hc->app->axis_app[hc->axis].scope.decimation = (decimation > 0U) ? decimation : 1U;
#else
	(void)decimation;
#endif
}

/**
 * r5_cdnp_read_drv_status() - 上报 R5 板级错误码与轴运行/就绪位图至 WG-CDNP 端口 0x13 DIAG
 * @ctx: r5_axis_hook_ctx_t 指针
 * @reg0: 输出板级错误码 (bsp_wg_r5_err_t)
 * @reg1: 输出轴状态位图（bit0=calibrated, bit1=running, bit2=ntc_ok, bit3=bus_ok,
 *        bit4=can_locked, bit5=nfault_latched）
 */
static void r5_cdnp_read_drv_status(void *ctx, uint16_t *reg0, uint16_t *reg1)
{
	const r5_axis_hook_ctx_t *hc = (const r5_axis_hook_ctx_t *)ctx;
	const bsp_wg_r5_board_t *b;
	const bsp_wg_r5_axis_t *a;
	uint16_t st = 0U;

	if (hc == NULL || hc->app == NULL)
		return;
	b = &hc->app->board;
	a = &b->axis[hc->axis];
	if (a->calibrated)
		st |= (1U << 0U);
	if (a->running)
		st |= (1U << 1U);
	if (a->ntc_ok)
		st |= (1U << 2U);
	if (b->bus_ok)
		st |= (1U << 3U);
	if (b->can_locked)
		st |= (1U << 4U);
	if ((b->nfault_latched_mask & (1U << hc->axis)) != 0U)
		st |= (1U << 5U);
	if (reg0 != NULL)
		*reg0 = (uint16_t)b->error;
	if (reg1 != NULL)
		*reg1 = st;
}

/* ==================== 3. 顶层双轴初始化与实时调度实现 ==================== */

/**
 * wg_dual_r5_app_default_cfg() - 填充 R5 双轴默认应用配置（优先有感 SPI 磁编 + USB-C + 双轴 Flash）
 * @cfg: 应用配置结构体指针
 */
void wg_dual_r5_app_default_cfg(wg_dual_r5_app_cfg_t *cfg)
{
	uint8_t i;

	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->port = bsp_wg_r5_default_port();
	cfg->pwm_arr = BSP_WG_R5_PWM_ARR;
	cfg->pwm_hz = BSP_WG_R5_PWM_FREQ_HZ;
	cfg->medium_hz = BSP_WG_R5_MEDIUM_LOOP_HZ;
	cfg->measured_vref = BSP_WG_R5_VREF_NOM_V;
	cfg->peak_guard_a = BSP_WG_R5_PEAK_GUARD_BRINGUP_A;
	cfg->require_motor_ntc =
	    false; /* 裸电机首次参数辨识默认不强求绕组 NTC，功率板 NTC 仍强制保护 */
	cfg->rezero_on_disable = true;
	cfg->link_fatal_fault = true;
	cfg->enable_flash = true;
	cfg->auto_grant_from_bus = true;
	cfg->enable_can_mit = false;
	bsp_wg_r5_comm_default_cfg(&cfg->comm);
	bsp_wg_r5_can_default_cfg(&cfg->can);
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		cfg->init_pole_pairs[i] = 7U;
		cfg->sensor[i].mode = BSP_WG_R5_FB_SPI_ENCODER;
		cfg->sensor[i].spi_type = BSP_WG_R5_ENC_AS5047P;
		cfg->sensor[i].cpr = 0U;
	}
}

/**
 * wg_dual_r5_app_init() - 完整初始化 WG Dual FOC R5 硬件、双轴应用、有感反馈与双 MAC 协议栈
 * @app: R5 顶层双轴应用实例指针
 * @cfg: 配置结构体指针（为 NULL 时自动使用默认配置）
 *
 * Return: 初始化成功返回 FOC_OK，否则返回错误码
 */
foc_err_t wg_dual_r5_app_init(wg_dual_r5_app_t *app, const wg_dual_r5_app_cfg_t *cfg)
{
	wg_dual_r5_app_cfg_t local_cfg;
	uint16_t arr;
	float pwm_hz;
	float med_hz;
	float vref;
	foc_err_t err;
	uint8_t i;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	if (cfg != NULL)
		local_cfg = *cfg;
	else
		wg_dual_r5_app_default_cfg(&local_cfg);

	arr = (local_cfg.pwm_arr >= 100U) ? local_cfg.pwm_arr : BSP_WG_R5_PWM_ARR;
	pwm_hz = (local_cfg.pwm_hz > 0.0f) ? local_cfg.pwm_hz : BSP_WG_R5_PWM_FREQ_HZ;
	med_hz = (local_cfg.medium_hz > 0.0f) ? local_cfg.medium_hz : BSP_WG_R5_MEDIUM_LOOP_HZ;
	vref = (local_cfg.measured_vref > 0.0f) ? local_cfg.measured_vref : BSP_WG_R5_VREF_NOM_V;

	memset(app, 0, sizeof(*app));
	app->cfg = local_cfg;

	if (!bsp_wg_r5_init(&app->board, (local_cfg.port.inhibit != NULL) ? &local_cfg.port : NULL,
			    arr, pwm_hz, vref)) {
		bsp_wg_r5_set_leds(false, true);
		return FOC_ERR_FAULT;
	}
	bsp_wg_r5_set_policy(&app->board, local_cfg.require_motor_ntc, local_cfg.rezero_on_disable);
	if (local_cfg.peak_guard_a >= 0.1f)
		(void)bsp_wg_r5_set_peak_guard(&app->board, local_cfg.peak_guard_a);

	err = bsp_wg_r5_router_init(&app->router, &local_cfg.comm);
	if (err != FOC_OK) {
		bsp_wg_r5_set_leds(false, true);
		return err;
	}

	if (local_cfg.enable_can_mit) {
		err = bsp_wg_r5_can_init(&app->can, &local_cfg.can);
		if (err != FOC_OK) {
			bsp_wg_r5_set_leds(false, true);
			return err;
		}
	}

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		foc_app_hw_t hw;
		kpcd_hooks_t k_hooks;
		wg_cdnp_hooks_t c_hooks;
		char info[96];
		size_t ipos = 0U;

		err = bsp_wg_r5_config_sensor(&app->board, i, &local_cfg.sensor[i]);
		if (err != FOC_OK)
			return err;

		memset(&hw, 0, sizeof(hw));
		hw.hal_pwm = bsp_wg_r5_pwm_hal(&app->board, i);
		hw.hal_adc = bsp_wg_r5_adc_hal(&app->board, i);
		hw.hal_encoder = bsp_wg_r5_encoder_hal(&app->board, i);
		hw.hal_time = bsp_wg_r5_time_hal();
		hw.comm = bsp_wg_r5_router_axis_comm(&app->router, i);
		hw.scope_comm = bsp_wg_r5_usb_uart_comm();
		if (local_cfg.enable_flash)
			hw.nv_storage = bsp_wg_r5_flash_storage(i);
		hw.elec_sensor_type = FOC_ELEC_SENSOR_ENCODER;
		hw.fast_loop_hz = pwm_hz;
		hw.medium_loop_hz = med_hz;

		err = foc_app_init(&app->axis_app[i], &hw);
		if (err != FOC_OK)
			return err;

		/* 若 Flash 无有效配置，套用初始极对数并同步到编码器与协议镜像 */
		if (app->axis_app[i].proto.regmap.mem[KPCD_REG_CONF_FROM] != 1U &&
		    local_cfg.init_pole_pairs[i] > 0U) {
			app->axis_app[i].motor.param.pole_pairs = local_cfg.init_pole_pairs[i];
			app->axis_app[i].params.pole_pairs = local_cfg.init_pole_pairs[i];
			app->axis_app[i].encoder.cfg.pole_pairs = local_cfg.init_pole_pairs[i];
		}

		/* 若该轴采用 120° 开关霍尔，挂载自适应 PLL 开关霍尔解算器替代编码器 */
		if (local_cfg.sensor[i].mode == BSP_WG_R5_FB_DIGITAL_HALL) {
			foc_hall_cfg_t hcfg;

			foc_hall_default_cfg(&hcfg);
			hcfg.hal = hw.hal_encoder;
			hcfg.pole_pairs = app->axis_app[i].motor.param.pole_pairs;
			hcfg.direction = app->axis_app[i].params.encoder_dir;
			hcfg.elec_offset = FOC_FROM_FLOAT(app->axis_app[i].params.elec_offset);
			hcfg.phase_lead_s = FOC_FROM_FLOAT(1.5f / pwm_hz);
			err = foc_hall_init(&app->hall[i], &hcfg);
			if (err != FOC_OK)
				return err;
			app->axis_app[i].motor.sensor = foc_hall_as_sensor(&app->hall[i]);
#if FOC_CTRL_PATH == FOC_CTRL_PATH_ADRC
			if (app->axis_app[i].proto.regmap.mem[KPCD_REG_CONF_FROM] != 1U) {
				/* 开关霍尔 6 扇区测速存在约半周期相位滞后，适当放缓 ESO
				 * 带宽杜绝极限环振荡 */
				foc_path_adrc_set_speed_params(
				    &app->axis_app[i].motor.ctrl, FOC_R(3.0), FOC_R(12.0),
				    app->axis_app[i].motor.ctrl.speed_adrc.b0_ms);
				app->axis_app[i].params.speed_kp = 3.0f;
				app->axis_app[i].params.speed_ki = 12.0f;
			}
#endif
		}

		/* 强制套用 R5 硬件安全 SVPWM (0.10..0.90) 与电压/温度/过流门禁 */
		r5_apply_safety_to_motor(app, i);

		/* 配置双轴独立单播 MAC、WG-CDNP v2 元数据与 R5 板级协议回调 */
		app->axis_app[i].proto.mac =
		    (i == BSP_WG_R5_AXIS_A) ? app->router.cfg.mac_a : app->router.cfg.mac_b;
		app->axis_app[i].proto.regmap.mem[KPCD_REG_MAC] = app->axis_app[i].proto.mac;
		foc_protocol_set_loop_meta(
		    &app->axis_app[i].proto, (uint32_t)(pwm_hz + 0.5f), (uint32_t)(med_hz + 0.5f),
		    r5_fb_to_cdnp_sensor_type(local_cfg.sensor[i].mode), BSP_WG_R5_HW_REV);
		app->axis_app[i].proto.cdnp.axis_count = BSP_WG_R5_AXIS_COUNT;

		s_axis_hook_ctx[i].app = app;
		s_axis_hook_ctx[i].axis = i;

		memset(&k_hooks, 0, sizeof(k_hooks));
		k_hooks.ctx = &s_axis_hook_ctx[i];
		k_hooks.flash_erase = r5_kpcd_flash_erase;
		k_hooks.flash_write = r5_kpcd_flash_write;
		k_hooks.flash_read = r5_kpcd_flash_read;
		k_hooks.on_save_conf = r5_kpcd_on_save_conf;
		k_hooks.on_reboot = r5_kpcd_on_reboot;
		k_hooks.on_encoder_cali = r5_kpcd_on_encoder_cali;
		k_hooks.on_bus_cfg_changed = r5_kpcd_on_bus_cfg_changed;
		foc_protocol_set_hooks(&app->axis_app[i].proto, &k_hooks);

		memset(&c_hooks, 0, sizeof(c_hooks));
		c_hooks.ctx = &s_axis_hook_ctx[i];
		c_hooks.rpc_start = r5_cdnp_rpc_start;
		c_hooks.rpc_abort = r5_cdnp_rpc_abort;
		c_hooks.rpc_query = r5_cdnp_rpc_query;
		c_hooks.read_drv_status = r5_cdnp_read_drv_status;
		c_hooks.on_scope_cfg = r5_cdnp_on_scope_cfg;
		c_hooks.read_inertia = r5_cdnp_read_inertia;
		c_hooks.write_inertia = r5_cdnp_write_inertia;
		foc_protocol_set_cdnp_hooks(&app->axis_app[i].proto, &c_hooks);

		info[0] = '\0';
		r5_fmt_str(info, &ipos, sizeof(info), "M: wg_dual_r5_");
		r5_fmt_str(info, &ipos, sizeof(info), (i == BSP_WG_R5_AXIS_A) ? "A" : "B");
		r5_fmt_str(info, &ipos, sizeof(info), "; HW: R5; MCU: AT32F435; FB: ");
		r5_fmt_str(info, &ipos, sizeof(info), r5_fb_name(local_cfg.sensor[i].mode));
		r5_fmt_str(info, &ipos, sizeof(info), "; BUS: ");
		r5_fmt_str(info, &ipos, sizeof(info), r5_bus_name(app->router.cfg.mode));
		foc_protocol_set_info(&app->axis_app[i].proto, info);
	}

	foc_dual_motor_init(&app->dual, &app->axis_app[0].motor, &app->axis_app[1].motor,
			    local_cfg.link_fatal_fault, false);
	bsp_wg_r5_set_leds(true, false);
	return FOC_OK;
}

/**
 * wg_dual_r5_app_apply_slopes() - 在首次采样前一次性写入单板实测 6 通道电流斜率与母线分压比
 * @app: R5 顶层应用指针
 * @measured: 单板实测斜率结构体指针（来自 Studio 或 fit_slopes.py 拟合结果）
 *
 * Return: 校验通过并锁定返回 true，超限或已开始采样返回 false
 */
bool wg_dual_r5_app_apply_slopes(wg_dual_r5_app_t *app, const bsp_wg_r5_slopes_t *measured)
{
	if (app == NULL || measured == NULL)
		return false;
	return bsp_wg_r5_set_slopes(&app->board, measured);
}

/**
 * r5_sync_board_trip_to_motors() - 将板级锁存故障同步至双轴电机状态机，确保双轴状态严格一致
 * @app: R5 顶层应用指针
 *
 * 当底层因 nFAULT 下降沿中断、GPIO 轮询或其它硬件联锁触发 bsp_wg_r5_trip() 时，
 * 立即将双轴 foc_motor_t 同步置入 FOC_STATE_FAULT 并清除 pwm_enabled 缓存标志，
 * 杜绝硬件已关断而软件仍滞留在 RUNNING 态的不一致。
 */
static void r5_sync_board_trip_to_motors(wg_dual_r5_app_t *app)
{
	const bsp_wg_r5_board_t *b;
	uint8_t i;

	if (app == NULL)
		return;
	b = &app->board;
	if (b->error == BSP_WG_R5_OK)
		return;

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		foc_motor_t *m = &app->axis_app[i].motor;
		foc_fault_flags_t flag = ((b->nfault_latched_mask & (1U << i)) != 0U)
					     ? FOC_FAULT_DRV_FAULT
					     : FOC_FAULT_HW_BREAK;

		if ((foc_fault_get_latched(&m->fault) & flag) == 0U)
			foc_fault_raise(&m->fault, flag);
		m->pwm_enabled = false;
		if (m->fsm.state != FOC_STATE_FAULT)
			foc_fsm_force_fault(&m->fsm);
	}
}

/**
 * wg_dual_r5_app_fast_isr() - 20 kHz 单轴快环中断调度入口（含联锁监控、故障联动与耗时统计）
 * @app: R5 顶层应用指针
 * @axis: 轴索引（0=轴 A, 1=轴 B）
 * @frame: 本拍抢占同步三相电流 ADC 原始采样帧
 *
 * Return: 本拍无板级错误且执行完成返回 true，触发故障返回 false
 */
bool wg_dual_r5_app_fast_isr(wg_dual_r5_app_t *app, uint8_t axis, const bsp_wg_r5_frame_t *frame)
{
	bsp_wg_r5_board_t *b;
	bsp_wg_r5_axis_t *a;
	const bsp_wg_r5_axis_t *peer;
	foc_motor_t *m;
	foc_hal_time_t th = bsp_wg_r5_time_hal();
	uint32_t t_start;
	uint32_t elapsed;
	foc_state_t st;

	if (app == NULL || axis >= BSP_WG_R5_AXIS_COUNT || frame == NULL)
		return false;

	b = &app->board;
	if (b->error != BSP_WG_R5_OK) {
		r5_sync_board_trip_to_motors(app);
		return false;
	}

	bsp_wg_r5_scope_out(true);
	t_start = (th.ops != NULL && th.ops->get_us != NULL) ? th.ops->get_us(th.ctx) : 0U;

	/* 1. 授权超时（等待双轴同时 enable）与慢环监视新鲜度超时守护 */
	if (b->requested != 0U && ++b->grant_ticks > 80U) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_NOT_READY);
		r5_sync_board_trip_to_motors(app);
		bsp_wg_r5_scope_out(false);
		return false;
	}
	if ((b->requested != 0U || b->axis[0].running || b->axis[1].running) &&
	    ++b->supervision_ticks > 120U) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_NOT_READY);
		r5_sync_board_trip_to_motors(app);
		bsp_wg_r5_scope_out(false);
		return false;
	}

	/* 2. 推入并校验本拍三相抢占同步 ADC 帧 */
	if (!bsp_wg_r5_push_frame(b, axis, frame)) {
		r5_sync_board_trip_to_motors(app);
		bsp_wg_r5_scope_out(false);
		return false;
	}

	a = &b->axis[axis];
	peer = &b->axis[axis ^ 1U];
	if ((a->running || a->granted) && !bsp_wg_r5_axis_is_ready(b, axis)) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_NOT_READY);
		r5_sync_board_trip_to_motors(app);
		bsp_wg_r5_scope_out(false);
		return false;
	}
	if ((peer->running || peer->granted) && !bsp_wg_r5_axis_is_ready(b, (uint8_t)(axis ^ 1U))) {
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_NOT_READY);
		r5_sync_board_trip_to_motors(app);
		bsp_wg_r5_scope_out(false);
		return false;
	}

	/* 3. 执行单轴快环控制与动态示波器采样 */
	m = &app->axis_app[axis].motor;
	st = m->fsm.state;
	foc_app_fast_isr(&app->axis_app[axis]);
	app->dual.isr_count[axis]++;

	/* 4. 校验本帧是否已被电流环或零偏校准严格消费（未校准 IDLE 态安全释放） */
	if (a->fresh) {
		if (a->running || a->granted || a->calibrated || st == FOC_STATE_CALIB_OFFSET ||
		    st == FOC_STATE_CALIB_MOTOR || st == FOC_STATE_CALIB_ENCODER) {
			bsp_wg_r5_trip(b, BSP_WG_R5_ERR_LOST_SAMPLE);
			r5_sync_board_trip_to_motors(app);
			bsp_wg_r5_scope_out(false);
			return false;
		}
		a->fresh = false;
	}

	/* 5. 跨轴致命故障联动急停 */
	if (foc_fault_has_fatal(&m->fault)) {
		if (app->dual.link_fatal_fault) {
			foc_motor_t *pm = app->dual.axis[axis ^ 1U];

			if (pm != NULL) {
				foc_fault_raise(&pm->fault, FOC_FAULT_HW_BREAK);
				foc_fsm_force_fault(&pm->fsm);
			}
		}
		bsp_wg_r5_trip(b, BSP_WG_R5_ERR_TRIPPED);
		r5_sync_board_trip_to_motors(app);
		bsp_wg_r5_scope_out(false);
		return false;
	}

	if (b->error != BSP_WG_R5_OK)
		r5_sync_board_trip_to_motors(app);

	elapsed =
	    ((th.ops != NULL && th.ops->get_us != NULL) ? th.ops->get_us(th.ctx) : 0U) - t_start;
	app->last_isr_us[axis] = (elapsed > 65535U) ? 65535U : (uint16_t)elapsed;
	foc_protocol_record_isr_us(&app->axis_app[axis].proto, app->last_isr_us[axis]);
	bsp_wg_r5_scope_out(false);
	return (b->error == BSP_WG_R5_OK);
}

/**
 * r5_hall_learn_step_1khz() - 在 1 kHz 中环采集开关霍尔状态与开环电角度，完成 6 扇区正反转学习
 * @app: R5 顶层应用指针
 */
static void r5_hall_learn_step_1khz(wg_dual_r5_app_t *app)
{
	wg_dual_r5_hall_learn_t *hl = &app->id.hall_learn;
	foc_app_t *ax = &app->axis_app[app->id.axis];
	foc_motor_t *m = &ax->motor;
	float dt = FOC_TO_FLOAT(ax->medium_dt);
	uint8_t h;

	if (m->fsm.state != FOC_STATE_RUNNING)
		return;

	hl->timer_s += dt;
	if (hl->phase == 0U) {
		/* 阶段 0：0.4 s 初始零角吸合 */
		if (hl->timer_s >= 0.4f) {
			hl->phase = 1U;
			hl->timer_s = 0.0f;
			foc_set_openloop_voltage(m, FOC_FROM_FLOAT(hl->align_v),
						 FOC_FROM_FLOAT(6.2831853f));
		}
		return;
	}

	/* 采集当前霍尔态并累加 sin/cos：OPENLOOP_VOLTAGE 沿 q 轴 (+pi/2) 施加电压，故转子 d 轴位于
	 * openloop_angle + pi/2 */
	h = (m->hal_adc.ctx != NULL && ax->motor.sensor.ctx != NULL)
		? app->hall[app->id.axis].cfg.hal.ops->read_hall_state(
		      app->hall[app->id.axis].cfg.hal.ctx)
		: 0U;
	if (h >= 1U && h <= 6U) {
		float ang = FOC_TO_FLOAT(m->openloop_angle) + 1.5707963267948966f;

		hl->sin_sum[h] += sinf(ang);
		hl->cos_sum[h] += cosf(ang);
		hl->counts[h]++;
	}

	if (hl->phase == 1U && hl->timer_s >= 1.5f) {
		hl->phase = 2U;
		hl->timer_s = 0.0f;
		foc_set_openloop_voltage(m, FOC_FROM_FLOAT(hl->align_v),
					 FOC_FROM_FLOAT(-6.2831853f));
	} else if (hl->phase == 2U && hl->timer_s >= 1.5f) {
		hl->phase = 3U;
		foc_disable(m);
	}
}

/**
 * wg_dual_r5_app_medium_isr() - 1 kHz 双轴中环定时调度入口
 * @app: R5 顶层应用指针
 */
void wg_dual_r5_app_medium_isr(wg_dual_r5_app_t *app)
{
	uint8_t i;

	if (app == NULL)
		return;

	if (app->board.error != BSP_WG_R5_OK)
		r5_sync_board_trip_to_motors(app);

	if (app->id.stage == WG_R5_ID_HALL_LEARN && app->id.stage_started)
		r5_hall_learn_step_1khz(app);
	if (app->id.stage != WG_R5_ID_IDLE && app->id.stage != WG_R5_ID_DONE &&
	    app->id.stage != WG_R5_ID_FAILED)
		app->id.stage_ticks_ms++;

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		const foc_motor_t *m = &app->axis_app[i].motor;

		if (app->bus_poll_active && m->fsm.state == FOC_STATE_IDLE &&
		    m->fsm.requested_state == FOC_STATE_RUNNING && !app->board.axis[i].granted)
			continue;
		foc_app_medium_isr(&app->axis_app[i]);
	}

	app->dual.total_i_bus_est =
	    app->axis_app[0].motor.tel.i_bus_est + app->axis_app[1].motor.tel.i_bus_est;
}

/**
 * wg_dual_r5_app_arm_and_enable() - 按 R5 联锁安全执行单次 PC9 ARM 授权并使能单轴或双轴闭环
 * @app: R5 顶层应用指针
 * @axis_mask: 1=仅轴 A, 2=仅轴 B, 3=双轴同步单边沿使能
 *
 * Return: 授权并提交使能请求成功返回 FOC_OK，否则返回错误码
 */
foc_err_t wg_dual_r5_app_arm_and_enable(wg_dual_r5_app_t *app, uint8_t axis_mask)
{
	uint8_t i;

	if (app == NULL || axis_mask == 0U || axis_mask > BSP_WG_R5_AXIS_MASK_BOTH)
		return FOC_ERR_INVALID_ARG;
	if (!bsp_wg_r5_grant_once(&app->board, axis_mask))
		return FOC_ERR_NOT_READY;

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		if ((axis_mask & (1U << i)) != 0U) {
			foc_err_t err = foc_enable(&app->axis_app[i].motor);

			if (err != FOC_OK) {
				wg_dual_r5_app_disable(app, BSP_WG_R5_AXIS_MASK_BOTH);
				return err;
			}
		}
	}
	return FOC_OK;
}

/**
 * wg_dual_r5_app_disable() - 安全关断指定轴掩码对应的电机控制器与功率级
 * @app: R5 顶层应用指针
 * @axis_mask: 1=轴 A, 2=轴 B, 3=双轴
 */
void wg_dual_r5_app_disable(wg_dual_r5_app_t *app, uint8_t axis_mask)
{
	uint8_t i;

	if (app == NULL)
		return;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		if ((axis_mask & (1U << i)) != 0U)
			foc_disable(&app->axis_app[i].motor);
	}
}

/**
 * wg_dual_r5_app_on_nfault_irq() - DRV8323H nFAULT 下降沿外部中断应用入口
 * @app: R5 顶层应用指针
 * @axis: 触发故障的轴索引（0=PC14 轴 A, 1=PC7 轴 B）
 *
 * 调用底层锁存并关断双轴硬件后，立即将双轴电机状态机同步置入 FOC_STATE_FAULT，
 * 保证硬件关断状态与双轴软件状态严格一致。
 */
void wg_dual_r5_app_on_nfault_irq(wg_dual_r5_app_t *app, uint8_t axis)
{
	if (app == NULL)
		return;
	bsp_wg_r5_on_nfault_irq(&app->board, axis);
	if (app->board.error != BSP_WG_R5_OK)
		r5_sync_board_trip_to_motors(app);
}

/**
 * wg_dual_r5_app_clear_fault() - 安全清除可恢复板级故障与双轴 FOC 故障状态
 * @app: R5 顶层应用指针
 *
 * 要求双轴均已物理停机、非 ES0003 永久锁死且硬件 nFAULT 恢复高电平；
 * 清除后双轴回到 FOC_STATE_IDLE，仍须重新完成 1024 帧零偏筛查与 PC9 授权方可启动。
 *
 * Return: 清除成功返回 FOC_OK，永久锁死返回 FOC_ERR_FAULT，未就绪返回 FOC_ERR_NOT_READY
 */
foc_err_t wg_dual_r5_app_clear_fault(wg_dual_r5_app_t *app)
{
	uint8_t i;

	if (app == NULL)
		return FOC_ERR_INVALID_ARG;
	if (app->board.can_locked || app->board.error == BSP_WG_R5_ERR_CAN_LOCKED ||
	    app->board.error == BSP_WG_R5_ERR_BAD_BIND)
		return FOC_ERR_FAULT;
	if (!bsp_wg_r5_clear_fault(&app->board))
		return FOC_ERR_NOT_READY;

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		foc_motor_t *m = &app->axis_app[i].motor;

		(void)foc_clear_fault(m);
		m->pwm_enabled = false;
		(void)foc_fsm_step(&m->fsm, false, false, app->axis_app[i].medium_dt);
		app->axis_app[i].proto.regmap.mem[KPCD_REG_STATE] = KPCD_STATE_IDLE;
	}
	return FOC_OK;
}

/**
 * wg_dual_r5_app_start_zero_calib() - 按 R5 标准 1024 帧噪声筛查规格启动指定轴静态零偏校准
 * @app: R5 顶层应用指针
 * @axis: 轴索引（0/1）
 *
 * Return: 启动成功返回 FOC_OK，参数非法或功率级非停机态返回错误码
 */
foc_err_t wg_dual_r5_app_start_zero_calib(wg_dual_r5_app_t *app, uint8_t axis)
{
	foc_calib_offset_cfg_t ocfg;
	foc_app_t *ax;

	if (app == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return FOC_ERR_INVALID_ARG;
	if (app->board.error != BSP_WG_R5_OK || app->board.axis[axis].running ||
	    app->board.axis[axis].granted)
		return FOC_ERR_NOT_READY;

	ax = &app->axis_app[axis];
	/* 清理本轴旧零偏统计，保证本次 1024 帧独立纯净 */
	app->board.axis[axis].calibrated = false;
	memset(&app->board.axis[axis].zero, 0, sizeof(app->board.axis[axis].zero));

	ocfg.sample_count = BSP_WG_R5_MIN_ZERO_FRAMES;
	ocfg.min_valid_raw = (int32_t)BSP_WG_R5_ZERO_MEAN_MIN;
	ocfg.max_valid_raw = (int32_t)BSP_WG_R5_ZERO_MEAN_MAX;
	foc_calib_offset_start(&ax->cal_offset, &ocfg);
	return foc_fsm_request_state(&ax->motor.fsm, FOC_STATE_CALIB_OFFSET);
}

/* ==================== 4. 一键有感电机参数辨识状态机实现 ==================== */

/**
 * r5_id_fail() - 中止当前参数辨识流程、关断电机、记录失败原因并输出诊断摘要
 * @app: R5 顶层应用指针
 * @reason: 失败原因枚举
 */
static void r5_id_fail(wg_dual_r5_app_t *app, wg_dual_r5_id_err_t reason)
{
	uint8_t axis = app->id.axis;

	foc_disable(&app->axis_app[axis].motor);
	app->id.work.valid = false;
	app->id.work.fail_reason = reason;
	app->last_id[axis] = app->id.work;
	app->id.stage = WG_R5_ID_FAILED;
	app->id.stage_started = false;
	if (app->id.cfg.print_report) {
		char report[512];

		if (wg_dual_r5_format_id_report(&app->last_id[axis], report, sizeof(report)) > 0U)
			(void)bsp_wg_r5_router_send_text(&app->router, report);
	}
}

/**
 * r5_id_schedule_stage() - 切换辨识目标阶段：若本轴未完成实时零偏复核则自动先插队 51 ms 零偏筛查
 * @app: R5 顶层应用指针
 * @target: 下一个目标辨识阶段
 */
static void r5_id_schedule_stage(wg_dual_r5_app_t *app, wg_dual_r5_id_stage_t target)
{
	uint8_t axis = app->id.axis;

	app->id.stage_started = false;
	app->id.stage_ticks_ms = 0U;
	if (!app->board.axis[axis].calibrated && target != WG_R5_ID_SAVE_FLASH &&
	    target != WG_R5_ID_DONE) {
		app->id.next_after_zero = target;
		app->id.stage = WG_R5_ID_WAIT_ZERO;
	} else {
		app->id.stage = target;
	}
}

/**
 * r5_id_compute_safe_align_v() - 根据实测 Rs 与板级峰值守护自动推导安全吸合/扫描电压
 * @app: R5 顶层应用指针
 *
 * Return: 不会触发过流守护且能可靠带动转子旋转的电压幅值 (V)
 */
static float r5_id_compute_safe_align_v(const wg_dual_r5_app_t *app)
{
	float guard = app->board.peak_guard;
	float rs = (app->id.work.rs_ohm > 0.05f) ? app->id.work.rs_ohm : 0.5f;
	float i_align = app->id.cfg.rs_test_current_a;
	float v_max_bus = app->board.bus * 0.35f;
	float v_safe;

	if (i_align > guard * 0.55f)
		i_align = guard * 0.55f;
	if (i_align < 0.3f)
		i_align = 0.3f;

	if (app->id.cfg.align_voltage_v > 0.0f) {
		v_safe = app->id.cfg.align_voltage_v;
		if (v_safe > rs * guard * 0.60f)
			v_safe = rs * guard * 0.60f;
	} else {
		v_safe = rs * i_align;
	}

	if (v_safe < 0.35f)
		v_safe = 0.35f;
	if (v_safe > v_max_bus && v_max_bus > 0.5f)
		v_safe = v_max_bus;
	return v_safe;
}

/**
 * r5_id_step_poll() - 在慢环中推进一键有感电机参数辨识状态机
 * @app: R5 顶层应用指针
 */
static void r5_id_step_poll(wg_dual_r5_app_t *app)
{
	wg_dual_r5_id_ctx_t *id = &app->id;
	uint8_t axis = id->axis;
	foc_app_t *ax = &app->axis_app[axis];
	bsp_wg_r5_axis_t *ba = &app->board.axis[axis];
	uint8_t mask = (uint8_t)(1U << axis);

	if (id->stage == WG_R5_ID_IDLE || id->stage == WG_R5_ID_DONE ||
	    id->stage == WG_R5_ID_FAILED)
		return;

	if (app->board.error != BSP_WG_R5_OK || foc_fault_has_fatal(&ax->motor.fault)) {
		r5_id_fail(app, WG_R5_ID_ERR_BOARD_FAULT);
		return;
	}

	/* 单阶段防卡死超时守护（齿槽扫描放宽至 60 s，其余阶段 15 s） */
	if (id->stage_ticks_ms > ((id->stage == WG_R5_ID_ANTICOG) ? 60000U : 15000U)) {
		r5_id_fail(app, WG_R5_ID_ERR_TIMEOUT);
		return;
	}

	switch (id->stage) {
	case WG_R5_ID_WAIT_ZERO:
		if (!id->stage_started) {
			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (wg_dual_r5_app_start_zero_calib(app, axis) != FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_ZERO_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if (ax->cal_offset.done && ax->motor.fsm.state == FOC_STATE_IDLE) {
			uint8_t ph;

			if (!ax->cal_offset.passed || !ba->calibrated) {
				r5_id_fail(app, WG_R5_ID_ERR_ZERO_FAILED);
				return;
			}
			for (ph = 0U; ph < 3U; ph++) {
				float mean = 0.0f;
				float sigma = 0.0f;
				uint16_t pp = 0U;

				if (bsp_wg_r5_zero_stats(ba, ph, &mean, &sigma, &pp)) {
					id->work.adc_offset[ph] = mean;
					id->work.adc_zero_sigma[ph] = sigma;
					id->work.adc_zero_pp[ph] = pp;
				}
			}
			id->work.vbus_v = app->board.bus;
			id->work.board_temp_c = ba->temperature;
			id->work.motor_temp_c = ba->winding;
			id->stage = id->next_after_zero;
			id->stage_started = false;
			id->stage_ticks_ms = 0U;
		}
		break;

	case WG_R5_ID_MOTOR_RL:
		if (!id->stage_started) {
			foc_calib_motor_cfg_t mcfg;
			float test_i = id->cfg.rs_test_current_a;

			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (!bsp_wg_r5_grant_once(&app->board, mask)) {
				r5_id_fail(app, WG_R5_ID_ERR_GRANT_DENIED);
				return;
			}
			foc_calib_motor_default_cfg(&mcfg);
			if (test_i > app->board.peak_guard * 0.55f)
				test_i = app->board.peak_guard * 0.55f;
			if (test_i < 0.25f)
				test_i = 0.25f;
			mcfg.test_current = FOC_FROM_FLOAT(test_i);
			mcfg.max_voltage = FOC_FROM_FLOAT(id->cfg.rs_max_voltage_v);
			mcfg.ls_test_v = FOC_FROM_FLOAT(id->cfg.ls_test_voltage_v);
			mcfg.ls_pulses = (id->cfg.ls_pulses > 0U) ? id->cfg.ls_pulses : 400U;
			foc_calib_motor_start(&ax->cal_motor, &mcfg);
			if (foc_fsm_request_state(&ax->motor.fsm, FOC_STATE_CALIB_MOTOR) !=
			    FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_RL_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if ((ax->cal_motor.stage == FOC_MCAL_DONE ||
		     ax->cal_motor.stage == FOC_MCAL_FAILED) &&
		    ax->motor.fsm.state == FOC_STATE_IDLE && !ba->running) {
			if (ax->cal_motor.stage != FOC_MCAL_DONE) {
				r5_id_fail(app, WG_R5_ID_ERR_RL_FAILED);
				return;
			}
			id->work.rs_ohm = FOC_TO_FLOAT(ax->cal_motor.rs_est);
			id->work.ld_h = FOC_TO_FLOAT(ax->cal_motor.ls_est);
			id->work.lq_h = FOC_TO_FLOAT(ax->cal_motor.ls_est);
			if (id->cfg.curr_bw_hz > 20.0f) {
				ax->params.curr_bw_hz = id->cfg.curr_bw_hz;
				ax->proto.cdnp.curr_bw_hz = id->cfg.curr_bw_hz;
				foc_ctrl_path_auto_tune_current(&ax->motor.ctrl, &ax->motor.param,
								FOC_FROM_FLOAT(id->cfg.curr_bw_hz));
			}
			if (ba->sensor.cfg.mode == BSP_WG_R5_FB_DIGITAL_HALL)
				r5_id_schedule_stage(app, WG_R5_ID_HALL_LEARN);
			else
				r5_id_schedule_stage(app, WG_R5_ID_ENCODER_ALIGN);
		}
		break;

	case WG_R5_ID_ENCODER_ALIGN:
		if (!id->stage_started) {
			foc_calib_encoder_cfg_t ecfg;

			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (!bsp_wg_r5_grant_once(&app->board, mask)) {
				r5_id_fail(app, WG_R5_ID_ERR_GRANT_DENIED);
				return;
			}
			/* 每次对齐前先将编码器方向复位为 +1，确保 tel->mech_angle
			 * 为未翻转的原始机械角 */
			foc_encoder_set_calibration(&ax->encoder, 1, FOC_ZERO);
			foc_calib_encoder_default_cfg(&ecfg);
			ecfg.pole_pairs = ax->motor.param.pole_pairs;
			ecfg.align_voltage = FOC_FROM_FLOAT(r5_id_compute_safe_align_v(app));
			foc_calib_encoder_start(&ax->cal_encoder, &ecfg);
			if (foc_fsm_request_state(&ax->motor.fsm, FOC_STATE_CALIB_ENCODER) !=
			    FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_ENCODER_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if ((ax->cal_encoder.stage == FOC_ECAL_DONE ||
		     ax->cal_encoder.stage == FOC_ECAL_FAILED) &&
		    ax->motor.fsm.state == FOC_STATE_IDLE && !ba->running) {
			if (ax->cal_encoder.stage != FOC_ECAL_DONE) {
				r5_id_fail(app, WG_R5_ID_ERR_ENCODER_FAILED);
				return;
			}
			id->work.detected_pole_pairs = ax->cal_encoder.detected_pole_pairs;
			id->work.pole_pairs_matched = ax->cal_encoder.pole_pairs_matched;
			id->work.sensor_dir = ax->cal_encoder.detected_dir;
			id->work.elec_offset_rad =
			    FOC_TO_FLOAT(ax->cal_encoder.detected_elec_offset);

			/* 若未知电机实测极对数与初值不同，自动采纳实测极对数并自动复校零偏一次 */
			if (id->cfg.auto_adopt_pole_pairs && !ax->cal_encoder.pole_pairs_matched &&
			    !id->pp_retried && ax->cal_encoder.detected_pole_pairs >= 1U &&
			    ax->cal_encoder.detected_pole_pairs <= 64U) {
				uint8_t new_pp = ax->cal_encoder.detected_pole_pairs;

				ax->motor.param.pole_pairs = new_pp;
				ax->encoder.cfg.pole_pairs = new_pp;
				ax->params.pole_pairs = new_pp;
				id->pp_retried = true;
				r5_id_schedule_stage(app, WG_R5_ID_ENCODER_ALIGN);
				return;
			}

			id->work.pole_pairs = ax->motor.param.pole_pairs;
			if (id->cfg.run_flux_id)
				r5_id_schedule_stage(app, WG_R5_ID_FLUX_KT);
			else if (id->cfg.run_inertia_id)
				r5_id_schedule_stage(app, WG_R5_ID_INERTIA_JB);
			else if (id->cfg.run_anticog_id)
				r5_id_schedule_stage(app, WG_R5_ID_ANTICOG);
			else
				r5_id_schedule_stage(app, WG_R5_ID_SAVE_FLASH);
		}
		break;

	case WG_R5_ID_HALL_LEARN:
		if (!id->stage_started) {
			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (!bsp_wg_r5_grant_once(&app->board, mask)) {
				r5_id_fail(app, WG_R5_ID_ERR_GRANT_DENIED);
				return;
			}
			memset(&id->hall_learn, 0, sizeof(id->hall_learn));
			id->hall_learn.align_v = r5_id_compute_safe_align_v(app);
			(void)foc_set_mode(&ax->motor, FOC_MODE_OPENLOOP_VOLTAGE);
			foc_set_openloop_voltage(&ax->motor, FOC_FROM_FLOAT(id->hall_learn.align_v),
						 FOC_ZERO);
			if (foc_enable(&ax->motor) != FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_HALL_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if (id->hall_learn.phase == 3U && ax->motor.fsm.state == FOC_STATE_IDLE &&
		    !ba->running) {
			uint8_t s_idx;
			uint8_t valid_sectors = 0U;

			for (s_idx = 1U; s_idx <= 6U; s_idx++) {
				if (id->hall_learn.counts[s_idx] > 0U) {
					float ang = atan2f(id->hall_learn.sin_sum[s_idx],
							   id->hall_learn.cos_sum[s_idx]);

					if (ang < 0.0f)
						ang += 6.28318530717958647692f;
					app->hall[axis].cfg.sector_table[s_idx] =
					    FOC_FROM_FLOAT(ang);
					id->work.hall_sector_table[s_idx] = ang;
					valid_sectors++;
				}
			}
			if (valid_sectors < 6U) {
				r5_id_fail(app, WG_R5_ID_ERR_HALL_FAILED);
				return;
			}
			app->hall[axis].cfg.direction = 1;
			app->hall[axis].cfg.elec_offset = FOC_ZERO;
			app->hall[axis].last_state = 0U;
			app->hall[axis].pll_locked = false;
			app->hall[axis].elec_speed = FOC_ZERO;
			id->work.pole_pairs = ax->motor.param.pole_pairs;
			id->work.detected_pole_pairs = ax->motor.param.pole_pairs;
			id->work.pole_pairs_matched = true;
			id->work.sensor_dir = 1;
			id->work.elec_offset_rad = 0.0f;
			if (id->cfg.run_flux_id)
				r5_id_schedule_stage(app, WG_R5_ID_FLUX_KT);
			else if (id->cfg.run_inertia_id)
				r5_id_schedule_stage(app, WG_R5_ID_INERTIA_JB);
			else
				r5_id_schedule_stage(app, WG_R5_ID_SAVE_FLASH);
		}
		break;

	case WG_R5_ID_FLUX_KT:
		if (!id->stage_started) {
			foc_calib_flux_cfg_t fcfg;

			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (!bsp_wg_r5_grant_once(&app->board, mask)) {
				r5_id_fail(app, WG_R5_ID_ERR_GRANT_DENIED);
				return;
			}
			foc_calib_flux_default_cfg(&fcfg, &ax->motor.param);
			fcfg.settle_time_s = FOC_R(0.8);
			if (id->cfg.flux_target_speed > 5.0f)
				fcfg.target_mech_speed = FOC_FROM_FLOAT(id->cfg.flux_target_speed);
			if (foc_app_start_flux_calib(ax, &fcfg) != FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_FLUX_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if (ax->cal_flux.stage == FOC_FCAL_DONE) {
			float psi = FOC_TO_FLOAT(ax->cal_flux.flux_est);
			float pp_f = (float)ax->motor.param.pole_pairs;
			float denom =
			    6.28318530717958647692f * 1.73205080756887729352f * pp_f * psi;

			id->work.flux_linkage_wb = psi;
			id->work.kt_nm_per_a = 1.5f * pp_f * psi;
			id->work.kv_rpm_per_v = (denom > 1e-6f) ? (60.0f / denom) : 0.0f;
			/* 立即关断逆变桥自由滑行，杜绝反接制动造成母线再生过压或过流跳闸 */
			foc_disable(&ax->motor);
			id->stage = WG_R5_ID_FLUX_BRAKE;
			id->stage_ticks_ms = 0U;
		} else if (ax->cal_flux.stage == FOC_FCAL_FAILED) {
			r5_id_fail(app, WG_R5_ID_ERR_FLUX_FAILED);
		}
		break;

	case WG_R5_ID_FLUX_BRAKE:
		/* 关管自由滑行等待转子自然减速至近零再进入下一辨识阶段 */
		if (ax->motor.fsm.state == FOC_STATE_IDLE && !ba->running &&
		    (fabsf(FOC_TO_FLOAT(ax->motor.tel.mech_speed)) < 4.0f ||
		     id->stage_ticks_ms >= 800U)) {
			if (id->cfg.run_inertia_id)
				r5_id_schedule_stage(app, WG_R5_ID_INERTIA_JB);
			else if (id->cfg.run_anticog_id)
				r5_id_schedule_stage(app, WG_R5_ID_ANTICOG);
			else
				r5_id_schedule_stage(app, WG_R5_ID_SAVE_FLASH);
		}
		break;

	case WG_R5_ID_INERTIA_JB:
		if (!id->stage_started) {
			foc_calib_inertia_cfg_t icfg;
			float kt = 1.5f * (float)ax->motor.param.pole_pairs *
				   FOC_TO_FLOAT(ax->motor.param.flux_linkage);
			float iq_amp = id->cfg.inertia_iq_amp_a;

			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (!bsp_wg_r5_grant_once(&app->board, mask)) {
				r5_id_fail(app, WG_R5_ID_ERR_GRANT_DENIED);
				return;
			}
			if (iq_amp > app->board.peak_guard * 0.45f)
				iq_amp = app->board.peak_guard * 0.45f;
			if (iq_amp < 0.2f)
				iq_amp = 0.2f;
			foc_calib_inertia_default_cfg(&icfg, (kt > 1e-5f) ? kt : 0.05f);
			icfg.iq_amp = FOC_FROM_FLOAT(iq_amp);
			if (id->cfg.inertia_exc_hz > 0.5f)
				icfg.exc_freq_hz = id->cfg.inertia_exc_hz;
			if (foc_app_start_inertia_calib(ax, &icfg) != FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_INERTIA_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if (ax->cal_inertia.stage == FOC_ICAL_DONE) {
			id->work.inertia_j = ax->inertia_j_est;
			id->work.damping_b = ax->damping_b_est;
			foc_disable(&ax->motor);
			if (ax->motor.fsm.state == FOC_STATE_IDLE && !ba->running) {
				if (id->cfg.run_anticog_id)
					r5_id_schedule_stage(app, WG_R5_ID_ANTICOG);
				else
					r5_id_schedule_stage(app, WG_R5_ID_SAVE_FLASH);
			}
		} else if (ax->cal_inertia.stage == FOC_ICAL_FAILED) {
			r5_id_fail(app, WG_R5_ID_ERR_INERTIA_FAILED);
		}
		break;

	case WG_R5_ID_ANTICOG:
		if (!id->stage_started) {
			if (ax->motor.fsm.state != FOC_STATE_IDLE || ba->running)
				return;
			if (!bsp_wg_r5_grant_once(&app->board, mask)) {
				r5_id_fail(app, WG_R5_ID_ERR_GRANT_DENIED);
				return;
			}
			if (foc_app_start_anticog_calib(ax) != FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_ANTICOG_FAILED);
				return;
			}
			id->stage_started = true;
			return;
		}
		if ((ax->cal_anticog.stage == FOC_ACAL_DONE ||
		     ax->cal_anticog.stage == FOC_ACAL_FAILED) &&
		    ax->motor.fsm.state == FOC_STATE_IDLE && !ba->running) {
			if (ax->cal_anticog.stage != FOC_ACAL_DONE) {
				r5_id_fail(app, WG_R5_ID_ERR_ANTICOG_FAILED);
				return;
			}
			id->work.anticog_max_iq = FOC_TO_FLOAT(ax->cal_anticog.out_max_iq);
			r5_id_schedule_stage(app, WG_R5_ID_SAVE_FLASH);
		}
		break;

	case WG_R5_ID_SAVE_FLASH:
		if (id->cfg.save_to_flash && app->cfg.enable_flash) {
			if (foc_app_save_params(ax) != FOC_OK) {
				r5_id_fail(app, WG_R5_ID_ERR_FLASH_FAILED);
				return;
			}
			id->work.saved_to_flash = true;
		}
		kpcd_regmap_sync_config_from_motor(&ax->proto.regmap);
		id->work.valid = true;
		id->work.fail_reason = WG_R5_ID_ERR_NONE;
		app->last_id[axis] = id->work;
		id->stage = WG_R5_ID_DONE;
		id->stage_started = false;
		if (id->cfg.print_report) {
			char report[512];

			if (wg_dual_r5_format_id_report(&app->last_id[axis], report,
							sizeof(report)) > 0U)
				(void)bsp_wg_r5_router_send_text(&app->router, report);
		}
		break;

	default:
		break;
	}
}

/**
 * r5_try_auto_grant_from_bus() - 将总线 KPCD/SYNC 发起的使能请求安全桥接至 R5 单次 PC9 ARM 授权
 * @app: R5 顶层应用指针
 *
 * 在一次慢环同步扫描两轴待启动请求并汇聚为单一 axis_mask：
 *  - 单轴 KPCD 使能 -> grant_mask = 1 或 2；
 *  - 0xFF 广播 0x14 SYNC EXEC_SYNC -> grant_mask = 3（两轴共用唯一一次 PC9 上升沿）；
 *  - 若板卡未通过 1024 帧零偏或对侧轴已运行，授权被拒绝后静默回退至 IDLE，绝不触发误跳闸。
 */
static void r5_try_auto_grant_from_bus(wg_dual_r5_app_t *app)
{
	uint8_t i;
	uint8_t grant_mask = 0U;

	if (!app->cfg.auto_grant_from_bus)
		return;
	if (app->id.stage != WG_R5_ID_IDLE && app->id.stage != WG_R5_ID_DONE &&
	    app->id.stage != WG_R5_ID_FAILED)
		return;

	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
		const foc_motor_t *m = &app->axis_app[i].motor;

		if (m->fsm.state == FOC_STATE_IDLE && m->fsm.requested_state == FOC_STATE_RUNNING &&
		    !app->board.axis[i].running && !app->board.axis[i].granted)
			grant_mask |= (uint8_t)(1U << i);
	}
	if (grant_mask == 0U)
		return;

	if (!bsp_wg_r5_grant_once(&app->board, grant_mask)) {
		for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++) {
			if ((grant_mask & (1U << i)) != 0U) {
				foc_disable(&app->axis_app[i].motor);
				app->axis_app[i].proto.regmap.mem[KPCD_REG_STATE] = KPCD_STATE_IDLE;
			}
		}
	}
}

/**
 * wg_dual_r5_app_slow_loop() - 慢环主循环：总线分流、双轴协议推进、参数辨识状态机与指示灯刷新
 * @app: R5 顶层应用指针
 */
void wg_dual_r5_app_slow_loop(wg_dual_r5_app_t *app)
{
	uint8_t i;
	bool faulted;

	if (app == NULL)
		return;

	if (app->board.error != BSP_WG_R5_OK)
		r5_sync_board_trip_to_motors(app);

	/* 1. 从单一物理总线（USB-C / CDCTL01A / USART3）收包并按 dst_mac 分发至两轴 */
	(void)bsp_wg_r5_router_poll(&app->router);

	/* 2. 推进两轴 KPCD / WG-CDNP v2 协议，并将总线使能/SYNC 原子桥接至单次 PC9 ARM 授权 */
	app->bus_poll_active = true;
	for (i = 0U; i < BSP_WG_R5_AXIS_COUNT; i++)
		foc_app_slow_loop(&app->axis_app[i]);
	r5_try_auto_grant_from_bus(app);
	app->bus_poll_active = false;

	/* 3. 若启用 CAN2 MIT 关节协议，处理双轴阻抗控制与使能/失能/设零指令并回传反馈帧 */
	if (app->cfg.enable_can_mit) {
		(void)bsp_wg_r5_can_poll(&app->can, &app->board, &app->axis_app[0].motor,
					 &app->axis_app[1].motor);
	}

	/* 4. 推进一键有感参数辨识状态机 */
	r5_id_step_poll(app);

	/* 5. 刷新板载绿/红指示灯 */
	faulted = (app->board.error != BSP_WG_R5_OK) ||
		  (foc_fault_get_latched(&app->axis_app[0].motor.fault) != FOC_FAULT_NONE) ||
		  (foc_fault_get_latched(&app->axis_app[1].motor.fault) != FOC_FAULT_NONE);
	bsp_wg_r5_set_leds(!faulted, faulted);
}

/**
 * wg_dual_r5_id_default_cfg() - 填充一键有感电机参数辨识的默认安全配置
 * @cfg: 辨识配置结构体指针
 */
void wg_dual_r5_id_default_cfg(wg_dual_r5_id_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	memset(cfg, 0, sizeof(*cfg));
	cfg->rs_test_current_a = 1.2f;
	cfg->rs_max_voltage_v = 6.0f;
	cfg->ls_test_voltage_v = 2.0f;
	cfg->ls_pulses = 400U;
	cfg->align_voltage_v = 0.0f; /* 0 = 按实测 Rs 与安全电流自动推导 */
	cfg->curr_bw_hz = 400.0f;
	cfg->flux_target_speed = 30.0f;
	cfg->inertia_iq_amp_a = 0.8f;
	cfg->inertia_exc_hz = 3.0f;
	cfg->auto_adopt_pole_pairs = true;
	cfg->run_flux_id = true;
	cfg->run_inertia_id = true;
	cfg->run_anticog_id = false;
	cfg->save_to_flash = true;
	cfg->print_report = true;
}

/**
 * wg_dual_r5_id_start() - 启动指定轴的全自动有感电机参数辨识流程
 * @app: R5 顶层应用指针
 * @axis: 目标轴索引（0=轴 A, 1=轴 B）
 * @cfg: 辨识配置指针（为 NULL 时采用默认安全配置）
 *
 * 要求启动瞬间整板无锁存故障、两轴均处于停机态、且母线电压与板载温度监视合法。
 *
 * Return: 启动成功返回 FOC_OK，否则返回具体错误码
 */
foc_err_t wg_dual_r5_id_start(wg_dual_r5_app_t *app, uint8_t axis, const wg_dual_r5_id_cfg_t *cfg)
{
	wg_dual_r5_id_cfg_t local_cfg;

	if (app == NULL || axis >= BSP_WG_R5_AXIS_COUNT)
		return FOC_ERR_INVALID_ARG;
	if (app->board.error != BSP_WG_R5_OK || !app->board.bus_ok || !app->board.axis[axis].ntc_ok)
		return FOC_ERR_NOT_READY;
	if (app->board.axis[0].running || app->board.axis[1].running || app->board.requested != 0U)
		return FOC_ERR_BUSY;
	if (app->id.stage != WG_R5_ID_IDLE && app->id.stage != WG_R5_ID_DONE &&
	    app->id.stage != WG_R5_ID_FAILED)
		return FOC_ERR_BUSY;

	if (cfg != NULL)
		local_cfg = *cfg;
	else
		wg_dual_r5_id_default_cfg(&local_cfg);

	memset(&app->id, 0, sizeof(app->id));
	app->id.cfg = local_cfg;
	app->id.axis = axis;
	app->id.work.axis = axis;
	app->id.work.fb_mode = app->board.axis[axis].sensor.cfg.mode;
	app->id.work.pole_pairs = app->axis_app[axis].motor.param.pole_pairs;

	/* 确保首步始终完成 1024 帧实时零偏并顺次进入 Rs/Ls -> 有感对齐 -> 磁链 -> 惯量 */
	r5_id_schedule_stage(app, WG_R5_ID_MOTOR_RL);
	return FOC_OK;
}

/**
 * wg_dual_r5_id_abort() - 立即中止正在进行的参数辨识并安全关断功率级
 * @app: R5 顶层应用指针
 */
void wg_dual_r5_id_abort(wg_dual_r5_app_t *app)
{
	if (app == NULL)
		return;
	if (app->id.stage != WG_R5_ID_IDLE && app->id.stage != WG_R5_ID_DONE &&
	    app->id.stage != WG_R5_ID_FAILED)
		r5_id_fail(app, WG_R5_ID_ERR_ABORTED);
}

/**
 * wg_dual_r5_id_get_stage() - 查询当前参数辨识所处阶段及估算进度百分比
 * @app: R5 顶层应用指针
 * @progress_pct: 可选输出进度百分比指针 [0..100]
 *
 * Return: 当前阶段枚举值
 */
wg_dual_r5_id_stage_t wg_dual_r5_id_get_stage(const wg_dual_r5_app_t *app, uint8_t *progress_pct)
{
	uint8_t pct = 0U;

	if (app == NULL)
		return WG_R5_ID_IDLE;

	switch (app->id.stage) {
	case WG_R5_ID_WAIT_ZERO:
		pct = 10U;
		break;
	case WG_R5_ID_MOTOR_RL:
		pct = 25U;
		break;
	case WG_R5_ID_ENCODER_ALIGN:
	case WG_R5_ID_HALL_LEARN:
		pct = 45U;
		break;
	case WG_R5_ID_FLUX_KT:
	case WG_R5_ID_FLUX_BRAKE:
		pct = 68U;
		break;
	case WG_R5_ID_INERTIA_JB:
		pct = 85U;
		break;
	case WG_R5_ID_ANTICOG:
		pct = 92U;
		break;
	case WG_R5_ID_SAVE_FLASH:
		pct = 96U;
		break;
	case WG_R5_ID_DONE:
		pct = 100U;
		break;
	default:
		pct = 0U;
		break;
	}
	if (progress_pct != NULL)
		*progress_pct = pct;
	return app->id.stage;
}

/**
 * wg_dual_r5_id_get_result() - 读取指定轴最近一次已完成的参数辨识结果结构体
 * @app: R5 顶层应用指针
 * @axis: 轴索引（0/1）
 * @out: 结果输出结构体指针
 *
 * Return: 若该轴已有有效辨识结果返回 true，否则返回 false
 */
bool wg_dual_r5_id_get_result(const wg_dual_r5_app_t *app, uint8_t axis,
			      wg_dual_r5_id_result_t *out)
{
	if (app == NULL || axis >= BSP_WG_R5_AXIS_COUNT || out == NULL)
		return false;
	*out = app->last_id[axis];
	return app->last_id[axis].valid;
}
