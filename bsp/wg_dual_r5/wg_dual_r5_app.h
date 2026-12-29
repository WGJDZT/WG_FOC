/*
 * wg_dual_r5_app.h - WG Dual FOC R5 双轴应用编排与一键有感参数辨识引擎接口
 *
 * 功能定位：
 *  1. 完整装配 R5 双轴运行环境：
 *     - 底层安全联锁 (bsp_wg_r5_board_t) + 双轴独立 foc_app_t[2] + foc_dual_motor_t 故障联动；
 *     - 优先支持有感反馈：SPI 磁编 (AS5047P/MT6816/MT6825/MA730/TLE5014)、ABZ 正交与 120°
 * 开关霍尔；
 *     - 双轴独立 AT32F435 内部 Flash A/B 乒乓存储 + 单物理口双 MAC (0x01/0x02) KPCD/WG-CDNP v2
 * 路由；
 *  2. 内置一键有感参数辨识流水线 (wg_dual_r5_id_start / poll / get_result)：
 *     严格遵循 R5 单边沿 ARM 联锁与低能量守护，全自动按序执行：
 *       (1) 1024 帧静态 ADC 零偏与噪声筛查 (mean / sigma / pp)
 *       (2) 定子相电阻 Rs 与相电感 Ls 辨识（完成后自动整定电流环 PI）
 *       (3) 有感传感器对齐：编码器/ABZ 方向 + 实测极对数校验（支持未知电机自动采纳极对数并复校）+
 * 电角度零偏； 或 120° 开关霍尔 6 扇区电角度中心表正反转自动学习 (4) 速度闭环恒速辨识永磁体磁链
 * psi_f、转矩常数 Kt 与估算 KV (RPM/V) (5) 可选正弦锁相辨识机械转动惯量 J 与粘滞阻尼 B（LQR
 * 路径自动解 DARE、ADRC 自动更新 b0） (6) 可选 256 点齿槽转矩扫描标定 (7) 一键持久化至该轴独立
 * AT32F435 Flash A/B 槽位，同步刷新 WG-CDNP v2 寄存器并可输出 ASCII 报告
 */

#ifndef WG_FOC_WG_DUAL_R5_APP_H
#define WG_FOC_WG_DUAL_R5_APP_H

#include "app/dual_motor.h"
#include "app/motor_app.h"
#include "bsp_wg_dual_r5_can.h"
#include "bsp_wg_dual_r5_cfg.h"
#include "bsp_wg_dual_r5_comm.h"
#include "bsp_wg_dual_r5_flash.h"
#include "observer/hall.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* R5 扩展 WG-CDNP 端口 0x11 一键全套参数辨识 RPC 任务编号（与 Schema 标准宏严格一致） */
#define WG_R5_RPC_TASK_FULL_ID WG_RPC_TASK_FULL_MOTOR_ID

/* 整板双轴初始化配置 */
typedef struct {
	bsp_wg_r5_port_t port; /* 功率端口回调（inhibit==NULL 时自动使用原生默认端口） */
	uint16_t pwm_arr;    /* PWM 自动重载计数（0=按 BSP_WG_R5_PWM_ARR 自动计算） */
	float pwm_hz;	     /* 快环开关频率 (Hz，默认 20000) */
	float medium_hz;     /* 中环调度频率 (Hz，默认 1000) */
	float measured_vref; /* 实测 ADC Vref+ (V，默认 3.3) */
	float peak_guard_a;  /* 峰值相电流软守护阈值 (A，默认 2.5 调试档) */
	bool require_motor_ntc; /* false=允许无绕组 NTC 的裸电机辨识（板载 NTC 仍强制保护） */
	bool rezero_on_disable; /* true=每次关管后强制重测 1024 帧零偏 */
	bool link_fatal_fault;	/* true=任一轴致命故障联动急停另一轴 */
	bool enable_flash;	/* true=启用双轴独立 AT32F435 A/B 乒乓 Flash 掉电存储 */
	bool auto_grant_from_bus; /* true=总线 KPCD/SYNC 请求使能时自动校验就绪并执行单次 PC9 ARM
				     授权 */
	bool enable_can_mit; /* true=启用 CAN2 (PB12/PB13) 双轴 MIT 关节协议路由 */
	uint8_t init_pole_pairs[2]; /* 初始极对数（未知时可填 7 并开启 auto_adopt_pole_pairs） */
	bsp_wg_r5_sensor_cfg_t sensor[2]; /* 轴 A/B 有感反馈配置 */
	bsp_wg_r5_comm_cfg_t comm; /* 物理总线（USB-C/CDCTL01A/USART3）与双轴 MAC 配置 */
	bsp_wg_r5_can_cfg_t can;   /* CAN2 双轴 MIT 配置（enable_can_mit==true 时启用） */
} wg_dual_r5_app_cfg_t;

/* 一键有感参数辨识流程配置 */
typedef struct {
	float rs_test_current_a; /* Rs 直流测试电流 (A，默认 1.2 A，自动受 peak_guard 限幅) */
	float rs_max_voltage_v;	 /* Rs 测试电压上限 (V，默认 6.0 V) */
	float ls_test_voltage_v; /* Ls 高频激励幅值 (V，默认 2.0 V) */
	uint32_t ls_pulses;	 /* Ls 翻转次数（默认 400） */
	float align_voltage_v; /* 编码器/霍尔对齐电压 (V，<=0 表示按 Rs*I_test 自动安全推导) */
	float curr_bw_hz; /* Rs/Ls 辨识完成后电流环自整定带宽 (Hz，默认 400 Hz) */
	float flux_target_speed; /* 磁链辨识恒速目标 (rad/s，默认 30.0 rad/s) */
	float inertia_iq_amp_a;	 /* 惯量辨识正弦力矩电流幅值 (A，默认 0.8 A) */
	float inertia_exc_hz;	 /* 惯量辨识激励频率 (Hz，默认 3.0 Hz) */
	bool auto_adopt_pole_pairs; /* 实测极对数与配置不符时自动采纳并复校零偏（默认 true） */
	bool run_flux_id;    /* 是否执行磁链 psi_f & Kt 辨识（默认 true） */
	bool run_inertia_id; /* 是否执行转动惯量 J & 阻尼 B 辨识（默认 true） */
	bool run_anticog_id; /* 是否执行 256 点齿槽转矩扫描（默认 false，按需开启） */
	bool save_to_flash; /* 全部完成后是否自动写入 AT32F435 A/B Flash（默认 true） */
	bool print_report; /* 完成后是否通过 USB-C 串口输出可读参数报告（默认 true） */
} wg_dual_r5_id_cfg_t;

/* 参数辨识流水线阶段枚举 */
typedef enum {
	WG_R5_ID_IDLE = 0,
	WG_R5_ID_WAIT_ZERO,	/* 1024 帧静态零偏与噪声筛查 */
	WG_R5_ID_MOTOR_RL,	/* 定子相电阻 Rs 与相电感 Ls 辨识 */
	WG_R5_ID_ENCODER_ALIGN, /* 磁编 / ABZ 方向、极对数校验与电角度零偏对齐 */
	WG_R5_ID_HALL_LEARN, /* 120° 开关霍尔 6 扇区电角度中心表正反转自动学习 */
	WG_R5_ID_FLUX_KT,    /* 速度闭环恒速辨识永磁磁链 psi_f 与 Kt */
	WG_R5_ID_FLUX_BRAKE, /* 磁链辨识结束后安全减速归零再关管 */
	WG_R5_ID_INERTIA_JB, /* 正弦激励锁相辨识转动惯量 J 与阻尼 B */
	WG_R5_ID_ANTICOG,    /* 可选 256 点齿槽转矩扫描 */
	WG_R5_ID_SAVE_FLASH, /* 持久化写入 AT32F435 内部 Flash */
	WG_R5_ID_DONE,	     /* 全部辨识成功完成 */
	WG_R5_ID_FAILED	     /* 辨识异常中止（见 fail_reason 与 board.error） */
} wg_dual_r5_id_stage_t;

/* 辨识失败细分错误码 */
typedef enum {
	WG_R5_ID_ERR_NONE = 0,
	WG_R5_ID_ERR_BOARD_FAULT,
	WG_R5_ID_ERR_AXIS_BUSY,
	WG_R5_ID_ERR_ZERO_FAILED,
	WG_R5_ID_ERR_GRANT_DENIED,
	WG_R5_ID_ERR_RL_FAILED,
	WG_R5_ID_ERR_ENCODER_FAILED,
	WG_R5_ID_ERR_HALL_FAILED,
	WG_R5_ID_ERR_FLUX_FAILED,
	WG_R5_ID_ERR_INERTIA_FAILED,
	WG_R5_ID_ERR_ANTICOG_FAILED,
	WG_R5_ID_ERR_FLASH_FAILED,
	WG_R5_ID_ERR_TIMEOUT,
	WG_R5_ID_ERR_ABORTED
} wg_dual_r5_id_err_t;

/* 单轴完整参数辨识结果结构体（直接获取电机全部机电与传感参数） */
typedef struct {
	bool valid;
	uint8_t axis;
	bsp_wg_r5_fb_mode_t fb_mode;
	uint8_t pole_pairs;		 /* 最终采纳的电机极对数 */
	uint8_t detected_pole_pairs;	 /* 扫描实测估算的极对数 */
	bool pole_pairs_matched;	 /* 最终极对数与实测是否一致 */
	int8_t sensor_dir;		 /* 传感器方向 (+1 / -1) */
	float elec_offset_rad;		 /* 电角度零点偏移 [0, 2*pi) (rad) */
	float hall_sector_table[8];	 /* 开关霍尔 1..6 扇区学习中心电角度 (rad) */
	float rs_ohm;			 /* 定子相电阻 Rs (Ohm) */
	float ld_h;			 /* d 轴相电感 Ld (H) */
	float lq_h;			 /* q 轴相电感 Lq (H) */
	float flux_linkage_wb;		 /* 永磁体磁链 psi_f (Wb) */
	float kt_nm_per_a;		 /* 转矩常数 Kt = 1.5 * pp * psi_f (N*m/A) */
	float kv_rpm_per_v;		 /* 估算空载转速常数 KV (RPM/V) */
	float inertia_j;		 /* 机械转动惯量 J (kg*m^2) */
	float damping_b;		 /* 粘滞阻尼系数 B (N*m*s/rad) */
	float adc_offset[3];		 /* 三相实测零偏均值 (ADC 码) */
	float adc_zero_sigma[3];	 /* 三相实测零偏噪声标准差 (ADC 码) */
	uint16_t adc_zero_pp[3];	 /* 三相实测零偏峰峰值 (ADC 码) */
	float vbus_v;			 /* 辨识时母线电压 (V) */
	float board_temp_c;		 /* 辨识时功率板温度 (°C) */
	float motor_temp_c;		 /* 辨识时电机绕组温度 (°C) */
	float anticog_max_iq;		 /* 齿槽补偿最大前馈电流 (A，未运行为 0) */
	bool saved_to_flash;		 /* 是否已成功写入 AT32F435 A/B Flash */
	wg_dual_r5_id_err_t fail_reason; /* 失败原因码 */
} wg_dual_r5_id_result_t;

/* 开关霍尔 6 扇区正反转自动学习累加器 */
typedef struct {
	uint8_t phase; /* 0=吸合, 1=正向慢扫, 2=反向慢扫, 3=完成 */
	float timer_s;
	float align_v;
	float sin_sum[8];
	float cos_sum[8];
	uint32_t counts[8];
} wg_dual_r5_hall_learn_t;

/* 一键参数辨识运行时上下文 */
typedef struct {
	wg_dual_r5_id_cfg_t cfg;
	wg_dual_r5_id_stage_t stage;
	wg_dual_r5_id_stage_t next_after_zero; /* 1024 帧零偏复核结束后即将进入的目标阶段 */
	uint8_t axis;
	bool stage_started;
	bool pp_retried;
	uint32_t stage_ticks_ms;
	wg_dual_r5_hall_learn_t hall_learn;
	wg_dual_r5_id_result_t work;
} wg_dual_r5_id_ctx_t;

/* WG Dual FOC R5 顶层双轴应用实例 */
typedef struct {
	wg_dual_r5_app_cfg_t cfg;
	bsp_wg_r5_board_t board;
	bsp_wg_r5_bus_router_t router;
	bsp_wg_r5_can_t can;
	foc_app_t axis_app[BSP_WG_R5_AXIS_COUNT];
	foc_dual_motor_t dual;
	foc_hall_t hall[BSP_WG_R5_AXIS_COUNT];
	wg_dual_r5_id_ctx_t id;
	wg_dual_r5_id_result_t last_id[BSP_WG_R5_AXIS_COUNT];
	uint16_t last_isr_us[BSP_WG_R5_AXIS_COUNT];
	uint8_t last_reboot_req; /* 最近一次 KPCD DO_REBOOT 请求模式（1=BL, 2=APP） */
	volatile bool bus_poll_active; /* 总线协议帧分发期间暂缓 IDLE->RUNNING 中环切换，避免双轴
					  SYNC 拆分为两次 ARM */
} wg_dual_r5_app_t;

/* ==================== 1. 初始化与实时调度入口 ==================== */

/* 填充 R5 双轴默认配置（优先有感 AS5047P SPI 磁编 + USB-C USART6 + 双轴 Flash） */
void wg_dual_r5_app_default_cfg(wg_dual_r5_app_cfg_t *cfg);

/* 初始化整板硬件抽象、双轴控制器、有感反馈、Flash 恢复、双 MAC 协议栈与可选 CAN2 MIT */
foc_err_t wg_dual_r5_app_init(wg_dual_r5_app_t *app, const wg_dual_r5_app_cfg_t *cfg);

/* 在首次采样前一次性应用单板实测 6 通道电流斜率与母线分压比 */
bool wg_dual_r5_app_apply_slopes(wg_dual_r5_app_t *app, const bsp_wg_r5_slopes_t *measured);

/* 20 kHz 单轴快环中断入口（挂接 ADC123 抢占完成回调，自动测量 ISR 耗时并维护 R5 联锁） */
bool wg_dual_r5_app_fast_isr(wg_dual_r5_app_t *app, uint8_t axis, const bsp_wg_r5_frame_t *frame);

/* 1 kHz 双轴中环定时入口（外环控制、霍尔学习采样、磁链/惯量步进与母线总电流汇总） */
void wg_dual_r5_app_medium_isr(wg_dual_r5_app_t *app);

/* 主循环慢环入口（双 MAC 总线路由、KPCD/WG-CDNP 协议、CAN2 MIT、参数辨识状态机与指示灯刷新） */
void wg_dual_r5_app_slow_loop(wg_dual_r5_app_t *app);

/* 独立安全使能辅助：校验就绪、执行单次 PC9 ARM 授权并切入闭环 RUNNING（支持单轴或双轴同步） */
foc_err_t wg_dual_r5_app_arm_and_enable(wg_dual_r5_app_t *app, uint8_t axis_mask);

/* 安全关断指定轴或双轴 */
void wg_dual_r5_app_disable(wg_dual_r5_app_t *app, uint8_t axis_mask);

/* DRV8323H nFAULT 下降沿外部中断应用入口：锁存并同步双轴硬件关断与 FOC 状态机进入 FAULT */
void wg_dual_r5_app_on_nfault_irq(wg_dual_r5_app_t *app, uint8_t axis);

/* 安全清除可恢复板级与双轴电机故障（须物理停机且 nFAULT 恢复高电平，清除后须重新零偏） */
foc_err_t wg_dual_r5_app_clear_fault(wg_dual_r5_app_t *app);

/* 触发 R5 标准 1024 帧静态零偏校准 */
foc_err_t wg_dual_r5_app_start_zero_calib(wg_dual_r5_app_t *app, uint8_t axis);

/* ==================== 2. 一键有感电机参数辨识 API ==================== */

/* 填充一键参数辨识安全默认配置（低能量测试电流 + 自动极对数核对 + 磁链/惯量 + Flash 保存） */
void wg_dual_r5_id_default_cfg(wg_dual_r5_id_cfg_t *cfg);

/* 启动指定轴 (0=轴 A, 1=轴 B) 的全自动有感参数辨识流程 */
foc_err_t wg_dual_r5_id_start(wg_dual_r5_app_t *app, uint8_t axis, const wg_dual_r5_id_cfg_t *cfg);

/* 立即中止正在进行的参数辨识并安全关断功率级 */
void wg_dual_r5_id_abort(wg_dual_r5_app_t *app);

/* 查询参数辨识当前阶段与进度百分比 [0..100] */
wg_dual_r5_id_stage_t wg_dual_r5_id_get_stage(const wg_dual_r5_app_t *app, uint8_t *progress_pct);

/* 读取指定轴最近一次完成的参数辨识结果结构体 */
bool wg_dual_r5_id_get_result(const wg_dual_r5_app_t *app, uint8_t axis,
			      wg_dual_r5_id_result_t *out);

/* 将辨识结果格式化为清晰易读的零 printf ASCII 参数摘要（可直接经 USB-C 串口输出） */
size_t wg_dual_r5_format_id_report(const wg_dual_r5_id_result_t *res, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_WG_DUAL_R5_APP_H */
