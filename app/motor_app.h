/*
 * motor_app.h - 顶层应用编排入口，整合控制器、磁编/线性霍尔、四类自校准、掉电存储与 KPCD 协议
 */

#ifndef WG_FOC_APP_H
#define WG_FOC_APP_H

#include "calibration/calib_anticog.h"
#include "calibration/calib_encoder.h"
#include "calibration/calib_inertia.h"
#include "calibration/calib_motor.h"
#include "calibration/calib_offset.h"
#include "core/controller.h"
#include "observer/encoder.h"
#include "observer/linear_hall.h"
#include "app/param_store.h"
#include "comm/kpcd_protocol.h"
#include "comm/scope.h"

#ifdef __cplusplus
extern "C" {
#endif

/* FOC 电角度传感器类型选择 */
typedef enum {
	FOC_ELEC_SENSOR_ENCODER = 0,	/* 磁编码器 / 正交编码器 */
	FOC_ELEC_SENSOR_LINEAR_HALL = 1 /* 线性霍尔（三路 120 度或两路 90 度） */
} foc_elec_sensor_type_t;

typedef struct {
	foc_motor_t motor;
	foc_elec_sensor_type_t elec_sensor_type;
	foc_encoder_t encoder;
	foc_linear_hall_t linear_hall;
	foc_calib_offset_t cal_offset;
	foc_calib_motor_t cal_motor;
	foc_calib_flux_t cal_flux;
	foc_calib_encoder_t cal_encoder;
	foc_calib_anticog_t cal_anticog;
	foc_calib_inertia_t cal_inertia;
	foc_protocol_t proto;
	foc_scope_t scope;
	foc_comm_if_t diag_comm; /* 独立波形/黑匣子诊断口（默认同 scope_comm） */
	foc_nv_storage_t nv_storage;
	foc_nv_params_t params;
	foc_real_t fast_dt;
	foc_real_t medium_dt;
	uint32_t medium_us;	  /* 中环单次周期 (us)，用于纯整数精确累加毫秒 */
	uint32_t proto_ms_acc_us; /* 协议定时微秒累加器 */
	float inertia_j_est;	  /* 最近一次正弦辨识得到的转动惯量 J (kg*m^2) */
	float damping_b_est;	  /* 最近一次正弦辨识得到的粘滞阻尼 B (N*m*s/rad) */
	volatile bool lqr_design_pending; /* 惯量辨识完成后在慢环离线求解 DARE */
	uint8_t rpc_active_task; /* 最近一次由 WG-CDNP 端口 0x11 启动的异步任务 ID */
} foc_app_t;

typedef struct {
	foc_hal_pwm_t hal_pwm;
	foc_hal_adc_t hal_adc;
	foc_hal_encoder_t hal_encoder;
	foc_hal_time_t hal_time; /* 可选时间与中断临界区接口 */
	foc_comm_if_t comm;	 /* 可选串口/RS-485/CDBUS/USB KPCD 通信接口 */
	foc_comm_if_t scope_comm; /* 可选独立 VOFA+ 波形/日志发送口（留空则复用 comm） */
	foc_nv_storage_t nv_storage;		 /* 可选掉电 Flash 参数存储接口 */
	foc_elec_sensor_type_t elec_sensor_type; /* 电角度来源：磁编或线性霍尔 */
	foc_lhall_mode_t lhall_mode; /* 线性霍尔布局：3 路 120 度 / 2 路 90 度 */
	float fast_loop_hz;	     /* 快环频率 (Hz)，默认 20000 */
	float medium_loop_hz;	     /* 中环频率 (Hz)，默认 1000 */
} foc_app_hw_t;

foc_err_t foc_app_init(foc_app_t *app, const foc_app_hw_t *hw);

/* 从非易失介质加载/保存参数（已自动衔接 KPCD save_conf 寄存器） */
foc_err_t foc_app_save_params(foc_app_t *app);

/* 触发六类自校准/辨识流程（含永磁磁链 psi_f 与转动惯量 J/B 自动整定） */
foc_err_t foc_app_start_offset_calib(foc_app_t *app);
foc_err_t foc_app_start_encoder_calib(foc_app_t *app);
foc_err_t foc_app_start_motor_calib(foc_app_t *app);
foc_err_t foc_app_start_flux_calib(foc_app_t *app, const foc_calib_flux_cfg_t *cfg);
foc_err_t foc_app_start_anticog_calib(foc_app_t *app);
foc_err_t foc_app_start_inertia_calib(foc_app_t *app, const foc_calib_inertia_cfg_t *cfg);

/* 按时间正序导出故障黑匣子冻结波形（CSV 文本行，经 diag_comm 或 KPCD 端口 0x09 发送） */
size_t foc_app_dump_blackbox(foc_app_t *app, bool rearm);

/* 快环中断入口（挂载至 ADC 注入/PWM 中断，如 20 kHz） */
void foc_app_fast_isr(foc_app_t *app);

/* 中环定时入口（挂载至 1 kHz ~ 4 kHz 定时器中断） */
void foc_app_medium_isr(foc_app_t *app);

/* 慢环主循环入口（在 main while(1) 中调用） */
void foc_app_slow_loop(foc_app_t *app);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_APP_H */
