/*
 * foc_comp.h - 电机非线性补偿模块（死区补偿、静/动摩擦补偿、齿槽转矩查表补偿）
 */

#ifndef WG_FOC_COMP_H
#define WG_FOC_COMP_H

#include "foc_svpwm.h"
#include "foc_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 死区补偿配置 */
typedef struct {
	bool enabled;
	bool use_ref_current; /* true: 使用目标电流方向防轻载采样抖动；false: 使用实测相电流 */
	foc_real_t comp_duty;  /* 归一化死区补偿占空比幅值 (t_dead / T_pwm) */
	foc_real_t current_th; /* 相电流过零平滑过渡阈值 (A) */
} foc_comp_deadtime_t;

/* 静摩擦 / 库仑摩擦 + 粘滞摩擦前馈补偿配置 */
typedef struct {
	bool enabled;
	foc_real_t i_static;  /* 静摩擦（启动突破）补偿电流 (A) */
	foc_real_t i_coulomb; /* 库仑动摩擦补偿电流 (A) */
	foc_real_t k_viscous; /* 粘滞摩擦系数 (A / (rad/s)) */
	foc_real_t speed_th;  /* 静/动摩擦平滑过渡转速阈值 (rad/s) */
	foc_real_t iq_cmd_th; /* 静止状态下用于判定意图运动方向的力矩电流阈值 (A) */
} foc_comp_friction_t;

/* 齿槽转矩（Anti-Cogging）单圈查表补偿（对接 KPCD 0x00E0..0x00E6） */
typedef struct {
	bool enabled;
	foc_real_t max_iq;		  /* 表满量程 (127) 对应的最大补偿电流 (A) */
	uint16_t ratio_vq;		  /* KPCD anticog_ratio_vq 标定比例记录 */
	uint16_t table_crc;		  /* 查找表 Modbus CRC16 校验值 */
	int8_t lut[FOC_ANTICOG_LUT_SIZE]; /* 归一化单圈齿槽转矩前馈表 [-127, +127] */
} foc_comp_anticog_t;

/* 聚合补偿上下文 */
typedef struct {
	foc_comp_deadtime_t deadtime;
	foc_comp_friction_t friction;
	foc_comp_anticog_t anticog;
} foc_comp_t;

/* 初始化全部补偿参数（默认均关闭，避免未标定时引入误前馈） */
void foc_comp_init(foc_comp_t *comp);

/* 根据死区时间 (ns) 与 PWM 频率 (Hz) 配置死区补偿并同步到 SVPWM 配置 */
void foc_comp_set_deadtime(foc_comp_t *comp, foc_svpwm_cfg_t *svpwm_cfg, bool enable,
			   float deadtime_ns, float pwm_freq_hz, foc_real_t current_th);

/* 选择死区补偿电流方向源（true = 参考电流，轻载更静音；false = 实测电流） */
void foc_comp_set_deadtime_ref_mode(foc_comp_t *comp, bool use_ref_current);

/* 配置静摩擦 / 库仑摩擦 / 粘滞摩擦前馈参数 */
void foc_comp_set_friction(foc_comp_t *comp, bool enable, foc_real_t i_static, foc_real_t i_coulomb,
			   foc_real_t k_viscous, foc_real_t speed_th);

/* 计算摩擦前馈补偿电流 Iq (A)（兼容浮点与定点，快环零浮点） */
foc_real_t foc_comp_calc_friction_iq(const foc_comp_friction_t *fric, foc_real_t mech_speed,
				     foc_real_t iq_cmd_hint);

/* 载入齿槽转矩查找表并计算 Modbus CRC16 */
void foc_comp_anticog_set_table(foc_comp_anticog_t *ac, const int8_t *table, size_t len,
				foc_real_t max_iq);

/* 根据当前单圈机械角 [0, 2*pi) 线性插值计算齿槽补偿电流 Iq (A) */
foc_real_t foc_comp_calc_anticog_iq(const foc_comp_anticog_t *ac, foc_real_t mech_angle);

/* 计算聚合前馈补偿电流（摩擦 + 齿槽），用于叠加到目标 Iq */
foc_real_t foc_comp_calc_total_iq_ff(const foc_comp_t *comp, foc_real_t mech_angle,
				     foc_real_t mech_speed, foc_real_t iq_cmd_hint);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_COMP_H */
