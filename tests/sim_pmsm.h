/*
 * sim_pmsm.h - 连续时间永磁同步电机（PMSM）物理仿真模型（4 阶龙格-库塔积分）
 */

#ifndef WG_FOC_SIM_PMSM_H
#define WG_FOC_SIM_PMSM_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	uint8_t pole_pairs;   /* 极对数 */
	double rs;	      /* 相电阻 (Ohm) */
	double ld;	      /* d 轴电感 (H) */
	double lq;	      /* q 轴电感 (H) */
	double flux_linkage;  /* 永磁体磁链 (Wb) */
	double inertia_j;     /* 转动惯量 (kg*m^2) */
	double friction_b;    /* 粘滞阻尼系数 (N*m*s/rad) */
	double v_bus;	      /* 直流母线电压 (V) */
	uint32_t encoder_cpr; /* 仿真编码器单圈分辨率 */
} sim_pmsm_cfg_t;

typedef struct {
	sim_pmsm_cfg_t cfg;
	/* 连续物理状态量 */
	double id;
	double iq;
	double mech_speed;  /* 机械角速度 (rad/s) */
	double mech_angle;  /* 累计机械角 (rad) */
	double load_torque; /* 外部负载转矩 (N*m) */
	bool pwm_enabled;
	foc_pwm_duty_t duty;
} sim_pmsm_t;

void sim_pmsm_default_cfg(sim_pmsm_cfg_t *cfg);
void sim_pmsm_init(sim_pmsm_t *sim, const sim_pmsm_cfg_t *cfg);
void sim_pmsm_step(sim_pmsm_t *sim, double dt);
void sim_pmsm_get_phase_currents(const sim_pmsm_t *sim, foc_abc_t *i_abc);
uint32_t sim_pmsm_get_encoder_count(const sim_pmsm_t *sim);
/* 输出模拟线性霍尔 ADC 原始值（use_2ch_90deg=false 为三路 120 度，true 为两路 90 度） */
void sim_pmsm_get_linear_hall(const sim_pmsm_t *sim, bool use_2ch_90deg, uint16_t *ha, uint16_t *hb,
			      uint16_t *hc);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_SIM_PMSM_H */
