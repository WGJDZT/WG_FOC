/*
 * sim_pmsm.c - 4 阶龙格-库塔（RK4）永磁同步电机物理模型实现
 */

#include "tests/sim_pmsm.h"
#include <math.h>
#include <string.h>

#define SIM_TWO_PI (6.28318530717958647692)
#define SIM_SQRT3_BY_2 (0.86602540378443864676)

typedef struct {
	double id;
	double iq;
	double wm;
	double th_m;
} pmsm_state_t;

/**
 * pmsm_deriv() - 计算永磁同步电机 dq 轴电气与机械状态微分方程右端项
 * @sim: PMSM 仿真模型只读实例指针
 * @s: 当前状态向量指针（id/iq 单位 A，wm 单位 rad/s，th_m 单位 rad）
 * @v_alpha: 静止坐标系 alpha 轴定子输入电压（单位：V）
 * @v_beta: 静止坐标系 beta 轴定子输入电压（单位：V）
 * @ds: 输出状态时间导数向量指针（did/dt、diq/dt、dwm/dt、dth_m/dt）
 */
static void pmsm_deriv(const sim_pmsm_t *sim, const pmsm_state_t *s, double v_alpha, double v_beta,
		       pmsm_state_t *ds)
{
	double pp = (double)sim->cfg.pole_pairs;
	double th_e = s->th_m * pp;
	double we = s->wm * pp;
	double sin_e = sin(th_e);
	double cos_e = cos(th_e);
	double ud = v_alpha * cos_e + v_beta * sin_e;
	double uq = -v_alpha * sin_e + v_beta * cos_e;
	double te;

	ds->id = (ud - sim->cfg.rs * s->id + we * sim->cfg.lq * s->iq) / sim->cfg.ld;
	ds->iq = (uq - sim->cfg.rs * s->iq - we * (sim->cfg.ld * s->id + sim->cfg.flux_linkage)) /
		 sim->cfg.lq;

	te = 1.5 * pp *
	     (sim->cfg.flux_linkage * s->iq + (sim->cfg.ld - sim->cfg.lq) * s->id * s->iq);
	ds->wm = (te - sim->cfg.friction_b * s->wm - sim->load_torque) / sim->cfg.inertia_j;
	ds->th_m = s->wm;
}

/**
 * sim_pmsm_default_cfg() - 填充永磁同步电机仿真模型的默认物理参数
 * @cfg: 待填充的 PMSM 配置结构体指针（为空时直接返回）
 */
void sim_pmsm_default_cfg(sim_pmsm_cfg_t *cfg)
{
	if (cfg == NULL)
		return;
	cfg->pole_pairs = 7U;
	cfg->rs = 0.25;
	cfg->ld = 0.0003;
	cfg->lq = 0.0003;
	cfg->flux_linkage = 0.012;
	cfg->inertia_j = 0.00015;
	cfg->friction_b = 0.0005;
	cfg->v_bus = 24.0;
	cfg->encoder_cpr = 16384U;
}

/**
 * sim_pmsm_init() - 初始化 PMSM 仿真模型状态与电机物理参数
 * @sim: PMSM 仿真模型实例指针（为空时直接返回）
 * @cfg: 自定义电机物理参数配置指针（为 NULL 时采用默认配置）
 */
void sim_pmsm_init(sim_pmsm_t *sim, const sim_pmsm_cfg_t *cfg)
{
	if (sim == NULL)
		return;
	memset(sim, 0, sizeof(*sim));
	if (cfg != NULL)
		sim->cfg = *cfg;
	else
		sim_pmsm_default_cfg(&sim->cfg);
	sim->duty.ta = FOC_HALF;
	sim->duty.tb = FOC_HALF;
	sim->duty.tc = FOC_HALF;
}

/**
 * sim_pmsm_step() - 以 4 阶龙格-库塔（RK4）法推进 PMSM 仿真模型一个时间步长
 * @sim: PMSM 仿真模型实例指针（为空时直接返回）
 * @dt: 数值积分时间步长（单位：s，需大于 0）
 */
void sim_pmsm_step(sim_pmsm_t *sim, double dt)
{
	double v_alpha = 0.0;
	double v_beta = 0.0;
	pmsm_state_t s0, k1, k2, k3, k4, tmp;

	if (sim == NULL || dt <= 0.0)
		return;

	if (!sim->pwm_enabled) {
		/* MOSFET 全关断高阻态（Hi-Z）：相电流归零，转子在阻尼与负载下自由滑行 */
		double accel = (-sim->cfg.friction_b * sim->mech_speed - sim->load_torque) /
			       sim->cfg.inertia_j;

		sim->id = 0.0;
		sim->iq = 0.0;
		sim->mech_speed += accel * dt;
		sim->mech_angle += sim->mech_speed * dt;
		return;
	}

	{
		double da = (double)FOC_TO_FLOAT(sim->duty.ta);
		double db = (double)FOC_TO_FLOAT(sim->duty.tb);
		double dc = (double)FOC_TO_FLOAT(sim->duty.tc);
		double v_avg = (da + db + dc) * sim->cfg.v_bus / 3.0;
		double va = da * sim->cfg.v_bus - v_avg;
		double vb = db * sim->cfg.v_bus - v_avg;
		double vc = dc * sim->cfg.v_bus - v_avg;

		v_alpha = (2.0 / 3.0) * (va - 0.5 * (vb + vc));
		v_beta = (vb - vc) / sqrt(3.0);
	}

	/* 4 阶龙格-库塔数值积分 */
	s0.id = sim->id;
	s0.iq = sim->iq;
	s0.wm = sim->mech_speed;
	s0.th_m = sim->mech_angle;

	pmsm_deriv(sim, &s0, v_alpha, v_beta, &k1);

	tmp.id = s0.id + 0.5 * dt * k1.id;
	tmp.iq = s0.iq + 0.5 * dt * k1.iq;
	tmp.wm = s0.wm + 0.5 * dt * k1.wm;
	tmp.th_m = s0.th_m + 0.5 * dt * k1.th_m;
	pmsm_deriv(sim, &tmp, v_alpha, v_beta, &k2);

	tmp.id = s0.id + 0.5 * dt * k2.id;
	tmp.iq = s0.iq + 0.5 * dt * k2.iq;
	tmp.wm = s0.wm + 0.5 * dt * k2.wm;
	tmp.th_m = s0.th_m + 0.5 * dt * k2.th_m;
	pmsm_deriv(sim, &tmp, v_alpha, v_beta, &k3);

	tmp.id = s0.id + dt * k3.id;
	tmp.iq = s0.iq + dt * k3.iq;
	tmp.wm = s0.wm + dt * k3.wm;
	tmp.th_m = s0.th_m + dt * k3.th_m;
	pmsm_deriv(sim, &tmp, v_alpha, v_beta, &k4);

	sim->id += (dt / 6.0) * (k1.id + 2.0 * k2.id + 2.0 * k3.id + k4.id);
	sim->iq += (dt / 6.0) * (k1.iq + 2.0 * k2.iq + 2.0 * k3.iq + k4.iq);
	sim->mech_speed += (dt / 6.0) * (k1.wm + 2.0 * k2.wm + 2.0 * k3.wm + k4.wm);
	sim->mech_angle += (dt / 6.0) * (k1.th_m + 2.0 * k2.th_m + 2.0 * k3.th_m + k4.th_m);
}

/**
 * sim_pmsm_get_phase_currents() - 将仿真模型当前 dq 电流反变换为三相定子相电流
 * @sim: PMSM 仿真模型只读实例指针（为空时直接返回）
 * @i_abc: 输出三相定子电流结构体指针（单位：A，为空时直接返回）
 */
void sim_pmsm_get_phase_currents(const sim_pmsm_t *sim, foc_abc_t *i_abc)
{
	double th_e, sin_e, cos_e, i_alpha, i_beta;
	double ia, ib, ic;

	if (sim == NULL || i_abc == NULL)
		return;
	th_e = sim->mech_angle * (double)sim->cfg.pole_pairs;
	sin_e = sin(th_e);
	cos_e = cos(th_e);

	i_alpha = sim->id * cos_e - sim->iq * sin_e;
	i_beta = sim->id * sin_e + sim->iq * cos_e;

	ia = i_alpha;
	ib = -0.5 * i_alpha + SIM_SQRT3_BY_2 * i_beta;
	ic = -0.5 * i_alpha - SIM_SQRT3_BY_2 * i_beta;

	i_abc->a = FOC_FROM_FLOAT((float)ia);
	i_abc->b = FOC_FROM_FLOAT((float)ib);
	i_abc->c = FOC_FROM_FLOAT((float)ic);
}

/**
 * sim_pmsm_get_encoder_count() - 将当前机械转角量化为单圈编码器原始计数值
 * @sim: PMSM 仿真模型只读实例指针
 *
 * Return: 单圈编码器计数值（范围 0 ~ encoder_cpr-1，参数非法时返回 0）
 */
uint32_t sim_pmsm_get_encoder_count(const sim_pmsm_t *sim)
{
	double wrapped;
	uint32_t cnt;

	if (sim == NULL || sim->cfg.encoder_cpr == 0U)
		return 0U;
	wrapped = fmod(sim->mech_angle, SIM_TWO_PI);
	if (wrapped < 0.0)
		wrapped += SIM_TWO_PI;
	cnt = (uint32_t)((wrapped / SIM_TWO_PI) * (double)sim->cfg.encoder_cpr);
	return cnt % sim->cfg.encoder_cpr;
}

/**
 * sim_pmsm_get_linear_hall() - 根据当前电角度合成理想 12 位线性霍尔 ADC 采样值
 * @sim: PMSM 仿真模型只读实例指针（为空时直接返回）
 * @use_2ch_90deg: true 表示输出 2 路 90° 正交（cos/sin）信号，false 表示输出 3 路 120° 信号
 * @ha: 输出 A 路线性霍尔 ADC 值指针（中点 2048，幅值 1024，可为 NULL）
 * @hb: 输出 B 路线性霍尔 ADC 值指针（中点 2048，幅值 1024，可为 NULL）
 * @hc: 输出 C 路线性霍尔 ADC 值指针（2 路模式下固定输出 2048，可为 NULL）
 */
void sim_pmsm_get_linear_hall(const sim_pmsm_t *sim, bool use_2ch_90deg, uint16_t *ha, uint16_t *hb,
			      uint16_t *hc)
{
	double th_e;

	if (sim == NULL)
		return;
	th_e = sim->mech_angle * (double)sim->cfg.pole_pairs;
	if (use_2ch_90deg) {
		if (ha != NULL)
			*ha = (uint16_t)(2048.0 + 1024.0 * cos(th_e));
		if (hb != NULL)
			*hb = (uint16_t)(2048.0 + 1024.0 * sin(th_e));
		if (hc != NULL)
			*hc = 2048U;
	} else {
		if (ha != NULL)
			*ha = (uint16_t)(2048.0 + 1024.0 * cos(th_e));
		if (hb != NULL)
			*hb = (uint16_t)(2048.0 + 1024.0 * cos(th_e - SIM_TWO_PI / 3.0));
		if (hc != NULL)
			*hc = (uint16_t)(2048.0 + 1024.0 * cos(th_e + SIM_TWO_PI / 3.0));
	}
}
