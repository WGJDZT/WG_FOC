/*
 * obs_smo.h - 无感滑模观测器（SMO + PLL，预留模块，置 FOC_ENABLE_SMO=1 启用）
 */

#ifndef WG_FOC_OBS_SMO_H
#define WG_FOC_OBS_SMO_H

#include "core/math_util.h"
#include "observer/sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t rs;		   /* 相电阻 (Ohm) */
	foc_real_t ls;		   /* 相电感 (H) */
	foc_real_t k_slide;	   /* 滑模开关增益 (V) */
	foc_real_t sat_width;	   /* 饱和边界层宽度 (A) */
	foc_real_t bemf_lpf_hz;	   /* 反电动势低通滤波截止频率 (Hz) */
	foc_real_t pll_bw_hz;	   /* 角度锁相环带宽 (Hz) */
	foc_real_t min_lock_speed; /* 判定观测器锁定的最低电角速度 (rad/s) */
} foc_obs_smo_cfg_t;

typedef struct {
	foc_obs_smo_cfg_t cfg;
	foc_ab_t i_est;
	foc_ab_t e_est;
	foc_lpf_t e_alpha_lpf;
	foc_lpf_t e_beta_lpf;
	foc_pll_t pll;
	bool valid;
} foc_obs_smo_t;

void foc_obs_smo_default_cfg(foc_obs_smo_cfg_t *cfg);
foc_err_t foc_obs_smo_init(foc_obs_smo_t *smo, const foc_obs_smo_cfg_t *cfg);
foc_sensor_if_t foc_obs_smo_as_sensor(foc_obs_smo_t *smo);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_OBS_SMO_H */
