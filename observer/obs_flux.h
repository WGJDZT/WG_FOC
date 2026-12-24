/*
 * obs_flux.h - 无感非线性磁链观测器（Ortega/VESC 风格，置 FOC_ENABLE_FLUX_OBS=1 启用）
 */

#ifndef WG_FOC_OBS_FLUX_H
#define WG_FOC_OBS_FLUX_H

#include "core/math_util.h"
#include "observer/sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t rs;
	foc_real_t ls;
	foc_real_t flux_linkage; /* 永磁体磁链幅值 psi_f (Wb) */
	foc_real_t gain_gamma;	 /* 非线性磁链误差反馈增益 */
	foc_real_t pll_bw_hz;
} foc_obs_flux_cfg_t;

typedef struct {
	foc_obs_flux_cfg_t cfg;
	foc_ab_t x_flux; /* 定子磁链状态估计 (alpha, beta) */
	foc_pll_t pll;
	bool valid;
} foc_obs_flux_t;

void foc_obs_flux_default_cfg(foc_obs_flux_cfg_t *cfg);
foc_err_t foc_obs_flux_init(foc_obs_flux_t *obs, const foc_obs_flux_cfg_t *cfg);
foc_sensor_if_t foc_obs_flux_as_sensor(foc_obs_flux_t *obs);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_OBS_FLUX_H */
