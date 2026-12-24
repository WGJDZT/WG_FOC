/*
 * obs_hfi.h - 高频注入（HFI）零/低速无感观测器预留接口（置 FOC_ENABLE_HFI=1 启用）
 */

#ifndef WG_FOC_OBS_HFI_H
#define WG_FOC_OBS_HFI_H

#include "core/math_util.h"
#include "observer/sensor_if.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	foc_real_t v_inj;     /* d 轴高频方波注入电压幅值 (V) */
	foc_real_t pll_bw_hz; /* 角度跟踪 PLL 带宽 (Hz) */
} foc_obs_hfi_cfg_t;

typedef struct {
	foc_obs_hfi_cfg_t cfg;
	int8_t polarity;
	foc_ab_t prev_i_ab;
	foc_pll_t pll;
	bool valid;
} foc_obs_hfi_t;

void foc_obs_hfi_default_cfg(foc_obs_hfi_cfg_t *cfg);
foc_err_t foc_obs_hfi_init(foc_obs_hfi_t *hfi, const foc_obs_hfi_cfg_t *cfg);
foc_real_t foc_obs_hfi_get_inj_vd(const foc_obs_hfi_t *hfi);
foc_sensor_if_t foc_obs_hfi_as_sensor(foc_obs_hfi_t *hfi);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_OBS_HFI_H */
