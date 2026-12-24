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
	foc_real_t err_norm;  /* 解调电流误差归一化基准 (A，默认 0.5 A) */
} foc_obs_hfi_cfg_t;

typedef struct {
	foc_obs_hfi_cfg_t cfg;
	int8_t polarity;
	foc_ab_t prev_i_ab;
	foc_pll_t pll;
	bool valid;

	/* N/S 磁极 180 度歧义判别（NSID 脉冲磁饱和法）状态 */
	uint8_t nsid_stage; /* 0=空闲, 1=正脉冲, 2=泄放, 3=负脉冲, 4=完成 */
	uint16_t nsid_ticks;
	uint16_t nsid_pulse_ticks;
	foc_real_t nsid_pulse_v;
	foc_real_t nsid_peak_pos;
	foc_real_t nsid_peak_neg;
	bool nsid_flipped; /* 判别结果：true 表示已自动修正 +pi */
} foc_obs_hfi_t;

void foc_obs_hfi_default_cfg(foc_obs_hfi_cfg_t *cfg);
foc_err_t foc_obs_hfi_init(foc_obs_hfi_t *hfi, const foc_obs_hfi_cfg_t *cfg);
foc_real_t foc_obs_hfi_get_inj_vd(const foc_obs_hfi_t *hfi);

/* 启动/推进 d 轴正负饱和脉冲 N/S 极性判别，结束返回 true 并自动修正 180° 歧义 */
void foc_obs_hfi_nsid_start(foc_obs_hfi_t *hfi, foc_real_t pulse_v, uint16_t pulse_ticks);
bool foc_obs_hfi_nsid_step(foc_obs_hfi_t *hfi, foc_real_t id_meas, foc_real_t *vd_out);

foc_sensor_if_t foc_obs_hfi_as_sensor(foc_obs_hfi_t *hfi);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_OBS_HFI_H */
