/*
 * notch.h - 机械谐振抑制二阶陷波滤波器（Biquad Notch Filter，DF-II 转置结构）
 *
 * 适用场景：
 *  - 柔性联轴器、谐波减速器或长臂机械负载在 80~400 Hz 激发的结构谐振啸叫；
 *  - 系数计算在初始化/调参阶段以双精度完成，运行期步进全路径纯 foc_real_t，定点模式下零浮点指令。
 */

#ifndef WG_FOC_NOTCH_H
#define WG_FOC_NOTCH_H

#include "core/types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	bool enabled;
	foc_real_t b0;
	foc_real_t b1;
	foc_real_t b2;
	foc_real_t a1;
	foc_real_t a2;
	foc_real_t z1; /* 转置直接 II 型延迟状态 1 */
	foc_real_t z2; /* 转置直接 II 型延迟状态 2 */
} foc_notch_t;

/* 初始化为关闭直通状态 */
void foc_notch_init(foc_notch_t *n);

/*
 * 按中心频率与品质因数 Q 配置二阶陷波系数（离线/初始化阶段调用）：
 *  @center_hz: 陷波中心频率 f0 (Hz)，须满足 0 < f0 < 0.45 * sample_hz
 *  @q_factor:  品质因数 Q = f0 / BW（典型值 2.0 ~ 10.0，越大陷波越窄）
 *  @sample_hz: 滤波器所在环路采样率 fs (Hz，如中环 1000 Hz)
 */
foc_err_t foc_notch_config(foc_notch_t *n, bool enable, float center_hz, float q_factor,
			   float sample_hz);

/* 复位内部状态至稳态输入 init_val（避免使能或切模式瞬态冲击） */
void foc_notch_reset(foc_notch_t *n, foc_real_t init_val);

/* 在线单步滤波（快/中环零浮点指令），未使能时零开销直通 */
foc_real_t foc_notch_step(foc_notch_t *n, foc_real_t x);

#ifdef __cplusplus
}
#endif

#endif /* WG_FOC_NOTCH_H */
