/* Read-only, dual-context adapter for WG_FOC hal/hal_adc.h. No output HAL. */
#ifndef WG_BENCH_HAL_H
#define WG_BENCH_HAL_H
#include "snapshot.h"
#include "hal/hal_adc.h"
typedef bool (*wg_motor_curve)(uint16_t code,int32_t *milli_celsius);
typedef struct {
    unsigned axis;       /* 0=A, 1=B */
    unsigned vdda_mv;    /* measured */
    float amp_per_lsb[3];/* signed, measured per phase. Set before init */
    wg_motor_curve motor_curve;
    float offset[3];
    bool zero_ok, fresh;
    uint8_t mask;
    wg_sample image;
} wg_axis_data;
/* Caller owns storage, zero-initialize it, then set calibration fields. */
foc_hal_adc_t wg_adc_hal(wg_axis_data *axis);
/* Pass a coherent sample copy (not a pointer to DMA/ISR storage). valid bit
 * 0/1/2 = U/V/W shunt conducting and settled over the full sampling aperture.
 * Derive it from the actual gate pattern. No assumed sector table. */
bool wg_feed(wg_axis_data *axis, const wg_sample *image, uint8_t valid);
bool wg_ntc_10k_b3950(uint16_t raw,int32_t *mc);
#endif
