/* WG Dual R5 board adaptation for WG_FOC. C99, single precision.
 * This module contains no direct GPIO writes. See README before binding a port.
 */
#ifndef WG_R5_H_
#define WG_R5_H_
#include "app/dual_motor.h"
#include "wg_r5_pins.h"
#if !FOC_USE_FLOAT
#error "WG Dual R5 requires the floating-point WG_FOC build"
#endif
#ifdef __FAST_MATH__
#error "Do not compile input validation with finite-math-only assumptions"
#endif
#ifdef __cplusplus
extern "C" {
#endif
enum { WG_R5_A = 0, WG_R5_B = 1, WG_R5_U_OK = 1, WG_R5_V_OK = 2, WG_R5_W_OK = 4 };
typedef enum {
    WG_R5_OK, WG_R5_BAD_BIND, WG_R5_BAD_ADC, WG_R5_LOST_SAMPLE,
    WG_R5_BAD_BUS, WG_R5_BAD_NTC, WG_R5_BAD_OFFSET, WG_R5_NOT_READY,
    WG_R5_BAD_PWM, WG_R5_OVERCURRENT, WG_R5_TRIPPED, WG_R5_BRAKE_UNSUPPORTED
} wg_r5_error_t;

typedef struct {
    /* All callbacks are synchronous, nonblocking, and safe from the fast ISR.
     * inhibit(0/1) must clear EN before ARM, even when PWM is stopped.
     * Immediately force that axis' three INHx pins low too (TI DRV8323
     * section 8.4.1.1). Emergency stop clears both EN together before the callbacks.
     * stage() writes preload only, in hardware CCR1,CCR2,CCR3 order.
     * ready() checks physical EN, nFAULT, interlocks and fresh supervisory data.
     * arm() accepts a MASK of permitted axes, not an index. The callback must
     * check the entire EN state, both interlocks and actual zero-vector preload
     * at the edge. Only one pulse is permitted on the shared ARM line.
     */
    void (*inhibit)(void *ctx, unsigned axis);
    bool (*stage)(void *ctx, unsigned axis, uint16_t c1, uint16_t c2, uint16_t c3);
    bool (*ready)(void *ctx, unsigned axis);
    bool (*arm)(void *ctx, unsigned axis_mask);
    void *ctx;
} wg_r5_port_t;
typedef struct {
    uint32_t index;       /* Increment once per new conversion, separately per axis. */
    uint16_t u, v, w;     /* U,V,W simultaneous. A at rank 1, B at rank 2. */
    uint8_t valid;        /* Only count channels whose low-side window is settled. */
} wg_r5_frame_t;
/* Per-axis calibration record. Use only with ARM held low and no phase current.
 * At most 65535 samples, so sum, sumsq and the integer variance fit below. */
enum { WG_R5_MIN_ZERO_FRAMES=1024, WG_R5_ZERO_SIGMA_MAX=4, WG_R5_ZERO_PP_MAX=32 };
typedef struct {
    uint64_t sumsq[3];
    uint32_t sum[3];
    uint16_t lo[3], hi[3], count;
} wg_r5_zero_t;
/* Optional measured DC slopes, one physical board only. Axis order A,B,
 * phase order U,V,W. Never write simulation outputs as calibration data. */
typedef struct {
    float mv_per_amp[2][3];
    float bus_ratio;  /* V(J6) / V(PC2) */
} wg_r5_slopes_t;
struct wg_r5_board;
typedef struct {
    struct wg_r5_board *board;
    unsigned id;
    wg_r5_frame_t last;
    wg_r5_zero_t zero;
    float offset[3], temperature, winding, amp_per_count[3];
    bool calibrated, fresh, seen, granted, running, ntc_ok;
} wg_r5_axis_t;
typedef struct wg_r5_board {
    wg_r5_axis_t axis[2];
    wg_r5_port_t io;
    uint16_t arr;
    float pwm_hz, vref, bus, peak_guard, bus_ratio;
    wg_r5_error_t error;    /* Latched. Reinitialize while physically inhibited. */
    bool bus_ok, slopes_set;
    uint8_t requested, pending;
    uint16_t grant_ticks, supervision_ticks;
} wg_r5_board_t;

/* Initialize with both axes inhibited. No re-initialization in an interrupt. */
bool wg_r5_init(wg_r5_board_t *b, const wg_r5_port_t *port, uint16_t arr,
                float pwm_hz, float measured_vref);
/* At most once immediately after successful init and before sampling.
 * Rejection is a latched fault. Default slopes are 50 mV/A and 15.7 V/V. */
bool wg_r5_set_slopes(wg_r5_board_t *b, const wg_r5_slopes_t *measured);
bool wg_r5_bind(wg_r5_board_t *b, unsigned axis, foc_controller_cfg_t *cfg);
void wg_r5_trip(wg_r5_board_t *b, wg_r5_error_t reason);
bool wg_r5_housekeeping(wg_r5_board_t *b, uint16_t bus, uint16_t ntc_a, uint16_t ntc_b,
                       uint16_t motor_a, uint16_t motor_b);
bool wg_r5_push(wg_r5_board_t *b, unsigned axis, const wg_r5_frame_t *frame);
/* Statistics in ADC codes. pp and sigma are population values. */
bool wg_r5_zero_stats(const wg_r5_axis_t *a, unsigned phase, float *mean, float *sigma, uint16_t *pp);
/* Bit 0 = A, bit 1 = B. A new grant requires both axes stopped. */
bool wg_r5_grant_once(wg_r5_board_t *b, unsigned axis_mask);
bool wg_r5_fast(wg_r5_board_t *b, foc_dual_motor_t *dual, unsigned axis, const wg_r5_frame_t *frame);
bool wg_r5_pwm_counts(const foc_pwm_duty_t *d, uint16_t arr, uint16_t cc[3]);
bool wg_r5_ntc_c(uint16_t count, float *deg_c);
#ifdef __cplusplus
}
#endif
#endif

