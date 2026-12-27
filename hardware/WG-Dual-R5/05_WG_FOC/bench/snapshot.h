/* ABI for the non-actuating bench image. Codes are raw, 12-bit right aligned. */
#ifndef WG_BENCH_SNAPSHOT_H
#define WG_BENCH_SNAPSHOT_H
#include <stdint.h>
#include <stdbool.h>
#include "wg_r5_pins.h"
#include "wg_r5_ntc.h"
enum {
    WG_ADC=1u, WG_SPI=2u, WG_LINK=4u, WG_UART=8u, WG_CLK=16u,
    WG_CPU=32u, WG_CLEAR=64u
};
typedef struct {
    uint32_t ms, sample, alarms, mask_version, hz;
    uint32_t raw[2][3];             /* [A,B][U,V,W] */
    uint32_t motor[2], bus, board[2]; /* 10,11,12,13,6 */
    uint32_t temp_ok, spi_ok, clr_high;
    uint32_t can_rx, can_last_ms, can_drop, can_ests, can_id;
    uint32_t can_live, can_seq, can_session, hall[2];
    uint32_t isr_last, isr_max;
} wg_sample;
static inline uint32_t wg_millivolts(uint32_t raw, uint32_t vdda_mv)
{
    /* Scale 15.7, 12-bit code, rounded to 1 mV. VDDA supplied by the caller. */
    return (raw * vdda_mv * 157u + 20480u) / 40960u;
}
static inline bool wg_board_ok(uint32_t code)
{
    int32_t out;
    return code <= 4095u && wg_r5_ntc_mc((uint16_t)code, &out);
}
static inline unsigned wg_hall_word(unsigned p1, unsigned p2, unsigned p3)
{
    unsigned v = (p1 & 1u) | ((p2 & 1u) << 1) | ((p3 & 1u) << 2);
    return (v == 7u || v == 0u) ? 0u : v;
}
#endif
