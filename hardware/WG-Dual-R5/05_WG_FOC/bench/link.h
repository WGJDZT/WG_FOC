/* Fixture-only continuity check. No drive commands, no outbound frames.
 * Standard 0x5A5, DLC 8: 52 35 op (op^FF) epoch_lo epoch_hi seq_lo seq_hi.
 * A new epoch is required after a fault/timeout, including for retransmitted
 * START records. Epoch is test state, not authentication or power-cycle proof. */
#ifndef WG_TEST_LINK_H
#define WG_TEST_LINK_H
#include <stdint.h>
#include <stdbool.h>
#define WG_LINK_ID      0x5A5u
#define WG_GAP_MS       30u
#define WG_HELLO        1u
#define WG_BEAT         2u
#define WG_STOP         3u
enum {LINK_OFF, LINK_WAIT, LINK_LIVE};
typedef struct { uint32_t last; uint16_t epoch, seq; uint8_t state; } wg_link;
static inline void wg_disconnect(wg_link *l) { l->state = LINK_OFF; }
static inline void wg_expire(wg_link *l, uint32_t ms)
{
    if (l->state && (uint32_t)(ms - l->last) >= WG_GAP_MS) wg_disconnect(l);
}
static inline bool wg_accept(wg_link *l, uint32_t ms, uint32_t id, bool extended,
                             bool rtr, uint8_t n, const uint8_t *b)
{
    wg_expire(l, ms);
    if (id != WG_LINK_ID || extended) return false;
    /* Check DLC before touching the payload. Fail closed on malformed test data. */
    if (rtr || n != 8u || !b || b[0] != 'R' || b[1] != '5' || (b[2] ^ b[3]) != 255u) {
        wg_disconnect(l);
        return false;
    }
    uint16_t e = b[4] | (b[5]<<8), q = b[6] | (b[7]<<8);
    if (b[2] == WG_STOP) { wg_disconnect(l); return true; }
    if (b[2] == WG_HELLO && !q && e && e > l->epoch) {
        l->last = ms;
        l->seq = 0;
        l->epoch = e;
        l->state = LINK_WAIT;
        return true;
    }
    if (b[2] == WG_BEAT && e == l->epoch && l->state != LINK_OFF &&
        q && q == (uint16_t)(l->seq + 1u)) {
        l->seq = q;
        l->last = ms;
        l->state = LINK_LIVE;
        return true;
    }
    wg_disconnect(l);
    return false;
}
#endif
