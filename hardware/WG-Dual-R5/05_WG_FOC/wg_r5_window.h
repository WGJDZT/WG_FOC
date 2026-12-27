/* Offline sizing & fail-closed timing arithmetic for WG Dual R5, AT32F435RGT7.
 * No GPIO, enable, timer or ADC writes. No automatic adjustment while running.
 * This is only a necessary scheduling test. It cannot qualify a physical sample.
 * See Sampling.md for scope, measurements and assumptions.
 */
#ifndef WG_R5_WINDOW_H_
#define WG_R5_WINDOW_H_
#include <stdbool.h>
#include <stdint.h>

enum {
    WG_WIN_ARR=7200, WG_WIN_CCR_MIN=720, WG_WIN_CCR_MAX=6480,
    WG_WIN_RANK=240, WG_WIN_DELAY_MAX=14,
    WG_WIN_FINISH_MAX=WG_WIN_DELAY_MAX+2*WG_WIN_RANK
};

/* Units: 288 MHz timer clocks. Round required times UP. Include both axes.
 * after: max from any preceding PWM edge to a usable analog reading.
 * before: exclusion before the next PWM edge.
 * jitter: additional phase error in either direction, including clock skew.
 * execute: worst dual service time, including IRQ and preemption up to preload.
 * commit: exclusion before the valley preload transfer.
 * No unmeasured zero terms allowed in this conservative model. */
typedef struct {
    uint16_t after, before, jitter, execute, commit;
} wg_win_need_t;

typedef struct {
    uint16_t lead_min, lead_max;        /* Tick distance from trigger to crest */
    uint16_t candidate_ccr4;            /* Up-count only. A bench hypothesis. */
    int32_t early_slack, late_slack;    /* Positive after all requirements */
    int32_t compute_limit, commit_slack;
} wg_win_result_t;

static inline bool wg_win_valid(const wg_win_need_t *r, uint16_t max_cc)
{
    return r && r->after && r->before && r->jitter && r->execute && r->commit &&
           max_cc>=WG_WIN_CCR_MIN && max_cc<=WG_WIN_CCR_MAX;
}

/* Score a FIXED proposed trigger, including the 12.5 ADC conversion cycles.
 * max_cc is the largest compare actually active in this cycle across both axes.
 * Assumes a single upcount trigger and simultaneous preload at the NEXT valley.
 * No edges outside that pattern, no late/dropped samples or stale compares. */
static inline bool wg_win_score(const wg_win_need_t *r, uint16_t max_cc,
                                uint16_t ccr4, wg_win_result_t *o)
{
    if (!o) return false;
    const wg_win_result_t zero={0,0,0,0,0,0,0};
    *o=zero;
    if (!wg_win_valid(r,max_cc)||!ccr4||ccr4>=WG_WIN_ARR) return false;
    const int32_t h=WG_WIN_ARR-max_cc, lead=WG_WIN_ARR-ccr4;
    const int32_t late=WG_WIN_FINISH_MAX+r->jitter;
    o->early_slack=h-r->after-r->jitter-lead;
    o->late_slack=h-r->before-late+lead;
    o->compute_limit=WG_WIN_ARR+lead-late-r->commit;
    o->commit_slack=o->compute_limit-r->execute;
    const int32_t pre=1+r->before+late-h;
    const int32_t stage=1+r->execute+r->commit+late-WG_WIN_ARR;
    const int32_t hi=h-r->after-r->jitter-1;
    int32_t lo=(pre>stage)?pre:stage;
    if (lo<1) lo=1;
    if (lo>hi) return false;
    o->lead_min=(uint16_t)lo;
    o->lead_max=(uint16_t)hi;
    o->candidate_ccr4=ccr4;
    return o->early_slack>0 && o->late_slack>0 && o->commit_slack>0;
}

/* Select a test point maximizing the smaller of the two edge margins within
 * the feasible lead interval. Run OFFLINE or inhibited. Never feed it into a
 * running timer in response to duty changes. A static trigger planned for
 * maximum duty also covers smaller compares with the same edge pattern. */
static inline bool wg_win_plan(const wg_win_need_t *r, uint16_t max_cc, wg_win_result_t *o)
{
    if (!o) return false;
    (void)wg_win_score(r,max_cc,WG_WIN_ARR-1,o);
    if (!o->lead_min) return false;
    int32_t lead=(WG_WIN_FINISH_MAX+(int32_t)r->before-r->after)/2;
    if (lead<o->lead_min) lead=o->lead_min;
    if (lead>o->lead_max) lead=o->lead_max;
    return wg_win_score(r,max_cc,(uint16_t)(WG_WIN_ARR-lead),o);
}
#endif
