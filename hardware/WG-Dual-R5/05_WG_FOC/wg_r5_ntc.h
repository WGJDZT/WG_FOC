/* HNTC0603-103F3950FB with 10 k pull-up to the ADC reference.
 * R113 and R213 only. For J7/J8 use the fitted motor NTC curve.
 * Nominal 12-bit divider codes in 5 C steps from -40 to +125 C.
 * The result is milli-degrees C. False means open, short or out of range. */
#ifndef WG_R5_NTC_H
#define WG_R5_NTC_H
#include <stdint.h>
#include <stdbool.h>
static inline bool wg_r5_ntc_mc(uint16_t code, int32_t *out)
{
    static const uint16_t lut[] = {
        3981, 3937, 3880, 3808, 3717, 3606, 3473, 3317,
        3139, 2942, 2729, 2505, 2276, 2048, 1827, 1617,
        1421, 1242, 1082, 939, 813, 703, 608, 526,
        455, 394, 342, 297, 259, 226, 198, 174,
        153, 135
    };
    if (!out || code > lut[0]) return false;
    for (unsigned i = 1; i < sizeof(lut)/sizeof(lut[0]); ++i) {
        if (code >= lut[i]) {
            int32_t span = lut[i-1] - lut[i];
            int32_t num = (lut[i-1]-code)*5000 + span/2;
            *out = ((int32_t)i-1)*5000 - 40000 + num/span;
            return true;
        }
    }
    return false;
}
#endif
