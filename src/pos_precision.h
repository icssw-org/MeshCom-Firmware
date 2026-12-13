#ifndef _POS_PRECISION_H_
#define _POS_PRECISION_H_

/*
 * WEB-UI-02 D2: reduced position precision for the own position.
 * No Arduino dependencies: this file also builds on the host.
 *
 * The operator picks a step; the own position is rounded to the nearest
 * multiple of that step in arc minutes before it leaves the node (LoRa
 * position beacon, Track, APRS-IS WX body). The wire format is unchanged:
 * DDMM.MM still carries two decimals, the extra ones are simply zero.
 * Applied after the GPS-11 grid hold (pos_grid_hold.h): hold first, then round.
 *
 * Stored in meshcom_settings.node_pospre as the enum value below
 * (0 = exact, today's behaviour, the default of every deployed node).
 */

#include <math.h>
#include <string.h>

enum PosPrecision
{
    POSPRE_EXACT = 0,   /* no rounding                */
    POSPRE_0_01  = 1,   /* 0.01' (about 18 m N-S)      */
    POSPRE_0_1   = 2,   /* 0.1'  (about 185 m N-S)     */
    POSPRE_1     = 3,   /* 1'    (about 1.85 km N-S)   */
    POSPRE_10    = 4,   /* 10'   (about 18.5 km N-S)   */
    POSPRE_COUNT = 5
};

/* Console/web spelling, index = enum value: "--posprec exact|0.01|0.1|1|10" */
static const char *const POSPRE_NAMES[POSPRE_COUNT] = { "exact", "0.01", "0.1", "1", "10" };

/* Step in arc minutes; 0 for exact or an out-of-range value. */
static inline double posPrecisionStepMin(int pre)
{
    switch (pre)
    {
        case POSPRE_0_01: return 0.01;
        case POSPRE_0_1:  return 0.1;
        case POSPRE_1:    return 1.0;
        case POSPRE_10:   return 10.0;
        default:          return 0.0;
    }
}

/* true and *out = enum value if txt is one of POSPRE_NAMES; else false, *out untouched. */
static inline bool posPrecisionParse(const char *txt, int *out)
{
    if (txt == NULL || out == NULL)
        return false;
    for (int i = 0; i < POSPRE_COUNT; i++)
    {
        if (strcmp(txt, POSPRE_NAMES[i]) == 0)
        {
            *out = i;
            return true;
        }
    }
    return false;
}

/* Name for display; "exact" for an out-of-range stored value (treated as exact). */
static inline const char *posPrecisionName(int pre)
{
    if (pre < 0 || pre >= POSPRE_COUNT)
        return POSPRE_NAMES[POSPRE_EXACT];
    return POSPRE_NAMES[pre];
}

/*
 * Round degrees (signed or absolute, either works: the magnitude is rounded,
 * the sign kept) to the nearest step in arc minutes. Exact or an invalid
 * value returns deg unchanged. A carry to 60' moves to the next degree.
 */
static inline double posPrecisionRound(double deg, int pre)
{
    double step = posPrecisionStepMin(pre);
    if (step <= 0.0)
        return deg;

    double sign = (deg < 0.0) ? -1.0 : 1.0;
    double mag = fabs(deg);
    double whole = floor(mag);
    double minutes = (mag - whole) * 60.0;
    /* small epsilon so a value printed as x.5 step by the old code rounds up consistently */
    double q = floor(minutes / step + 0.5 + 1e-9);
    minutes = q * step;
    if (minutes >= 60.0)
    {
        whole += 1.0;
        minutes -= 60.0;
    }
    return sign * (whole + minutes / 60.0);
}

#endif
