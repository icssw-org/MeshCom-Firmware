// pos_tag_assemble.h -- pure helpers of the position frame's tag block (POS-NAN-01, POS-PARM-01).
// Arduino-free, host-tested by test/test_pos_tag_assemble; PositionToAPRS() (loop_functions.cpp) calls them.
//
//   posTagClearNan   a NaN reading drops only its own tag (empty buffer), never the whole frame
//   posTagsAssemble  appends each tag only when it fits whole, else skips it (order kept): no tag is cut mid-value
//   posTagBase*      the three tags that stay with --parm + posparmkeep: /B= battery, /A= altitude, /N neighbours
#pragma once

#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "pos_tag_nan.h"
#include "alt_qnh.h"

static inline void posTagClearNan(char *tag)
{
    if(tag != NULL && posTagIsNan(tag))
        tag[0] = 0x00;
}

// /T= or /O= (letter): a number is a reading, 0.0 C included; NAN means "no sensor" -> empty buffer.
// Concept B.8: 0.0 never stands for "missing" (the caller passes NAN, see posTempReading in pos_temp_slots.h).
static inline void posTagTemp(char *buf, size_t cap, char letter, float celsius)
{
    buf[0] = 0x00;
    if(!isnan(celsius))
        snprintf(buf, cap, "/%c=%.1f", letter, (double)celsius);
    posTagClearNan(buf);
}

// Append every non-empty tag whole while it fits (terminator included); a tag that does not fit is skipped,
// the next shorter one may still go in. Returns the length of dst.
static inline size_t posTagsAssemble(char *dst, size_t cap, const char *const *tags, int n)
{
    if(dst == NULL || cap == 0)
        return 0;
    dst[0] = 0x00;
    size_t len = 0;
    for(int i = 0; i < n; i++)
    {
        if(tags[i] == NULL)
            continue;
        const size_t tl = strlen(tags[i]);
        if(tl == 0 || len + tl + 1 > cap)
            continue;
        memcpy(dst + len, tags[i], tl + 1);
        len += tl;
    }
    return len;
}

// /B=%03d, only with battery hardware (0 percent stays a tag: empty would mean "no battery")
static inline void posTagBaseBatt(char *buf, size_t cap, bool hwPresent, int proz)
{
    buf[0] = 0x00;
    if(hwPresent)
        snprintf(buf, cap, "/B=%03d", proz);
}

// Metres to feet, rounded half up away from zero (symmetric for negative altitudes).
static inline int posTagFeet(int alt_m)
{
    const bool neg = alt_m < 0;
    double fuss = (double)(neg ? -alt_m : alt_m) * 10;
    fuss = fuss * 3.28084;
    const int ifuss = (int)(fuss + 5) / 10;
    return neg ? -ifuss : ifuss;
}

// /A=: altitude in metres (ALT_UNSET = -1 -> no tag; 0 and negative values are real). Feet on air when bFuss.
// APRS: six digits in feet; negative is '-' plus five digits (also in metre mode, five digits).
static inline void posTagBaseAlt(char *buf, size_t cap, int alt_m, bool bFuss)
{
    buf[0] = 0x00;
    if(!altKnown(alt_m))
        return;
    const int v = bFuss ? posTagFeet(alt_m) : alt_m;
    if(v < 0)
        snprintf(buf, cap, "/A=-%05i", -v);
    else
        snprintf(buf, cap, bFuss ? "/A=%06i" : "/A=%05i", v);
}

// /N<count>, capped to maxCount, only above 0
static inline void posTagBaseNcnt(char *buf, size_t cap, int count, int maxCount)
{
    buf[0] = 0x00;
    if(count > maxCount)
        count = maxCount;
    if(count > 0)
        snprintf(buf, cap, "/N%i", count);
}
