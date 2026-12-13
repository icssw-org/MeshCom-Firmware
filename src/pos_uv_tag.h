// pos_uv_tag.h -- the /S= UV index tag of the position frame (POS-CFG-01 wave 3), pure, host-tested by
// test/test_pos_tag_assemble. No globals, no Arduino.
//
// A UV tag is sent only while a reading exists: wx_uv_last starts at 0.0 and a failed LTR390 read keeps the old value,
// so the value alone says nothing. PosUvState holds the time of the last successful read (ms, 32-bit, wraps like
// millis()). It is cleared on sensor begin / end (--uv on / off, boot) and on a failed read, and a reading older than
// POS_UV_MAX_AGE_MS (3 read intervals) is stale.
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <math.h>

#define POS_UV_READ_MS    60000u                 // the LTR390 is read once a minute (esp32_main.cpp)
#define POS_UV_MAX_AGE_MS (3u * POS_UV_READ_MS)  // older than this: no tag
#define POS_UV_TAG_MAX    15.0f                  // on-air range 0.0..15.0

typedef struct { uint32_t t_ms; bool have; } PosUvState;

static inline void posUvInvalidate(PosUvState *s) { s->t_ms = 0; s->have = false; }
static inline void posUvSampled(PosUvState *s, uint32_t now_ms) { s->t_ms = now_ms; s->have = true; }
static inline bool posUvValid(const PosUvState *s, uint32_t now_ms)
{
    return s->have && (uint32_t)(now_ms - s->t_ms) <= POS_UV_MAX_AGE_MS;
}

// "/S=x.x" into out when the reading is valid and a number; value clamped to 0..15. Otherwise out is "" and the
// result false (also when the tag does not fit: never cut).
static inline bool posUvTag(char *out, size_t cap, const PosUvState *s, uint32_t now_ms, float uv)
{
    if(out == NULL || cap == 0)
        return false;
    out[0] = 0;
    if(!posUvValid(s, now_ms) || isnan(uv))
        return false;
    if(uv > POS_UV_TAG_MAX)
        uv = POS_UV_TAG_MAX;
    if(uv < 0.0f)
        uv = 0.0f;
    const int n = snprintf(out, cap, "/S=%.1f", (double)uv);
    if(n < 0 || (size_t)n >= cap)
    {
        out[0] = 0;
        return false;
    }
    return true;
}
