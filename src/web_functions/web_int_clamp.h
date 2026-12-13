// POS-CFG-01 w5: read-back compare of the integer web parameters whose console setter clamps (src/prod_lock.h).
// Arduino-free, host-tested by test/test_web_pos_frame (env native_web_coord).
#pragma once

#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "num_parse.h"
#include "prod_lock.h"

// true if the stored value is what the setter makes of the typed one: "postime" and "ptime" clamp to their floor/ceiling
// (--postime 5 stores 300), so a clamped value is OK and the page echoes the stored one. A typed text that is no whole
// number is never "clamped". Every other name: stored == typed.
static inline bool webIntMatches(const char *name, int stored, const char *typed)
{
    const bool isPostime = strcmp(name, "postime") == 0;
    if (isPostime || strcmp(name, "ptime") == 0)
    {
        const char *s = typed;
        size_t n = strlen(typed);
        mcTrimSpan(&s, &n);
        int32_t v = 0;
        if (!mcParseInt(s, n, INT32_MIN, INT32_MAX, &v))
            return false;
        return stored == (isPostime ? prodClampPostime((int)v) : prodClampPtime((int)v));
    }
    return stored == (int)atol(typed);
}
