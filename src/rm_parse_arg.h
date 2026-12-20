// src/rm_parse_arg.h -- numeric argument of an RM write command (pin, gpio number), LIVE-FU-03 f.
//
// Header-only, no Arduino. Replaces the unchecked atoi(): garbage is refused instead of read as 0.
// The old atoi accepted leading blanks and ignored trailing ones, and an RM line can arrive with a
// trailing CR or LF, so surrounding space, tab, CR and LF are dropped here; mcParseInt itself is strict
// (num_parse.h: callers trim first). Anything else inside the argument refuses.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "num_parse.h"

// Parses the whole (s, n) as a whole number in [lo, hi] after dropping surrounding space, tab, CR, LF.
// On refusal *out is not written.
inline bool rmParseIntArg(const char *s, size_t n, int32_t lo, int32_t hi, int32_t *out)
{
    if (s == 0)
        return false;
    // trailing: space, tab, CR, LF in any order ("5 \r", "5\r ")
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\r' || s[n - 1] == '\n'))
        n--;
    mcTrimSpan(&s, &n); // leading space and tab
    return mcParseInt(s, n, lo, hi, out);
}

// Pin / GPIO number of the RM commands: 0..48.
inline bool rmParsePinArg(const char *s, size_t n, int32_t *out)
{
    return rmParseIntArg(s, n, 0, 48, out);
}
