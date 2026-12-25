// Reads one decimal number at the start of a text, as sscanf("%f") / sscanf("%lf") did: 1 = read, 0 = none, *out then unchanged.
// sscanf with a float format pulls a second, 9 kB scanf into the ESP32 images; tools/mc_build_defines.py maps the remaining calls (whole
// numbers and words only) to siscanf there. tools/tests/test_scan_num.py keeps float formats out.
#pragma once

#include <stdlib.h>

template <typename T>
static inline int scanNum(const char *text, T *out)
{
    char *end = nullptr;
    const double v = strtod(text, &end);
    if(end == text)
        return 0;
    *out = (T)v;
    return 1;
}
