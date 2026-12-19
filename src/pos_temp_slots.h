// TEMP-SWAP-01: which temperature goes into which position tag.
// Normally temp (main sensor) -> /T= and temp2 (DS18B20) -> /O=. With the
// swap setting on the two values trade places; tag order and length stay.
// Whether a value exists is decided by posTempReading() before the slots are filled; 0.0 C is a reading.
#pragma once

#include <math.h>
#include <stddef.h>
#include <stdio.h>

// Concept B.8: a temperature exists when its driver stored a good reading (ok = node_temp_ok / node_temp2_ok,
// runtime flags every writer of node_temp / node_temp2 maintains, loop_functions_extern.h). Otherwise NAN = "no value".
// 0.0 C with ok is a reading (a DS18B20 delivers exactly 0.0); 0.0 without ok is the boot value or a failed-read
// fallback, and a stale value of a dropped-out sensor (ok false) is no value either.
static inline float posTempReading(bool ok, float celsius)
{
    return ok ? celsius : NAN;
}


static inline void posTempSlots(bool swap, float temp, float temp2, float *t_slot, float *o_slot)
{
    *t_slot = swap ? temp2 : temp;
    *o_slot = swap ? temp : temp2;
}

// TEMP-DISP-01: text of a temperature on the displays (OLED, T114 WX page, web WX page, --wx). One decimal while the
// driver holds a good reading, "--" otherwise, so a failed read no longer shows the stale value (plus its offset).
// Telemetry, BLE and the external UDP JSON keep sending the stored value (operator 2026-12-17).
static inline const char *tempReadingText(char *buf, size_t len, bool ok, float celsius)
{
    if (ok && isfinite(celsius))
        snprintf(buf, len, "%.1f", (double)celsius);
    else
        snprintf(buf, len, "--");
    return buf;
}
