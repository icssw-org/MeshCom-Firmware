// Station altitude and QNH helpers (WEBUI-EXT-APRSWX wave 6). Host-pure: no Arduino includes.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdbool.h>

#define ALT_UNSET (-1) // "altitude not known"; 0 and negative values are real altitudes
#define ALT_STORE_MIN_DELTA_M 5
#define ALT_STORE_MIN_INTERVAL_MS 3600000u

static inline bool altKnown(int alt_m)
{
    return alt_m != ALT_UNSET;
}

// QNH (sea level pressure) from station pressure. Standard reduction with the station altitude h:
// qfe / (1 - 0.0065 h / (T + 0.0065 h + 273.15))^5.257. NAN when the altitude is unset or qfe invalid.
static inline float qnhFromQfe(float qfe_hpa, float temp_c, int alt_m)
{
    if (!altKnown(alt_m) || !isfinite(qfe_hpa) || qfe_hpa <= 0.0f)
        return NAN;
    if (alt_m == 0)
        return qfe_hpa;
    if (!isfinite(temp_c))
        temp_c = 15.0f;
    const float h = 0.0065f * (float)alt_m;
    return qfe_hpa / powf(1.0f - h / (temp_c + h + 273.15f), 5.257f);
}

// Persist a changed GPS altitude only when GPS is settled, it moved > 5 m and >= 1 h passed since the last store.
static inline bool altStoreDue(int stored_alt, int current_alt, bool gps_settled, uint32_t last_store_ms,
                               bool stored_once, uint32_t now_ms)
{
    if (!gps_settled || !altKnown(current_alt))
        return false;
    if (altKnown(stored_alt))
    {
        int d = current_alt - stored_alt;
        if (d < 0)
            d = -d;
        if (d <= ALT_STORE_MIN_DELTA_M)
            return false;
    }
    if (stored_once && (uint32_t)(now_ms - last_store_ms) < ALT_STORE_MIN_INTERVAL_MS)
        return false;
    return true;
}

// Legacy settings stored 0 for "unset"; map it to ALT_UNSET once.
static inline int altMigrateLegacyZero(int stored_alt, bool already_migrated)
{
    return (!already_migrated && stored_alt == 0) ? ALT_UNSET : stored_alt;
}
