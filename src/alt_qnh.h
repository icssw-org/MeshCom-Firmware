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

// Plausible typed altitude (--setalt, web, BLE phone frame, RM pos): -1000..40000 m. ALT_UNSET (-1) is inside.
static inline bool altInRange(int alt_m)
{
    return alt_m >= -1000 && alt_m <= 40000;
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

// Barometric altitude anchored to a base: the pressure and the altitude of the base are one pair (press_base was
// read while the station was at base_alt_m). h = base_alt - 7990 m * ln(p / p_base). This is the ONE meaning of
// /F= on every sensor (BMx280, BME680, BMP390): never an altitude against 1013.25 hPa. NAN when the base is
// unknown (base pressure <= 0, i.e. not anchored yet) or any input is not a finite, positive pressure.
static inline float baroAltFromBase(float press_hpa, float base_press_hpa, float base_alt_m)
{
    if (!isfinite(press_hpa) || press_hpa <= 0.0f || !isfinite(base_press_hpa) || base_press_hpa <= 0.0f ||
        !isfinite(base_alt_m))
        return NAN;
    return (float)((double)base_alt_m - 7990.0 * log((double)press_hpa / (double)base_press_hpa));
}

// Re-anchor decision of the barometer base. Compares the KALMAN value (never the fused output: that one carries the
// barometer's own offset and would feed back into its own base) with the base altitude. Only after the filter
// settled once, and only when a base exists.
static inline bool altRelatchDue(bool converged_once, bool converged_now, bool base_known, float kalman_alt_m,
                                 float base_alt_m)
{
    if (!converged_once || !converged_now || !base_known || !isfinite(kalman_alt_m) || !isfinite(base_alt_m))
        return false;
    long d = lroundf(kalman_alt_m) - lroundf(base_alt_m);
    if (d < 0)
        d = -d;
    return d > ALT_STORE_MIN_DELTA_M;
}

// nRF52 GPS altitude is an exponential average (n-1)/n of the stored/previous value; it counts as settled after
// this many fixes of average (about 10 fixes of the 1/11 weight: the first sample's weight is below 40 %).
#define ALT_EMA_SETTLED_FIXES 10

// One EMA step. *fixes == 0 is the first fix: seed from the stored altitude when there is one, else from the
// sample (ema_prev is ignored then). Counts the fixes; settled once ALT_EMA_SETTLED_FIXES were averaged.
static inline int altEmaStep(int ema_prev, int stored_alt_m, int sample_m, int *fixes, bool *settled)
{
    const bool have_base = (*fixes != 0) || altKnown(stored_alt_m);   // an EMA of -1 m is a value, not "unset"
    const int base = (*fixes == 0) ? stored_alt_m : ema_prev;
    // Rounded to nearest (not truncated): truncation biased the average ~5 m low under GPS noise, right at the
    // 5 m store threshold (advisor 2026-12-13).
    const int num = (base * 10) + sample_m;
    const int out = have_base ? (num >= 0 ? (num + 5) / 11 : -((-num + 5) / 11)) : sample_m;
    if (*fixes < ALT_EMA_SETTLED_FIXES)
        (*fixes)++;
    *settled = (*fixes >= ALT_EMA_SETTLED_FIXES);
    return out;
}
