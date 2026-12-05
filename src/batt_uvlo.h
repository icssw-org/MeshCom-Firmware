// TBEAM1W-UVLO-01: low-battery deep sleep with a timer-wake recovery loop
// (docs/tbeam1w-pa-calibration-20261202.md section 6; design: docs/archive/issue-962-deepsleep-verdict.md, option B).
//
// Pure and host-testable (pattern of tbeam1w_pa_cap.h). The board glue is in batt_functions.cpp (sample hook,
// boot check) and esp32_sleep.cpp (RTC flag, timer wake). Compiled in only where the variant defines
// BAT_UVLO_SUPPORT (today: LilyGo_T-Beam-1W); the setting --lowbattsleep switches it at run time.
//
// Why the extra conditions (issue #1053): a node with the wrong scale (single-cell BAT_MAX_VOLTAGE against a 2S pack),
// a half empty pack at boot or a sagging pack on a cold start must never be sent to sleep, so the guard arms only
// after the pack was seen charged, decides on the settled filtered voltage and waits 60 s.
#pragma once

#include <stdint.h>

// below this the T-Beam 1W cannot tell a 2S pack from a floating ADC on USB; read_batt() reports 0 (USB)
static const float BATT_UVLO_USB_BELOW_MV = 5000.0f;
// the voltage must stay below the cut-off for this long (a 1.5 W TX burst sags the pack for seconds)
static const uint32_t BATT_UVLO_DEBOUNCE_MS = 60000u;
// timer wake while the "low battery" flag is set (s)
static const uint32_t BATT_UVLO_WAKE_S = 600u;

struct BattUvloState
{
    bool     armed;        // "seen charged": measured >= recover voltage once in this uptime, or woken by the guard's timer
    bool     below;        // currently counting
    uint32_t belowSinceMs; // millis() of the first sample below the cut-off in the current run
};

// guardWake: this boot is a wake from the guard's own timer (the pack is known to be the one that was low)
inline void battUvloInit(BattUvloState *s, bool guardWake)
{
    s->armed = guardWake;
    s->below = false;
    s->belowSinceMs = 0;
}

// One call per battery sample. true = go to deep sleep now. Inputs are the pipeline values:
// filteredMv = battFilteredMv(), detected = battDetected(), settled = battSettled().
// The caller defers the sleep itself while a TX is active (the decision stays true at the next sample).
inline bool battUvloCutDecision(BattUvloState *s, bool settingOn, float filteredMv, bool detected, bool settled,
                                uint32_t nowMs, float cutoffMv, float recoverMv)
{
    const bool usable = detected && settled && filteredMv >= BATT_UVLO_USB_BELOW_MV;   // 0 mV = USB, no battery, not settled: never
    if (usable && filteredMv >= recoverMv) { s->armed = true; }                        // armed even with the setting off
    const bool isBelow = usable && filteredMv < cutoffMv;
    if (!settingOn || !s->armed || !isBelow)
    {
        s->below = false;
        return false;
    }
    if (!s->below)
    {
        s->below = true;
        s->belowSinceMs = nowMs;
        return false;
    }
    return (uint32_t)(nowMs - s->belowSinceMs) >= BATT_UVLO_DEBOUNCE_MS;
}

enum BattWake
{
    BATT_WAKE_BOOT = 0,       // boot normally (button wake, power-on, no flag, USB)
    BATT_WAKE_SLEEP_AGAIN,    // flag + timer wake + pack still low: back to sleep at once
    BATT_WAKE_RECOVERED       // flag + timer wake + pack recharged: boot normally, one-time log
};

// Decision at boot. flagSet = RTC "low battery" flag, timerCause = wake cause is the timer,
// unloadedMv = pack voltage measured before radio/display/GPS/Wi-Fi/BLE started.
// A button wake always boots normally (the user's override). A reading below 5000 mV is USB
// (nothing to protect): boot normally.
inline BattWake battUvloWakeDecision(bool flagSet, bool timerCause, float unloadedMv, float recoverMv)
{
    if (!flagSet || !timerCause) { return BATT_WAKE_BOOT; }
    if (unloadedMv < BATT_UVLO_USB_BELOW_MV) { return BATT_WAKE_BOOT; }
    return unloadedMv >= recoverMv ? BATT_WAKE_RECOVERED : BATT_WAKE_SLEEP_AGAIN;
}

// ---- board glue (ESP32 only, compiled where the variant defines BAT_UVLO_SUPPORT) ----
#if defined(BAT_UVLO_SUPPORT) && defined(ESP32) && !defined(UNIT_TEST)
// batt_functions.cpp: called first thing in esp32setup(), before init_flash(), display, radio, GPS, Wi-Fi, BLE.
// Handles the guard's timer wake (measure unloaded, sleep again or boot) and clears the flag on every other boot.
void battUvloBootCheck(void);
// esp32_sleep.cpp: RTC "low battery" flag and the sleep with timer wake (guard path only).
bool  esp32LowBattWake(bool *timerCause);   // true = flag set; *timerCause = this boot is a timer wake from deep sleep
void  esp32LowBattFlagClear(void);
float esp32LowBattFactor(void);             // --batt factor of the previous run (the settings are not loaded yet)
void  esp32EnterLowBattSleep(float battFactor);   // never returns
void  esp32LowBattResleep(void);                  // early boot: back to sleep at once, never returns
#endif
