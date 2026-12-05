// TBEAM1W-PWR-02: T-Beam 1W PA cap by supply voltage (docs/tbeam1w-pa-calibration-20261202.md, section 5).
//
// The stored setting (meshcom_settings.node_power) is the SX1262 chip power and is never modified by
// the cap. The radio gets min(setting, cap(supply)). Pure and host-testable (pattern of rf_pa.h);
// the board specific state (battery readings, band memory, log) lives in batt_functions.cpp.
// All thresholds, caps and measured values are in this one file (Hans re-measures, then they may move).
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <math.h>
#include <stddef.h>

// caps (chip power setting, dBm)
static const int8_t TBEAM1W_CAP_USB      = 16;   // USB / 0 mV / battery not present
static const int8_t TBEAM1W_CAP_BAT_LOW  = 18;   // battery present below TBEAM1W_BAT_SPLIT_MV, or not settled yet
static const int8_t TBEAM1W_CAP_BAT_HIGH = 19;   // battery at or above TBEAM1W_BAT_SPLIT_MV

// band threshold (filtered battery voltage) and hysteresis
static const float TBEAM1W_BAT_SPLIT_MV = 7200.0f;
static const float TBEAM1W_BAT_HYST_MV  = 100.0f;
// below this the board cannot tell a 2S pack from a floating ADC on USB; read_batt() reports 0 (USB)
static const float TBEAM1W_USB_BELOW_MV = 5000.0f;

// Band for the filtered battery voltage. prevCap = band chosen last time (hysteresis memory).
// Not present or below 5000 mV (what read_batt() reports as 0 = USB): USB band. Present but not settled: lower battery band.
inline int8_t tbeam1wPowerCap(float filteredMv, bool battPresent, bool settled, int8_t prevCap)
{
    if (!battPresent || filteredMv < TBEAM1W_USB_BELOW_MV) { return TBEAM1W_CAP_USB; }
    if (!settled) { return TBEAM1W_CAP_BAT_LOW; }
    if (filteredMv >= TBEAM1W_BAT_SPLIT_MV + TBEAM1W_BAT_HYST_MV) { return TBEAM1W_CAP_BAT_HIGH; }
    if (filteredMv <  TBEAM1W_BAT_SPLIT_MV - TBEAM1W_BAT_HYST_MV) { return TBEAM1W_CAP_BAT_LOW; }
    return (prevCap == TBEAM1W_CAP_BAT_HIGH) ? TBEAM1W_CAP_BAT_HIGH : TBEAM1W_CAP_BAT_LOW;   // dead band: keep
}

inline int8_t tbeam1wEffectivePower(int8_t setting, int8_t cap)
{
    return setting < cap ? setting : cap;
}

// Estimated output, dBm x 10, index = setting + 9, settings -9..22 (section 5.3).
// DD7MH-66, 2026-11-30 / 2026-12-02, conducted, 438.175 MHz. USB row for the USB band, the 7.2 V row
// for both battery bands (conservative).
static const int16_t TBEAM1W_OUT_DBMx10_USB[32] = {
    48, 60, 70, 80, 102, 105, 112, 124, 134, 144, 152, 163, 170, 184, 190, 202,
    214, 223, 233, 242, 250, 259, 268, 275, 283, 291, 297, 302, 303, 305, 307, 307 };
static const int16_t TBEAM1W_OUT_DBMx10_BAT[32] = {
    49, 62, 72, 82, 99, 106, 113, 125, 133, 145, 154, 164, 172, 184, 192, 204,
    214, 224, 235, 244, 253, 262, 272, 280, 290, 300, 308, 315, 321, 325, 328, 326 };

// effective setting (clamped to -9..22) -> estimated output in dBm x 10
inline int16_t tbeam1wEstimateDbmx10(int effectiveSetting, bool batteryBand)
{
    int i = effectiveSetting + 9;
    if (i < 0) { i = 0; }
    if (i > 31) { i = 31; }
    return batteryBand ? TBEAM1W_OUT_DBMx10_BAT[i] : TBEAM1W_OUT_DBMx10_USB[i];
}

// "20 dBm (effective 19, about 32 dBm / 1.6 W)" for --info and the web info page
inline void tbeam1wPowerText(char *buf, size_t n, int setting, int cap, bool batteryBand)
{
    const int eff = (int)tbeam1wEffectivePower((int8_t)setting, (int8_t)cap);
    const float dbm = (float)tbeam1wEstimateDbmx10(eff, batteryBand) / 10.0f;
    const float mw = powf(10.0f, dbm / 10.0f);
    if (mw >= 1000.0f)
        snprintf(buf, n, "%d dBm (effective %d, about %.0f dBm / %.1f W)", setting, eff, dbm, mw / 1000.0f);
    else
        snprintf(buf, n, "%d dBm (effective %d, about %.0f dBm / %.0f mW)", setting, eff, dbm, mw);
}

// The one helper both PA call sites use: rfApplyOutputPower(radio, tbeam1wCappedPower(setting)).
// Other boards: identity, i.e. exactly today's behaviour. T-Beam 1W: min(setting, current cap),
// implemented in batt_functions.cpp (needs the battery state).
#if defined(BOARD_TBEAM_1W) && !defined(UNIT_TEST)
int8_t tbeam1wCappedPower(int8_t setting);
int8_t tbeam1wCurrentCap(void);         // band now (updates the hysteresis memory, logs a band change)
bool   tbeam1wCapBatteryBand(void);     // true: battery bands (estimate uses the BAT row)
void   tbeam1wReapplyPower(void);       // lora_setchip.cpp: re-apply only the output power
#else
inline int8_t tbeam1wCappedPower(int8_t setting) { return setting; }
#endif
