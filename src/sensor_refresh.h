// SENS-07: one rate-limited fresh sensor read when a weather view opens (web WX card, --wx, T114 WX page, E290 weather page).
// The pure rate-limit decision lives here (host-testable, no Arduino); the reads live in sensor_refresh.cpp.
#pragma once
#include <stdint.h>

// Minimum gap between two refreshes. Bench-tunable: INSTRUMENT builds log the read time per sensor.
#define SENSOR_REFRESH_MIN_GAP_MS 10000u

// true when a refresh may run now: never ran yet (ever == false), or at least min_gap_ms have passed
// since last_ms. Unsigned subtraction survives the millis() wrap.
static inline bool sensorRefreshDue(uint32_t now_ms, uint32_t last_ms, bool ever, uint32_t min_gap_ms)
{
    if (!ever)
        return true;
    return (uint32_t)(now_ms - last_ms) >= min_gap_ms;
}

#ifndef NATIVE_BUILD
// One read of every present sensor that can be read on demand, rate-limited by SENSOR_REFRESH_MIN_GAP_MS.
// Returns false when skipped (called again inside the gap), true when the reads ran.
// Skipped on purpose: wind (needs its 1 s accumulation window), MCU811/CCS811 (calibration and availability
// window), BME680 (asynchronous: it starts a measurement and delivers later; the last value stays).
bool sensorRefreshNow(uint32_t now_ms);

// Read bodies shared by the main loops and the refresh (one implementation each, moved out of
// esp32_main.cpp / nrf52_main.cpp). Return the "lreduction" the loop subtracts from its timer
// (0 = full interval, else the sensor comes back sooner after a first start step).
unsigned long sensorReadOneWire(void);   // DS18B20 (two-step) + DHT; needs OneWire_GPIO, else returns 0
bool sensorBmxGroupPresent(void);        // a BMx280 / AHT20 / SHT21 is on and found (the loop's gate)
unsigned long sensorReadBmxGroup(void);  // BMx280 / AHT20 / SHT21 (each under its ENABLE_ guard)
void sensorReadUv(bool keep_on_miss = false);   // LTR390; no-op without ENABLE_LTR390; keep_on_miss: no invalidate when not ready
extern unsigned long uvTimeWait;         // the UV timer (60 s gate in the main loop), reset by a refresh
#endif
