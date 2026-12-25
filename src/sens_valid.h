#pragma once
// APP-SENS-01: which quantities of the phone register "W" carry a valid current reading (VOK) and which are missing
// from a switched-on sensor (VBAD). Contract: docs/campaign-app-sens-20261219.md, "Decision 2026-12-19".
//
// A driver result that was read GOOD (no NaN, no fallback 0.0, no bus error, not the old value again) is stamped with
// sensStamp(q, millis()) where it is copied into meshcom_settings. A quantity is valid while its stamp is younger than
// SENS_VALID_MS. Header-only (no heap, 44 bytes of RAM), host-tested with a fake clock. The values
// themselves, telemetry, position frame, web do not look at the stamps.
//
// Read intervals (esp32_main.cpp, nrf52_main.cpp, loop_scheduler.h, sensor_refresh.cpp):
//   BMx280 / AHT20 / SHT21 group 60 s (a retry 2 s later while a BMx measurement is not ready), BME680 60 s,
//   BMP390 / CCS811 / INA226 60 s (scheduler table), LPS33 DRUCK_INTERVAL, LTR390 60 s (POS_UV_READ_MS),
//   1-Wire (DS18, DHT) 30 s, wind 1 s tick. The slowest is 60 s: the limit is three of them. --lowpower sleeps at
//   most 1 s per light sleep (LP_SLEEP_CAP_MS), jobs slip by <= 1 s: no healthy sensor turns bad.

#include <stdint.h>
#include <string.h>

// Bit order of VOK / VBAD (the contract).
enum SensQ : uint8_t
{
    SENSQ_TEMP = 0,   // TEMP
    SENSQ_TOUT,       // TOUT
    SENSQ_HUM,        // HUM
    SENSQ_PRES,       // PRES
    SENSQ_QNH,        // QNH
    SENSQ_ALT,        // ALT
    SENSQ_GAS,        // GAS
    SENSQ_CO2,        // CO2
    SENSQ_INA,        // INA226: VBUS, VSHUNT, VAMP, VPOW
    SENSQ_UVI,        // UVI
    SENSQ_WIND,       // WSPD, WGST
    SENSQ_N
};

#define SENS_BIT(q) ((uint16_t)(1u << (q)))
#define SENS_ALL_MASK ((uint16_t)((1u << SENSQ_N) - 1u))

#define SENS_READ_INTERVAL_MS 60000u                        // the slowest regular read interval
#define SENS_VALID_MS (3u * SENS_READ_INTERVAL_MS)          // a good read is current for three of them

// One stamp per quantity; 0 = never stamped. The function-local static is shared by every translation unit.
inline uint32_t *sensStamps(void)
{
    static uint32_t s_stamps[SENSQ_N];
    return s_stamps;
}

// Call after a GOOD read was copied into the settings. A real 0 ms is stored as 1 (0 means never).
static inline void sensStamp(SensQ q, uint32_t now_ms)
{
    sensStamps()[q] = now_ms ? now_ms : 1u;
}

static inline void sensStampsClear(void)
{
    memset(sensStamps(), 0, sizeof(uint32_t) * SENSQ_N);
}

// Current while younger than SENS_VALID_MS; wrap safe (unsigned difference), 0 = never.
static inline bool sensStampFresh(uint32_t stamp, uint32_t now_ms)
{
    return stamp != 0 && (uint32_t)(now_ms - stamp) <= SENS_VALID_MS;
}

// Write rule: a read that was NOT good must not write its fallback (0.0, NaN, the stale register content of a failed bus
// access) over a quantity that a good read stamped within the limit. Use before the write of a value that can come from a
// bad read: `if (sensMayWrite(q, good, now)) { value = ...; }`, and stamp after a good write. Intended consequence for a
// single failing sensor: its last good value stays (and keeps its node_temp_ok) until the stamp is older than the limit;
// then the fallback is written as before. One missed read no longer sends a 0. Two healthy sensors: the last writer wins.
static inline bool sensMayWrite(SensQ q, bool good, uint32_t now_ms)
{
    return good || !sensStampFresh(sensStamps()[q], now_ms);
}

// The two masks. expect_found: quantities of switched-on sensors that answered at boot (a failure shows only after the
// limit, and the first SENS_VALID_MS after the boot are a grace period for a quantity never read yet).
// expect_missing: quantities of switched-on sensors that were never found: bad at once.
// A bit is never in both masks; nothing expected = neither.
static inline void sensMasks(uint32_t now_ms, const uint32_t *stamps, uint16_t expect_found, uint16_t expect_missing,
                             uint16_t *vok, uint16_t *vbad)
{
    uint16_t valid = 0, pending = 0;
    for (unsigned q = 0; q < SENSQ_N; q++)
    {
        if (sensStampFresh(stamps[q], now_ms))
            valid |= SENS_BIT(q);
        else if (stamps[q] == 0 && now_ms < SENS_VALID_MS)
            pending |= SENS_BIT(q);   // boot phase: the first read was not due yet
    }
    const uint16_t expect = (uint16_t)((expect_found | expect_missing) & SENS_ALL_MASK);
    *vok = (uint16_t)(valid & expect);
    *vbad = (uint16_t)(expect & ~valid & ~(pending & ~expect_missing));
}

// The expectation and the masks of the running firmware (sens_valid.cpp): reads the sensor switches, the found flags,
// the build guards and the UV / wind mean windows.
void sensMasksNow(uint32_t now_ms, uint16_t *vok, uint16_t *vbad);
