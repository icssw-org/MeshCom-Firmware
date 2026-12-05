// RELAY-ORDER-01 option B: receiver noise estimate and relay hold (pure logic, no Arduino).
// Plan: docs/plan-relay-noise-hold-01-20261205.md. The caller passes `now` (millis()).
// Sample = rssi - snr of a decoded frame; running median of the last RELAY_NOISE_N samples;
// pen = min(cap, max(0, est - REF) / DIV * TICK).
#pragma once
#include <stdint.h>

#ifndef RELAY_NOISE_REF_DBM
#define RELAY_NOISE_REF_DBM 	-118
#endif
#ifndef RELAY_NOISE_DIV_DB
#define RELAY_NOISE_DIV_DB 		10
#endif
#ifndef RELAY_NOISE_TICK_MS
#define RELAY_NOISE_TICK_MS 	1500
#endif
#ifndef RELAY_NOISE_CAP_MS
#define RELAY_NOISE_CAP_MS 		4500	// 0 = off at compile time
#endif
#ifndef RELAY_NOISE_N
#define RELAY_NOISE_N 			16
#endif
#ifndef RELAY_NOISE_MIN_N
#define RELAY_NOISE_MIN_N 		8
#endif
#ifndef RELAY_NOISE_SNR_MAX_DB
#define RELAY_NOISE_SNR_MAX_DB 	4		// SNR >= +5 is dropped (SX126x saturation)
#endif
#ifndef RELAY_NOISE_STALE_MS
#define RELAY_NOISE_STALE_MS 	1800000UL
#endif
#ifndef RELAY_NOISE_MIN_DBM
#define RELAY_NOISE_MIN_DBM 	-135
#endif
#ifndef RELAY_NOISE_MAX_DBM
#define RELAY_NOISE_MAX_DBM 	-60
#endif

struct RelayNoise {
    int16_t  s[RELAY_NOISE_N];
    uint8_t  n;          // valid samples
    uint8_t  w;          // next write index
    uint32_t last_ms;    // time of newest sample
    int16_t  median;     // published median (valid if n > 0)
};

inline void relayNoiseInit(RelayNoise &r)
{
    for (int i = 0; i < RELAY_NOISE_N; i++) r.s[i] = 0;
    r.n = 0; r.w = 0; r.last_ms = 0; r.median = 0;
}

inline bool relayNoiseSampleOk(int16_t rssi, int8_t snr)
{
    if (snr > RELAY_NOISE_SNR_MAX_DB) return false;
    int v = (int)rssi - (int)snr;
    return v >= RELAY_NOISE_MIN_DBM && v <= RELAY_NOISE_MAX_DBM;
}

inline void relayNoisePush(RelayNoise &r, int16_t rssi, int8_t snr, uint32_t now_ms)
{
    if (!relayNoiseSampleOk(rssi, snr)) return;
    r.s[r.w] = (int16_t)((int)rssi - (int)snr);
    r.w = (uint8_t)((r.w + 1) % RELAY_NOISE_N);
    if (r.n < RELAY_NOISE_N) r.n++;
    r.last_ms = now_ms;

    int16_t t[RELAY_NOISE_N];
    for (int i = 0; i < r.n; i++) t[i] = r.s[i];
    for (int i = 1; i < r.n; i++) {          // insertion sort, n <= 16
        int16_t v = t[i]; int j = i - 1;
        while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
        t[j + 1] = v;
    }
    r.median = t[(r.n - 1) / 2];             // even n: lower middle
}

// Valid from MIN_N samples while the newest one is younger than STALE_MS (wrap-safe).
inline bool relayNoiseEstimate(const RelayNoise &r, uint32_t now_ms, int16_t *est)
{
    if (r.n < RELAY_NOISE_MIN_N) return false;
    if ((uint32_t)(now_ms - r.last_ms) >= (uint32_t)RELAY_NOISE_STALE_MS) return false;   // P4: younger than 30 min
    if (est) *est = r.median;
    return true;
}

// cap_ms is a parameter so the cap == 0 case is testable; 0 = no penalty.
inline uint32_t relayNoisePenaltyMsCap(bool have_est, int16_t est, uint32_t cap_ms)
{
    if (!have_est || cap_ms == 0 || est <= RELAY_NOISE_REF_DBM) return 0;
    uint32_t ticks = (uint32_t)((int)est - RELAY_NOISE_REF_DBM) / RELAY_NOISE_DIV_DB;
    uint32_t pen = ticks * (uint32_t)RELAY_NOISE_TICK_MS;
    return pen > cap_ms ? cap_ms : pen;
}

inline uint32_t relayNoisePenaltyMs(bool have_est, int16_t est)
{
    return relayNoisePenaltyMsCap(have_est, est, (uint32_t)RELAY_NOISE_CAP_MS);
}

// P6 steps 1-3. `enabled` is the runtime switch (--relaynoise; no default argument, so a caller
// cannot silently skip it). max_attempts is the
// caller's CSMA_MAX_ATTEMPTS (configuration_global.h, not included here: it pulls in Arduino);
// from that attempt on the CSMA rapid-fire path runs and gets no penalty.
inline uint32_t relayNoiseApply(uint32_t today_ms, bool is_rf_relay, bool is_ack, int attempt,
                                int max_attempts, uint32_t pen_ms, bool enabled)
{
    if (!enabled || !is_rf_relay || is_ack || attempt >= max_attempts) return today_ms;
    return today_ms + pen_ms;
}
