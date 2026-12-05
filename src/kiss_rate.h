// KISS-RATE-01 W1: pure admission verdicts for KISS message/position injections.
// No Arduino, header-only; the caller passes `now` (millis()) and the airtime estimate.
// Order of checks: busy (P6), retry cap (P5), minimum interval (P2), airtime budget (P3).
// A refused frame changes no state except its counter; kissRateCharge() books an accepted one.
// Constants are overridable (-D or configuration_global.h); KISS_RATE_ENABLE 0 is read by the caller.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "backpressure.h"   // BP_QUIET, BackPressure::QRS_MIN_DEPTH (P6 b, c)

#ifndef KISS_RATE_ENABLE
#define KISS_RATE_ENABLE 1
#endif
#ifndef KISS_MIN_INTERVAL_MS
#define KISS_MIN_INTERVAL_MS 10000UL        // P2
#endif
#ifndef KISS_WINDOW_MS
#define KISS_WINDOW_MS 300000UL             // P3, = PRIO_STAT_INTERVAL_S * 1000
#endif
#ifndef KISS_AIRTIME_BUDGET_MS
#define KISS_AIRTIME_BUDGET_MS 15000UL      // P3
#endif
#ifndef KISS_RETRY_MAX
#define KISS_RETRY_MAX 3                    // P5: copies accepted after the first
#endif
#ifndef KISS_RETRY_WINDOW_MS
#define KISS_RETRY_WINDOW_MS 600000UL       // P5
#endif
#ifndef KISS_RETRY_SLOTS
#define KISS_RETRY_SLOTS 8                  // P5
#endif
#define KISS_BUSY_DEPTH (BackPressure::QRS_MIN_DEPTH)   // P6 b: the pool depth where QRS starts

enum KissRateVerdictT { KR_OK = 0, KR_INTERVAL, KR_BUDGET, KR_BUSY, KR_RETRYCAP };

struct KissRateRetry {
    uint32_t key;
    uint32_t first_ms;
    uint8_t  count;   // accepted copies; 0 = slot free
};

struct KissRate {
    bool     has_last;
    uint32_t last_ms;
    uint32_t window_start_ms;
    uint32_t airtime_used_ms;
    KissRateRetry retry[KISS_RETRY_SLOTS];
    uint32_t accepted;
    uint32_t refused_interval, refused_budget, refused_busy, refused_retry;
};

static inline void kissRateInit(KissRate& s)
{
    s = KissRate();
    s.has_last = false;
}

static inline uint16_t kissRateSecs(uint32_t ms)   // round up, clamp to 16 bit
{
    uint32_t v = (ms + 999UL) / 1000UL;
    return v > 0xFFFFu ? (uint16_t)0xFFFFu : (uint16_t)v;
}

static inline bool kissRateWindowExpired(const KissRate& s, uint32_t now)
{
    return !s.has_last || (uint32_t)(now - s.window_start_ms) >= KISS_WINDOW_MS;
}

static inline KissRateRetry* kissRateFind(KissRate& s, uint32_t now, uint32_t key)
{
    for (int i = 0; i < KISS_RETRY_SLOTS; i++) {
        KissRateRetry& r = s.retry[i];
        if (r.count && r.key == key && (uint32_t)(now - r.first_ms) < KISS_RETRY_WINDOW_MS) return &r;
    }
    return nullptr;
}

// wait_s (optional): seconds until the verdict can change, 0 when unknown.
static inline KissRateVerdictT kissRateAdmit(KissRate& s, uint32_t now, uint32_t airtime_ms, uint32_t key,
                                             bool user_waiting, int depth, int bp_state,
                                             uint16_t* wait_s = nullptr)
{
    uint32_t wait_ms = 0;
    KissRateVerdictT v = KR_OK;
    if (user_waiting || depth >= KISS_BUSY_DEPTH || bp_state != (int)BP_QUIET) {
        v = KR_BUSY;
        s.refused_busy++;
    } else {
        KissRateRetry* r = kissRateFind(s, now, key);
        if (r && r->count >= 1 + KISS_RETRY_MAX) {
            v = KR_RETRYCAP;
            wait_ms = KISS_RETRY_WINDOW_MS - (uint32_t)(now - r->first_ms);
            s.refused_retry++;
        } else if (s.has_last && (uint32_t)(now - s.last_ms) < KISS_MIN_INTERVAL_MS) {
            v = KR_INTERVAL;
            wait_ms = KISS_MIN_INTERVAL_MS - (uint32_t)(now - s.last_ms);
            s.refused_interval++;
        } else {
            uint32_t used = kissRateWindowExpired(s, now) ? 0 : s.airtime_used_ms;
            if (used + airtime_ms > KISS_AIRTIME_BUDGET_MS) {
                v = KR_BUDGET;
                wait_ms = kissRateWindowExpired(s, now) ? 0 : KISS_WINDOW_MS - (uint32_t)(now - s.window_start_ms);
                s.refused_budget++;
            }
        }
    }
    if (wait_s) *wait_s = kissRateSecs(wait_ms);
    return v;
}

static inline void kissRateCharge(KissRate& s, uint32_t now, uint32_t airtime_ms, uint32_t key)
{
    if (kissRateWindowExpired(s, now)) {
        s.window_start_ms = now;
        s.airtime_used_ms = 0;
    }
    s.airtime_used_ms += airtime_ms;
    s.last_ms = now;
    s.has_last = true;
    s.accepted++;

    KissRateRetry* r = kissRateFind(s, now, key);
    if (r) { if (r->count < 255) r->count++; return; }
    // free or expired slot first, else the oldest
    int pick = -1;
    uint32_t oldest_age = 0;
    for (int i = 0; i < KISS_RETRY_SLOTS; i++) {
        uint32_t age = (uint32_t)(now - s.retry[i].first_ms);
        if (!s.retry[i].count || age >= KISS_RETRY_WINDOW_MS) { pick = i; break; }
        if (pick < 0 || age > oldest_age) { pick = i; oldest_age = age; }
    }
    s.retry[pick].key = key;
    s.retry[pick].first_ms = now;
    s.retry[pick].count = 1;
}

// P5: retry-cap key = FNV-1a over a tag byte, the addressee (may be empty), 0xFF, the text
// (without "{nn") and the client message number (empty when none): same text with a new nn is a new key.
static inline uint32_t kissRateKey(char tag, const char* addr, const char* text, const char* nn)
{
    uint32_t h = 2166136261UL;
    h = (h ^ (uint8_t)tag) * 16777619UL;
    for (const char* c = addr; c && *c; c++) h = (h ^ (uint8_t)*c) * 16777619UL;
    h = (h ^ 0xFFu) * 16777619UL;
    for (const char* c = text; c && *c; c++) h = (h ^ (uint8_t)*c) * 16777619UL;
    h = (h ^ 0xFEu) * 16777619UL;   // separates the text from the client message number
    for (const char* c = nn; c && *c; c++) h = (h ^ (uint8_t)*c) * 16777619UL;
    return h;
}

// ---- TX-result codes (KISS port 15) and their mapping, shared with kiss_functions.cpp ----
// KISS_TYPE_TXRES payload: [status] (+ [msg_id: 4 B LE] when status == OK)
//                          (+ [wait_s: 2 B LE] for 0x05/0x06/0x07 when a retry-after is known, KISS-RATE-01)
#define KISS_TXRES_OK         0x01   // accepted, queued for LoRa TX
#define KISS_TXRES_BADCALL    0x02   // rejected: src base call != node call
#define KISS_TXRES_TXOFF      0x03   // rejected: --kiss tx off
#define KISS_TXRES_BADFRAME   0x04   // rejected: unparseable / unsupported payload
#define KISS_TXRES_RATELIMIT  0x05   // rejected: 8/s cap or the minimum interval between frames
#define KISS_TXRES_BUSY       0x06   // rejected: user traffic waiting / backpressure / pool refused or dropped it
#define KISS_TXRES_BUDGET     0x07   // rejected: airtime budget of the window used up
#define KISS_TXRES_RETRYCAP   0x08   // rejected: same frame seen too often (retry cap)

// Refusal verdict -> TX-result code; KR_OK is no refusal and maps to 0.
static inline uint8_t kissRateVerdictCode(KissRateVerdictT v)
{
    switch (v) {
        case KR_INTERVAL: return KISS_TXRES_RATELIMIT;
        case KR_BUSY:     return KISS_TXRES_BUSY;
        case KR_BUDGET:   return KISS_TXRES_BUDGET;
        case KR_RETRYCAP: return KISS_TXRES_RETRYCAP;
        default:          return 0;
    }
}

// sendMessage() result (BpSendResult, backpressure.h) -> TX-result code.
// BP_SEND_OK (and any value the glue does not know) falls through to KISS_TXRES_OK:
// the final result frame is still decided by the msg_id the send handed back.
static inline uint8_t kissRateSendResultCode(int sres)
{
    if (sres == BP_SEND_REFUSED || sres == BP_SEND_DROPPED) return KISS_TXRES_BUSY;   // pool refused/dropped: busy, not a bad frame
    if (sres == BP_SEND_INVALID) return KISS_TXRES_BADFRAME;
    return KISS_TXRES_OK;
}

// Encode the KISS_TYPE_TXRES payload into out[7]; returns the length.
// msg_id (4 B LE) only for OK; wait_s (2 B LE) only for 0x05/0x06/0x07 and only when > 0.
static inline size_t kissTxResEncode(uint8_t* out, uint8_t status, uint32_t msg_id, uint16_t wait_s)
{
    out[0] = status;
    if (status == KISS_TXRES_OK) {
        out[1] = (uint8_t)(msg_id & 0xFF);
        out[2] = (uint8_t)((msg_id >> 8) & 0xFF);
        out[3] = (uint8_t)((msg_id >> 16) & 0xFF);
        out[4] = (uint8_t)((msg_id >> 24) & 0xFF);
        return 5;
    }
    if (wait_s > 0 && (status == KISS_TXRES_RATELIMIT || status == KISS_TXRES_BUSY || status == KISS_TXRES_BUDGET)) {
        out[1] = (uint8_t)(wait_s & 0xFF);
        out[2] = (uint8_t)((wait_s >> 8) & 0xFF);
        return 3;
    }
    return 1;
}
