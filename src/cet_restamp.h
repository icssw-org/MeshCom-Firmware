// cet_restamp.h -- CET-RESTAMP-01 (upstream #1340, Option B): a transmitter with NTP or GPS-with-fix
// overwrites the 19 time characters of a {CET} text in its TX copy with its own time at the end of
// the airtime, and recomputes the FCS. Pure, header-only, no Arduino includes. 0 bytes change on air;
// the msg_id stays, so dedup (by msg_id) still sees one beacon.
// Concept: docs/concept-cet-restamp-01-20261116.md.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "cet_age.h"          // cetParsePayload(), cetEpochFromFields()
#include "time_rank.h"        // TR_NTP, TR_GPS
#include "pn_retry.h"         // pnFrameFcsOffset(): FCS field of a TX frame

// Frame check sequence: the plain byte sum of frame[0..n), the same sum the RX check in decodeAPRS() builds.
static inline unsigned int cetFcsSum(const uint8_t *buf, uint16_t n)
{
    unsigned int sum = 0;
    for (uint16_t i = 0; i < n; i++)
        sum += (unsigned int)buf[i];
    return sum;
}

#ifndef GPS_NMEA_LATENCY_MS
// Time from the second edge a GPS time sentence names until the sentence is complete in the feed, in ms.
// Measured 2026-12-01 on DK5EN-92 (T-Beam, NEO module, 9600 baud) against the NTP ms anchor: 78 and
// 100-101 ms over two NTP anchors, so 90 +/- 12 ms; about 73 ms of it is the ~70-char RMC at 9600 baud.
#define GPS_NMEA_LATENCY_MS 90
#endif
#define GPS_STAMP_MAX_AGE_MS 10000   // no sentence for this long: no restamp (RAK getGPS() reads every ~3 s)
#define GPS_OFFSET_WINDOW_MS 15000   // earliest-arrival filter window (millis() drift inside: well under 1 ms)
#define GPS_STEP_RESET_MS 3000       // a sample this far below the best offset is a time step, not a read delay

#define CET_RESTAMP_PAYLOAD_LEN 24   // "{CET}" + "YYYY-MM-DD hh:mm:ss"

// Restamp only from a time source that is accurate to a few ms: NTP, or GPS with a fix. Never RTC,
// phone, manual or {CET}-derived time (rank CET/NONE). `clock_set` = node_date_* was ever set.
static inline bool cetRestampAllowed(int time_rank, bool gps_fix, bool clock_set)
{
    if(!clock_set) return false;
    return time_rank == (int)TR_NTP || (time_rank == (int)TR_GPS && gps_fix);
}

// Days since 1970-01-01 -> civil date (Howard Hinnant, civil_from_days).
static inline void cetCivilFromDays(int32_t z, int32_t *y, uint32_t *m, uint32_t *d)
{
    z += 719468;
    const int32_t era = (z >= 0 ? z : z - 146096) / 146097;
    const uint32_t doe = (uint32_t)(z - era * 146097);
    const uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const uint32_t mp = (5 * doy + 2) / 153;
    *d = doy - (153 * mp + 2) / 5 + 1;
    *m = mp < 10 ? mp + 3 : mp - 9;
    *y = (int32_t)yoe + era * 400 + (*m <= 2);
}

// Rewrites the time of a {CET} text frame in place to round(utc_ms + airtime_ms) (whole seconds, UTC,
// .500 rounds up) and recomputes the FCS. `frame` as cetFindInFrame(): [0]=0x3A, ... "SRC>DEST:" then
// the payload, 0x00, HW, MOD, FCS(2). Returns true when rewritten; on false the frame is untouched
// (not a {CET} text, "{CET}<", unparsable or wrong payload length, no FCS field, result outside
// 2024..2099). `old_utc`, if given, receives the stamp that was replaced.
static inline bool cetRestampFrame(uint8_t *frame, uint16_t len, uint64_t utc_ms, uint32_t airtime_ms,
                                   uint32_t *old_utc = NULL)
{
    if(frame == NULL || len < 8 || frame[0] != 0x3A) return false;
    uint16_t colon = 0;
    for(uint16_t i = 6; i < len; i++)
        if(frame[i] == ':') { colon = i; break; }
    if(colon == 0) return false;
    const uint16_t p = (uint16_t)(colon + 1);
    if((uint32_t)p + CET_RESTAMP_PAYLOAD_LEN > len) return false;
    uint32_t old = 0;
    if(!cetParsePayload((const char *)frame + p, CET_RESTAMP_PAYLOAD_LEN, &old)) return false;

    const int fcs_off = pnFrameFcsOffset(frame, len);
    if(fcs_off < 0) return false;
    // payload must end exactly at the 0x00 that precedes HW, MOD and FCS
    if(fcs_off != (int)p + CET_RESTAMP_PAYLOAD_LEN + 3) return false;

    const uint64_t t = (utc_ms + (uint64_t)airtime_ms + 500u) / 1000u;
    const int32_t days = (int32_t)(t / 86400u);
    const uint32_t sod = (uint32_t)(t % 86400u);
    int32_t y; uint32_t mo, d;
    cetCivilFromDays(days, &y, &mo, &d);
    if(y < 2024 || y > 2099) return false;

    char *w = (char *)frame + p + 5;
    const uint32_t v[6] = {(uint32_t)y, mo, d, sod / 3600u, (sod / 60u) % 60u, sod % 60u};
    w[0] = (char)('0' + v[0] / 1000); w[1] = (char)('0' + (v[0] / 100) % 10);
    w[2] = (char)('0' + (v[0] / 10) % 10); w[3] = (char)('0' + v[0] % 10);
    w[4] = '-'; w[5] = (char)('0' + v[1] / 10); w[6] = (char)('0' + v[1] % 10);
    w[7] = '-'; w[8] = (char)('0' + v[2] / 10); w[9] = (char)('0' + v[2] % 10);
    w[10] = ' '; w[11] = (char)('0' + v[3] / 10); w[12] = (char)('0' + v[3] % 10);
    w[13] = ':'; w[14] = (char)('0' + v[4] / 10); w[15] = (char)('0' + v[4] % 10);
    w[16] = ':'; w[17] = (char)('0' + v[5] / 10); w[18] = (char)('0' + v[5] % 10);

    const unsigned int sum = cetFcsSum(frame, (uint16_t)fcs_off);
    frame[fcs_off] = (uint8_t)((sum >> 8) & 0xFF);
    frame[fcs_off + 1] = (uint8_t)(sum & 0xFF);
    if(old_utc) *old_utc = old;
    return true;
}

// ---- time source for the restamp: "now" in UTC ms ----

// GPS time stamp for the restamp, fed with every completed time sentence (WZ_GPS_Feed(), RAK getGPS()).
// A sentence is read some time after it arrived (loop pass, UART buffer), never before, so the pair read
// closest to its arrival has the LARGEST offset utc_ms - at_ms: an earliest-arrival filter keeps that pair
// per GPS_OFFSET_WINDOW_MS window and also uses the best of the previous window, so a late first sample of
// a new window cannot pull the time early. (utc_ms, at_ms) is the best pair of the current window.
struct GpsTimeStamp
{
    bool valid;
    uint64_t utc_ms;        // best pair, current window: UTC ms the sentence names
    uint32_t at_ms;         //   ... and the millis() it was read at
    uint32_t win_ms;        // millis() the current window started
    uint32_t last_ms;       // millis() of the last accepted sentence
    bool prev_valid;
    uint64_t prev_utc_ms;   // best pair of the previous window
    uint32_t prev_at_ms;
};

// true when pair 1 has the larger offset (utc - at) than pair 2; millis() wrap safe
static inline bool gpsPairBetter(uint64_t u1, uint32_t a1, uint64_t u2, uint32_t a2)
{
    return (int64_t)(u1 - u2) - (int64_t)(int32_t)(a1 - a2) > 0;
}

// Records a completed time sentence. `time_value` is TinyGPS time.value() = hhmmsscc. Refused (state
// untouched, false): out-of-range fields, year outside 2024..2099, and the first 2 s of a UTC day (a GGA
// there can come with yesterday's date from the RMC before it). True: the sentence counted as a sample.
static inline bool gpsStampFromSentence(GpsTimeStamp *st, uint32_t year, uint32_t month, uint32_t day,
                                        uint32_t time_value, uint32_t now_ms)
{
    if(st == NULL) return false;
    const uint32_t h = time_value / 1000000u, mi = (time_value / 10000u) % 100u;
    const uint32_t s = (time_value / 100u) % 100u, cs = time_value % 100u;
    if(h > 23 || mi > 59 || s > 59) return false;
    if(h == 0 && mi == 0 && s < 2) return false;
    uint32_t epoch = 0;
    if(!cetEpochFromFields(year, month, day, h, mi, s, &epoch)) return false;
    const uint64_t utc_ms = (uint64_t)epoch * 1000u + cs * 10u;
    if(!st->valid)
    {
        st->valid = true; st->prev_valid = false;
        st->utc_ms = utc_ms; st->at_ms = now_ms; st->win_ms = now_ms;
    }
    else if(gpsPairBetter(st->utc_ms, st->at_ms + GPS_STEP_RESET_MS, utc_ms, now_ms))
    {
        // offset below the best by more than GPS_STEP_RESET_MS: the receiver's time stepped back (leap
        // seconds at cold start, fix loss), not a read delay; start over so the old time does not linger
        st->prev_valid = false;
        st->utc_ms = utc_ms; st->at_ms = now_ms; st->win_ms = now_ms;
    }
    else if((uint32_t)(now_ms - st->win_ms) >= GPS_OFFSET_WINDOW_MS)
    {
        // new window; the old best stays usable only if the old window was not a long gap ago
        st->prev_valid = (uint32_t)(now_ms - st->win_ms) < 2u * GPS_OFFSET_WINDOW_MS;
        st->prev_utc_ms = st->utc_ms; st->prev_at_ms = st->at_ms;
        st->utc_ms = utc_ms; st->at_ms = now_ms; st->win_ms = now_ms;
    }
    else if(gpsPairBetter(utc_ms, now_ms, st->utc_ms, st->at_ms))
    {
        st->utc_ms = utc_ms; st->at_ms = now_ms;
    }
    st->last_ms = now_ms;
    return true;
}

// UTC ms now: best pair (current or previous window) + latency + its age. The sentence is written AFTER the
// second edge it names, so the real time is later than the named time by the latency: the latency is added.
// Needs a fix and a sentence within GPS_STAMP_MAX_AGE_MS; millis() wrap safe. False: out untouched.
static inline bool gpsStampNowMs(const GpsTimeStamp *st, bool fix, uint32_t now_ms, uint32_t latency_ms,
                                 uint64_t *out)
{
    if(st == NULL || out == NULL || !st->valid || !fix) return false;
    if((uint32_t)(now_ms - st->last_ms) > GPS_STAMP_MAX_AGE_MS) return false;
    uint64_t u = st->utc_ms;
    uint32_t a = st->at_ms;
    if(st->prev_valid && gpsPairBetter(st->prev_utc_ms, st->prev_at_ms, u, a)) { u = st->prev_utc_ms; a = st->prev_at_ms; }
    *out = u + latency_ms + (uint32_t)(now_ms - a);
    return true;
}

// Firmware side (gps_functions.cpp for ENABLE_GPS, nrf52_main.cpp for ENABLE_RAK_GPS): UTC ms from the
// board's stamp, GPS_NMEA_LATENCY_MS applied.
bool gpsNowUtcMs(uint64_t *out);

// Time for the restamp: NTP first, else GPS, else none. Only for ranks NTP and GPS (the same gate as
// cetRestampAllowed(), whose rank this takes); `*_ok` say the source delivered a value just now.
static inline bool cetRestampNowMs(int time_rank, bool ntp_ok, uint64_t ntp_ms, bool gps_ok, uint64_t gps_ms,
                                   uint64_t *out)
{
    if(out == NULL) return false;
    if(time_rank != (int)TR_NTP && time_rank != (int)TR_GPS) return false;
    if(ntp_ok) { *out = ntp_ms; return true; }
    if(gps_ok) { *out = gps_ms; return true; }
    return false;
}
