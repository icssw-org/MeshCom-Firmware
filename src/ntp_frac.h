// ntp_frac.h -- CET-RESTAMP-01: sub-second NTP time, pure arithmetic (no Arduino includes, host-tested in
// test/test_cet_restamp). NtpAsync keeps whole seconds for the rest of the firmware (getEpochTime());
// this is the extra millisecond view used only for the {CET} TX restamp.
#pragma once
#include <stdint.h>

// An NTP anchor older than this is not used for a restamp: the millis() drift since the reply would
// no longer be "a few ms", and the 49.7-day millis() wrap stays out of reach. The refresh runs every
// 15 min (nRF52: 60 min safety net), so a healthy client is always younger.
#define NTP_NOW_MAX_AGE_MS (65UL * 60UL * 1000UL)

// The reply is harvested once per loop pass, so the measured rtt includes the harvest delay and rtt/2
// would put the anchor early by half of it. A reply with a longer rtt does not refresh the ms anchor.
#define NTP_MS_MAX_RTT_MS 200u
static inline bool ntpRttUsable(uint32_t rtt_ms) { return rtt_ms <= NTP_MS_MAX_RTT_MS; }

// Transmit-timestamp fraction word (NTP packet bytes 44..47, big endian, units of 2^-32 s) -> ms,
// rounded to nearest. 0xFFFFFFFF gives 1000: callers add it to a ms count, so the carry is exact.
static inline uint32_t ntpFracToMs(uint32_t frac)
{
    return (uint32_t)((((uint64_t)frac * 1000u) + 0x80000000u) >> 32);
}

// Epoch ms (UTC, since 1970) at the moment the reply is read: server transmit time + the one-way path
// delay rtt/2 (rtt = request sent .. reply read, floor). Callers skip replies with an unknown send time.
static inline uint64_t ntpReplyEpochMs(uint32_t secs_since_1970, uint32_t frac, uint32_t rtt_ms)
{
    return (uint64_t)secs_since_1970 * 1000u + ntpFracToMs(frac) + (uint64_t)(rtt_ms / 2u);
}

// Now in epoch ms from the anchor (epoch_ms at the millis() value at_ms). millis() wrap safe.
// False (out untouched) without a time, without out, or when the anchor is older than NTP_NOW_MAX_AGE_MS.
static inline bool ntpNowMs(bool have_time, uint64_t epoch_ms, uint32_t at_ms, uint32_t now_ms, uint64_t *out)
{
    if(!have_time || out == 0) return false;
    const uint32_t age = (uint32_t)(now_ms - at_ms);
    if(age > NTP_NOW_MAX_AGE_MS) return false;
    *out = epoch_ms + age;
    return true;
}
