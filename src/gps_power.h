#ifndef _GPS_POWER_H_
#define _GPS_POWER_H_

// What `--gps off` can do on a board, without Arduino calls so the host tests can check it.

#include <stdint.h>
#include <stddef.h>

enum GpsOffState
{
    GPS_OFF_RUNS = 0,   // no way to switch the module, it keeps running
    GPS_OFF_ASLEEP,     // supplied, but in standby or backup
    GPS_OFF_CUT         // supply switched off
};

// cut: the supply was switched off. standbyPin: the board drives the L76K WAKEUP pin low.
// ublox: a u-blox was detected in this boot; ubloxQuiet: it stopped sending after the sleep command.
// A u-blox has no WAKEUP pin of that kind, so on a board with the pin only its own answer counts.
static inline GpsOffState gpsOffState(bool cut, bool standbyPin, bool ublox, bool ubloxQuiet)
{
    if (cut) return GPS_OFF_CUT;
    if (ublox) return ubloxQuiet ? GPS_OFF_ASLEEP : GPS_OFF_RUNS;
    return standbyPin ? GPS_OFF_ASLEEP : GPS_OFF_RUNS;
}

// Boot with GPS off: search the module, so it can be put to sleep again? Always where it is built in; an add-on only
// when the last --gps off put one to sleep and nothing else uses its two pins now.
struct GpsPins { int rx, tx; };
static inline bool gpsSearchAtBoot(bool builtIn, bool sleepMark, uint64_t claimed, GpsPins gps, bool softSerial, GpsPins ss)
{
    if (builtIn) return true;
    if (!sleepMark || (claimed & ((1ULL << gps.rx) | (1ULL << gps.tx))) != 0) return false;
    return !softSerial || (ss.rx != gps.rx && ss.rx != gps.tx && ss.tx != gps.rx && ss.tx != gps.tx);
}

// The mark stays after a search that heard the module but could not tell its type: one missed answer must not leave
// it running after every later restart. It goes when nothing was heard, or an L76K, which has no sleep command.
static inline bool gpsKeepSleepMark(bool asleep, bool heard, bool l76k)
{
    return asleep || (heard && !l76k);
}

// After the sleep command: GPS_QUIET_MS without a sentence = asleep. A sentence in the first GPS_BURST_MS was already on
// its way (about 260 ms at 38400 baud with GSV).
#define GPS_BURST_MS 500u
#define GPS_QUIET_MS 1800u
static inline bool gpsStillSends(char c, uint32_t since_ms)
{
    return c == '$' && since_ms > GPS_BURST_MS;
}

static inline const char *gpsOffText(GpsOffState state)
{
    if (state == GPS_OFF_CUT) return "GPS: module off";
    if (state == GPS_OFF_ASLEEP) return "GPS: module asleep";
    return "GPS: module runs on, this board cannot switch it";
}

// UBX-RXM-PMREQ, 16-byte form (version 0): duration 0 = until woken, flags backup | force, wake on an edge on
// UART RX. u-blox M10 SPG 5.10 interface description (UBX-21035062), 3.16.6:
// https://content.u-blox.com/sites/default/files/u-blox-M10-SPG-5.10_InterfaceDescription_UBX-21035062.pdf
// M8 takes the same form from protocol version 18 (UBX-13003221, 32.18.3). Older receivers ignore it.
#define GPS_PMREQ_LEN 24

static inline void gpsUbloxPmreq(uint8_t out[GPS_PMREQ_LEN])
{
    static const uint8_t body[GPS_PMREQ_LEN - 2] = {
        0xB5, 0x62, 0x02, 0x41, 16, 0,   // sync, class, id, length
        0, 0, 0, 0,                      // version 0, reserved
        0, 0, 0, 0,                      // duration ms
        0x06, 0, 0, 0,                   // flags
        0x08, 0, 0, 0                    // wakeupSources: uartrx
    };
    uint8_t a = 0, b = 0;
    for (size_t i = 0; i < sizeof(body); i++)
    {
        out[i] = body[i];
        if (i >= 2)                      // checksum runs from the class byte
        {
            a = (uint8_t)(a + body[i]);
            b = (uint8_t)(b + a);
        }
    }
    out[GPS_PMREQ_LEN - 2] = a;
    out[GPS_PMREQ_LEN - 1] = b;
}

#endif
