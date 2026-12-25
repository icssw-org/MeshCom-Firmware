#pragma once

// LOG-FORMAT-01: when is a sys.clock line due? At boot once the time is known,
// after every clock change of more than a second and every hour. No Arduino
// include: tested natively.

#include <stdint.h>

#define CLOCK_LOG_EVERY_MS 3600000u

struct ClockLog
{
    bool     jumped;    // the clock was moved since the last line
    bool     said;      // a line was printed
    uint32_t last_ms;   // millis() of that line
};

// Ask before a set: does it move the clock by more than a second? old_epoch was
// counted up to start_ms, the clock has run on since (0 = never set).
// A set that only confirms the running clock (GPS, NTP, RTC set it all the time)
// is no change.
static inline void clockLogNoteSet(ClockLog &s, int64_t old_epoch, int64_t new_epoch, uint32_t start_ms,
                                   uint32_t now_ms)
{
    const int64_t running = old_epoch + (start_ms == 0 ? 0 : (int64_t)((now_ms - start_ms) / 1000u));
    const int64_t d = new_epoch - running;
    if(d > 1 || d < -1)
        s.jumped = true;
}

// One call per main loop pass. True: print the line now.
static inline bool clockLogDue(ClockLog &s, bool time_known, uint32_t now_ms)
{
    if(!time_known)
        return false;
    if(s.said && !s.jumped && now_ms - s.last_ms < CLOCK_LOG_EVERY_MS)
        return false;
    s.jumped = false;
    s.said = true;
    s.last_ms = now_ms;
    return true;
}

// cTimeSource as the word of the line: "{CET}" -> "cet", "NTP" -> "ntp".
static inline void clockLogSourceWord(char *out, unsigned size, const char *src)
{
    unsigned n = 0;
    for(const char *p = src; *p != 0 && n + 1 < size; p++)
    {
        const char c = *p;
        if(c >= 'A' && c <= 'Z')
            out[n++] = (char)(c - 'A' + 'a');
        else if((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))
            out[n++] = c;
    }
    out[n] = 0;
}
