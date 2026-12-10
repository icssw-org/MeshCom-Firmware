// #1395: pure rule for the console auto-reboot timer (rebootAuto): deadline, announce-once, seconds left.
// No Arduino includes; host-testable.
#pragma once
#include <stdint.h>

struct AutoRebootPlan
{
    uint32_t at_ms;   // new deadline (millis() based), never 0 (0 = not armed)
    bool announce;    // false only for a second arm on the same command line (same deadline within 1 s)
};

inline AutoRebootPlan autoRebootPlan(uint32_t prev_at_ms, uint32_t now_ms, uint32_t delay_ms)
{
    AutoRebootPlan p;
    p.at_ms = now_ms + delay_ms;
    if (p.at_ms == 0)
        p.at_ms = 1;
    p.announce = true;
    if (prev_at_ms != 0)
    {
        const int32_t d = (int32_t)(p.at_ms - prev_at_ms);
        if (d > -1000 && d < 1000)
            p.announce = false;
    }
    return p;
}

// whole seconds left, rounded up; 0 when not armed or already due (wrap-safe)
inline uint32_t autoRebootSecondsLeft(uint32_t at_ms, uint32_t now_ms)
{
    if (at_ms == 0)
        return 0;
    const int32_t d = (int32_t)(at_ms - now_ms);
    if (d <= 0)
        return 0;
    return ((uint32_t)d + 999u) / 1000u;
}

// The arm step of the glue: sets *deadline (last arm wins) and returns true when the caller prints the reboot text.
// "Once per line" is approximated as "within 1 s of the last announced deadline": two separate lines that arm the
// same delay less than 1 s apart, or a shorter delay that lands on the announced deadline, print once. The reboot
// time then equals the one already announced. Only an announced arm is remembered, so a silent arm (e.g. --setcall) never swallows a later announced one on the
// same line (--setcall X --setctry EU8).
inline bool autoRebootArm(uint32_t *deadline, uint32_t *announced_at, uint32_t now_ms, uint32_t delay_ms, bool announce)
{
    const AutoRebootPlan p = autoRebootPlan(*announced_at, now_ms, delay_ms);
    *deadline = p.at_ms;
    if (!announce || !p.announce)
        return false;
    *announced_at = p.at_ms;
    return true;
}
