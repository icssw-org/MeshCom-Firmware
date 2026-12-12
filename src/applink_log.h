// AppLink login/session log lines (APPLINK-LOG-01, `--applinkdebug on`). Pure formatters, Arduino-free:
// the glue prints the result with Serial.printf("%s\n", ...) only while bAPPLINKDEBUG is set.
// Every formatter writes a terminated string into out[n] and returns its length (0 when n == 0).
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "applink_auth.h"

#define APPLINK_LOG_COALESCE_MS 10000  // refusals inside this window after a printed one are only counted

static inline size_t alLogFin(char *out, size_t n, int w)
{
    if (!out || n == 0)
        return 0;
    if (w < 0)
    {
        out[0] = 0;
        return 0;
    }
    return (size_t)w < n ? (size_t)w : n - 1;
}

static inline size_t alLogLoginOk(char *out, size_t n, const char *ip)
{
    return alLogFin(out, n, snprintf(out, n, "[APPLINK] login ok from %s", ip));
}

static inline size_t alLogLoginFail(char *out, size_t n, const char *ip)
{
    return alLogFin(out, n, snprintf(out, n, "[APPLINK] login failed from %s (wrong password)", ip));
}

static inline size_t alLogLockout(char *out, size_t n, const char *ip, bool global)
{
    if (global)
        return alLogFin(out, n, snprintf(out, n, "[APPLINK] lockout all addresses for %u s (%u failures)",
                                         (unsigned)(APPLINK_LOCK_MS / 1000), (unsigned)APPLINK_LOCK_GLOBAL_FAILS));
    return alLogFin(out, n, snprintf(out, n, "[APPLINK] lockout %s for %u s (%u failures)", ip,
                                     (unsigned)(APPLINK_LOCK_MS / 1000), (unsigned)APPLINK_LOCK_FAILS));
}

// first refusal prints, further ones within APPLINK_LOG_COALESCE_MS are counted into the next printed line
struct AlRefuseLog
{
    uint32_t last_ms;
    uint16_t skipped;
    bool have;
};

static inline void alRefuseLogInit(AlRefuseLog *r)
{
    r->last_ms = 0;
    r->skipped = 0;
    r->have = false;
}

// returns 0 (nothing to print) while coalescing
static inline size_t alLogRefusedLocked(char *out, size_t n, AlRefuseLog *r, const char *ip, uint32_t ms_left,
                                        uint32_t now_ms)
{
    if (r->have && (uint32_t)(now_ms - r->last_ms) < APPLINK_LOG_COALESCE_MS)
    {
        if (r->skipped < 0xFFFF)
            r->skipped++;
        if (out && n)
            out[0] = 0;
        return 0;
    }
    int w = snprintf(out, n, "[APPLINK] login refused from %s: locked, %u s left", ip, (unsigned)((ms_left + 999) / 1000));
    if (r->skipped && w > 0 && (size_t)w < n)
        w += snprintf(out + w, n - (size_t)w, " (+%u refused since last line)", (unsigned)r->skipped);
    r->have = true;
    r->last_ms = now_ms;
    r->skipped = 0;
    return alLogFin(out, n, w);
}

static inline size_t alLogRefusedDisabled(char *out, size_t n, const char *ip)
{
    return alLogFin(out, n, snprintf(out, n, "[APPLINK] login refused from %s: no password set", ip));
}

// new_lan_ip NULL = taken over by the BLE phone
static inline size_t alLogTakeover(char *out, size_t n, const char *old_ip, const char *new_lan_ip)
{
    if (new_lan_ip)
        return alLogFin(out, n, snprintf(out, n, "[APPLINK] session %s taken over by LAN %s", old_ip, new_lan_ip));
    return alLogFin(out, n, snprintf(out, n, "[APPLINK] session %s taken over by BLE", old_ip));
}

static inline const char *alCloseWord(uint16_t code)
{
    switch (code)
    {
    case 4409: return "takeover";
    case 4401: return "auth";
    case 4403: return "passwd";
    case 4429: return "locked";
    default: return NULL;
    }
}

static inline size_t alLogClosed(char *out, size_t n, const char *ip, uint16_t code)
{
    const char *w = alCloseWord(code);
    if (w)
        return alLogFin(out, n, snprintf(out, n, "[APPLINK] session closed %s (%u %s)", ip, (unsigned)code, w));
    return alLogFin(out, n, snprintf(out, n, "[APPLINK] session closed %s (%u)", ip, (unsigned)code));
}
