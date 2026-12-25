// AppLink login/session log lines (APPLINK-LOG-01, `--applinkdebug on`): app.state and app.auth_fail.
// The glue calls these only while bAPPLINKDEBUG is set. Shared by ESP32 and nRF52.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include <mesh_log.h>
#include "applink_auth.h"

#define APPLINK_LOG_COALESCE_MS 10000  // refusals inside this window after a printed one are only counted

static inline void alLogLoginOk(const char *ip)
{
    mlog('I', "app.state to=auth if=lan ip=%s", ip);
}

static inline void alLogLoginFail(const char *ip)
{
    mlog('W', "app.auth_fail why=bad_pw ip=%s", ip);
}

static inline void alLogLockout(const char *ip, bool global)
{
    if (global)
        mlog('W', "app.auth_fail why=lockout wait_s=%u n=%u",
             (unsigned)(APPLINK_LOCK_MS / 1000), (unsigned)APPLINK_LOCK_GLOBAL_FAILS);
    else
        mlog('W', "app.auth_fail why=lockout ip=%s wait_s=%u n=%u", ip,
             (unsigned)(APPLINK_LOCK_MS / 1000), (unsigned)APPLINK_LOCK_FAILS);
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

static inline void alLogRefusedLocked(AlRefuseLog *r, const char *ip, uint32_t ms_left, uint32_t now_ms)
{
    if (r->have && (uint32_t)(now_ms - r->last_ms) < APPLINK_LOG_COALESCE_MS)
    {
        if (r->skipped < 0xFFFF)
            r->skipped++;
        return;
    }
    const unsigned wait_s = (unsigned)((ms_left + 999) / 1000);
    if (r->skipped)
        mlog('W', "app.auth_fail why=locked ip=%s wait_s=%u n=%u", ip, wait_s, (unsigned)r->skipped);
    else
        mlog('W', "app.auth_fail why=locked ip=%s wait_s=%u", ip, wait_s);
    r->have = true;
    r->last_ms = now_ms;
    r->skipped = 0;
}

static inline void alLogRefusedDisabled(const char *ip)
{
    mlog('W', "app.auth_fail why=no_pw ip=%s", ip);
}

// new_lan_ip NULL = taken over by the BLE phone
static inline void alLogTakeover(const char *old_ip, const char *new_lan_ip)
{
    if (new_lan_ip)
        mlog('I', "app.state to=taken if=lan ip=%s by=%s", old_ip, new_lan_ip);
    else
        mlog('I', "app.state to=taken if=lan by=ble ip=%s", old_ip);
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

static inline void alLogClosed(const char *ip, uint16_t code)
{
    const char *w = alCloseWord(code);
    if (w)
        mlog('I', "app.state to=down if=lan ip=%s code=%u why=%s", ip, (unsigned)code, w);
    else
        mlog('I', "app.state to=down if=lan ip=%s code=%u", ip, (unsigned)code);
}
