// AppLink login core (docs/applink-api-contract.md sections 3, 6, 8).
// Header-only, Arduino-free, no heap. Needs src/hmac_sha256.cpp linked.
#ifndef APPLINK_AUTH_H
#define APPLINK_AUTH_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>    // snprintf (alHwLabel)
#include <stdlib.h>   // calloc/free (alLockoutEnsure, alLockoutService)
#include <string.h>
#include "hmac_sha256.h"
#include "hex_digit.h"

#define APPLINK_NONCE_LEN 16
#define APPLINK_MAC_LABEL "MCAPPLINK1"
#define APPLINK_MAC_LABEL_LEN 10
#define APPLINK_LOGIN_TIMEOUT_MS 10000
#define APPLINK_HB_INTERVAL_MS 15000
#define APPLINK_SILENCE_MS 45000
#define APPLINK_LOCK_FAILS 5
#define APPLINK_LOCK_WINDOW_MS 60000
#define APPLINK_LOCK_MS 60000
#define APPLINK_LOCK_IPS 8           // tracked source addresses
#define APPLINK_LOCK_GLOBAL_FAILS 20 // failures from all addresses within the window lock every address
// capabilities announced in "ok" (contract 3.3 v1.1); one place, later waves append to it
#define APPLINK_CAPS_JSON "[\"bye\",\"status\"]"
// the same with the optional "resume" capability (history callbacks present)
#define APPLINK_CAPS_RESUME_JSON "[\"bye\",\"status\",\"resume\"]"

// key = password without trailing spaces (node_passwd is space padded); empty -> false
static inline bool alAuthExpectedMac(const char *password, const uint8_t nonce[APPLINK_NONCE_LEN], uint8_t out[32])
{
    if (!password || !nonce || !out)
        return false;
    size_t klen = strlen(password);
    while (klen > 0 && password[klen - 1] == ' ')
        klen--;
    if (klen == 0)
        return false;
    uint8_t msg[APPLINK_MAC_LABEL_LEN + APPLINK_NONCE_LEN];
    memcpy(msg, APPLINK_MAC_LABEL, APPLINK_MAC_LABEL_LEN);
    memcpy(msg + APPLINK_MAC_LABEL_LEN, nonce, APPLINK_NONCE_LEN);
    hmacSha256(reinterpret_cast<const uint8_t *>(password), klen, msg, sizeof(msg), out);
    return true;
}

// --- bounded JSON writer ------------------------------------------------------

struct AlW
{
    char *p;
    size_t cap;
    size_t n;
    bool bad;
};

static inline void alwCh(AlW *w, char c)
{
    if (w->n + 1 < w->cap)
        w->p[w->n] = c;
    else
        w->bad = true;
    w->n++;
}

static inline void alwStr(AlW *w, const char *s)
{
    while (s && *s)
        alwCh(w, *s++);
}

// JSON string body: escape " and \, drop control chars
static inline void alwEsc(AlW *w, const char *s)
{
    for (; s && *s; s++)
    {
        unsigned char c = (unsigned char)*s;
        if (c < 0x20 || c == 0x7f)
            continue;
        if (c == '"' || c == '\\')
            alwCh(w, '\\');
        alwCh(w, (char)c);
    }
}

static inline void alwUint(AlW *w, uint32_t v)
{
    char t[10];
    int i = 0;
    do
    {
        t[i++] = (char)('0' + v % 10);
        v /= 10;
    } while (v);
    while (i)
        alwCh(w, t[--i]);
}

static inline size_t alwEnd(AlW *w)
{
    if (w->bad || w->cap == 0)
    {
        if (w->cap)
            w->p[0] = 0;
        return 0;
    }
    w->p[w->n] = 0;
    return w->n;
}

// "hw" in the challenge: the board name the contract shows ("HELTEC_V3"), taken from the firmware's own table
// (nbrHardwareName(), the caller passes it in). Where the table has no name ("no info", empty) the board number
// is sent instead (operator decision 2026-11-21). Truncates to out_size; returns out.
static inline const char *alHwLabel(const char *name, unsigned hw, char *out, size_t out_size)
{
    if (!out || !out_size)
        return out;
    if (name && name[0] && strcmp(name, "no info") != 0)
        snprintf(out, out_size, "%s", name);
    else
        snprintf(out, out_size, "%u", hw);
    return out;
}

static inline size_t alAuthChallengeJson(const uint8_t nonce[APPLINK_NONCE_LEN], const char *call, const char *fw,
                                         const char *hw, char *out, size_t out_size)
{
    if (!out || !out_size || !nonce)
        return 0;
    AlW w = {out, out_size, 0, false};
    char hex[2 * APPLINK_NONCE_LEN + 1];
    hexLower(nonce, APPLINK_NONCE_LEN, hex);
    alwStr(&w, "{\"t\":\"chal\",\"v\":2,\"nonce\":\"");
    alwStr(&w, hex);
    alwStr(&w, "\",\"call\":\"");
    alwEsc(&w, call);
    alwStr(&w, "\",\"fw\":\"");
    alwEsc(&w, fw);
    alwStr(&w, "\",\"hw\":\"");
    alwEsc(&w, hw);
    alwStr(&w, "\"}");
    return alwEnd(&w);
}

// boot_id 0 = omit "boot"; resume = announce the "resume" capability
static inline size_t alAuthOkJson(uint16_t mtu, uint32_t boot_id, bool resume, char *out, size_t out_size)
{
    if (!out || !out_size)
        return 0;
    AlW w = {out, out_size, 0, false};
    alwStr(&w, "{\"t\":\"ok\",\"mtu\":");
    alwUint(&w, mtu);
    alwStr(&w, resume ? ",\"caps\":" APPLINK_CAPS_RESUME_JSON : ",\"caps\":" APPLINK_CAPS_JSON);
    if (boot_id)
    {
        alwStr(&w, ",\"boot\":");
        alwUint(&w, boot_id);
    }
    alwCh(&w, '}');
    return alwEnd(&w);
}

// sequence tag in front of a data frame (resume mode) and the "frames lost" notice
static inline size_t alSqJson(uint32_t n, char *out, size_t out_size)
{
    if (!out || !out_size)
        return 0;
    AlW w = {out, out_size, 0, false};
    alwStr(&w, "{\"t\":\"sq\",\"n\":");
    alwUint(&w, n);
    alwCh(&w, '}');
    return alwEnd(&w);
}

static inline size_t alGapJson(uint32_t from, uint32_t to, char *out, size_t out_size)
{
    if (!out || !out_size)
        return 0;
    AlW w = {out, out_size, 0, false};
    alwStr(&w, "{\"t\":\"gap\",\"from\":");
    alwUint(&w, from);
    alwStr(&w, ",\"to\":");
    alwUint(&w, to);
    alwCh(&w, '}');
    return alwEnd(&w);
}

static inline size_t alAuthErrJson(const char *code, char *out, size_t out_size)
{
    if (!out || !out_size)
        return 0;
    AlW w = {out, out_size, 0, false};
    alwStr(&w, "{\"t\":\"err\",\"code\":\"");
    alwEsc(&w, code);
    alwStr(&w, "\"}");
    return alwEnd(&w);
}

static inline size_t alHbJson(char *out, size_t out_size)
{
    if (!out || !out_size)
        return 0;
    AlW w = {out, out_size, 0, false};
    alwStr(&w, "{\"t\":\"hb\"}");
    return alwEnd(&w);
}

// back_s > 0: "back" (seconds until the node is reachable again); by / by_ip NULL: field omitted
static inline size_t alByeJson(const char *reason, uint16_t back_s, const char *by, const char *by_ip, char *out,
                               size_t out_size)
{
    if (!out || !out_size)
        return 0;
    AlW w = {out, out_size, 0, false};
    alwStr(&w, "{\"t\":\"bye\",\"reason\":\"");
    alwEsc(&w, reason);
    alwCh(&w, '"');
    if (back_s)
    {
        alwStr(&w, ",\"back\":");
        alwUint(&w, back_s);
    }
    if (by)
    {
        alwStr(&w, ",\"by\":\"");
        alwEsc(&w, by);
        alwCh(&w, '"');
    }
    if (by_ip)
    {
        alwStr(&w, ",\"ip\":\"");
        alwEsc(&w, by_ip);
        alwCh(&w, '"');
    }
    alwCh(&w, '}');
    return alwEnd(&w);
}

// --- control-frame scanner ----------------------------------------------------

enum AlCtl : uint8_t
{
    AL_CTL_BAD = 0,
    AL_CTL_UNKNOWN,
    AL_CTL_AUTH,
    AL_CTL_HB,
    AL_CTL_RESUME
};

static inline void alSkipWs(const char *j, size_t len, size_t *i)
{
    while (*i < len && (j[*i] == ' ' || j[*i] == '\t' || j[*i] == '\r' || j[*i] == '\n'))
        (*i)++;
}

// Scan a JSON string at j[*i] == '"'. Gives the raw span (escapes not decoded).
static inline bool alScanString(const char *j, size_t len, size_t *i, size_t *start, size_t *slen)
{
    if (*i >= len || j[*i] != '"')
        return false;
    size_t s = ++(*i);
    while (*i < len && j[*i] != '"')
    {
        if (j[*i] == '\\')
            (*i)++;
        (*i)++;
    }
    if (*i >= len)
        return false;
    *start = s;
    *slen = *i - s;
    (*i)++;
    return true;
}

static inline bool alSpanIs(const char *j, size_t start, size_t slen, const char *lit)
{
    size_t n = strlen(lit);
    return slen == n && memcmp(j + start, lit, n) == 0;
}

// Skip a non-string value (number, literal, nested object/array) to the next , or }
static inline bool alSkipValue(const char *j, size_t len, size_t *i)
{
    int depth = 0;
    while (*i < len)
    {
        char c = j[*i];
        if (c == '"')
        {
            size_t a, b;
            if (!alScanString(j, len, i, &a, &b))
                return false;
            continue;
        }
        if (c == '{' || c == '[')
            depth++;
        else if (c == '}' || c == ']')
        {
            if (depth == 0)
                return true;
            depth--;
        }
        else if (c == ',' && depth == 0)
            return true;
        (*i)++;
    }
    return false;
}

// unsigned decimal at j[*i] up to , } or whitespace; false on sign, fraction, exponent, overflow, no digit
static inline bool alScanUint32(const char *j, size_t len, size_t *i, uint32_t *out)
{
    uint64_t v = 0;
    size_t d = 0;
    while (*i < len && j[*i] >= '0' && j[*i] <= '9')
    {
        v = v * 10 + (uint64_t)(j[*i] - '0');
        if (v > 0xFFFFFFFFull)
            return false;
        (*i)++;
        d++;
    }
    if (!d)
        return false;
    if (*i < len && j[*i] != ',' && j[*i] != '}' && j[*i] != ' ' && j[*i] != '\t' && j[*i] != '\r' && j[*i] != '\n')
        return false;
    *out = (uint32_t)v;
    return true;
}

// boot_out / last_out may be NULL; they are written only for AL_CTL_RESUME
static inline AlCtl alCtlParseEx(const char *json, size_t len, uint8_t mac_out[32], uint32_t *boot_out, uint32_t *last_out)
{
    if (!json || !len)
        return AL_CTL_BAD;
    size_t i = 0;
    alSkipWs(json, len, &i);
    if (i >= len || json[i] != '{')
        return AL_CTL_BAD;
    i++;

    bool have_t = false, t_auth = false, t_hb = false, t_resume = false;
    bool have_mac = false;
    bool have_boot = false, have_last = false;
    uint32_t rboot = 0, rlast = 0;
    uint8_t mac[32];

    alSkipWs(json, len, &i);
    if (i < len && json[i] == '}')
        return AL_CTL_BAD;
    for (;;)
    {
        size_t ks, kl;
        alSkipWs(json, len, &i);
        if (!alScanString(json, len, &i, &ks, &kl))
            return AL_CTL_BAD;
        alSkipWs(json, len, &i);
        if (i >= len || json[i] != ':')
            return AL_CTL_BAD;
        i++;
        alSkipWs(json, len, &i);
        if (i >= len)
            return AL_CTL_BAD;

        bool is_t = alSpanIs(json, ks, kl, "t");
        bool is_mac = alSpanIs(json, ks, kl, "mac");
        const bool is_boot = alSpanIs(json, ks, kl, "boot");
        const bool is_last = alSpanIs(json, ks, kl, "last");
        if (json[i] == '"')
        {
            size_t vs, vl;
            if (!alScanString(json, len, &i, &vs, &vl))
                return AL_CTL_BAD;
            if (is_t)
            {
                have_t = true;
                t_auth = alSpanIs(json, vs, vl, "auth");
                t_hb = alSpanIs(json, vs, vl, "hb");
                t_resume = alSpanIs(json, vs, vl, "resume");
            }
            else if (is_boot)
                have_boot = false;
            else if (is_last)
                have_last = false;
            else if (is_mac)
            {
                have_mac = false;
                if (vl == 64)
                {
                    have_mac = true;
                    for (size_t k = 0; k < 32; k++)
                    {
                        int hi = mcHexVal(json[vs + 2 * k]);
                        int lo = mcHexVal(json[vs + 2 * k + 1]);
                        if (hi < 0 || lo < 0)
                        {
                            have_mac = false;
                            break;
                        }
                        mac[k] = (uint8_t)((hi << 4) | lo);
                    }
                }
            }
        }
        else
        {
            if (is_t)
            {
                have_t = true;
                t_auth = t_hb = t_resume = false;
            }
            if (is_mac)
                have_mac = false;
            if (is_boot || is_last)
            {
                uint32_t v = 0;
                const size_t i0 = i;
                bool ok = alScanUint32(json, len, &i, &v);
                if (!ok)
                {
                    i = i0;  // not a clean uint32: skip it like any value, resume turns BAD below
                    if (!alSkipValue(json, len, &i))
                        return AL_CTL_BAD;
                }
                if (is_boot)
                    have_boot = ok, rboot = v;
                else
                    have_last = ok, rlast = v;
            }
            else if (!alSkipValue(json, len, &i))
                return AL_CTL_BAD;
        }
        alSkipWs(json, len, &i);
        if (i >= len)
            return AL_CTL_BAD;
        if (json[i] == ',')
        {
            i++;
            continue;
        }
        if (json[i] == '}')
            break;
        return AL_CTL_BAD;
    }

    if (!have_t)
        return AL_CTL_BAD;
    if (t_hb)
        return AL_CTL_HB;
    if (t_resume)
    {
        if (!have_boot || !have_last)
            return AL_CTL_BAD;
        if (boot_out)
            *boot_out = rboot;
        if (last_out)
            *last_out = rlast;
        return AL_CTL_RESUME;
    }
    if (t_auth)
    {
        if (!have_mac || !mac_out)
            return AL_CTL_BAD;
        memcpy(mac_out, mac, 32);
        return AL_CTL_AUTH;
    }
    return AL_CTL_UNKNOWN;
}

static inline AlCtl alCtlParse(const char *json, size_t len, uint8_t mac_out[32])
{
    return alCtlParseEx(json, len, mac_out, NULL, NULL);
}

static inline bool alAuthCheck(const uint8_t mac[32], const char *password, const uint8_t nonce[APPLINK_NONCE_LEN])
{
    uint8_t want[32];
    if (!mac || !alAuthExpectedMac(password, nonce, want))
        return false;
    return ctEqual(want, mac, 32);
}

// --- brute-force lockout ------------------------------------------------------
// Per source address (contract 8): APPLINK_LOCK_FAILS failures within APPLINK_LOCK_WINDOW_MS lock that address
// for APPLINK_LOCK_MS. Across all addresses APPLINK_LOCK_GLOBAL_FAILS failures within the window lock every
// address for APPLINK_LOCK_MS. Table of APPLINK_LOCK_IPS addresses; when full, the address whose last failure
// is the oldest is replaced. A successful login clears only its own address. The IP is an opaque uint32_t
// (0 = unknown, its own bucket). The lock starts at the failure that filled the list, so no separate lock
// timestamp is stored. About 280 bytes, heap block of both glues (alLockoutEnsure() with the connection
// memory, alLockoutService() frees it only when that is gone and the table is empty).

struct AlLockout
{
    uint32_t ip[APPLINK_LOCK_IPS];
    uint32_t fail_ms[APPLINK_LOCK_IPS][APPLINK_LOCK_FAILS];  // chronological, [n-1] newest
    uint8_t n[APPLINK_LOCK_IPS];                             // 0 = slot free
    uint32_t g_fail_ms[APPLINK_LOCK_GLOBAL_FAILS];
    uint8_t g_n;
};

static inline void alLockoutInit(AlLockout *l)
{
    memset(l, 0, sizeof(*l));
}

// One failure list: true = full and still inside the lock time. Otherwise forget what is outside the window.
// A failure is only ever compared against the 32-bit clock, so a stale entry looks fresh again after 2^32 ms
// (49.7 days); pruning on every poll (alLockoutActive runs on each connection attempt) keeps entries from
// surviving that long.
static inline bool alLockList(uint32_t *f, uint8_t *n, uint8_t cap, uint32_t now_ms)
{
    if (*n >= cap)
    {
        if ((uint32_t)(now_ms - f[*n - 1]) < APPLINK_LOCK_MS)
            return true;
        *n = 0;
        return false;
    }
    uint8_t k = 0;
    for (uint8_t i = 0; i < *n; i++)
        if ((uint32_t)(now_ms - f[i]) < APPLINK_LOCK_WINDOW_MS)
            f[k++] = f[i];
    *n = k;
    return false;
}

static inline int alLockoutFind(const AlLockout *l, uint32_t ip)
{
    for (int i = 0; i < APPLINK_LOCK_IPS; i++)
        if (l->n[i] && l->ip[i] == ip)
            return i;
    return -1;
}

// milliseconds left of a full list's lock (list known to be locked)
static inline uint32_t alLockLeft(const uint32_t *f, uint8_t n, uint32_t now_ms)
{
    return APPLINK_LOCK_MS - (uint32_t)(now_ms - f[n - 1]);
}

// prunes every list as a side effect
static inline uint32_t alLockoutRemainingMs(AlLockout *l, uint32_t ip, uint32_t now_ms)
{
    uint32_t left = 0;
    for (int i = 0; i < APPLINK_LOCK_IPS; i++)
        if (l->n[i] && alLockList(l->fail_ms[i], &l->n[i], APPLINK_LOCK_FAILS, now_ms) && l->ip[i] == ip)
            left = alLockLeft(l->fail_ms[i], l->n[i], now_ms);
    if (alLockList(l->g_fail_ms, &l->g_n, APPLINK_LOCK_GLOBAL_FAILS, now_ms))
    {
        uint32_t g = alLockLeft(l->g_fail_ms, l->g_n, now_ms);
        if (g > left)
            left = g;
    }
    return left;
}

// A2: prune without a connection attempt; the glue calls this every loop pass (alLockoutService) so no entry outlives 2^32 ms
static inline void alLockoutTick(AlLockout *l, uint32_t now_ms)
{
    (void)alLockoutRemainingMs(l, 0, now_ms);
}

// true when the table holds no failure at all (no per-address entry, no global one)
static inline bool alLockoutEmpty(const AlLockout *l)
{
    if (l->g_n)
        return false;
    for (int i = 0; i < APPLINK_LOCK_IPS; i++)
        if (l->n[i])
            return false;
    return true;
}

// Keep/free decision of the on-demand block (glue calls it every loop pass while the block exists): prunes,
// then true only when the connection memory is gone AND no entry is left. A locked address therefore
// survives a dropped network or AppLink switched off; a WiFi disturbance cannot reset the lock.
static inline bool alLockoutShouldFree(AlLockout *l, bool mem_present, uint32_t now_ms)
{
    alLockoutTick(l, now_ms);
    return !mem_present && alLockoutEmpty(l);
}

// The block exists afterwards (zeroed when new). An existing one is kept as it is: it may hold a lock.
static inline bool alLockoutEnsure(AlLockout **l)
{
    if (!*l)
        *l = (AlLockout *)calloc(1, sizeof(AlLockout));
    return *l != nullptr;
}

// Every loop pass, also while off or offline: prunes, and frees the block once alLockoutShouldFree() allows it.
static inline void alLockoutService(AlLockout **l, bool mem_present, uint32_t now_ms)
{
    if (*l && alLockoutShouldFree(*l, mem_present, now_ms))
    {
        free(*l);
        *l = nullptr;
    }
}

static inline bool alLockoutActive(AlLockout *l, uint32_t ip, uint32_t now_ms)
{
    return alLockoutRemainingMs(l, ip, now_ms) != 0;
}

static inline void alLockoutFail(AlLockout *l, uint32_t ip, uint32_t now_ms)
{
    if (alLockoutActive(l, ip, now_ms))
        return;
    int s = alLockoutFind(l, ip);
    if (s < 0)
    {
        // Replace the slot whose last failure is oldest, but never a locked slot while an unlocked one
        // exists: otherwise 8 fresh addresses would evict a locked IP and hand it new tries.
        uint32_t worst = 0;
        bool worst_locked = true;
        for (int i = 0; i < APPLINK_LOCK_IPS; i++)
        {
            if (!l->n[i])
            {
                s = i;
                break;
            }
            bool locked = l->n[i] >= APPLINK_LOCK_FAILS;  // lists are pruned by alLockoutActive above
            uint32_t age = (uint32_t)(now_ms - l->fail_ms[i][l->n[i] - 1]);
            if (s < 0 || (worst_locked && !locked) || (locked == worst_locked && age > worst))
            {
                s = i;
                worst = age;
                worst_locked = locked;
            }
        }
        l->ip[s] = ip;
        l->n[s] = 0;
    }
    l->fail_ms[s][l->n[s]++] = now_ms;
    l->g_fail_ms[l->g_n++] = now_ms;
}

static inline void alLockoutSuccess(AlLockout *l, uint32_t ip)
{
    int s = alLockoutFind(l, ip);
    if (s >= 0)
        l->n[s] = 0;
}

#endif // APPLINK_AUTH_H
