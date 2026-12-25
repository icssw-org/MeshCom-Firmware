// phone_gw_core.h -- gateway over the phone, the pure part: frame decode and encode,
// splitter, joiner, rate limit and the state machine of the relay. No Arduino, time passed in, wrap-safe uint32_t.
// Glue: src/phone_gw.cpp.
#ifndef PHONE_GW_CORE_H
#define PHONE_GW_CORE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "phone_frame.h"   // phoneGwInLen(), phoneGwOutOk(), PHONE_TYPE_GW

// The one compile switch of the feature. 0 = no code and no RAM. nRF52 sets it per board in variants/*/platformio.ini:
// on for the boards without Ethernet, off for the RAK4631 (no flash left).
#ifndef HAS_PHONE_GW
#if defined(NRF52_SERIES)
#define HAS_PHONE_GW 0
#else
#define HAS_PHONE_GW 1
#endif
#endif

// An own way (WiFi, cable) exists in this build. Without one there is nothing to watch, no time server and no way back.
#if !defined(NRF52_SERIES) || HAS_NRF_ETH
#define PGW_HAS_OWN_WAY 1
#else
#define PGW_HAS_OWN_WAY 0
#endif

#define PGW_OP_HELLO 0x01u
#define PGW_OP_STATE 0x02u
#define PGW_OP_DOWN 0x03u
#define PGW_OP_BYE 0x04u
#define PGW_OP_OPEN 0x81u
#define PGW_OP_CLOSE 0x82u
#define PGW_OP_UP 0x83u

#define PGW_CLOSE_OFF 0u
#define PGW_CLOSE_OWN_NET 1u
#define PGW_CLOSE_RESET 2u

#define PGW_UP_MAX 291u    // longest datagram to the server
#define PGW_DOWN_MAX 255u  // longest datagram from the server
#define PGW_PART_HDR 6u    // [0x47][len][op][session][number][part]
#define PGW_NAME_MAX 63u
#define PGW_MIN_MTU 100u
#define PGW_PARTS_MAX 4u

#define PGW_OWN_SILENT_MS (3UL * 60UL * 1000UL)
#define PGW_STATE_WAIT_MS (10UL * 1000UL)
#define PGW_STATE_WAIT_MAX_MS (5UL * 60UL * 1000UL)
#define PGW_REOPEN_MS (3UL * 60UL * 1000UL)
#define PGW_REOPEN_MAX_MS (15UL * 60UL * 1000UL)
#define PGW_CHECK_MS (10UL * 60UL * 1000UL)
#define PGW_CHECK_MAX_MS (60UL * 60UL * 1000UL)
#define PGW_KEEP_MS (30UL * 1000UL)          // the KEEP period of the own way (HEARTBEAT_INTERVAL)
#define PGW_STATE_KEEP_MIN_MS (10UL * 1000UL)
#define PGW_PART_TIMEOUT_MS (10UL * 1000UL)
#define PGW_RATE_PER_DGRAM_MS 200u           // 5 per second
#define PGW_RATE_BURST_MS 1000u              // burst of 5

// ---------------------------------------------------------------- frames

struct PgwIn
{
    uint8_t op;
    uint8_t version;      // HELLO
    uint8_t session;      // STATE, DOWN
    uint8_t state;        // STATE
    uint8_t ip[4];        // STATE
    uint8_t number, part; // DOWN
    const uint8_t *data;  // DOWN, points into the frame
    uint8_t dlen;
};

// App to node. false = not a frame to act on (unknown op, too short, lying length). Reads only buf[0..len).
static inline bool pgwDecode(const uint8_t *buf, size_t len, PgwIn *out)
{
    const size_t n = phoneGwInLen(buf, len);
    if (n == 0)
        return false;
    memset(out, 0, sizeof(*out));
    out->op = buf[2];
    switch (out->op)
    {
    case PGW_OP_HELLO:
        if (n < 4)
            return false;
        out->version = buf[3];   // an unknown version counts as 1
        return true;
    case PGW_OP_STATE:
        if (n < 9)
            return false;
        out->session = buf[3];
        out->state = buf[4];
        memcpy(out->ip, buf + 5, 4);
        return true;
    case PGW_OP_DOWN:
        if (n <= PGW_PART_HDR)
            return false;
        out->session = buf[3];
        out->number = buf[4];
        out->part = buf[5];
        out->data = buf + PGW_PART_HDR;
        out->dlen = (uint8_t)(n - PGW_PART_HDR);
        return true;
    case PGW_OP_BYE:
        return true;
    default:
        return false;
    }
}

// OPEN into out[PHONE_GW_MAX]; 0 when the name is empty or longer than 63.
static inline size_t pgwEncodeOpen(uint8_t *out, uint8_t session, uint16_t port, const char *name)
{
    const size_t nl = name ? strlen(name) : 0;
    if (nl == 0 || nl > PGW_NAME_MAX)
        return 0;
    const size_t n = 7 + nl;
    out[0] = PHONE_TYPE_GW;
    out[1] = (uint8_t)n;
    out[2] = PGW_OP_OPEN;
    out[3] = session;
    out[4] = (uint8_t)(port & 0xFFu);
    out[5] = (uint8_t)(port >> 8);
    out[6] = (uint8_t)nl;
    memcpy(out + 7, name, nl);
    return n;
}

static inline size_t pgwEncodeClose(uint8_t *out, uint8_t session, uint8_t reason)
{
    out[0] = PHONE_TYPE_GW;
    out[1] = 5;
    out[2] = PGW_OP_CLOSE;
    out[3] = session;
    out[4] = reason;
    return 5;
}

// ---------------------------------------------------------------- splitter (node to app)

struct PgwSplitter
{
    uint8_t buf[PGW_UP_MAX];
    uint16_t len, off;
    uint8_t chunk;    // data bytes of every part but the last
    uint8_t part, count;
    uint8_t number;   // of the datagram in hand
    uint8_t next;     // of the next datagram
};

static inline void pgwSplitReset(PgwSplitter *s)
{
    s->len = s->off = 0;
    s->part = s->count = 0;
    s->number = s->next = 0;
}

static inline bool pgwSplitBusy(const PgwSplitter *s) { return s->part < s->count; }

// false = busy, empty, too long, or the MTU needs more than 4 parts.
static inline bool pgwSplitStart(PgwSplitter *s, const uint8_t *data, size_t n, uint16_t mtu)
{
    if (pgwSplitBusy(s) || data == NULL || n == 0 || n > PGW_UP_MAX || mtu < PGW_MIN_MTU)
        return false;
    const size_t frame = (size_t)(mtu - 3) < PHONE_GW_MAX ? (size_t)(mtu - 3) : PHONE_GW_MAX;
    const size_t chunk = frame - PGW_PART_HDR;
    const size_t count = (n + chunk - 1) / chunk;
    if (count > PGW_PARTS_MAX)
        return false;
    memcpy(s->buf, data, n);
    s->len = (uint16_t)n;
    s->off = 0;
    s->chunk = (uint8_t)chunk;
    s->part = 0;
    s->count = (uint8_t)count;
    s->number = s->next++;
    return true;
}

// The next UP frame into out[PHONE_GW_MAX], 0 when nothing waits. pgwSplitAdvance() once the link's slot has it.
static inline size_t pgwSplitFrame(const PgwSplitter *s, uint8_t session, uint8_t *out)
{
    if (!pgwSplitBusy(s))
        return 0;
    const size_t left = (size_t)(s->len - s->off);
    const size_t d = left < s->chunk ? left : s->chunk;
    out[0] = PHONE_TYPE_GW;
    out[1] = (uint8_t)(PGW_PART_HDR + d);
    out[2] = PGW_OP_UP;
    out[3] = session;
    out[4] = s->number;
    out[5] = (uint8_t)((s->part << 4) | s->count);
    memcpy(out + PGW_PART_HDR, s->buf + s->off, d);
    return PGW_PART_HDR + d;
}

static inline void pgwSplitAdvance(PgwSplitter *s)
{
    if (!pgwSplitBusy(s))
        return;
    const size_t left = (size_t)(s->len - s->off);
    s->off = (uint16_t)(s->off + (left < s->chunk ? left : s->chunk));
    s->part++;
}

// ---------------------------------------------------------------- joiner (app to node)

struct PgwJoiner
{
    uint8_t buf[PGW_DOWN_MAX + 1];
    uint16_t len;
    uint8_t number, count, have;   // have > 0: a datagram is being assembled
    uint32_t lastMs;
    uint32_t dropped;              // datagrams given up
};

static inline void pgwJoinReset(PgwJoiner *j)
{
    j->len = 0;
    j->have = 0;
}

static inline void pgwJoinDrop(PgwJoiner *j)
{
    if (j->have)
        j->dropped++;
    pgwJoinReset(j);
}

static inline void pgwJoinTick(PgwJoiner *j, uint32_t now)
{
    if (j->have && (uint32_t)(now - j->lastMs) >= PGW_PART_TIMEOUT_MS)
        pgwJoinDrop(j);
}

// Length of the finished datagram in j->buf (the rest of buf is zero), or 0.
static inline size_t pgwJoinFeed(PgwJoiner *j, uint8_t number, uint8_t part, const uint8_t *data, size_t n, uint32_t now)
{
    const uint8_t index = (uint8_t)(part >> 4);
    const uint8_t count = (uint8_t)(part & 0x0F);
    pgwJoinTick(j, now);
    if (count == 0 || count > PGW_PARTS_MAX || index >= count || data == NULL || n == 0)
    {
        pgwJoinDrop(j);
        return 0;
    }
    if (index == 0)
    {
        pgwJoinDrop(j);   // whatever was in hand is over: another number, or a repeated first part
        j->number = number;
        j->count = count;
    }
    else if (!j->have || number != j->number || count != j->count || index != j->have)
    {
        pgwJoinDrop(j);
        return 0;
    }
    if ((size_t)j->len + n > PGW_DOWN_MAX)
    {
        j->dropped++;
        pgwJoinReset(j);
        return 0;
    }
    memcpy(j->buf + j->len, data, n);
    j->len = (uint16_t)(j->len + n);
    j->have++;
    j->lastMs = now;
    if (j->have < j->count)
        return 0;
    const size_t total = j->len;
    memset(j->buf + total, 0, sizeof(j->buf) - total);
    pgwJoinReset(j);
    return total;
}

// ---------------------------------------------------------------- rate limit

struct PgwRate
{
    uint32_t lastMs;
    uint16_t credit;   // milliseconds of budget
    uint32_t dropped;
};

static inline void pgwRateReset(PgwRate *r, uint32_t now)
{
    r->lastMs = now;
    r->credit = PGW_RATE_BURST_MS;
}

static inline bool pgwRateAllow(PgwRate *r, uint32_t now)
{
    const uint32_t gone = (uint32_t)(now - r->lastMs);
    r->lastMs = now;
    r->credit = gone >= (uint32_t)(PGW_RATE_BURST_MS - r->credit) ? PGW_RATE_BURST_MS : (uint16_t)(r->credit + gone);
    if (r->credit < PGW_RATE_PER_DGRAM_MS)
    {
        r->dropped++;
        return false;
    }
    r->credit = (uint16_t)(r->credit - PGW_RATE_PER_DGRAM_MS);
    return true;
}

// ---------------------------------------------------------------- state machine

enum PgwPhase : uint8_t
{
    PGW_CLOSED = 0,  // own way (or nothing)
    PGW_WAIT,        // OPEN out, no STATE yet: the own way, if there is one, goes on
    PGW_REFUSED,     // STATE 1..3, the app reports again by itself: the own way goes on
    PGW_UP           // STATE 0: a way to the server, the own way pauses
};

struct PgwInputs
{
    uint32_t now;
    bool gwOn;        // --gateway
    bool swOn;        // --gwphone
    bool codeSet;     // a Bluetooth code is set
    bool proven;      // this session has proven it
    bool ble;         // the session is a Bluetooth session
    bool regBlocked;  // gwRegBlocked()
    bool ownAddr;     // own address (WiFi, cable)
    uint16_t mtu;
    uint32_t ownRx;   // server frames over the own way, count
    uint32_t relayRx; // server frames over the relay, count
    uint32_t ntpRx;   // NTP replies on the own way, count
};

struct PgwOutputs
{
    bool sendOpen;
    bool sendClose;
    uint8_t closeReason;
    bool flushQueue;  // first STATE 0 after a login: empty the unsent frames
    bool askNtp;      // ask a time server over the own way
    bool sendKeep;    // over the relay
};

struct PgwState
{
    PgwPhase phase;
    uint8_t session;       // of the last OPEN, 0 never used after the first
    bool hello;
    bool bye;
    bool flushed;          // the queue was emptied after this login
    // own way
    bool hadAddr, ownDead;
    uint32_t ownSinceMs, ownRxSeen;
    // way back
    bool wasUp;            // this relay has reached the server way once
    bool probing;          // CLOSE after an NTP answer, the own server has not answered yet
    bool asked;
    uint32_t askRefMs, checkMs, ntpAtAsk;
    // OPEN and STATE
    bool openTaken;
    uint32_t openTakenMs, stateWaitMs;
    // STATE 0
    uint32_t relayRxSeen, relayRxMs, reopenMs;
    bool keepNow, stateKeepDone;
    uint32_t keepMs, stateKeepMs;
};

// Every accepted login, every code change and the end of a session.
static inline void pgwReset(PgwState *s)
{
    s->phase = PGW_CLOSED;
    s->hello = s->bye = s->flushed = false;
    s->probing = s->asked = s->wasUp = false;
    s->checkMs = PGW_CHECK_MS;
    s->stateWaitMs = PGW_STATE_WAIT_MS;
    s->reopenMs = PGW_REOPEN_MS;
    s->keepNow = s->stateKeepDone = false;
}

// seed: any random number, the first session number comes from it.
static inline void pgwInit(PgwState *s, uint32_t seed)
{
    memset(s, 0, sizeof(*s));
    s->session = (uint8_t)(seed % 255u);
    pgwReset(s);
}

static inline bool pgwMaySendUp(const PgwState *s) { return s->phase == PGW_UP; }
// Only one way sends KEEP (and drains the queue) at a time. An OPEN without STATE 0 does not stop the own way: a phone
// that never answers must not silence a gateway whose network is back.
static inline bool pgwOwnMayKeep(const PgwState *s) { return s->phase != PGW_UP; }
static inline bool pgwActive(const PgwState *s) { return s->phase != PGW_CLOSED; }

static inline void pgwOnHello(PgwState *s)
{
    s->hello = true;   // a HELLO while a relay is open changes nothing
    s->bye = false;
}

static inline void pgwOnBye(PgwState *s)
{
    s->hello = false;
    s->bye = true;
}

// The Bluetooth link took the OPEN frame: the wait for STATE starts.
static inline void pgwOpenTaken(PgwState *s, uint32_t now)
{
    if (s->phase != PGW_WAIT)
        return;
    s->openTaken = true;
    s->openTakenMs = now;
}

// true = the STATE belongs to the current session and was taken.
static inline bool pgwOnState(PgwState *s, uint8_t session, uint8_t state, uint32_t now)
{
    if (s->phase == PGW_CLOSED || session != s->session || state > 3)
        return false;
    s->openTaken = false;
    s->stateWaitMs = PGW_STATE_WAIT_MS;
    if (state != 0)
    {
        s->phase = PGW_REFUSED;
        return true;
    }
    s->relayRxMs = now;   // a new connection of the app: the server gets the full time to answer
    if (s->phase != PGW_UP)
    {
        s->phase = PGW_UP;
        s->wasUp = true;
        s->keepMs = now;
    }
    // KEEP at once, at most one per 10 s for this reason.
    if (!s->stateKeepDone || (uint32_t)(now - s->stateKeepMs) >= PGW_STATE_KEEP_MIN_MS)
    {
        s->keepNow = true;
        s->stateKeepDone = true;
        s->stateKeepMs = now;
    }
    return true;
}

static inline void pgwOpen(PgwState *s, PgwOutputs *o)
{
    s->session = s->session == 255 ? 1 : (uint8_t)(s->session + 1);
    s->phase = PGW_WAIT;
    s->openTaken = false;
    s->keepNow = false;
    o->sendOpen = true;
}

static inline void pgwClose(PgwState *s, PgwOutputs *o, uint8_t reason)
{
    s->phase = PGW_CLOSED;
    s->asked = false;
    s->keepNow = false;
    o->sendClose = true;
    o->closeReason = reason;
}

static inline void pgwTick(PgwState *s, const PgwInputs &in, PgwOutputs *o)
{
    memset(o, 0, sizeof(*o));
    const uint32_t now = in.now;
    const bool active = s->phase != PGW_CLOSED;

    // The own way is watched always, also while no session is there.
    const bool ownFrame = in.ownRx != s->ownRxSeen;
    s->ownRxSeen = in.ownRx;
    if (in.ownAddr && (ownFrame || !s->hadAddr))
    {
        s->ownSinceMs = now;
        s->ownDead = false;
    }
    else if (in.ownAddr && !s->ownDead && (uint32_t)(now - s->ownSinceMs) >= PGW_OWN_SILENT_MS)
        s->ownDead = true;   // latched: the age alone would wrap
    s->hadAddr = in.ownAddr;
    if (ownFrame && !active && s->probing)
    {
        s->probing = false;
        s->checkMs = PGW_CHECK_MS;
    }

    const bool relayFrame = in.relayRx != s->relayRxSeen;
    s->relayRxSeen = in.relayRx;

    const bool allowed = in.gwOn && in.swOn && in.codeSet && in.proven && in.ble && !in.regBlocked && in.mtu >= PGW_MIN_MTU && s->hello;
    if (!allowed)
    {
        if (active)
            pgwClose(s, o, (!in.gwOn || !in.swOn || !in.codeSet || s->bye) ? PGW_CLOSE_OFF : PGW_CLOSE_RESET);
        s->probing = false;
        return;
    }

    if (!active)
    {
        if (in.ownAddr && !s->ownDead)
            return;
        if (s->probing)
        {
            // the NTP answer promised more than the server held
            if (in.ownAddr)
                s->checkMs = s->checkMs >= PGW_CHECK_MAX_MS / 2 ? PGW_CHECK_MAX_MS : s->checkMs * 2;
            s->probing = false;
        }
        s->stateWaitMs = PGW_STATE_WAIT_MS;
        s->reopenMs = PGW_REOPEN_MS;
        s->askRefMs = now;
        s->asked = false;
        s->wasUp = false;
        pgwOpen(s, o);
        return;
    }

    if (s->phase != PGW_UP)
    {
        // the own way still works meanwhile: a server frame over it ends the attempt
        if (in.ownAddr && ownFrame)
        {
            s->checkMs = PGW_CHECK_MS;
            pgwClose(s, o, PGW_CLOSE_OWN_NET);
            return;
        }
        if (!s->wasUp)
            s->askRefMs = now;   // the pause to the first check starts with STATE 0
        if (s->phase == PGW_WAIT && s->openTaken && (uint32_t)(now - s->openTakenMs) >= s->stateWaitMs)
        {
            s->stateWaitMs = s->stateWaitMs >= PGW_STATE_WAIT_MAX_MS / 2 ? PGW_STATE_WAIT_MAX_MS : s->stateWaitMs * 2;
            pgwOpen(s, o);
        }
        return;
    }

    if (!s->flushed)
    {
        s->flushed = true;
        o->flushQueue = true;
    }

    // way back: the own way has an address, a time server proves that it reaches the internet
    if (!in.ownAddr)
        s->asked = false;
    else if (s->asked && in.ntpRx != s->ntpAtAsk)
    {
        pgwClose(s, o, PGW_CLOSE_OWN_NET);
        s->probing = true;
        s->ownSinceMs = now;
        s->ownDead = false;
        return;
    }
    else if ((uint32_t)(now - s->askRefMs) >= s->checkMs)
    {
        s->askRefMs = now;
        s->asked = true;
        s->ntpAtAsk = in.ntpRx;
        o->askNtp = true;
    }

    if (relayFrame)
    {
        s->relayRxMs = now;
        s->reopenMs = PGW_REOPEN_MS;
    }
    else if ((uint32_t)(now - s->relayRxMs) >= s->reopenMs)
    {
        // a silent server: a fresh socket and name lookup, 3, 6, 12, then every 15 min
        s->reopenMs = s->reopenMs >= PGW_REOPEN_MAX_MS / 2 ? PGW_REOPEN_MAX_MS : s->reopenMs * 2;
        s->stateWaitMs = PGW_STATE_WAIT_MS;
        pgwOpen(s, o);
        return;
    }

    if (s->keepNow || (uint32_t)(now - s->keepMs) >= PGW_KEEP_MS)
    {
        s->keepNow = false;
        s->keepMs = now;
        o->sendKeep = true;
    }
}

#endif
