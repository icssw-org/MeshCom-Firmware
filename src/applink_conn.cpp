// AppLink connection engine, see applink_conn.h.
#include "applink_conn.h"
#include <stdlib.h>   // malloc/free: handshake scratch
#include <string.h>

static void alFinish(AlConn *c, uint16_t code)
{
    // wasAuthed = the glue was told about the session. ALC_AUTHED alone is not enough: the state is
    // set before the "ok" flush, and a link that dies in that flush never reached onAuthed.
    bool was = c->announced;
    c->announced = false;
    c->state = ALC_IDLE;
    c->st.last_close = code;
    c->io.close(c->io.ctx);
    c->io.onClosed(c->io.ctx, was);
}

// false = connection dead (io.write returned -1)
static bool alFlush(AlConn *c)
{
    while (c->out_off < c->out_len)
    {
        int n = c->io.write(c->io.ctx, c->out + c->out_off, (size_t)(c->out_len - c->out_off));
        if (n < 0)
            return false;
        if (n == 0)
            break;
        size_t rem = (size_t)(c->out_len - c->out_off);
        c->out_off = (uint16_t)(c->out_off + ((size_t)n > rem ? rem : (size_t)n));
    }
    if (c->out_off >= c->out_len)
        c->out_off = c->out_len = 0;
    return true;
}

static size_t alFree(const AlConn *c)
{
    return APPLINK_OUT_BUF - (size_t)(c->out_len - c->out_off);
}

// make room at the tail by dropping the already sent head
static void alCompact(AlConn *c)
{
    if (c->out_off)
    {
        memmove(c->out, c->out + c->out_off, (size_t)(c->out_len - c->out_off));
        c->out_len = (uint16_t)(c->out_len - c->out_off);
        c->out_off = 0;
    }
}

// queue one complete encoded frame; false if it does not fit
static bool alQueueFrame(AlConn *c, uint8_t op, const uint8_t *payload, size_t len)
{
    alCompact(c);
    size_t n = alWsEncode(op, payload, len, c->out + c->out_len, APPLINK_OUT_BUF - c->out_len);
    if (!n)
        return false;
    c->out_len = (uint16_t)(c->out_len + n);
    return true;
}

static bool alQueueText(AlConn *c, const char *json, size_t len)
{
    return len && alQueueFrame(c, AL_OP_TEXT, (const uint8_t *)json, len);
}

static void alDead(AlConn *c)
{
    alFinish(c, 1006);
}

static inline size_t alEncLen(size_t len)
{
    return len + (len < 126 ? 2 : 4);
}

static inline bool alHasHistory(const AlConn *c)
{
    return c->io.history && c->io.histBounds;
}

// replay: queue as much as fits (gap message, then sq + frame pairs). One call per pump.
static void alReplayFill(AlConn *c)
{
    uint8_t buf[APPLINK_MAX_OUT];
    char t[48];
    for (;;)
    {
        if (c->pend_gap)
        {
            size_t n = alGapJson(c->gap_from, c->gap_to, t, sizeof(t));
            if (alEncLen(n) > alFree(c) || !alQueueText(c, t, n))
                return;
            c->pend_gap = false;
        }
        if (c->rp_next >= c->rp_end)
        {
            c->replay = false;
            return;
        }
        uint32_t seq = c->rp_next;
        uint16_t n = c->io.history(c->io.ctx, seq, buf, sizeof(buf));
        if (!n || n > sizeof(buf))
        {
            // evicted meanwhile: coalesce consecutive misses into one gap
            c->gap_from = c->gap_to = seq;
            c->pend_gap = true;
            c->rp_next = seq + 1;
            while (c->rp_next < c->rp_end)
            {
                uint16_t m = c->io.history(c->io.ctx, c->rp_next, buf, sizeof(buf));
                if (m && m <= sizeof(buf))
                    break;
                c->gap_to = c->rp_next++;
            }
            continue;
        }
        size_t sn = alSqJson(seq, t, sizeof(t));
        if (alEncLen(sn) + alEncLen(n) > alFree(c))
            return;  // next pump, once the socket drained
        alQueueText(c, t, sn);
        alQueueFrame(c, AL_OP_BIN, buf, n);
        c->st.frames_out++;
        c->rp_next = seq + 1;
    }
}

static void alResumeStart(AlConn *c, uint32_t boot, uint32_t last, const AlConnInfo *info)
{
    uint32_t oldest = 0, live = 0;
    c->io.histBounds(c->io.ctx, &oldest, &live);
    c->live_next = live;  // the live drain continues here; alConnSendFrameSeq() keeps it in step
    // a different boot (or a node without boot id) means the app's numbers mean nothing here
    uint32_t n = (info && info->boot_id && boot == info->boot_id) ? last : 0;
    c->resume_on = true;
    c->replay = false;
    c->pend_gap = false;
    uint32_t first = n + 1;
    if (n == 0xFFFFFFFFu || first >= live)
        return;  // nothing to replay
    if (first < oldest)
    {
        c->pend_gap = true;
        c->gap_from = first;
        c->gap_to = (oldest < live ? oldest : live) - 1;
        first = oldest;
    }
    c->rp_next = first;
    c->rp_end = live;
    c->replay = c->rp_next < c->rp_end;
}

// queue sq tag + frame as one unit; false (nothing queued) if both do not fit
static bool alQueueTagged(AlConn *c, const uint8_t *frame, uint16_t len, uint32_t seq)
{
    char t[48];
    size_t sn = alSqJson(seq, t, sizeof(t));
    if (!sn || alEncLen(sn) + alEncLen(len) > alFree(c))
        return false;
    return alQueueText(c, t, sn) && alQueueFrame(c, AL_OP_BIN, frame, len);
}

// flush, queue pending pong/hb that fit, flush again; handles a dead connection
static void alPump(AlConn *c)
{
    if (c->state == ALC_IDLE)
        return;
    if (!alFlush(c))
        return alDead(c);
    if (c->pend_pong && alQueueFrame(c, AL_OP_PONG, c->pong, c->pong_len))
        c->pend_pong = false;
    if (c->pend_hb)
    {
        char t[16];
        size_t n = alHbJson(t, sizeof(t));
        if (alQueueText(c, t, n))
            c->pend_hb = false;
    }
    if (c->replay || c->pend_gap)
        alReplayFill(c);
    if (!alFlush(c))
        alDead(c);
}

void alConnInit(AlConn *c, const AlConnIo *io)
{
    memset(c, 0, sizeof(*c));
    c->io = *io;
    c->state = ALC_IDLE;
}

void alConnOpen(AlConn *c, const uint8_t nonce[APPLINK_NONCE_LEN], uint32_t now_ms)
{
    memcpy(c->nonce, nonce, APPLINK_NONCE_LEN);
    c->state = ALC_HTTP;
    c->open_ms = c->last_rx = c->hb_ms = now_ms;
    c->out_off = c->out_len = 0;
    c->http_len = 0;
    c->pend_hb = c->pend_pong = false;
    c->announced = false;
    c->pong_len = 0;
    c->peer_ip = 0;
    c->resume_on = c->replay = c->pend_gap = false;
    c->rp_next = c->rp_end = c->gap_from = c->gap_to = c->live_next = 0;
}

bool alConnAuthed(const AlConn *c)
{
    return c->state == ALC_AUTHED;
}

bool alConnActive(const AlConn *c)
{
    return c->state != ALC_IDLE;
}

void alConnCloseEx(AlConn *c, uint16_t code, const char *reason, uint16_t back_s, const char *by, const char *by_ip)
{
    if (c->state == ALC_IDLE)
        return;
    // RFC 6455 7.4.1: 1005/1006/1015 are status values, never sent in a close
    // frame. The glue uses 1006 for a dead socket: no bye, no close frame.
    const bool wireCode = code != 1005 && code != 1006 && code != 1015;
    if (c->state >= ALC_CHAL && wireCode)
    {
        bool alive = alFlush(c);
        if (alive)
        {
            if (c->state == ALC_AUTHED && reason && *reason)
            {
                char t[192];
                size_t n = alByeJson(reason, back_s, by, by_ip, t, sizeof(t));
                alQueueText(c, t, n);
            }
            alCompact(c);
            size_t n = alWsEncodeClose(code, NULL, c->out + c->out_len, APPLINK_OUT_BUF - c->out_len);
            c->out_len = (uint16_t)(c->out_len + n);
            alFlush(c);  // best effort
        }
    }
    alFinish(c, code);
}

void alConnClose(AlConn *c, uint16_t code, const char *reason)
{
    alConnCloseEx(c, code, reason, 0, NULL, NULL);
}

static bool alPasswordEmpty(const char *p)
{
    if (!p)
        return true;
    while (*p)
        if (*p++ != ' ')
            return false;
    return true;
}

static inline void alAuthEv(AlConn *c, AlAuthEvent ev, uint32_t arg)
{
    if (c->io.onAuthEvent)
        c->io.onAuthEvent(c->io.ctx, ev, arg);
}

static void alHandleAuth(AlConn *c, const uint8_t mac[32], const AlConnInfo *info, AlLockout *lock, uint32_t now)
{
    char t[96];  // longest: ok with caps and boot
    if (lock && alLockoutActive(lock, c->peer_ip, now))
    {
        alAuthEv(c, AL_EV_REFUSED_LOCKED, alLockoutRemainingMs(lock, c->peer_ip, now));
        alQueueText(c, t, alAuthErrJson("locked", t, sizeof(t)));
        alConnClose(c, 4429, NULL);
        return;
    }
    if (!info || alPasswordEmpty(info->password))
    {
        alAuthEv(c, AL_EV_REFUSED_DISABLED, 0);
        alQueueText(c, t, alAuthErrJson("disabled", t, sizeof(t)));
        alConnClose(c, 4403, NULL);
        return;
    }
    if (alAuthCheck(mac, info->password, c->nonce))
    {
        if (lock)
            alLockoutSuccess(lock, c->peer_ip);
        alAuthEv(c, AL_EV_LOGIN_OK, 0);
        alQueueText(c, t, alAuthOkJson(APPLINK_MAX_OUT, info->boot_id, alHasHistory(c), t, sizeof(t)));
        c->state = ALC_AUTHED;
        c->hb_ms = c->last_rx = now;
        alPump(c);
        if (c->state == ALC_AUTHED)
        {
            c->announced = true;
            c->io.onAuthed(c->io.ctx);
        }
        return;
    }
    alAuthEv(c, AL_EV_LOGIN_FAIL, 0);
    if (lock)
    {
        alLockoutFail(lock, c->peer_ip, now);
        // alLockoutActive pruned the lists: a full global list now means every address is locked, which
        // wins over this address's own lock when one failure started both
        if (alLockoutActive(lock, c->peer_ip, now))
            alAuthEv(c, AL_EV_LOCKED_NOW, lock->g_n >= APPLINK_LOCK_GLOBAL_FAILS ? 1 : 0);
    }
    c->st.auth_fail++;
    alQueueText(c, t, alAuthErrJson("auth", t, sizeof(t)));
    alConnClose(c, 4401, NULL);
}

// returns the input bytes NOT consumed (non-zero only when io.rxHold held the rest)
static size_t alWsRx(AlConn *c, const uint8_t *buf, size_t len, const AlConnInfo *info, AlLockout *lock, uint32_t now)
{
    AlWsDecoder *d = &c->u.dec;
    while (len > 0 && c->state >= ALC_CHAL)
    {
        AlWsEvent ev = AL_WS_NONE;
        size_t used = alWsFeed(d, buf, len, &ev);
        buf += used;
        len -= used;
        switch (ev)
        {
        case AL_WS_ERROR:
            alConnClose(c, d->error_code, NULL);
            return 0;
        case AL_WS_TEXT:
            if (c->state == ALC_CHAL)
            {
                uint8_t mac[32];
                if (alCtlParse((const char *)d->msg, d->msg_len, mac) == AL_CTL_AUTH)
                    alHandleAuth(c, mac, info, lock, now);
            }
            else if (alHasHistory(c))
            {
                uint8_t mac[32];
                uint32_t boot = 0, last = 0;
                if (alCtlParseEx((const char *)d->msg, d->msg_len, mac, &boot, &last) == AL_CTL_RESUME)
                    alResumeStart(c, boot, last, info);
            }
            break;
        case AL_WS_BINARY:
            if (c->state == ALC_CHAL)
                alConnClose(c, 4401, NULL);
            else
            {
                c->st.frames_in++;
                c->io.onFrame(c->io.ctx, d->msg, d->msg_len);
                if (c->state >= ALC_CHAL && c->io.rxHold && c->io.rxHold(c->io.ctx))
                    return len;
            }
            break;
        case AL_WS_PING:
            memcpy(c->pong, d->ctl, d->ctl_len);
            c->pong_len = (uint8_t)d->ctl_len;
            c->pend_pong = true;
            break;
        case AL_WS_CLOSE:
            alConnClose(c, d->close_code == 1005 ? 1000 : d->close_code, NULL);
            return 0;
        default:
            break;
        }
        if (used == 0 && ev == AL_WS_NONE)
            break;
    }
    return 0;
}

static void alHttpRx(AlConn *c, const uint8_t *buf, size_t len, const AlConnInfo *info, AlLockout *lock, uint32_t now)
{
    size_t space = APPLINK_HTTP_MAX - c->http_len;
    size_t n = len < space ? len : space;
    memcpy(c->u.http + c->http_len, buf, n);
    c->http_len = (uint16_t)(c->http_len + n);

    AlHttpReq req;
    AlHttpResult r = alHttpParse(c->u.http, c->http_len, &req);
    if (r == AL_HTTP_NEED_MORE)
        return;
    // RFC 6455 4.4: a wrong version gets 426 + Sec-WebSocket-Version, anything else 400
    const int status = (r == AL_HTTP_OK) ? alHttpStatusFor(&req) : 400;
    if (status != 0)
    {
        char t[160];
        size_t m = alHttpReject(status, t, sizeof(t));
        if (m)
            c->io.write(c->io.ctx, (const uint8_t *)t, m);  // best effort
        alFinish(c, (uint16_t)status);
        return;
    }
    size_t end = 0;
    while (end + 4 <= c->http_len && memcmp(c->u.http + end, "\r\n\r\n", 4) != 0)
        end++;
    end += 4;
    // Handshake scratch: not on the stack (the nRF52 loop task has 4 KB in total) and not static either
    // (1.25 KB of RAM on every node that never uses AppLink, T-Beam idle-heap gate 2026-11-21). One heap
    // block per handshake, freed before this returns.
    struct Scratch
    {
        uint8_t tail[APPLINK_HTTP_MAX];
        char json[256];
    };
    Scratch *sc = (Scratch *)malloc(sizeof(Scratch));
    if (!sc)
        return alFinish(c, 1011);
    size_t tail_len = c->http_len > end ? c->http_len - end : 0;
    if (tail_len)
        memcpy(sc->tail, c->u.http + end, tail_len);

    c->out_off = c->out_len = 0;
    size_t a = alHttpAccept(&req, (char *)c->out, APPLINK_OUT_BUF);
    size_t jl = a ? alAuthChallengeJson(c->nonce, info ? info->call : "", info ? info->fw : "", info ? info->hw : "", sc->json, sizeof(sc->json)) : 0;
    bool ok = a && jl;
    if (ok)
    {
        c->out_len = (uint16_t)a;
        ok = alQueueText(c, sc->json, jl);
    }
    if (!ok)
    {
        free(sc);
        return alFinish(c, 1011);
    }
    alWsDecoderInit(&c->u.dec);  // overwrites the HTTP buffer, which is consumed
    c->state = ALC_CHAL;
    alPump(c);
    if (c->state != ALC_IDLE && tail_len)
        alWsRx(c, sc->tail, tail_len, info, lock, now);
    free(sc);
    if (c->state == ALC_IDLE)
        return;
    if (n < len && c->state >= ALC_CHAL)
        (void)alWsRx(c, buf + n, len - n, info, lock, now);   // never holds: the session is not authed yet, no frame is dispatched
}

size_t alConnRx(AlConn *c, const uint8_t *buf, size_t len, const AlConnInfo *info, AlLockout *lock, uint32_t now_ms)
{
    if (c->state == ALC_IDLE || !len)
        return len;
    c->last_rx = now_ms;
    size_t left = 0;   // the HTTP path never holds: frames before the login are not dispatched
    if (c->state == ALC_HTTP)
        alHttpRx(c, buf, len, info, lock, now_ms);
    else
        left = alWsRx(c, buf, len, info, lock, now_ms);
    alPump(c);
    return len - left;
}

void alConnPoll(AlConn *c, uint32_t now_ms)
{
    if (c->state == ALC_IDLE)
        return;
    if (c->state != ALC_AUTHED)
    {
        if ((uint32_t)(now_ms - c->open_ms) >= APPLINK_LOGIN_TIMEOUT_MS)
            return alConnClose(c, 4408, NULL);
    }
    else
    {
        if ((uint32_t)(now_ms - c->last_rx) >= APPLINK_SILENCE_MS)
            return alConnClose(c, 4408, NULL);
        if ((uint32_t)(now_ms - c->hb_ms) >= APPLINK_HB_INTERVAL_MS)
        {
            c->pend_hb = true;
            c->hb_ms = now_ms;
        }
    }
    alPump(c);
}

BlePhoneSend alConnSendFrame(AlConn *c, const uint8_t *frame, uint16_t len, uint32_t now_ms)
{
    return alConnSendFrameSeq(c, frame, len, 0, now_ms);
}

BlePhoneSend alConnSendFrameSeq(AlConn *c, const uint8_t *frame, uint16_t len, uint32_t seq, uint32_t now_ms)
{
    (void)now_ms;
    if (c->state != ALC_AUTHED)
        return BLE_SEND_DOWN;
    if (!alFlush(c))
    {
        alDead(c);
        return BLE_SEND_DOWN;
    }
    const bool tag = c->resume_on && seq != 0;
    if (tag)
    {
        // Numbered data frames: the app must see every seq once, in order, or a gap for the rest.
        const int32_t d = (int32_t)(seq - c->live_next);
        if (d < 0)
            return BLE_SEND_SENT;  // the replay already covers it (history copy): report it sent, queue nothing
        if (d > 0 || c->replay || c->pend_gap)
        {
            // d > 0: producers evicted [live_next, seq) before the drain read it. The replay delivers what the
            // history still holds and turns the rest into a gap. DOWN = not the frame's fault: the drain neither
            // counts a retry nor pops, the frame is offered again after the replay. Each fill queues a frame or
            // a gap, so the replay ends and the frame goes out.
            if (d > 0)
            {
                if (!c->replay)
                    c->rp_next = c->live_next;
                c->rp_end = seq;
                c->replay = true;
                c->live_next = seq;
            }
            return BLE_SEND_DOWN;
        }
    }
    // seq 0 (command ring, config burst) is not history and needs no order against the replay: it goes
    // out between the sq + frame pairs, each pair is queued in one call
    if (tag ? !alQueueTagged(c, frame, len, seq) : (alEncLen(len) > alFree(c) || !alQueueFrame(c, AL_OP_BIN, frame, len)))
    {
        c->st.busy++;
        // A numbered frame waits with DOWN (no retry counted, not popped): BUSY would let the drain drop it
        // after its retry cap, and only a later replay or nothing would bring it back. An sq + frame pair is
        // at most 287 B and always fits the emptied 512 B buffer, so it cannot block the ring for good.
        return tag ? BLE_SEND_DOWN : BLE_SEND_BUSY;
    }
    if (tag)
        c->live_next = seq + 1;
    c->st.frames_out++;
    if (!alFlush(c))
        alDead(c);  // frame counted as sent; connection is gone now
    return BLE_SEND_SENT;
}
