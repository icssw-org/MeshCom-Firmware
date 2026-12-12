// AppLink connection engine (docs/applink-api-contract.md): one TCP connection's whole life --
// HTTP upgrade, challenge/login, heartbeat, timeouts, output buffering, close.
// Transport independent: the platform glue supplies AlConnIo. Arduino-free, no heap.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "applink_ws.h"
#include "applink_auth.h"
#include "ble_phone_drain.h"

#define APPLINK_OUT_BUF 512

// Login outcome, reported to io.onAuthEvent (diagnostics only; the engine always fires, the glue decides to print)
enum AlAuthEvent
{
    AL_EV_LOGIN_OK,          // arg 0
    AL_EV_LOGIN_FAIL,        // wrong password, arg 0
    AL_EV_LOCKED_NOW,        // this failure started a lock; arg 1 = all addresses (global), 0 = this address
    AL_EV_REFUSED_LOCKED,    // login refused while locked; arg = ms left of the lock
    AL_EV_REFUSED_DISABLED   // login refused, no password set; arg 0
};

struct AlConnIo
{
    int (*write)(void *ctx, const uint8_t *buf, size_t len);  // bytes accepted (0 = would block), -1 = connection dead
    void (*close)(void *ctx);                                 // close the TCP socket now (engine never touches it again)
    void (*onFrame)(void *ctx, uint8_t *frame, size_t len);   // binary message after login (the phone frame)
    void (*onAuthed)(void *ctx);                              // login ok ("ok" queued)
    void (*onClosed)(void *ctx, bool wasAuthed);              // connection finished, after io.close
    void *ctx;
    // optional resume support (NULL = none; both or neither). Appended last: older initialisers stay valid.
    // history: wire length of the data frame with that seq, framed exactly as the live sink gets it; 0 = not stored.
    uint16_t (*history)(void *ctx, uint32_t seq, uint8_t *out, uint16_t outmax);
    // oldest = oldest seq still stored, live = seq of the next frame the live drain sends
    void (*histBounds)(void *ctx, uint32_t *oldest, uint32_t *live);
    // optional flow hold (NULL = never): checked after each binary dispatch; true = stop feeding, alConnRx returns
    // the bytes consumed so far and the glue offers the rest again later
    bool (*rxHold)(void *ctx);
    // optional login diagnostics (NULL = none). Appended last.
    void (*onAuthEvent)(void *ctx, AlAuthEvent ev, uint32_t arg);
};

struct AlConnInfo
{
    const char *call;
    const char *fw;
    const char *hw;
    const char *password;
    uint32_t boot_id;  // random per boot, sent in "ok"; 0 = omit
};

enum AlConnState : uint8_t { ALC_IDLE = 0, ALC_HTTP, ALC_CHAL, ALC_AUTHED };

struct AlConnStats
{
    uint32_t frames_in, frames_out, auth_fail, busy;
    uint16_t last_close;
};

struct AlConn
{
    AlConnState state;
    AlConnIo io;
    AlConnStats st;
    uint32_t peer_ip;  // remote IPv4 as delivered by the glue (opaque), 0 = unknown; the glue writes it after alConnOpen
    uint8_t nonce[APPLINK_NONCE_LEN];
    uint32_t open_ms;  // alConnOpen time (login timeout)
    uint32_t last_rx;  // last byte received (silence timeout)
    uint32_t hb_ms;    // last node heartbeat queued
    uint16_t out_off;  // first unsent byte of out
    uint16_t out_len;  // end of queued bytes
    uint16_t http_len;
    bool announced;    // onAuthed was delivered: onClosed(wasAuthed) reports this, not the state
    bool pend_hb;
    bool pend_pong;
    bool resume_on;    // app sent resume: data frames with seq != 0 are tagged
    bool replay;       // replay in progress: tagged live frames wait (DOWN), seq 0 frames go out
    bool pend_gap;     // gap message [gap_from, gap_to] still to queue (before the next replayed frame)
    uint32_t rp_next;  // next seq to replay
    uint32_t rp_end;   // replay [rp_next, rp_end)
    uint32_t live_next; // seq the next live data frame must have (resume on); a higher one means unread eviction
    uint32_t gap_from, gap_to;
    uint8_t pong_len;
    uint8_t pong[125];
    uint8_t out[APPLINK_OUT_BUF];
    // HTTP phase precedes WebSocket phase: share the memory
    union
    {
        char http[APPLINK_HTTP_MAX];
        AlWsDecoder dec;
    } u;
};

void alConnInit(AlConn *c, const AlConnIo *io);
void alConnOpen(AlConn *c, const uint8_t nonce[APPLINK_NONCE_LEN], uint32_t now_ms);  // new TCP connection
// returns the input bytes consumed (== len unless io.rxHold asked to hold the rest)
size_t alConnRx(AlConn *c, const uint8_t *buf, size_t len, const AlConnInfo *info, AlLockout *lock, uint32_t now_ms);
void alConnPoll(AlConn *c, uint32_t now_ms);  // flush output, heartbeat, timeouts; call every loop pass
BlePhoneSend alConnSendFrame(AlConn *c, const uint8_t *frame, uint16_t len, uint32_t now_ms);  // = alConnSendFrameSeq(..., 0, ...)
// seq != 0 and resume on: {"t":"sq","n":seq} + frame queued atomically (BUSY if both do not fit).
//   seq == live_next and no replay: sent. seq > live_next (unread frames evicted) or a replay running: not sent, the
//   missing range is replayed from the history (rest = gap), DOWN so the drain keeps the frame and counts no retry.
//   seq < live_next: the replay delivered it, reported SENT without queuing. seq 0 is never held back.
BlePhoneSend alConnSendFrameSeq(AlConn *c, const uint8_t *frame, uint16_t len, uint32_t seq, uint32_t now_ms);
// bye with back_s (0 = omit), by / by_ip (NULL = omit); otherwise as alConnClose
void alConnCloseEx(AlConn *c, uint16_t code, const char *reason, uint16_t back_s, const char *by, const char *by_ip);
void alConnClose(AlConn *c, uint16_t code, const char *reason);  // = alConnCloseEx(c, code, reason, 0, NULL, NULL); reason -> {"t":"bye"} best effort, close frame, io.close, onClosed
bool alConnAuthed(const AlConn *c);
bool alConnActive(const AlConn *c);  // state != ALC_IDLE
