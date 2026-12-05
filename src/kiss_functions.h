#ifndef _KISS_FUNCTIONS_H_
#define _KISS_FUNCTIONS_H_

#include <Arduino.h>

// KISS-over-TCP interface (Variant C, ESP32 v1).
//
// A second, standards-based machine interface alongside ext-udp: a single TCP
// client speaks standard KISS framing (SLIP: FEND 0xC0 ...), carrying AX.25 UI
// frames. Received MeshCom text/position frames are converted to AX.25 and
// pushed to the client; AX.25 message frames from the client are converted back
// and injected via sendMessage(). The on-air MeshCom protocol is unchanged and
// the node stays fully in the mesh.
//
// See docs/archive/kiss_mode_analysis.md.

#if defined(ESP32) && !defined(DISABLE_KISS_TCP)

// one-time / idempotent — opens the listening socket once WiFi is up
void kissSetup();

// non-blocking poll — call from esp32loop() while bKISS is set
void kissLoop();

// close listening + client socket — call when bKISS is cleared
void kissStop();

// set the shared secret for the optional HMAC auth (reuses --passwd)
void kissSetPassword(const char *pw);

// queue a received LoRa frame for conversion — copy only, no sockets, no
// allocation. On mainstream ESP32 targets this is called synchronously from the
// loop task (esp32loop -> checkRX); on BOARD_T5_EPAPER it runs in lora_task, so
// the drain side (flushKissQueue) snapshots each slot before use.
void queueKiss(uint8_t *buffer, uint16_t buflen, int16_t rssi, int8_t snr);

// drain the deferred queue: convert to AX.25, send to the client. Loop context.
void flushKissQueue();

bool isKissClientConnected();

// KISS-RATE-01 (P9): counters of the admission gate for the --kiss status line. Any pointer may be null.
// airtime_used_ms is the airtime booked in the running window (0 once the window has expired).
void kissRateCounters(uint32_t *accepted, uint32_t *interval, uint32_t *budget, uint32_t *busy,
                      uint32_t *retry, uint32_t *airtime_used_ms);

#else  // no-op stubs (nRF52 / DISABLE_KISS_TCP)

inline void kissSetup() {}
inline void kissLoop() {}
inline void kissStop() {}
inline void kissSetPassword(const char *) {}
inline void queueKiss(uint8_t *, uint16_t, int16_t, int8_t) {}
inline void flushKissQueue() {}
inline bool isKissClientConnected() { return false; }
inline void kissRateCounters(uint32_t *a, uint32_t *i, uint32_t *b, uint32_t *y, uint32_t *r, uint32_t *t)
{
    if (a) { *a = 0; }
    if (i) { *i = 0; }
    if (b) { *b = 0; }
    if (y) { *y = 0; }
    if (r) { *r = 0; }
    if (t) { *t = 0; }
}

#endif

#endif // _KISS_FUNCTIONS_H_
