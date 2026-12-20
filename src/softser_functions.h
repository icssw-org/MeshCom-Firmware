#ifndef _SOFTSER_FUNCTIONS_H_
#define _SOFTSER_FUNCTIONS_H_

#include <stdint.h>
#include "softser_rx.h"

// LIVE-FU-03: non-blocking receiver. The legacy reader spun in the main loop
// for up to 6 s per query. This state machine is polled once per loop pass,
// reads at most a byte budget, and keeps the bounded line buffer across calls.
// Pure (no Arduino): testable on a host.
#define SOFTSER_RX_TIMEOUT_MS 6000u

// Bytes read per poll. softserRecvPoll stops by itself at the NUL terminator or
// when the line buffer (SOFTSER_RX_CAP) is full, so this only bounds a flood of
// bytes that all render empty. The poll drains everything the UART holds.
#define SOFTSER_POLL_MAX_BYTES 1024

// ESP32 EspSoftwareSerial buffers (default is 64 bytes = 67 ms at 9600 baud).
// RX ring: one full line. ISR ring: bit edges of the data stream, drained only
// when the port is read; plain text has about 6 edges per byte, binary up to 10,
// so 6 per byte covers a full RX ring of text (about 6 KB heap, allocated only
// when a baud rate is configured). nRF52 Serial1 uses SERIAL_BUFFER_SIZE (250,
// set in platformio.ini for all nRF52 envs).
// Loop-gap tolerance with an empty ring at the start of the gap:
//   9600 baud:   255 bytes = 266 ms     115200 baud:   255 bytes = 22 ms
#define SOFTSER_ESP_RXBUF SOFTSER_RX_CAP
#define SOFTSER_ESP_ISRBUF (SOFTSER_ESP_RXBUF * 6)

enum SoftserPollState {
    SOFTSER_POLL_IDLE = 0,   // no receive in progress
    SOFTSER_POLL_PENDING,    // keep polling
    SOFTSER_POLL_DONE,       // NUL byte ended the line
    SOFTSER_POLL_CAP,        // line buffer full, line finished early
    SOFTSER_POLL_TIMEOUT     // no terminator within SOFTSER_RX_TIMEOUT_MS, partial line
};

struct SoftserRecv {
    SoftserRx rx;
    uint32_t startMs;
    bool active;
};

typedef int (*SoftserReadFn)(void *ctx);   // next byte 0..255, or -1 when none is available

inline void softserRecvInit(SoftserRecv *s)
{
    softserRxReset(&s->rx);
    s->startMs = 0;
    s->active = false;
}

inline void softserRecvStart(SoftserRecv *s, uint32_t nowMs)
{
    softserRxReset(&s->rx);
    s->startMs = nowMs;
    s->active = true;
}

// Read at most maxBytes available bytes. Returns PENDING while the line is open,
// IDLE when no receive is active, otherwise the reason the line finished (the
// receiver is then inactive; the text is in s->rx.buf). Never waits.
inline SoftserPollState softserRecvPoll(SoftserRecv *s, uint32_t nowMs, SoftserReadFn rd, void *ctx, int maxBytes)
{
    if (!s->active)
        return SOFTSER_POLL_IDLE;

    for (int i = 0; i < maxBytes && !s->rx.done; i++) {
        int c = rd(ctx);
        if (c < 0)
            break;
        softserRxPush(&s->rx, (uint8_t)c);
        if (s->rx.dropped > 0)
            break;   // full: stop reading, finish below
    }

    SoftserPollState end = SOFTSER_POLL_PENDING;
    if (s->rx.done)
        end = SOFTSER_POLL_DONE;
    else if (s->rx.dropped > 0 || s->rx.len >= SOFTSER_RX_CAP - 1)
        end = SOFTSER_POLL_CAP;
    else if ((uint32_t)(nowMs - s->startMs) > SOFTSER_RX_TIMEOUT_MS)
        end = SOFTSER_POLL_TIMEOUT;

    if (end != SOFTSER_POLL_PENDING)
        s->active = false;
    return end;
}

#ifndef SOFTSER_PURE_ONLY
#include <Arduino.h>
#include "configuration.h"

#if defined(ENABLE_SOFTSER)

bool setupSOFTSER();
bool loopSOFTSER(int ID);
bool appSOFTSER(int ID);
bool sendSOFTSER(char cText[100]);
void displaySOFTSER(struct aprsMessage &aprsmsg);


#endif
#endif

#endif
