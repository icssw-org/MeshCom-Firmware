#pragma once

// LOG-FORMAT-01: how one formatted line reaches an output that may take only a
// part of it. No Arduino include: tested natively.

#include <stddef.h>
#include <stdint.h>

// ---- outputs that never wait (ESP32: USB CDC with timeout 0, console socket)

// `mid`: the last byte this output took was not '\n'. Call after every write of
// buf[0..size) of which `sent` bytes went out, log line or not.
static inline void mlogNoteSent(bool &mid, const uint8_t *buf, size_t sent)
{
    if(sent > 0)
        mid = buf[sent - 1] != '\n';
}

// A log line starts at a line start: end a cut line first. No waiting; while the
// output takes nothing, the new line is lost whole instead of glued to the cut one.
template <class Write>      // size_t write(const uint8_t *, size_t): bytes taken
static inline void mlogWriteLine(bool &mid, Write write, const uint8_t *line, size_t len)
{
    if(mid)
    {
        const uint8_t nl = '\n';
        if(write(&nl, 1) != 1)
            return;
        mid = false;
    }
    mlogNoteSent(mid, line, write(line, len));
}

#if defined(ESP32) && !defined(DISABLE_NET_CONSOLE)
// net_console.cpp: one log line to Serial and the console, a line start on each.
void netConsoleWriteLine(const uint8_t *buf, size_t size);
#endif

// ---- nRF52 USB CDC: write() blocks on a dead endpoint (N-21)

struct MlogCdc
{
    bool torn;      // part of a line went out, end it first
    bool stalled;   // a line was dropped: do not wait again until there is room
};

// Returns the bytes dropped. A line that fits the FIFO is written whole or not at
// all, after at most 20 ms without progress. A stalled output costs that wait once.
// Port: bool connected(); size_t room(); void write(const uint8_t *, size_t);
//       uint32_t ms(); void pause();
template <class Port>
static inline size_t mlogWriteCdc(MlogCdc &s, Port &port, const uint8_t *line, size_t len, bool canWait, size_t fifo)
{
    if(!port.connected())
    {
        port.write(line, len);      // discards, never blocks
        return 0;
    }
    if(s.torn && port.room() > 0)
    {
        const uint8_t nl = '\n';
        port.write(&nl, 1);
        s.torn = false;
    }

    const size_t need = len < fifo ? len : fifo;
    if(s.stalled && port.room() >= need)
        s.stalled = false;

    size_t off = 0;
    uint32_t t0 = port.ms();
    while(off < len && port.connected())
    {
        const size_t room = port.room();
        if(room == 0 || (off == 0 && room < need))
        {
            if(!canWait || s.stalled || port.ms() - t0 > 20)
                break;
            port.pause();
            continue;
        }
        const size_t n = len - off < room ? len - off : room;
        port.write(line + off, n);
        off += n;
        t0 = port.ms();
    }
    if(off < len)
    {
        s.stalled = true;
        s.torn = s.torn || off > 0;
    }
    return len - off;
}
