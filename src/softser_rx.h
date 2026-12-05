// LIVE-HAZ-01 W1 (LIVE-07): bounded line buffer for the external soft-serial port.
// Header-only, no Arduino includes. Replaces the unbounded String tmp_data in
// softser_functions.cpp (W2 wires it in).
#pragma once
#include <stddef.h>
#include <stdint.h>

#define SOFTSER_RX_CAP 256

struct SoftserRx {
    char buf[SOFTSER_RX_CAP];   // always NUL-terminated; text capacity SOFTSER_RX_CAP-1
    size_t len;
    uint32_t dropped;           // bytes (not renderings) that did not fit; bytes after done are not counted
    bool done;                  // a NUL byte ended the line
};

inline void softserRxReset(SoftserRx *r)
{
    r->len = 0;
    r->dropped = 0;
    r->done = false;
    r->buf[0] = '\0';
}

inline void softserRxPush(SoftserRx *r, uint8_t b)
{
    if (r->done)
        return;
    if (b == 0x00) {
        r->done = true;
        return;
    }

    // same rule as the legacy code: CR and LF pass, other bytes < 0x20 or > 0x7f are rendered "<0x%02x>"
    if ((b < 0x20 || b > 0x7f) && b != 0x0d && b != 0x0a) {
        static const char hex[] = "0123456789abcdef";
        if (r->len + 6 > SOFTSER_RX_CAP - 1) {
            r->dropped++;
            return;
        }
        char *p = r->buf + r->len;
        p[0] = '<'; p[1] = '0'; p[2] = 'x';
        p[3] = hex[b >> 4]; p[4] = hex[b & 0x0f];
        p[5] = '>';
        r->len += 6;
    } else {
        if (r->len + 1 > SOFTSER_RX_CAP - 1) {
            r->dropped++;
            return;
        }
        r->buf[r->len++] = (char)b;
    }
    r->buf[r->len] = '\0';
}
