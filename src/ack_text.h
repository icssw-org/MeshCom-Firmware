#pragma once

// FNK-05: the ONE parser for text acknowledgements. A payload is an ack or a
// reject only when the tag sits behind a callsign field, not when a text merely
// mentions ":ack".
//
//   "<call padded to 9>:ackNNN"     SendAckMessage(), tag at byte 9
//   ":<call padded to 9>:ackNNN"    server APRS-IS bridge, tag at byte 10
//   "<call>[blanks]:ackNNN"         unpadded, other software
//
// ":rej" likewise. Behind a padded field anything may follow the digits; behind
// an unpadded one only blanks or a "{NNN", so a sentence is not taken as an ack.
// The bare "ackNNNN" to WLNK-1 has no call field and depends on the
// destination: see mboxClassify() (msgstore_hook.h).
//
// Header-only, Arduino-free, no allocation (env native_ack_text).

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "ping_target.h"   // pingTargetIsCallShape()

enum AckTextKind : uint8_t
{
    ACK_TEXT_NONE = 0,
    ACK_TEXT_ACK,
    ACK_TEXT_REJ
};

struct AckText
{
    AckTextKind kind;
    uint32_t    number;     // 0 for NONE; the callers use the low 10 bits, so a wrap does not matter
    size_t      digitsAt;   // index of the first digit, 0 for NONE
};

/**
 * @brief True for the Winlink / SOTA APRS gateway calls, exact and case-sensitive
 *        ("WLNK-1", "APRS2SOTA"). NULL or empty: false.
 *
 * Mirrors the special calls in src/regex_functions.cpp (checkRegexCall), which
 * takes an Arduino String; this header must stay String-free.
 */
static inline bool mboxIsServiceCall(const char *call)
{
    if (call == 0 || call[0] == 0)
        return false;
    return strcmp(call, "WLNK-1") == 0 || strcmp(call, "APRS2SOTA") == 0;
}

/** @brief A source call a node can answer: the shape and special calls of checkRegexCall(). */
static inline bool ackTextIsCall(const char *call)
{
    return mboxIsServiceCall(call) ||
           strcmp(call, "OE2YOTA-1") == 0 ||
           strcmp(call, "BOT GATE") == 0 ||
           pingTargetIsCallShape(call);
}

static inline AckText ackTextParse(const char *payload)
{
    const AckText none = { ACK_TEXT_NONE, 0, 0 };
    if (payload == 0)
        return none;

    const char *field = (payload[0] == ':') ? payload + 1 : payload;
    const char *tag = strchr(field, ':');
    if (tag == 0)
        return none;

    size_t width = (size_t)(tag - field);
    bool padded = (width == 9);
    if (width > 9)
        return none;
    while (width > 0 && field[width - 1] == ' ')
        width--;

    char call[10];
    memcpy(call, field, width);
    call[width] = 0;
    if (!ackTextIsCall(call))
        return none;

    AckTextKind kind;
    if (strncmp(tag, ":ack", 4) == 0)
        kind = ACK_TEXT_ACK;
    else if (strncmp(tag, ":rej", 4) == 0)
        kind = ACK_TEXT_REJ;
    else
        return none;

    const char *p = tag + 4;
    uint32_t number = 0;
    const char *first = p;
    for (; *p >= '0' && *p <= '9'; p++)
    {
        number = number * 10 + (uint32_t)(*p - '0');
    }
    if (p == first)
        return none;

    if (!padded)
    {
        while (*p == ' ' || *p == '\r' || *p == '\n')
            p++;
        if (*p != 0 && *p != '{')
            return none;
    }

    AckText a = { kind, number, (size_t)(tag + 4 - payload) };
    return a;
}
