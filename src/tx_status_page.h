// tx_status_page.h -- after the user sends a text, the OLED shows recipient, text and delivery state.
//
// Pure decision and line layout (no Arduino, no heap, time passed in): builds in env:native.
// Drawing and the hooks are in tx_status_page.cpp. Boards: HAS_TX_STATUS_PAGE (configuration_global.h).
//
// Sharing the screen:
//  - only the newest own text is tracked;
//  - the page leaves by itself TXS_HOLD_MS after the last state change;
//  - a received message or ping (txStatusPageSuperseded) takes the screen for good: this text is not shown again;
//  - any other draw over the page (button, track page, command) releases it without restoring anything;
//  - a dark or switched-off display is never woken, and a change that happens then is dropped.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "backpressure.h"      // MsgOrigin
#include "own_msg_status.h"    // state codes, ownMsgStatusRank()
#include "text_fold.h"         // UTF-8 -> Latin-1, one byte per glyph

#define TXS_HOLD_MS   8000UL
#define TXS_COLS      21       // 128 px / 6 px glyph
#define TXS_ROWS      5        // recipient, 3 text rows, state
#define TXS_TEXT_MAX  64       // folded text kept: 3 rows

struct TxStatusPage
{
    uint32_t id;         // 0 = nothing tracked
    uint32_t shownAt;    // millis() of the last draw
    uint8_t  state;      // newest state taken over (codes of own_msg_status.h)
    bool     dm;
    bool     visible;    // the screen holds this page
    bool     dirty;      // draw on the next step
    bool     first;      // the draw that follows the send itself
    bool     superseded;
    bool     more;       // the text did not fit into TXS_TEXT_MAX
    char     dst[10];
    char     text[TXS_TEXT_MAX + 1];
};

enum TxStatusAction
{
    TXS_NONE = 0,
    TXS_DRAW,       // draw the page now
    TXS_LEAVE       // hold time over and the screen is still ours: draw the normal page
};

struct TxStatusInputs
{
    uint32_t now;
    int      status;       // ownMsgStatusGet(id), -1 unknown
    bool     displayOff;   // --display off, or the panel is dark
    bool     busy;         // the user is browsing pages
    bool     overdrawn;    // somebody else drew since our last draw
};

// Texts the user typed: not KISS, not EXTUDP, not the node's own (ORIGIN_NONE), no control tag, no RM1 frame.
static inline bool txStatusWanted(MsgOrigin origin, bool kiss, const char *text)
{
    if (kiss || text == NULL || text[0] == '{' || strncmp(text, "RM1 ", 4) == 0)
        return false;
    return origin == ORIGIN_SERIAL || origin == ORIGIN_BLE || origin == ORIGIN_WEB || origin == ORIGIN_GUI;
}

static inline void txStatusNote(TxStatusPage &p, uint32_t id, const char *dst, const char *text, bool dm)
{
    memset(&p, 0, sizeof(p));
    p.id = id;
    p.dm = dm;
    p.dirty = true;
    p.first = true;
    snprintf(p.dst, sizeof(p.dst), "%.9s", strcmp(dst, "*") == 0 ? "all" : dst);

    char fold[TXS_TEXT_MAX + 8];   // room past the limit, so "longer than the limit" is visible
    const size_t n = text_fold(text, strlen(text), fold, sizeof(fold), TF_LATIN1);
    p.more = n > TXS_TEXT_MAX;
    snprintf(p.text, sizeof(p.text), "%.*s", TXS_TEXT_MAX, fold);
}

// A received message or ping owns the screen from now on.
static inline void txStatusSupersede(TxStatusPage &p)
{
    p.superseded = true;
    p.visible = false;
    p.dirty = false;
}

static inline TxStatusAction txStatusStep(TxStatusPage &p, const TxStatusInputs &in)
{
    if (p.id == 0)
        return TXS_NONE;

    uint8_t st = in.status < 0 ? p.state : (uint8_t)in.status;
    // a group or "all" text ends at "heard": a server ACK means heard, the DM-only states do not apply
    if (!p.dm)
        st = (st == 0x02 || st == 0x01) ? 0x01 : p.state;

    bool changed = false;
    if (ownMsgStatusRank(st) > ownMsgStatusRank(p.state))
    {
        p.state = st;
        changed = true;
    }

    const bool released = p.visible && in.overdrawn;
    if (released)
        p.visible = false;

    if (p.superseded || in.displayOff)
    {
        p.visible = false;
        p.dirty = false;
        p.first = false;
        return TXS_NONE;
    }

    // a change in the same pass as a foreign draw would paint over what was just drawn
    if (changed && !released)
        p.dirty = true;

    if (p.dirty)
    {
        p.dirty = false;
        // the send is the user's newest action; later changes do not interrupt browsing
        if (p.first || !in.busy)
        {
            p.first = false;
            p.visible = true;
            p.shownAt = in.now;
            return TXS_DRAW;
        }
    }

    if (p.visible && (uint32_t)(in.now - p.shownAt) >= TXS_HOLD_MS)
    {
        p.visible = false;
        return TXS_LEAVE;
    }
    return TXS_NONE;
}

static inline const char *txStatusWord(uint8_t state)
{
    switch (state)
    {
    case 0x01: return "heard";
    case 0x02: return "ACK";
    case 0x03: return "failed";
    case 0x04: return "held";
    default:   return "sent";
    }
}

// Fill lines[0..rows-1] with at most cols characters each: recipient, rows-2 text rows, state.
// Text that does not fit ends in "...". cols 4..TXS_COLS, rows 3..TXS_ROWS.
static inline void txStatusLayout(const TxStatusPage &p, int cols, int rows, char lines[][TXS_COLS + 1])
{
    if (cols > TXS_COLS)
        cols = TXS_COLS;

    // "To: " is dropped before the call sign is cut
    const bool prefix = (int)strlen(p.dst) + 4 <= cols;
    snprintf(lines[0], (size_t)cols + 1, "%s%.*s", prefix ? "To: " : "", prefix ? cols - 4 : cols, p.dst);

    const char *s = p.text;
    for (int r = 1; r < rows - 1; r++)
    {
        while (*s == ' ')
            s++;
        size_t len = strlen(s);
        size_t take = len;
        if (take > (size_t)cols)
        {
            take = (size_t)cols;
            for (size_t k = (size_t)cols; k > 0; k--)   // back up to the last blank
                if (s[k] == ' ')
                {
                    take = k;
                    break;
                }
        }
        memcpy(lines[r], s, take);
        lines[r][take] = 0x00;
        s += take;

        if (r == rows - 2)
        {
            while (*s == ' ')
                s++;
            if (*s != 0x00 || p.more)
            {
                const size_t at = take > (size_t)cols - 3 ? (size_t)cols - 3 : take;
                memcpy(lines[r] + at, "...", 4);
            }
        }
    }

    snprintf(lines[rows - 1], (size_t)cols + 1, "%s", txStatusWord(p.state));
}

// Glue (tx_status_page.cpp, HAS_TX_STATUS_PAGE only). All three: main loop task only.
void txStatusPageSent(uint32_t msg_id, const char *dst, const char *text, bool dm, MsgOrigin origin, bool kiss);
void txStatusPageSuperseded(void);   // a received message or ping takes the screen
#if defined(HAS_TX_STATUS_PAGE) && !HAS_TX_STATUS_PAGE
static inline void txStatusPageLoop(void) {}
#else
void txStatusPageLoop(void);         // every loop pass, after mainStartTimeLoop()
#endif
bool txStatusPageOnScreen(void);     // the other timed redraws keep off while true
