#pragma once
// MCFW-WX1: APRS-IS weather uplink over Wi-Fi (ESP32 only; nRF52 gets no-op stubs).
// Non-blocking: every call does at most one short step (no delay(), no blocking connect/read).

#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "aprs_wx_fields.h"

// Call from the main loop ONLY while bAPRSWX is set: steps a running session and
// runs the interval timer (node_aprswxint minutes). One attempt per cycle.
void aprsWxLoop(void);

// --sendaprswx: start one cycle now (needs bAPRSWX, IP, position and a reading). Prints why not.
bool aprsWxSendNow(void);

// Re-arm the interval timer (first cycle ~immediately) after "--aprswx on".
void aprsWxRearm(void);

// Drop a running session (after "--aprswx off").
void aprsIsAbort(void);

bool aprsIsBusy(void);

// WEBUI-EXT-APRSWX B.7: the first missing setting (exact refusal text), NULL = go ahead. ESP32 only; nRF52: NULL.
const char *aprsWxRefuseNow(void);

// WEBUI-EXT-APRSWX B.6: state for GET /aprswxpreview. line = the exact upload line (empty if none can be built),
// text = plain text of the values, missing = first refusal text (empty = none), last = last attempt.
struct AprsWxPreview
{
    bool on;
    char fields[APRSWX_FIELDS_BUF];
    char line[180];
    char text[160];
    char missing[96];
    char last_t[8];
    char last_result[40];
};
void aprsWxPreview(AprsWxPreview *p);
