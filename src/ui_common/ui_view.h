// Texts that every T-Deck shows: time or age, one MHeard row, the GPS and TRACK view. The screens (table,
// columns, text area) stay with each device.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "nbr_views.h"

// Local time "HH:MM" of an event `age_min` minutes ago, or "<age>m" without a valid clock.
void uiTimeOrAge(uint16_t age_min, char *out, size_t outlen);

// One MHeard row as cell texts; a screen shows the columns it has room for. Unknown values are "   -".
struct UiMhRow
{
    char call[NBR_CALL_LEN];
    char time[8];
    char type[8];
    char hw[24];
    char rssi[8];
    char snr[8];
    char count[8];
};

// Row `idx` (from nbrMhRows()) of nbrMatrix. false: no MHeard row, *row is unchanged.
bool uiMhRow(int idx, uint16_t now_min, UiMhRow *row);

// The GPS / TRACK view. With a fix, `nextOwnLine` puts interval and countdown on two lines (RATE, NEXT) at
// the end (T-Deck Pro); else both share the RATE line (T-Deck).
void uiTrackText(char *out, size_t outlen, bool nextOwnLine);
