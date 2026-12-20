// IDEE-08 runtime: boot / nightly recompute of the firmware-age state. Decision logic is pure (fw_expiry.h).
#pragma once

#include <stdbool.h>

extern bool bFwExpired;

// Read the clock day, its validity and source, move node_fwtday forward (saves settings only on change) and
// set bFwExpired. Call after settings load, after the first trusted time source, and at every day change.
void fwExpiryRecompute(void);

bool fwExpiryActive(void);            // true when the firmware is expired: stop RX and TX
int fwExpiryDaysLeft(void);           // days to expiry from the stored day; <= 0 expired
const char *fwExpiryBannerText(void); // "FW expired - update", "FW expires in N d - update" (< 30 d) or nullptr
const char *fwExpiryBannerShort(void); // same as fwExpiryBannerText() in <= 20 chars for 21-column status lines
