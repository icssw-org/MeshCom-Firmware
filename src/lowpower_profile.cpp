// PWR-02: boot latch of the low-power relay profile (platform-neutral). Contract and decision: lowpower_profile.h.
#include "lowpower_profile.h"
#include <stdio.h>

static bool s_latched = false;
static bool s_active = false;

bool lowpowerActive(void)
{
    return s_active;
}

void lowpowerLatch(bool settingOn)
{
    if (s_latched)
        return;
    s_latched = true;
    s_active = lpProfileDecide(MC_LP_SUPPORTED != 0, settingOn);
}

// PWR-02 power hint (operator 2026-12-17): what stays on, set once by the platform glue.
static char s_keptReason[240];

void lowpowerSetKeptReason(const char *text)
{
    snprintf(s_keptReason, sizeof(s_keptReason), "%s", text ? text : "");
}

const char *lowpowerKeptReason(void)
{
    return s_keptReason;
}
