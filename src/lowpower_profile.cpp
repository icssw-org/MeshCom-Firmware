// Low power switch and power hint (platform-neutral). Contract: lowpower_profile.h.
#include "lowpower_profile.h"
#include "meshcom_settings.h"
#include <stdio.h>

bool lowpowerActive(void)
{
    return MC_LP_SUPPORTED && meshcom_settings.node_lowpower;
}

#if MC_LP_TWO_PLLS
#include <Arduino.h>
uint32_t lowpowerCpuMhz(void) { return getCpuFrequencyMhz(); }
#else
uint32_t lowpowerCpuMhz(void) { return 0; }
#endif

static char s_keptReason[240];

void lowpowerSetKeptReason(const char *text)
{
    snprintf(s_keptReason, sizeof(s_keptReason), "%s", text ? text : "");
}

const char *lowpowerKeptReason(void)
{
    return lowpowerActive() ? s_keptReason : "";
}
