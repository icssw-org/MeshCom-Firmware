#include "fw_expiry_runtime.h"

#include <Arduino.h>

#include "clock.h"
#include "configuration.h"
#include "fw_expiry.h"
#include "loop_functions.h"   // save_settings() via the platform flash header
#include "loop_functions_extern.h"
#include "meshcom_settings.h"

bool bFwExpired = false;

void fwExpiryRecompute(void)
{
    const uint32_t build = fwBuildDayIndex(FW_BUILD_DATE);
    const bool valid = mcClockYearValid(MyClock.Year(), mcBuildYear(FW_BUILD_DATE));
    const uint32_t clockDay = fwDayIndex(MyClock.Year(), MyClock.Month(), MyClock.Day());
    const bool trusted = fwSourceTrusted(cTimeSource, meshcom_settings.node_rtctrust);

    const uint32_t stored = meshcom_settings.node_fwtday;
    const uint32_t next = fwTrustedDay(clockDay, valid, trusted, stored, build);
    if (next != stored)
    {
        meshcom_settings.node_fwtday = next;
        save_settings();
    }
    bFwExpired = fwExpired(build, next);
}

bool fwExpiryActive(void)
{
    return bFwExpired;
}

int fwExpiryDaysLeft(void)
{
    uint32_t stored = meshcom_settings.node_fwtday;
    const uint32_t build = fwBuildDayIndex(FW_BUILD_DATE);
    if (stored == 0)
        stored = build;
    return fwDaysLeft(build, stored);
}

const char *fwExpiryBannerText(void)
{
    static char buf[32];
    const uint32_t build = fwBuildDayIndex(FW_BUILD_DATE);
    uint32_t stored = meshcom_settings.node_fwtday;
    if (stored == 0)
        stored = build;
    const int kind = bFwExpired ? 2 : fwBannerKind(build, stored);
    return fwBannerFormat(kind, fwDaysLeft(build, stored), buf, sizeof(buf));
}

const char *fwExpiryBannerShort(void)
{
    static char buf[24];
    const uint32_t build = fwBuildDayIndex(FW_BUILD_DATE);
    uint32_t stored = meshcom_settings.node_fwtday;
    if (stored == 0)
        stored = build;
    const int kind = bFwExpired ? 2 : fwBannerKind(build, stored);
    return fwBannerFormatShort(kind, fwDaysLeft(build, stored), buf, sizeof(buf));
}
