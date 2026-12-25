// RTC-06: nRF52 decision "is the clock valid this pass, and are node_date_* synced from it".
// Pure, header-only, no Arduino includes. Year validity comes from mcClockYearValid (clock_valid.h).
#pragma once

#include <stdbool.h>

struct McClockSyncIn
{
    bool rtcPresent;      // RTC chip found and holding a valid time (rtcTimeValid())
    bool rtcReadOk;       // RTC read this pass gave a valid year and was applied to MyClock
    bool timeSrcValid;    // GPS fix with a usable date or valid NTP time this pass
    bool myClockYearOk;   // mcClockYearValid(MyClock.Year(), build year)
    bool gpsFix;          // GPS fix with a usable date this pass (gpsFixHasTime())
};

struct McClockSyncOut
{
    bool clockValid;      // run MyClock.CheckEvent() and sync node_date_*
    bool syncNodeDate;    // call syncNodeDateFromClock()
    bool writeRtc;        // RTC may be written from MyClock (still rate limited by the caller)
};

// GPS fix with a plausible MyClock year on an RTC board: the RTC is written from the clock.
inline bool mcClockSyncWriteRtc(bool rtcPresent, bool gpsFix, bool myClockYearOk)
{
    return rtcPresent && gpsFix && myClockYearOk;
}

inline McClockSyncOut mcClockSyncDecide(const McClockSyncIn &in)
{
    McClockSyncOut out;
    if (!in.rtcPresent)
        out.clockValid = true;   // unchanged: no RTC, the clock always runs
    else
        // RTC read ok, or GPS/NTP time with a valid year (RTC-06: previously false with RTC + GPS fix)
        out.clockValid = in.rtcReadOk || (in.timeSrcValid && in.myClockYearOk);
    out.syncNodeDate = out.clockValid;
    out.writeRtc = mcClockSyncWriteRtc(in.rtcPresent, in.gpsFix, in.myClockYearOk);
    return out;
}
