// LIVE-HAZ-01 W1 (LIVE-08, LIVE-12, decision D2): clock validity by build year and UTC offset in seconds.
// Header-only, no Arduino includes.
#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>

// Build year from __DATE__ ("Sep 25 2026", day space-padded; same format fwTlsBuildFloor in fw_tls_time.h
// parses). Returns the 4-digit year, 0 when the string does not parse. NULL is allowed and returns 0.
// C++11 constexpr (the board toolchains compile gnu++11): single-return helpers, no loops or locals.
constexpr bool mcBdMonthAt(const char *d, const char *m, int i)
{
    return i < 12 && ((d[0] == m[i * 3] && d[1] == m[i * 3 + 1] && d[2] == m[i * 3 + 2]) || mcBdMonthAt(d, m, i + 1));
}
constexpr bool mcBdDigit(char c)
{
    return c >= '0' && c <= '9';
}
constexpr int mcBuildYear(const char *date)
{
    // reads stop at the first mismatch, so a short string never reads past its NUL
    return (date != nullptr && mcBdMonthAt(date, "JanFebMarAprMayJunJulAugSepOctNovDec", 0) && date[3] == ' ' &&
            date[4] != '\0' && date[5] != '\0' && date[6] == ' ' && mcBdDigit(date[7]) && mcBdDigit(date[8]) &&
            mcBdDigit(date[9]) && mcBdDigit(date[10]))
               ? (date[7] - '0') * 1000 + (date[8] - '0') * 100 + (date[9] - '0') * 10 + (date[10] - '0')
               : 0;
}

// D2: the clock is valid when its year is at least the firmware's build year. floor_year 0 (unparsable build
// date) or negative falls back to year >= 2024.
inline bool mcClockYearValid(int year, int floor_year)
{
    return year >= (floor_year > 0 ? floor_year : 2024);
}

// UTC offset in hours -> seconds, rounded to the nearest second, clamped to -12..+14 h; NaN/inf -> 0.
inline int32_t mcUtcOffsetSeconds(float hours)
{
    if (!isfinite(hours))
        return 0;
    if (hours < -12.0f)
        hours = -12.0f;
    else if (hours > 14.0f)
        hours = 14.0f;
    return (int32_t)lroundf(hours * 3600.0f);
}

// LIVE-FU-01: the clock comes from a real time source (not the INIT placeholder and not the CPU free-run that
// starts from the time restored from flash). cTimeSource values: GPS, NTP, RTC, PHONE (phone_commands), CMD and
// HAND (--setdate / command_functions), {CET} (loop_functions, written with braces; CLK_SRC name "CET"), SER
// (softser) are real; INIT and CPU are not. NULL/unknown -> false. Header-only, gnu++11.
inline bool mcClockSourceReal(const char *src)
{
    if (src == nullptr)
        return false;
    const char *const real[] = {"GPS", "NTP", "RTC", "PHONE", "CMD", "HAND", "CET", "{CET}", "SER"};
    for (size_t i = 0; i < sizeof(real) / sizeof(real[0]); i++)
    {
        size_t k = 0;
        while (real[i][k] != '\0' && src[k] == real[i][k])
            k++;
        if (real[i][k] == '\0' && src[k] == '\0')
            return true;
    }
    return false;
}
