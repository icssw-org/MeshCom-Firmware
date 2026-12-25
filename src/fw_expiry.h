// IDEE-08: firmware age. FW_EXPIRY_DAYS after the build date the node stops RX and TX: 365 days, 90 in a build
// with the dev channel (MC_AU_DEV_CHANNEL: fork CI releases and local fork builds).
//
// Why a node may stop itself. All nodes share one frequency, so an outdated one harms everybody, not only its
// owner, and nobody can switch it off from outside:
//   - It cannot be reached. Receivers and the server can ignore an old version, the old node still transmits.
//     Firmware since 2026-05 drops frames older than 4.35a and those nodes are still on the air.
//   - Old defects stay on the air for ever: firmware before 4.35p transmits without listening first (no CAD),
//     builds before 2026-08-27 flood the server with HEY frames when millis() wraps after 49.7 days.
//   - A change of the frame format can only replace the old one when the
//     nodes that cannot read it are gone.
// Why 365 days: one update a year is enough to stay on the air, and the node warns for the last FW_WARN_DAYS.
// Why 90 days with the dev channel: these are test builds. A defect in one must leave the air by itself.
//
// What keeps it fair: only LoRa stops, web, BLE and update go on; any newer build, also one compiled from the
// same source, starts the period again; without a trusted clock (GPS, NTP, an RTC chip set by them) the age does
// not advance, so a node that has none of them does not expire.
//
// Pure logic, header-only, no Arduino includes. Wiring (boot, nightly, TX/RX gate, banner) lives elsewhere.
// Trusted date sources: GPS, NTP and the RTC chip only. {CET} over LoRa, --setdate (CMD), the phone app
// (PHONE) and soft-serial (SER) never move the stored date. The stored day (settings key node_fwtday)
// only ages forward, is ignored before build_day and is clamped to build_day + FW_EXPIRY_PLAUSIBLE_DAYS.
#pragma once

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "clock_valid.h" // mcBuildYear, mcBdMonthAt, mcBdDigit

#if defined(MC_AU_DEV_CHANNEL)
#define FW_EXPIRY_DAYS 90U  // test builds: a defect must not stay on the air
#else
#define FW_EXPIRY_DAYS 365U // releases: one update a year
#endif
#define FW_EXPIRY_PLAUSIBLE_DAYS 400U

// Bench tests may pin the build date: -D MC_FW_BUILD_DATE_OVERRIDE=\"Jan 01 2026\"
#ifdef MC_FW_BUILD_DATE_OVERRIDE
#define FW_BUILD_DATE MC_FW_BUILD_DATE_OVERRIDE
#else
#define FW_BUILD_DATE __DATE__
#endif

// An unparsable build date would make fwBuildDayIndex() return 0 and fwExpired() never fire (fail open,
// silently). mcBuildYear() is constexpr, so the build breaks instead.
static_assert(mcBuildYear(FW_BUILD_DATE) != 0, "FW_BUILD_DATE does not parse (expected \"Mmm dd yyyy\"): firmware expiry would fail open");

// Days since 2000-01-01 (civil calendar, proleptic Gregorian). 0 for an invalid date (year < 2000,
// month 1..12, day 1..31).
inline uint32_t fwDayIndex(int year, int month, int day)
{
    if (year < 2000 || year > 2999 || month < 1 || month > 12 || day < 1 || day > 31)
        return 0;
    int y = year - (month <= 2 ? 1 : 0);
    int era = y / 400;
    int yoe = y - era * 400;
    int doy = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    long days = (long)era * 146097L + doe - 719468L; // days since 1970-01-01
    long idx = days - 10957L;                        // 2000-01-01 is day 10957 since 1970
    return idx > 0 ? (uint32_t)idx : 0;
}

// __DATE__ "Mmm dd yyyy" ("Dec  7 2026" with space-padded day). 0 on parse failure.
inline uint32_t fwBuildDayIndex(const char *date)
{
    int year = mcBuildYear(date); // validates "Mmm ? ? yyyy" shape and the month name
    if (year == 0)
        return 0;
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    int month = 0;
    for (int i = 0; i < 12; i++)
        if (strncmp(date, months + i * 3, 3) == 0)
        {
            month = i + 1;
            break;
        }
    int d4 = date[4], d5 = date[5];
    int day;
    if (d4 == ' ' && mcBdDigit((char)d5))
        day = d5 - '0';
    else if (mcBdDigit((char)d4) && mcBdDigit((char)d5))
        day = (d4 - '0') * 10 + (d5 - '0');
    else
        return 0;
    return fwDayIndex(year, month, day);
}

// Source names as passed to CLK_SRC() / cTimeSource: "GPS", "NTP", "RTC" are trusted.
// Not trusted: "CET" (LoRa frame), "CMD" (--setdate), "PHONE" (app), "SER" (soft-serial), "INIT", NULL.
inline bool fwTimeSourceTrusted(const char *src)
{
    return src != nullptr && (strcmp(src, "GPS") == 0 || strcmp(src, "NTP") == 0 || strcmp(src, "RTC") == 0);
}

// New stored day. A clock day moves it (forward only) when the clock is valid, the source is trusted and the
// day is not before build_day. A day after build_day + 400 is clamped to build_day + 400, not ignored: a node
// that was shelved and comes back much later must expire (400 > FW_EXPIRY_DAYS). stored_day 0 starts from build_day.
// Unparsable build (0): unchanged.
inline uint32_t fwTrustedDay(uint32_t clock_day, bool clock_valid, bool source_trusted, uint32_t stored_day,
                             uint32_t build_day)
{
    if (build_day == 0)
        return stored_day;
    if (stored_day == 0)
        stored_day = build_day;
    if (clock_valid && source_trusted && clock_day >= build_day)
    {
        if (clock_day > build_day + FW_EXPIRY_PLAUSIBLE_DAYS)
            clock_day = build_day + FW_EXPIRY_PLAUSIBLE_DAYS;
        if (clock_day > stored_day)
            return clock_day;
    }
    return stored_day;
}

// Expired when the trusted day is FW_EXPIRY_DAYS or more days after the build day. Unparsable build never expires.
inline bool fwExpired(uint32_t build_day, uint32_t trusted_day)
{
    return build_day != 0 && trusted_day >= build_day + FW_EXPIRY_DAYS;
}

// Source trust with the RTC rule: "GPS" and "NTP" always count; "RTC" only when the chip was last written from
// GPS or NTP (settings key node_rtctrust). A hand-set or phone-set RTC date could otherwise keep the node
// expired until a reflash.
inline bool fwSourceTrusted(const char *src, bool rtc_trusted)
{
    if (!fwTimeSourceTrusted(src))
        return false;
    return strcmp(src, "RTC") != 0 || rtc_trusted;
}

// Days left until expiry (build_day + FW_EXPIRY_DAYS - trusted_day). Negative or 0 when expired. Unparsable build: a large
// value (never expires).
inline int fwDaysLeft(uint32_t build_day, uint32_t trusted_day)
{
    if (build_day == 0)
        return 32767;
    return (int)(build_day + FW_EXPIRY_DAYS) - (int)trusted_day;
}

#define FW_WARN_DAYS 30

// Banner decision: 0 none, 1 "expires in N days" (fewer than FW_WARN_DAYS left), 2 expired.
inline int fwBannerKind(uint32_t build_day, uint32_t trusted_day)
{
    if (fwExpired(build_day, trusted_day))
        return 2;
    return fwDaysLeft(build_day, trusted_day) < (int)FW_WARN_DAYS ? 1 : 0;
}

// Banner text for a fwBannerKind(): kind 2 "FW expired - update", kind 1 "FW expires in N d - update", else
// nullptr. N is clamped to 0..99. Returns buf.
inline const char *fwBannerFormat(int kind, int days_left, char *buf, size_t n)
{
    if (buf == nullptr || n == 0)
        return nullptr;
    if (kind == 2)
    {
        snprintf(buf, n, "FW expired - update");
        return buf;
    }
    if (kind == 1)
    {
        if (days_left < 0)
            days_left = 0;
        if (days_left > 99)
            days_left = 99;
        snprintf(buf, n, "FW expires in %d d - update", days_left);
        return buf;
    }
    return nullptr;
}

// Short form of fwBannerFormat() for 21-character status lines: "FW expired: update" (kind 2),
// "FW exp in 29d:update" (kind 1, N clamped to 0..99), else nullptr. At most 20 characters. Returns buf.
inline const char *fwBannerFormatShort(int kind, int days_left, char *buf, size_t n)
{
    if (buf == nullptr || n == 0)
        return nullptr;
    if (kind == 2)
    {
        snprintf(buf, n, "FW expired: update");
        return buf;
    }
    if (kind == 1)
    {
        if (days_left < 0)
            days_left = 0;
        if (days_left > 99)
            days_left = 99;
        snprintf(buf, n, "FW exp in %dd:update", days_left);
        return buf;
    }
    return nullptr;
}
