/**
 * Check of an IPv4 setting (own IP, gateway, netmask, DNS) before it is stored.
 *
 * NOT for settings that also take a host name (NTP server, external UDP target).
 *
 * "" and "none" (any case) are valid: they clear the setting. The dotted form
 * must be exact, because the consumers hand the stored text to
 * IPAddress::fromString(), which tolerates no blank or line end and, on failure,
 * leaves a partly written address behind.
 *
 * Arduino-free so test_ipv4_check can run it on the host.
 */
#ifndef IPV4_CHECK_H
#define IPV4_CHECK_H

#include <stdint.h>

/** "" or "none" in any case. */
inline bool ipv4ClearValue(const char *s)
{
    if (!*s)
        return true;

    // ASCII lower case by hand; the first mismatch ends the comparison, so a shorter string is safe
    return (s[0] | 0x20) == 'n' && (s[1] | 0x20) == 'o' && (s[2] | 0x20) == 'n' &&
           (s[3] | 0x20) == 'e' && s[4] == '\0';
}

/** Four decimal parts of 1 to 3 digits, each 0..255, and nothing else. */
inline bool ipv4Parse(const char *s, uint32_t *out)
{
    uint32_t addr = 0;

    for (int part = 0; part < 4; ++part)
    {
        unsigned value = 0;
        int digits = 0;

        while (*s >= '0' && *s <= '9' && digits < 3)
        {
            value = value * 10 + (unsigned)(*s++ - '0');
            ++digits;
        }

        if (digits == 0 || value > 255)
            return false;

        if (*s != (part < 3 ? '.' : '\0'))
            return false;

        if (part < 3)
            ++s;

        addr = (addr << 8) | value;
    }

    *out = addr;
    return true;
}

/** True for a value an IP, gateway or DNS setting may hold; 0.0.0.0 included. */
inline bool ipv4SettingOk(const char *s)
{
    uint32_t addr = 0;
    return s && (ipv4ClearValue(s) || ipv4Parse(s, &addr));
}

/** As ipv4SettingOk(), and the ones of a netmask are contiguous from the left. */
inline bool ipv4MaskOk(const char *s)
{
    if (!s)
        return false;

    if (ipv4ClearValue(s))
        return true;

    uint32_t mask = 0;
    if (!ipv4Parse(s, &mask))
        return false;

    const uint32_t host = ~mask;
    return (host & (host + 1u)) == 0;
}

#endif // IPV4_CHECK_H
