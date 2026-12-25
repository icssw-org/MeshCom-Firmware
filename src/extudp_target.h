#ifndef EXTUDP_TARGET_H
#define EXTUDP_TARGET_H

// Extern-UDP target address check (EXT-03). The node sends every frame it
// hears as JSON to node_extern:1799. A broadcast target turns that into a
// flood of the whole LAN (seen in the field: 255.255.255.255 configured), so
// the limited broadcast, the directed broadcast of the node's own subnet,
// multicast, 0.0.0.0 and the node's own address are refused -- in the
// --extudpip command (web GUI and app go through it) and again when the
// socket is started, which also covers a value already stored in flash.
//
// Pure C++, no Arduino includes: test/test_extudp_target/ runs it on the host.

#include <cstdint>
#include <cstdio>
#include <cstring>

enum ExtudpTargetVerdict
{
    EXTUDP_TARGET_OK = 0,
    EXTUDP_TARGET_LIMITED_BROADCAST,    // 255.255.255.255
    EXTUDP_TARGET_DIRECTED_BROADCAST,   // the broadcast address of own_ip/netmask
    EXTUDP_TARGET_MULTICAST,            // 224.0.0.0/4
    EXTUDP_TARGET_UNSPECIFIED,          // 0.0.0.0
    EXTUDP_TARGET_OWN_IP                // the node itself
};

// Strict dotted quad: four decimal octets 0..255, nothing else. Hostnames
// return false and are left to DNS (ESP32) or to IPAddress::fromString().
inline bool extudp_parse_ipv4(const char *s, uint32_t &out)
{
    if (s == nullptr)
        return false;
    uint32_t v = 0;
    int octets = 0;
    const char *p = s;
    while (*p != '\0')
    {
        if (*p < '0' || *p > '9')
            return false;
        unsigned n = 0;
        int digits = 0;
        while (*p >= '0' && *p <= '9')
        {
            n = n * 10 + (unsigned)(*p - '0');
            if (n > 255 || ++digits > 3)
                return false;
            p++;
        }
        v = (v << 8) | n;
        octets++;
        if (*p == '.')
        {
            if (octets == 4 || p[1] == '\0')
                return false;
            p++;
        }
        else if (*p != '\0')
            return false;
    }
    if (octets != 4)
        return false;
    out = v;
    return true;
}

// A netmask is usable when it is a contiguous run of ones followed by zeros
// and leaves room for a broadcast address (/0 .. /30).
static inline bool extudp_mask_usable(uint32_t mask)
{
    if (mask == 0xFFFFFFFFu || mask == 0xFFFFFFFEu)
        return false;
    uint32_t inv = ~mask;
    return (inv & (inv + 1)) == 0;   // ~mask is 2^n - 1
}

static inline ExtudpTargetVerdict extudp_target_check(const char *target, const char *own_ip, const char *netmask)
{
    uint32_t t;
    if (!extudp_parse_ipv4(target, t))
        return EXTUDP_TARGET_OK;   // hostname: resolved later, the resolved address is checked again
    if (t == 0xFFFFFFFFu)
        return EXTUDP_TARGET_LIMITED_BROADCAST;
    if (t == 0)
        return EXTUDP_TARGET_UNSPECIFIED;
    if ((t & 0xF0000000u) == 0xE0000000u)
        return EXTUDP_TARGET_MULTICAST;

    uint32_t own, mask;
    if (extudp_parse_ipv4(own_ip, own))
    {
        if (t == own)
            return EXTUDP_TARGET_OWN_IP;
        if (extudp_parse_ipv4(netmask, mask) && extudp_mask_usable(mask))
        {
            if (t == ((own & mask) | ~mask))
                return EXTUDP_TARGET_DIRECTED_BROADCAST;
        }
    }
    return EXTUDP_TARGET_OK;
}

static inline const char *extudp_target_reason(ExtudpTargetVerdict v)
{
    switch (v)
    {
        case EXTUDP_TARGET_LIMITED_BROADCAST:  return "255.255.255.255 is the limited broadcast";
        case EXTUDP_TARGET_DIRECTED_BROADCAST: return "the broadcast address of the own subnet";
        case EXTUDP_TARGET_MULTICAST:          return "a multicast address";
        case EXTUDP_TARGET_UNSPECIFIED:        return "0.0.0.0 is not a destination";
        case EXTUDP_TARGET_OWN_IP:             return "the node's own address";
        default:                               return "ok";
    }
}

// #1252: false for an empty field and for "none" (the factory value). "off" was never a target either.
static inline bool extudp_target_set(const char *s)
{
    if (s == nullptr || *s == '\0')
        return false;
    const char *const unset[] = {"none", "off"};
    for (const char *w : unset)
    {
        size_t i = 0;
        while (w[i] != '\0' && (s[i] | 0x20) == w[i])
            i++;
        if (w[i] == '\0' && s[i] == '\0')
            return false;
    }
    return true;
}

// A DNS name: letters, digits, '-' and '_' in labels of 1 to 63 characters. The last label needs a letter, so a
// mistyped address ("192.168.1.500", "192.168.1") is no name.
static inline bool extudp_is_name(const char *s)
{
    size_t label = 0;
    bool letter = false;
    if (s == nullptr)
        return false;
    for (; *s != '\0'; s++)
    {
        const char c = *s;
        const bool alpha = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
        if (c == '.')
        {
            if (label == 0)
                return false;
            if (s[1] == '\0')   // one trailing dot (fully qualified) is legal
                break;
            label = 0;
            letter = false;
            continue;
        }
        if (!alpha && !(c >= '0' && c <= '9') && c != '-' && c != '_')
            return false;
        letter = letter || alpha;
        if (++label > 63)
            return false;
    }
    return label > 0 && letter;
}

// Reason why the --extudpip argument cannot be stored, nullptr if it can. cap: size of the settings field.
// names: the board has a resolver (ESP32). Broadcast and own address: extudp_target_check().
static inline const char *extudp_target_unusable(const char *s, size_t cap, bool names)
{
    if (strlen(s) >= cap)
        return "longer than 39 characters";
    uint32_t v;
    if (extudp_parse_ipv4(s, v))
        return nullptr;
    if (!extudp_is_name(s))
        return names ? "neither an IP address nor a name" : "not an IP address";
    return names ? nullptr : "this board needs an IP address, it cannot look up names";
}

#endif // EXTUDP_TARGET_H
