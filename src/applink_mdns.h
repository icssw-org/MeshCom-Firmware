// AppLink mDNS advertising plan (pure, host-testable). The node advertises _meshcom._tcp whenever it has a
// network; the TXT key "al" tells the app why a login may not work.
#pragma once
#include <stdint.h>

enum AlMdnsState : uint8_t { AL_MDNS_ON, AL_MDNS_NOPW, AL_MDNS_OFF, AL_MDNS_DOWN };

struct AlMdnsPlan
{
    bool advertise;
    AlMdnsState al;
};

inline AlMdnsPlan alMdnsPlan(bool applink_on, bool pw_set, bool net_up, bool listening)
{
    AlMdnsPlan p;
    p.advertise = net_up;
    p.al = !applink_on ? AL_MDNS_OFF : !pw_set ? AL_MDNS_NOPW : listening ? AL_MDNS_ON : AL_MDNS_DOWN;
    return p;
}

inline const char *alMdnsStateText(AlMdnsState s)
{
    switch (s)
    {
    case AL_MDNS_ON: return "on";
    case AL_MDNS_NOPW: return "nopw";
    case AL_MDNS_OFF: return "off";
    default: return "down";
    }
}

// When applinkLoop() calls the refresh: the plan changed since the last successful apply, or the last apply failed
// (valid == false) and its retry time has come. A failed mDNS start is retried every APPLINK_MDNS_RETRY_MS, not on
// every loop pass. Wrap-safe.
#define APPLINK_MDNS_RETRY_MS 5000u
inline bool alMdnsShouldRefresh(bool valid, AlMdnsPlan last, AlMdnsPlan cur, uint32_t now_ms, uint32_t retry_at_ms)
{
    if (!valid)
        return (int32_t)(now_ms - retry_at_ms) >= 0;
    return cur.advertise != last.advertise || cur.al != last.al;
}
