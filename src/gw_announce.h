// GWUP-01: gateway announcement follows server reachability.
//
// A node with --gateway on (bGATEWAY stays set; it keeps reconnecting) announces
// itself in its HEY as gateway ("HG") only while the MeshCom server answers
// (gwLinkAnnounceAlive(), src/gw_link_status.h; a reconnect alone does not count). When the server stops answering
// it announces "H" instead, and "HG" again once it answers.
//
// Contract of gwAnnounceUpdate():
//  - gateway == false: announced_gw = false at once, no hold (the --gateway off
//    command has its own HEY path). Returns true only if it was true.
//  - gateway == true: desired = server_alive. A change is made if it is the very
//    first change since gwAnnounceInit() (free, so a freshly booted gateway
//    announces HG as soon as the server answers) or if at least
//    GW_ANNOUNCE_MIN_CHANGE_MS passed since the last change (wrap-safe).
//  - Returns true iff announced_gw changed in this call; the caller then sends a
//    HEY at once (heyGatewayChanged()).
// Pure and platform-neutral: no Arduino includes.
#ifndef GW_ANNOUNCE_H
#define GW_ANNOUNCE_H

#include <stdint.h>

#ifndef GW_ANNOUNCE_MIN_CHANGE_MS
#define GW_ANNOUNCE_MIN_CHANGE_MS (5UL * 60UL * 1000UL)
#endif

struct GwAnnounce {
    bool announced_gw;
    bool changed_once;
    uint32_t last_change_ms;
};

inline void gwAnnounceInit(GwAnnounce &s)
{
    s.announced_gw = false;
    s.changed_once = false;
    s.last_change_ms = 0;
}

inline bool gwAnnounceUpdate(GwAnnounce &s, bool gateway, bool server_alive, uint32_t now_ms)
{
    if (!gateway) {
        bool was = s.announced_gw;
        s.announced_gw = false;
        return was;
    }

    if (server_alive == s.announced_gw)
        return false;

    if (s.changed_once &&
        (uint32_t)(now_ms - s.last_change_ms) < (uint32_t)GW_ANNOUNCE_MIN_CHANGE_MS)
        return false;

    s.announced_gw = server_alive;
    s.changed_once = true;
    s.last_change_ms = now_ms;
    return true;
}

#endif // GW_ANNOUNCE_H
