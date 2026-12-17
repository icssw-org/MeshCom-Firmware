// gw_port_rotate.h -- NAT reconnect: reopen the server socket on a new local
// port after 3 min without any server frame, then 6, 12, 24 min, then every
// 30 min. Pure and platform-neutral (compiled into the native suite); the
// callers pass millis(), the link state and the receive counter.
//
// Why: a router that keeps its old NAT entry after a new public address keeps
// forwarding the server's replies to the dead address as long as our 30 s
// keepalive refreshes that entry. A new local port gets a new entry.
// Users: src/esp32/gateway_service_esp32.cpp, src/nrf52/gateway_service_nrf52.cpp.
#ifndef GW_PORT_ROTATE_H
#define GW_PORT_ROTATE_H
#include <stdint.h>

#define GW_ROT_FIRST_MS 180000UL    // 3 min without a server frame
#define GW_ROT_MAX_MS   1800000UL   // retry interval is capped at 30 min

struct GwPortRotate { uint32_t since; uint32_t wait; uint32_t rxSeen; bool armed; };

// eligible: gateway on, link up, server address known, node not refused by the server.
//           While false the timer is disarmed and starts again (3 min) when it turns true.
// rxCount:  number of frames received from the server (gwLinkRxCount()).
// Returns true when the socket must be reopened on a new local port.
inline bool gwPortRotateTick(GwPortRotate &s, bool eligible, uint32_t rxCount, uint32_t now)
{
    if (!eligible) { s.armed = false; return false; }
    if (!s.armed || rxCount != s.rxSeen)
    {
        s.armed = true; s.since = now; s.wait = GW_ROT_FIRST_MS; s.rxSeen = rxCount;
        return false;
    }
    if ((uint32_t)(now - s.since) < s.wait) return false;
    s.since = now;
    s.wait = (s.wait >= GW_ROT_MAX_MS / 2) ? GW_ROT_MAX_MS : s.wait * 2;
    return true;
}

// 40000..48999: below the lwIP ephemeral range (49152 and up); never the current port
inline uint16_t gwPortPick(uint32_t rnd, uint16_t current)
{
    uint16_t p = (uint16_t)(40000u + rnd % 9000u);
    if (p == current) p = (p == 48999u) ? 40000u : (uint16_t)(p + 1);
    return p;
}
#endif
