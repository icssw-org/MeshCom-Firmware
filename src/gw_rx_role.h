// what a gateway does with a text it hears on the air. Everything here depends on `serverAlive`
// (gwLinkServerAlive()), not on the gateway switch alone: a gateway that has lost its server acknowledges
// nothing and relays like a plain node. The upload path stays on bGATEWAY, so a text is still held for later.
#pragma once

#include <string.h>

enum GwRxAck
{
    GW_RXACK_NONE,
    GW_RXACK_PHONE,     // own message to all heard back: status 0x01 to the phone
    GW_RXACK_AIR        // gateway ACK (0x41) on the air
};

static inline GwRxAck gwRxAck(bool serverAlive, bool ownMsg, const char *dest, bool isGroup)
{
    if (!serverAlive)
        return GW_RXACK_NONE;
    const bool toAll = strcmp(dest, "*") == 0;
    if (ownMsg)
        return toAll ? GW_RXACK_PHONE : GW_RXACK_NONE;
    // a DM gets its ACK from the addressed node, not from the gateway
    return (toAll || isGroup || strcmp(dest, "WLNK-1") == 0 || strcmp(dest, "APRS2SOTA") == 0) ? GW_RXACK_AIR : GW_RXACK_NONE;
}

// Destinations the server delivers: no need to relay them once it has the frame.
static inline bool gwServerOnlyDest(const char *dest)
{
    return strcmp(dest, "WLNK-1") == 0 || strcmp(dest, "APRS2SOTA") == 0 || strcmp(dest, "100001") == 0;
}

// true: the gateway keeps the frame off the air because it already took its hops (path cap of the gateway).
static inline bool gwPathCapped(char type, int pathCnt, int maxHopText, int maxHopPos)
{
    return (type == ':' && pathCnt >= maxHopText + 1) || (type == '!' && pathCnt >= maxHopPos + 1);
}
