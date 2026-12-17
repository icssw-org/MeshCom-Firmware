#pragma once
// WEBUI-EXT-APRSWX B.7: one function decides whether "--aprswx on", the web switch, "--sendaprswx" and
// "Send weather report now" are refused, and says why. Pure C/C++, header-only, host-testable.
// Only missing configuration refuses; no IP, no position yet, a sensor that reads nothing are states, not refusals.

#include <stdbool.h>
#include <stdint.h>
#include "aprs_wx_fields.h"

struct AprsWxRefuseIn
{
    bool wxcall_ok;       // WX call set, valid and different from the node call (aprsIsWxCall())
    bool passcode_set;    // node_aprsispass not empty
    bool wifi_ok;         // Wi-Fi name set and AP mode off (wifiAprsWxWantsStart())
    uint8_t fields_mask;  // APRSWX_F_* of the selection
};

#define APRSWX_REFUSE_WXCALL "Set a WX call first (CALL-SSID, not the node call)."
#define APRSWX_REFUSE_PASS   "Set the APRS-IS passcode first."
#define APRSWX_REFUSE_WIFI   "Set a Wi-Fi network first (Settings, IP network; AP mode off)."

// NULL = go ahead, else the text of the first failing check (table order of B.7).
static inline const char *aprsWxRefuseWhy(const AprsWxRefuseIn &in)
{
    if(!in.wxcall_ok)
        return APRSWX_REFUSE_WXCALL;
    if(!in.passcode_set)
        return APRSWX_REFUSE_PASS;
    if(!in.wifi_ok)
        return APRSWX_REFUSE_WIFI;
    if(!(in.fields_mask & APRSWX_F_VALUE_ANY))
        return APRSWX_WHY_NONE;
    return NULL;
}
