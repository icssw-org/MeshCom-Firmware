// What every T-Deck does with its setup and message fields: one place for T-Deck, T-Deck Plus and T-Deck Pro.
// The screens stay with each device; reading, checking, storing and sending the fields is here.
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <lvgl.h>
#include "alt_qnh.h"
#include "num_parse.h"
#include "scan_num.h"

#define UI_FORM_GROUPS 6

// uiFormSend(): the destination is no call sign or group, nothing was sent. Next to the values of BpSendResult.
#define UI_SEND_BAD_DEST (-10)

// LIVE-HAZ-01 D6: text fields are user input. The parsers write *out only on success, so a rejected field
// leaves the setting unchanged.
static inline bool uiFieldInt(const char *txt, int32_t lo, int32_t hi, int32_t *out)
{
    const char *p = txt;
    size_t n = strlen(txt);
    mcTrimSpan(&p, &n);
    return mcParseInt(p, n, lo, hi, out);
}

static inline bool uiFieldDec3(const char *txt, int32_t lo_milli, int32_t hi_milli, int32_t *milli)
{
    const char *p = txt;
    size_t n = strlen(txt);
    mcTrimSpan(&p, &n);
    return mcParseDec3(p, n, lo_milli, hi_milli, milli);
}

// Coordinates keep full precision (mcParseDec3 stops at 3 decimals). The sign is the hemisphere field.
static inline bool uiFieldCoord(const char *txt, double lim, double *out)
{
    double v = 0.0;
    if(scanNum(txt, &v) != 1 || !(v >= 0.0 && v <= lim))
        return false;
    *out = v;
    return true;
}

// Altitude in metres. An empty, wrong or implausible field is rejected.
static inline bool uiFieldAlt(const char *txt, int32_t *out)
{
    int32_t v = 0;
    if(!uiFieldInt(txt, INT32_MIN, INT32_MAX, &v) || !altInRange((int)v))
        return false;
    *out = v;
    return true;
}

// What the altitude field shows: empty while the altitude is not set.
static inline void uiFormAltText(char *out, size_t outlen, int alt_m)
{
    if(altKnown(alt_m))
        snprintf(out, outlen, "%i", alt_m);
    else
        out[0] = '\0';
}

// Setup fields. The rules (maximum length, accepted characters) are the same on every T-Deck.
enum UiField { UI_F_CALL, UI_F_LAT, UI_F_LAT_C, UI_F_LON, UI_F_LON_C, UI_F_ALT, UI_F_GROUP };
void uiFormFieldRules(lv_obj_t *ta, UiField field);

struct UiNodeForm
{
    const char *call;
    const char *lat, *lat_c;      // degrees, N or S
    const char *lon, *lon_c;      // degrees, E or W
    const char *group[UI_FORM_GROUPS];
};

// Takes over call sign, position and groups. An empty or wrong field keeps its setting, except a group:
// that is cleared. The caller saves the settings and shows them again.
void uiFormStoreNode(const UiNodeForm &form);

// Sends the text to `dest` ("" = to all). Returns BpSendResult or UI_SEND_BAD_DEST; keep the text unless it is
// BP_SEND_OK. The text is never run as a command.
int uiFormSend(const char *dest, const char *text);

enum UiSwitch { UI_SW_GPS, UI_SW_TRACK, UI_SW_WEBSERVER, UI_SW_WIFIAP, UI_SW_MESH, UI_SW_NOMSGALL, UI_SW_MUTE };

// A switch of the setup screen, through the console command that also stores it. Returns the state that holds now:
// false
// for UI_SW_WIFIAP and UI_SW_WEBSERVER while WiFi is off, for the web server also without a WiFi name.
bool uiFormSwitch(UiSwitch sw, bool on);

// What the switch shows. Web server and access point are off while WiFi is off.
bool uiSwitchState(UiSwitch sw);

// TD-25: cuts the text field to the byte limit of a message to `dest_ta` and shows the bytes left in `label`
// (may be NULL). For LV_EVENT_VALUE_CHANGED of both fields.
void uiFormBudget(lv_obj_t *text_ta, lv_obj_t *dest_ta, lv_obj_t *label);
