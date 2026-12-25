#ifndef _APP_REGISTERS_H_
#define _APP_REGISTERS_H_
// "--getset <topic>": settings the phone app shows but does not get at connect. Keys, meaning and sizes: docs/app-registers.md.
// The packets are built here without any I/O, so that the host test sees what goes out. The command is in
// src/commands/cmd_getset.cpp.
//
// Rules: a key is missing when the board does not have the feature; no password ever, only whether one is set; a
// packet that would pass BLE_JSON_PAYLOAD_MAX is a bug the host test finds with the longest values.

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <ArduinoJson.h>
#include "charset_filter.h"     // charset_utf8_safe_truncate()
#include "lowpower_profile.h"   // MC_LP_SUPPORTED
#include "meshcom_settings.h"
#include "phone_gw_core.h"   // HAS_PHONE_GW

// The boards of each topic; the commands that set the values have the same conditions (src/commands/).
#if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
#define APP_REG_BEEP 1
#endif
#if !defined(BOARD_E290) && !defined(BOARD_WIRELESS_PAPER) && !defined(BOARD_E213) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_HELTEC_T114) && !defined(BOARD_T_ECHO) && !defined(BOARD_T5_EPAPER) && !defined(BOARD_T_DECK_PRO) && !defined(BOARD_T_CONNECT_PRO)
#define APP_REG_CONTRAST 1
#endif
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
#define APP_REG_TDECK 1
#endif
#if defined(APP_REG_CONTRAST) || defined(APP_REG_TDECK) || defined(HAS_TFT_114)
#define APP_REG_DISP 1
#endif

enum AppRegKind : uint8_t { REG_INT, REG_U8, REG_BOOL, REG_BOOL_INT, REG_NOT_U8, REG_TEXT };

struct AppRegRow
{
    const char *key;
    const void *value;
    AppRegKind kind;
};

// At most max bytes of a stored text. The set commands cut by bytes: half a character at the end goes, a strict JSON
// reader would refuse the whole packet. The NUL is offered to the cut as one more byte, so it sees the broken end.
static inline void appRegCopy(char *out, const char *in, size_t max)
{
    size_t n = strlen(in);
    n = charset_utf8_safe_truncate(in, n + 1, n < max ? n : max);
    memcpy(out, in, n);
    out[n] = 0;
}

static inline void appRegPut(JsonDocument &doc, const AppRegRow *rows, size_t n)
{
    for (size_t i = 0; i < n; i++)
    {
        const AppRegRow &r = rows[i];
        if (r.kind == REG_TEXT)
        {
            char s[64];   // the longest text has 49 characters
            appRegCopy(s, (const char *)r.value, sizeof(s) - 1);
            doc[r.key] = s;
            continue;
        }
        const int v = (r.kind == REG_INT || r.kind == REG_BOOL_INT) ? *(const int *)r.value
                    : r.kind == REG_BOOL                             ? (int)*(const bool *)r.value
                                                                     : (int)*(const uint8_t *)r.value;
        if (r.kind == REG_INT || r.kind == REG_U8)
            doc[r.key] = v;
        else
            doc[r.key] = (r.kind == REG_NOT_U8) ? v == 0 : v != 0;
    }
}

template <size_t N> static inline void appRegPut(JsonDocument &doc, const AppRegRow (&rows)[N]) { appRegPut(doc, rows, N); }

// Pin names of the port expander, eight at a time. Names full of quotes pass the limit: they are cut then, all to the
// same length; the array always has eight entries.
static inline void appRegIoNames(JsonDocument &doc, const char (*names)[16], size_t payload_max)
{
    for (size_t len = 15;; len--)
    {
        JsonArray a = doc["N"].to<JsonArray>();
        for (int i = 0; i < 8; i++)
        {
            char s[16];
            appRegCopy(s, names[i], len);
            a.add(s);
        }
        if (measureJson(doc) <= payload_max || len == 0)
            return;
    }
}

#define REG_ROW(key, member, kind) {key, &meshcom_settings.member, kind}
#define REG_STR(key, member) {key, meshcom_settings.member, REG_TEXT}

// network, power, remote management
static inline void appRegSys(JsonDocument &doc, bool rxAmpFitted)
{
    static const AppRegRow rows[] = {
#if defined(ESP32)
        REG_ROW("WIFI", node_wifion, REG_BOOL),
#endif
        REG_ROW("BLE", node_bleon, REG_BOOL),
#if defined(HAS_ETHERNET)
        REG_ROW("NETM", node_netmode, REG_INT),
#endif
#if HAS_PHONE_GW
        REG_ROW("GWPH", node_gwphone, REG_BOOL),
#endif
        REG_ROW("RM", node_rm, REG_BOOL_INT),
        REG_ROW("RMS", node_rmstrict, REG_BOOL_INT),
#if MC_LP_SUPPORTED
        REG_ROW("LPWR", node_lowpower, REG_BOOL),
#endif
#if defined(ESP32) && defined(BAT_UVLO_SUPPORT)
        REG_ROW("LBSLP", node_lowbattsleep, REG_BOOL_INT),
#endif
#if defined(ESP32)
        REG_ROW("GPIOC", node_gpioctl, REG_BOOL_INT),
#endif
#if defined(OneWire_GPIO)
        REG_ROW("DHT", node_dht_type, REG_INT),
#endif
    };
    doc["TYP"] = "SY";
    appRegPut(doc, rows);
    if (rxAmpFitted)
        doc["RXAMP"] = meshcom_settings.node_rxamp;
}

// telemetry; TM (--tel) holds all of it in one packet and loses the end when the lists are long
static inline void appRegTel1(JsonDocument &doc)
{
    static const AppRegRow rows[] = {REG_ROW("PTIME", node_parm_time, REG_INT), REG_STR("PARM", node_parm), REG_STR("UNIT", node_unit),
                                     REG_STR("VALUES", node_values)};
    doc["TYP"] = "TL1";
    appRegPut(doc, rows);
}

static inline void appRegTel2(JsonDocument &doc)
{
    static const AppRegRow rows[] = {REG_STR("FORMAT", node_format), REG_STR("EQNS", node_eqns)};
    doc["TYP"] = "TL2";
    appRegPut(doc, rows);
}

#if defined(ESP32)
// firmware update
static inline void appRegUpd(JsonDocument &doc)
{
    static const AppRegRow rows[] = {REG_ROW("MODE", node_autoupd, REG_INT), REG_ROW("CHAN", node_updchan, REG_INT),
                                     REG_ROW("DAY", node_auday, REG_INT), REG_ROW("DELAY", node_audelay, REG_INT),
                                     REG_ROW("TIME", node_autime, REG_INT)};
    doc["TYP"] = "UP";
    appRegPut(doc, rows);
}

// weather to APRS-IS; fields = the canonical list
static inline void appRegAprsWx1(JsonDocument &doc)
{
    static const AppRegRow rows[] = {REG_ROW("ON", node_aprswx, REG_BOOL_INT), REG_ROW("INT", node_aprswxint, REG_INT),
                                     REG_STR("CALL", node_aprswxcall), REG_STR("SRV", node_aprsisserver),
                                     REG_ROW("PORT", node_aprsisport, REG_INT)};
    doc["TYP"] = "AX1";
    appRegPut(doc, rows);
    doc["PASS"] = meshcom_settings.node_aprsispass[0] != 0;
}

static inline void appRegAprsWx2(JsonDocument &doc, const char *fields)
{
    doc["TYP"] = "AX2";
    doc["FLD"] = fields;
}
#endif

#if defined(APP_REG_BEEP)
static inline void appRegBeep(JsonDocument &doc)
{
    static const AppRegRow rows[] = {
        REG_ROW("ON", node_beep, REG_BOOL), REG_ROW("ALARM", node_beep_alarm, REG_BOOL_INT),
        REG_ROW("TIME", node_beep_time, REG_INT), REG_ROW("EMGRP", node_beep_emgrp, REG_INT),
        REG_ROW("DM", node_beep_dm_off, REG_NOT_U8), REG_ROW("GRP", node_beep_grp_off, REG_NOT_U8),
        REG_ROW("MDM", node_beep_mel_dm, REG_U8), REG_ROW("MGRP", node_beep_mel_grp, REG_U8),
        REG_ROW("MALM", node_beep_mel_alm, REG_U8),
#if defined(ESP32)
        REG_ROW("PIN", node_beep_pin, REG_INT), REG_ROW("LED", node_beep_led, REG_INT), REG_ROW("POL", node_beep_pol, REG_INT),
#endif
    };
    doc["TYP"] = "BP";
    appRegPut(doc, rows);
}
#endif

// position frame; vals = the words of --posvalues
static inline void appRegPosFrame(JsonDocument &doc, const char *vals)
{
    static const AppRegRow rows[] = {
        REG_ROW("PTIME", node_postime, REG_INT), REG_ROW("TSWAP", node_temp_swap, REG_BOOL_INT), REG_ROW("KEEP", node_posparmk, REG_BOOL),
#if defined(ENABLE_LTR390)
        REG_ROW("UVTAG", node_uvtag, REG_BOOL),
#endif
    };
    doc["TYP"] = "PF";
    doc["VALS"] = vals;
    appRegPut(doc, rows);
}

#if defined(APP_REG_DISP)
static inline void appRegDisp(JsonDocument &doc)
{
    static const AppRegRow rows[] = {
#if defined(APP_REG_TDECK)
        REG_ROW("THEME", node_tdeck_theme, REG_U8), REG_ROW("FONT", node_tdeck_chatfont, REG_U8),
        REG_ROW("BRIGHT", node_bl_day, REG_INT), REG_ROW("BRNIGHT", node_bl_night, REG_INT),
#endif
#if defined(APP_REG_CONTRAST)
        REG_ROW("CONTR", node_contrast, REG_INT),
#endif
        {nullptr, nullptr, REG_INT},
    };
    doc["TYP"] = "DP";
    appRegPut(doc, rows, sizeof(rows) / sizeof(rows[0]) - 1);
#if defined(APP_REG_TDECK)
    doc["BLMODE"] = meshcom_settings.node_bl_auto ? 1 : meshcom_settings.node_bl_fnight ? 2 : 0;   // BL_MODE_* of daylight.h
#endif
#if defined(HAS_TFT_114)
    doc["THEME"] = (meshcom_settings.node_sset2 & 0x2000) ? 1 : 2;   // no light sensor: auto is stored as light
#endif
}
#endif

#endif
