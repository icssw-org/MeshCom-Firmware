// Above the board guard on purpose: test_command_setters pins this include outside any guard
// (boards without ENABLE_MSGSTORE once lost the number parser). Header-only, harmless in the HAS_NRF_ETH=0 TU.
#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include "mesh_log.h"
#include "num_parse.h" // FORMAL-02 7b step 6 (B5): strict whole-input number parse, trim first
#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
/*
This file contains all web-based setup functions
*/
#include "web_setup.h"
#include "../phone_gw_core.h" // HAS_PHONE_GW
#include <command_functions.h>
#include <regex_functions.h>
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <applink.h> // HAS_APPLINK, bAPPLINK: the "applink" row
#include <fw_schedule.h> // install schedule: fwSchedParseDelay/Day/Time (ESP32 setters audelay, auday, autime)
#if defined(ENABLE_MSGSTORE)
#include <msgstore_api.h> // stage 3 store node: store/storecall/storetime/storeslots/storenotice setparam mapping
#endif
#include <blocked_calls.h> // BLK-01
#include <telemetry_parm.h> // TELE-WEB-02: telApplyAll (the "telemetry" parameter)
#include "pos_precision.h" // WEB-UI-02 D2: posprec names
#include "beep.h" // NOTIFY-01: beepOutputApply() after a change of on / pin / pol / led
#include <mcpout_refusal.h> // WEB-PIN-01
#include "web_guard.h" // webGuardIsGpioParam
#include "web_coord.h" // P-0124 webCoordMatches (setlat/setlon read-back)
#include "pos_values.h" // POSFRAME-BUILDER: posValsToKw, posValsInUse (read-back of the "posframe" parameter)
#include "web_pos_frame.h" // POSFRAME-BUILDER: webPosFrameApply (the "posframe" parameter)
#include "ipv4_check.h"  // CMD-06: the four address fields
#include "web_int_clamp.h" // POS-CFG-01 w5: webIntMatches (postime/ptime: a value the setter clamped is OK)
#include "lowpower_profile.h" // MC_LP_SUPPORTED (the "lowpower" row)
#include "gpio_control.h" // GPIO-01 Part B: gpioCtlCommand (ESP32 only)
#include <string>
#if defined(ESP32)
#include "aprs_is_client.h" // WEBUI-EXT-APRSWX B.7: aprsWxRefuseNow() for the "aprswx on" why
#include "aprs_wx_fields.h" // aprswxfields setter
#endif


/**
 * Table of the uniform parameters: setParam sends "--<cmd> <value>" through commandAction() and checks the
 * stored value, getParam reads it back. Everything with its own logic (setcall, tz, setlat, mesh, aumode, ...)
 * stays as explicit code in the two functions below.
 *   ONOFF: stored bool, value "on" is true, read back "on"/"off"
 *   INT:   stored int, compared with toInt()
 *   FLOAT: stored float, compared by magnitude with toFloat(); digits >= 0 is the read-back precision (-1 = String() default)
 *   STR:   stored char[], compared with strcmp()
 * The *_RO rows are the getParam side of a feature whose setter is compiled out: getParam answers on every
 * board, setParam answers UNKNOWN there (as before the table). The lint test/golden/producer_match_lint.py reads
 * the settable rows of this table as setParam handlers; keep one row per line and the table closing at column 0.
 */
enum WsParamType : uint8_t { WS_T_ONOFF, WS_T_INT, WS_T_FLOAT, WS_T_STR };

// Type-tagged address of the stored value. Plain data, so the table is a constant expression (flash, not RAM):
// captureless lambdas are not constant expressions in C++11 (nRF52 builds gnu++11) and put the table into .data.
enum WsKind : uint8_t { WS_K_BOOL, WS_K_INT, WS_K_FLOAT, WS_K_CHARS };

struct WsVar {
    const void *p;
    WsKind kind;
};

// One helper per row macro: a row whose variable has another type fails to compile
// (WSP_ONOFF takes bool or int 0/1 via the wsOnOffVar overloads).
constexpr WsVar wsBoolVar(const bool *v)   { return WsVar{v, WS_K_BOOL}; }
constexpr WsVar wsIntVar(const int *v)     { return WsVar{v, WS_K_INT}; }
constexpr WsVar wsOnOffVar(const bool *v)  { return WsVar{v, WS_K_BOOL}; }   // WSP_ONOFF: bool-backed ...
constexpr WsVar wsOnOffVar(const int *v)   { return WsVar{v, WS_K_INT}; }    // ... or int-backed 0/1 (TEMP-SWAP-01)
constexpr WsVar wsFloatVar(const float *v) { return WsVar{v, WS_K_FLOAT}; }
template<size_t N> constexpr WsVar wsCharsVar(const char (*v)[N]) { return WsVar{v, WS_K_CHARS}; }

struct WsParam {
    const char *name;           // Web API name (unchanged)
    const char *cmd;            // console command after the "--"
    WsParamType type;
    int8_t digits;              // FLOAT read-back digits, -1 = default
    bool settable;
    WsVar var;                  // address of the stored value (all types; STR = CHARS)
};

// numeric value (ONOFF, INT, FLOAT); bool -> 1/0
static double wsNum(const WsVar &v){
    switch(v.kind) {
        case WS_K_BOOL:  return *static_cast<const bool *>(v.p) ? 1 : 0;
        case WS_K_INT:   return *static_cast<const int *>(v.p);
        case WS_K_FLOAT: return *static_cast<const float *>(v.p);
        default:         return 0;
    }
}

// text value (STR)
static const char *wsStr(const WsVar &v){
    return (v.kind == WS_K_CHARS) ? static_cast<const char *>(v.p) : "";
}

#define WSP_ROW(n, c, t, d, s, var) { n, c, t, d, s, var }
#define WSP_ONOFF(n, c, v)        WSP_ROW(n, c, WS_T_ONOFF, 0, true,  wsOnOffVar(&(v)))
#define WSP_INT(n, c, v)          WSP_ROW(n, c, WS_T_INT,   0, true,  wsIntVar(&(v)))
#define WSP_FLOAT(n, c, d, v)     WSP_ROW(n, c, WS_T_FLOAT, d, true,  wsFloatVar(&(v)))
#define WSP_STR(n, c, v)          WSP_ROW(n, c, WS_T_STR,   0, true,  wsCharsVar(&(v)))
#define WSP_ONOFF_RO(n, v)        WSP_ROW(n, "", WS_T_ONOFF, 0, false, wsBoolVar(&(v)))
#define WSP_INT_RO(n, v)          WSP_ROW(n, "", WS_T_INT,   0, false, wsIntVar(&(v)))
#define WSP_FLOAT_RO(n, d, v)     WSP_ROW(n, "", WS_T_FLOAT, d, false, wsFloatVar(&(v)))
#define WSP_STR_RO(n, v)          WSP_ROW(n, "", WS_T_STR,   0, false, wsCharsVar(&(v)))

static constexpr WsParam wsParams[] = {
    #ifdef OneWire_GPIO
    WSP_INT   ("onewiregpio", "onewire gpio", meshcom_settings.node_owgpio),
    WSP_ONOFF ("onewire", "onewire", bONEWIRE),
    WSP_INT   ("dht", "dht", meshcom_settings.node_dht_type), // SENS-05(c): 11 or 22; WEB-UI-02: settable (--dht refuses others)
    #else
    WSP_INT_RO("onewiregpio", meshcom_settings.node_owgpio),
    WSP_ONOFF_RO("onewire", bONEWIRE),
    WSP_INT_RO("dht", meshcom_settings.node_dht_type), // no 1-Wire on this board: read-only
    #endif
    #if MC_LP_SUPPORTED
    WSP_ONOFF ("lowpower", "lowpower", meshcom_settings.node_lowpower),   // "--lowpower on|off"
    #endif
    WSP_ONOFF ("rxamp", "rxamp", meshcom_settings.node_rxamp),   // "--rxamp on|off"
    WSP_ONOFF ("ble", "ble", meshcom_settings.node_bleon),   // "--ble on|off"; the page confirms "off" first (mc.js setvalue)
    #if defined(ESP32)
    WSP_ONOFF ("wifi", "wifi", meshcom_settings.node_wifion),   // WIFI-OFF-01: "--wifi on|off"; the page confirms "off" first (mc.js setvalue)
    #endif
    WSP_ONOFF ("tempswap", "tempswap", meshcom_settings.node_temp_swap),   // TEMP-SWAP-01: int-backed 0/1 (wsOnOffVar)
    #if defined(LPS33)
    WSP_ONOFF ("lps33", "lps33", bLPS33),          // WEB-UI-02 D8: same guard as the --lps33 rung (RAK variant)
    #endif
    #if defined(ENABLE_BMP390)
    WSP_ONOFF ("bmp390", "390", bBMP3ON),          // WEB-UI-02 D8: only where ENABLE_BMP390 is built
    #endif
    #ifndef BOARD_T_DECK_PRO
    WSP_INT   ("buttongpio", "button gpio", meshcom_settings.node_button_pin),
    #else
    WSP_INT_RO("buttongpio", meshcom_settings.node_button_pin),
    #endif
    WSP_ONOFF ("button", "button", bButtonCheck),
    WSP_INT   ("setctry", "setctry", meshcom_settings.node_country),
    WSP_INT   ("txpower", "txpower", meshcom_settings.node_power),
    // Issues #1183/#1190: MTU on every board; --mtu rejects out-of-range input, so
    // returnCode FAIL tells the page the value was refused. Param name stays "ethmtu"
    // (Web API stability). "mtu" is the MTU preset dropdown of the setup page (same command and range check);
    // read-back is the stored value (a refused value leaves it unchanged -> FAIL).
    WSP_INT   ("ethmtu", "mtu", meshcom_settings.node_ethmtu),
    WSP_INT   ("mtu", "mtu", meshcom_settings.node_ethmtu),
    // CS-02: hop limit for text messages, through commandAction() like everything else here (HL-01/HL-03)
    WSP_INT   ("maxhop", "maxhop", meshcom_settings.max_hop_text),
    WSP_FLOAT ("utcoffset", "utcoff", 1, meshcom_settings.node_utcoff),
    WSP_FLOAT ("maxv", "maxv", 3, meshcom_settings.node_maxv),
    WSP_ONOFF ("volt", "volt", bDisplayVolt),
    WSP_ONOFF ("via", "via", bVIA),
    WSP_ONOFF ("gateway", "gateway", bGATEWAY),
    WSP_STR   ("gwsrv", "gateway srv", meshcom_settings.node_gwsrv),   // WEB-GWSRV-01: OE, DL, ...; the console refuses an unknown code
    #if HAS_PHONE_GW
    WSP_ONOFF ("gwphone", "gwphone", meshcom_settings.node_gwphone),
    #endif
    WSP_INT   ("setalt", "setalt", meshcom_settings.node_alt),
    #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    WSP_ONOFF ("gps", "gps", bGPSON),
    #else
    WSP_ONOFF_RO("gps", bGPSON),
    #endif
    WSP_ONOFF ("track", "track", bDisplayTrack),
    WSP_STR   ("setname", "setname", meshcom_settings.node_name),
    WSP_STR   ("atxt", "atxt", meshcom_settings.node_atxt),
    // TELE-WEB-01: APRS telemetry lists (validated in the console setters; "none" clears) and interval
    WSP_STR   ("parm", "parm", meshcom_settings.node_parm),
    WSP_STR   ("unit", "unit", meshcom_settings.node_unit),
    WSP_STR   ("values", "values", meshcom_settings.node_values),
    WSP_INT   ("ptime", "ptime", meshcom_settings.node_parm_time),
    // POS-CFG-01 w5: position interval; the console setter clamps to 300..86400 (prod_lock.h) and the read-back echoes the stored value (0 = default)
    WSP_INT   ("postime", "postime", meshcom_settings.node_postime),
    WSP_ONOFF ("uvtag", "uvtag", meshcom_settings.node_uvtag),   // POS-CFG-01 w3: /S= UV index in the position frame
    WSP_ONOFF ("posparmk", "posparmkeep", meshcom_settings.node_posparmk),   // POS-PARM-01: --parm set keeps /B= /A= /N
    #if defined(ANALOG_PIN)
    WSP_INT   ("angpio", "analog gpio", meshcom_settings.node_analog_pin),
    WSP_FLOAT ("afactor", "analog factor", -1, meshcom_settings.node_analog_faktor),
    WSP_FLOAT ("aslope", "analog slope", -1, meshcom_settings.node_analog_slope),
    WSP_FLOAT ("aoffset", "analog offset", -1, meshcom_settings.node_analog_offset),
    WSP_ONOFF ("analogcheck", "analog check", bAnalogCheck),
    // WEB-UI-02: the rest of the analog settings, on the Pins page (webAnalogCard). atten 0..3 and
    // alpha are checked by the console; the sampling / output interval is part of alpha (ms = alpha % 100, s = alpha / 100).
    WSP_FLOAT ("aatten", "analog atten", 0, meshcom_settings.node_analog_atten),
    WSP_FLOAT ("aalpha", "analog alpha", 3, meshcom_settings.node_analog_alpha),
    WSP_ONOFF ("afilter", "analog filter", bAnalogFilter),
    #else
    WSP_INT_RO("angpio", meshcom_settings.node_analog_pin),
    WSP_FLOAT_RO("afactor", -1, meshcom_settings.node_analog_faktor),
    WSP_FLOAT_RO("aslope", -1, meshcom_settings.node_analog_slope),
    WSP_FLOAT_RO("aoffset", -1, meshcom_settings.node_analog_offset),
    WSP_ONOFF_RO("analogcheck", bAnalogCheck),
    WSP_FLOAT_RO("aatten", 0, meshcom_settings.node_analog_atten),
    WSP_FLOAT_RO("aalpha", 3, meshcom_settings.node_analog_alpha),
    WSP_ONOFF_RO("afilter", bAnalogFilter),
    #endif
    // MCFW-WX1 / WEB-UI-02: APRS-IS weather (Wi-Fi, ESP32 only: the settings fields exist only there, so no read-only twins). All writes go through the console (--aprswx,
    // --aprswxint, --aprsis server|port), so the refusals (no WX call, range, spaces) stay in one place and a refused
    // value reads back unchanged -> FAIL. aprswxcall and aprsispass (write-only) are explicit branches below.
    #if defined(ESP32)
    WSP_ONOFF ("aprswx", "aprswx", meshcom_settings.node_aprswx),
    WSP_INT   ("aprswxint", "aprswxint", meshcom_settings.node_aprswxint),
    WSP_STR   ("aprsisserver", "aprsis server", meshcom_settings.node_aprsisserver),
    WSP_INT   ("aprsisport", "aprsis port", meshcom_settings.node_aprsisport),
    #endif
    #if defined(ENABLE_BMX280)
    WSP_ONOFF ("bmp", "bmp", bBMPON),
    WSP_ONOFF ("bme", "bme", bBMEON),
    WSP_ONOFF ("680", "680", bBME680ON),
    WSP_ONOFF ("811", "811", bMCU811ON),
    #else
    WSP_ONOFF_RO("bmp", bBMPON),
    WSP_ONOFF_RO("bme", bBMEON),
    WSP_ONOFF_RO("680", bBME680ON),
    WSP_ONOFF_RO("811", bMCU811ON),
    #endif
    #if defined(ENABLE_INA226)
    WSP_ONOFF ("ina226", "ina226", bINA226ON),
    #else
    WSP_ONOFF_RO("ina226", bINA226ON),
    #endif
    // WX-01 (#999): uv/wind have no read-only row, as before
    #if defined(ENABLE_LTR390)
    WSP_ONOFF ("uv", "uv", bUVON),
    #endif
    #if defined(ENABLE_WIND)
    WSP_ONOFF ("wind", "wind", bWINDON),
    #endif
    #if defined(ENABLE_AHT20)
    WSP_ONOFF ("aht20", "aht20", bAHT20ON),
    #else
    WSP_ONOFF_RO("aht20", bAHT20ON),
    #endif
    #if defined(ENABLE_SHT21)
    WSP_ONOFF ("sht21", "sht21", bSHT21ON),
    #else
    WSP_ONOFF_RO("sht21", bSHT21ON),
    #endif
    #if defined(ENABLE_SOFTSER)
    WSP_ONOFF ("softser", "softser", bSOFTSERON),
    #else
    WSP_ONOFF_RO("softser", bSOFTSERON),
    #endif
    WSP_ONOFF ("nomsgall", "nomsgall", bNoMSGtoALL),
    WSP_ONOFF ("msgwake", "msgwake", bMsgWake),        // T114-DARK-01 (#1314): a message wakes an off display
    #ifndef BOARD_RAK4630
    WSP_STR   ("setssid", "setssid", meshcom_settings.node_ssid),
    WSP_STR   ("setpwd", "setpwd", meshcom_settings.node_pwd),
    #else
    WSP_STR_RO("setssid", meshcom_settings.node_ssid),
    WSP_STR_RO("setpwd", meshcom_settings.node_pwd),
    #endif
    WSP_STR   ("setownip", "setownip", meshcom_settings.node_ownip),
    WSP_STR   ("setownms", "setownms", meshcom_settings.node_ownms),
    WSP_STR   ("setowngw", "setowngw", meshcom_settings.node_owngw),
    WSP_STR   ("setowndns", "setowndns", meshcom_settings.node_owndns),
    WSP_STR   ("setownntp", "setownntp", meshcom_settings.node_ownntp),
    WSP_STR   ("extudpip", "extudpip", meshcom_settings.node_extern),
    WSP_ONOFF ("extudp", "extudp", bEXTUDP),
    // AppLink: the write goes through "--applink on|off" (commandAction), so the password / RAK refusals
    // and the persistence are the console's; a refused "on" reads back "off" and the GUI shows FAIL.
    #if defined(HAS_APPLINK)
    WSP_ONOFF ("applink", "applink", bAPPLINK),
    #else
    WSP_ONOFF_RO("applink", bAPPLINK),
    #endif
    #ifndef DISABLE_NET_CONSOLE
    WSP_ONOFF ("netconsole", "netconsole", bNETCONSOLE),
    #else
    WSP_ONOFF_RO("netconsole", bNETCONSOLE),
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    WSP_ONOFF ("kiss", "kiss", bKISS),
    WSP_ONOFF ("kisstx", "kiss tx", bKISSTX),
    WSP_ONOFF ("kissmeta", "kiss meta", bKISSMETA),
    WSP_ONOFF ("kissauth", "kiss auth", bKISSAUTH),
    #endif
    // NOTIFY-01 beeper (the console's --beep family does the validation, pinCanAssign() included, and the
    // read-back shows a refusal). beepalarm and beeppol (stored as int, set with words) are explicit below.
    // Web only on ESP32 (and the RAK4631 Ethernet build, which has no beeper); the T-Deck uses --mute.
    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    WSP_ONOFF ("beep", "beep", meshcom_settings.node_beep),
    WSP_INT   ("beeptime", "beep time", meshcom_settings.node_beep_time),
    WSP_INT   ("beepemgrp", "beep emgrp", meshcom_settings.node_beep_emgrp),
    WSP_INT   ("beeppin", "beep pin", meshcom_settings.node_beep_pin),
    WSP_INT   ("beepled", "beep led", meshcom_settings.node_beep_led),
    #endif
    // EXTUDP-STATUS-01 S5: transmit the INA226 values in the position frame (--ina226 tx)
    #if defined(ENABLE_INA226)
    WSP_ONOFF ("inatx", "ina226 tx", meshcom_settings.node_inatx),
    #else
    WSP_ONOFF_RO("inatx", meshcom_settings.node_inatx),
    #endif
};

static const WsParam *wsFindParam(const String &name){
    for(size_t i = 0; i < sizeof(wsParams) / sizeof(wsParams[0]); i++) {
        if(name.equals(wsParams[i].name))
            return &wsParams[i];
    }
    return nullptr;
}

// true if the stored value equals the requested one (same compare per type as the explicit rungs below)
static bool wsMatches(const WsParam &p, const String &value){
    switch(p.type) {
        case WS_T_ONOFF: return (wsNum(p.var) != 0) == (value.compareTo("on")==0);
        case WS_T_INT:   return webIntMatches(p.name, (int)wsNum(p.var), value.c_str());   // postime/ptime: the clamped value counts
        case WS_T_FLOAT: return fabs(wsNum(p.var)) == fabs(value.toFloat());
        default:         return strcmp(wsStr(p.var), value.c_str()) == 0;
    }
}

static String wsReadback(const WsParam &p){
    switch(p.type) {
        case WS_T_ONOFF: return (wsNum(p.var) != 0) ? "on" : "off";
        case WS_T_INT:   return String((int)wsNum(p.var));
        case WS_T_FLOAT: return (p.digits < 0) ? String((float)wsNum(p.var)) : String((float)wsNum(p.var), (int)p.digits);
        default:         return String(wsStr(p.var));
    }
}


/**
 * ###########################################################################################################################
 * Processes the given parameter and checks if the parameter was accepted.
 * It will return a code that correspondens to wether the parameter was set, not set or not known.
 * 
 * @param setupData a pointer to a struct that contains the parameter name, the parameter value and will contain the return code and return value
 */
#if defined(ESP32)
// Install schedule read-back texts (same spelling as the console and the select values).
static String auSchedDayName(int d){
    static const char *const n[] = {"off", "mon", "tue", "wed", "thu", "fri", "sat", "sun"};
    return String((d >= 0 && d <= 7) ? n[d] : n[0]);
}
static String auSchedTimeText(int m){
    char b[8];
    if(m < 0 || m > 1439) m = FWSCHED_TIME_DEFAULT;
    snprintf(b, sizeof(b), "%02d:%02d", m / 60, m % 60);
    return String(b);
}
#endif

void webSetup_setParam(setupStruct *setupData){
    bool bPhoneReady = (isPhoneReady == 1);
    char message_text[200];

    if(DBG_GEN)
    {
        // never a secret in the log: the WiFi password, the APRS-IS passcode and a manual command (--passwd, --setpwd, ...)
        const bool secret = setupData->paramName.equals("aprsispass") || setupData->paramName.equals("setpwd") || setupData->paramName.equals("manualcommand");
        mlog('D', "web.param what=param name=%s text=\"%s\"", setupData->paramName.c_str(), secret ? "***" : setupData->paramValue.c_str());
    }

    #if defined(ESP32)
    // WEBUI-EXT-APRSWX B.7: "aprswx on" is refused with the reason (no WX call, passcode, Wi-Fi, no value chosen);
    // the page shows "Value could not be set: <why>". Off goes through the table.
    if(setupData->paramName.equals("aprswx") && setupData->paramValue.compareTo("on") == 0) {
        const char *awWhy = aprsWxRefuseNow();
        if(awWhy != NULL) {
            setupData->why = awWhy;
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = bAPRSWX ? "on" : "off";
            return;
        }
    }
    #endif

    // CMD-06: the four address fields are checked here too, so the page can say why nothing was saved
    if(setupData->paramName.equals("setownip") || setupData->paramName.equals("setowngw") ||
       setupData->paramName.equals("setownms") || setupData->paramName.equals("setowndns")) {
        const WsParam *addrRow = wsFindParam(setupData->paramName);
        String addr = setupData->paramValue;
        addr.trim();
        if(addr.length() == 0)
            addr = "none";   // the command needs an argument
        const bool mask = setupData->paramName.equals("setownms");
        // a bad value goes to the command too: it refuses it and cancels the restart the other fields have armed
        snprintf(message_text, sizeof(message_text), "--%s %s", addrRow->cmd, addr.c_str());
        commandAction(message_text, bPhoneReady);
        if(!(mask ? ipv4MaskOk(addr.c_str()) : ipv4SettingOk(addr.c_str()))) {
            setupData->why = mask ? "not a netmask (like 255.255.255.0, or none)" : "not an IPv4 address (a.b.c.d, or none)";
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = wsReadback(*addrRow);
            return;
        }
        setupData->returnValue = wsReadback(*addrRow);
        // nRF52 stores 0.0.0.0 as empty
        const bool stored = setupData->returnValue.equals(addr) || (addr.equals("0.0.0.0") && setupData->returnValue.length() == 0);
        setupData->returnCode = stored ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        return;
    }

    // uniform parameters (table above); a row without setter on this board falls through to UNKNOWN
    const WsParam *wsRow = wsFindParam(setupData->paramName);
    if(wsRow && wsRow->settable) {
        snprintf(message_text, sizeof(message_text), "--%s %s", wsRow->cmd, setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        // beepOutputApply() is the console setter's job, on success only (a refused pin must not end a running alarm)
        setupData->returnCode = wsMatches(*wsRow, setupData->paramValue)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = wsReadback(*wsRow);
        return;
    }

    // MCFW-WX1: WX call (stored upper case; "-" or empty clears) and the write-only IS passcode. The passcode is
    // never read back or logged: the answer is "set" / "not set".
    #if defined(ESP32)
    if(setupData->paramName.equals("aprswxcall")) {
        String wxc = setupData->paramValue;
        wxc.trim();
        const bool bClear = wxc.length() == 0 || wxc.equals("-");
        snprintf(message_text, sizeof(message_text), "--aprswxcall %s", bClear ? "-" : wxc.c_str());
        commandAction(message_text, bPhoneReady);
        const bool bOk = bClear ? (meshcom_settings.node_aprswxcall[0] == 0x00) : (strcasecmp(meshcom_settings.node_aprswxcall, wxc.c_str()) == 0);
        setupData->returnValue = String(meshcom_settings.node_aprswxcall);
        setupData->returnCode = bOk ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        return;
    }
    // WEBUI-EXT-APRSWX B.5: field list of the report; returnValue = the stored list, why = the refusal text
    if(setupData->paramName.equals("aprswxfields")) {
        uint8_t fm = 0;
        char canon[APRSWX_FIELDS_BUF];
        const char *fwhy = NULL;
        String fl = setupData->paramValue;
        fl.trim();
        if(aprsWxFieldsParse(fl.c_str(), &fm, canon, sizeof(canon), &fwhy)) {
            snprintf(message_text, sizeof(message_text), "--aprswxfields %s", canon);
            commandAction(message_text, bPhoneReady);
            setupData->returnCode = (strcmp(meshcom_settings.node_aprswxfld, canon) == 0) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        } else {
            setupData->why = fwhy != NULL ? fwhy : "refused";
            setupData->returnCode = WS_RETURNCODE_FAIL;
        }
        aprsWxFieldsToString(aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld), canon, sizeof(canon));
        setupData->returnValue = String(canon);
        return;
    }
    if(setupData->paramName.equals("aprsispass")) {
        snprintf(message_text, sizeof(message_text), "--aprsis pass %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        memset(message_text, 0, sizeof(message_text));
        setupData->returnCode = (setupData->paramValue.length() > 0 && strcmp(meshcom_settings.node_aprsispass, setupData->paramValue.c_str()) == 0) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        setupData->returnValue = meshcom_settings.node_aprsispass[0] ? "set" : "not set";
        return;
    }
    #endif

    // TELE-WEB-02: telemetry = values|parm|unit|ptime, one combined setter (all or nothing), so a refusal of
    // one list cannot leave the node half configured. The old rows parm / unit / values / ptime stay. The card
    // edits positions 1..5; the stored MCP23017 bit labels (6..13) are passed in and carried over.
    if(setupData->paramName.equals("telemetry")) {
        char tValues[TEL_BUF_BYTES], tParm[TEL_BUF_BYTES], tUnit[TEL_BUF_BYTES];
        int tPtime = 0;
        const char *tWhy = NULL;
        if(telApplyAll(setupData->paramValue.c_str(), tValues, tParm, tUnit, &tPtime, &tWhy, meshcom_settings.node_parm, meshcom_settings.node_unit)) {
            snprintf(meshcom_settings.node_values, sizeof(meshcom_settings.node_values), "%s", tValues);
            snprintf(meshcom_settings.node_parm, sizeof(meshcom_settings.node_parm), "%s", tParm);
            snprintf(meshcom_settings.node_unit, sizeof(meshcom_settings.node_unit), "%s", tUnit);
            meshcom_settings.node_parm_time = tPtime;
            save_settings();
            setupData->returnCode = WS_RETURNCODE_OKAY;
        } else {
            setupData->why = tWhy != NULL ? tWhy : "refused";
            setupData->returnCode = WS_RETURNCODE_FAIL;
        }
        setupData->returnValue = String(meshcom_settings.node_values) + "|" + meshcom_settings.node_parm + "|" + meshcom_settings.node_unit + "|" + String(meshcom_settings.node_parm_time);
        return;
    }

    // POSFRAME-BUILDER w3a: posframe = "KEYWORDS|TSWAP|POSTIME", one combined setter (all or nothing), like "telemetry".
    // KEYWORDS: comma list, "none" (mandatory parts only) or "off" (classic frame). webPosFrameApply() (web_pos_frame.h,
    // host-testable) checks all three fields and the byte budget with the same posBudgetCheck/posBudgetReason as the console,
    // from the node's own comment / name / groups lengths; the settings are stored only when it says yes. The single
    // setters posparmk, uvtag, inatx, postime, tempswap stay for other clients.
    if(setupData->paramName.equals("posframe")) {
        char pfLetters[16], pfWhy[120];
        long pfTs = 0, pfPt = 0;
        size_t pa = 0, pn = 0, pg = 0;
        bool pt = false;
        posBudgetInputs(&pa, &pn, &pg, &pt);
        if(webPosFrameApply(setupData->paramValue.c_str(), pa, pn, pg, pfLetters, sizeof(pfLetters), &pfTs, &pfPt, pfWhy, sizeof(pfWhy))) {
            memcpy(meshcom_settings.node_posvals, pfLetters, strlen(pfLetters) + 1);
            meshcom_settings.node_temp_swap = (int)pfTs;
            meshcom_settings.node_postime = prodClampPostime((int)pfPt);   // as --postime: 0 = default, 1..299 -> 300
            posinfo_interval = meshcom_settings.node_postime > 0 ? meshcom_settings.node_postime : POSINFO_INTERVAL;
            save_settings();
            setupData->returnCode = WS_RETURNCODE_OKAY;
        } else {
            setupData->why = pfWhy;
            setupData->returnCode = WS_RETURNCODE_FAIL;
        }
        char pfKwOut[POS_VALS_KW_MAX];
        posValsToKw(meshcom_settings.node_posvals, pfKwOut, sizeof(pfKwOut));
        setupData->returnValue = String(posValsInUse(meshcom_settings.node_posvals) ? (pfKwOut[0] ? pfKwOut : "none") : "off") + "|" + String((int)meshcom_settings.node_temp_swap) + "|" + String((int)meshcom_settings.node_postime);
        return;
    }

    // WEB-UI-02 D2: position precision by name (exact|0.01|0.1|1|10); the setter refuses anything else
    if(setupData->paramName.equals("posprec")) {
        snprintf(message_text, sizeof(message_text), "--posprec %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnValue = posPrecisionName(meshcom_settings.node_pospre);
        setupData->returnCode = setupData->returnValue.equals(setupData->paramValue) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        return;
    }

    // WEB-UI-02 D1: --nopmother is a bit (node_sset3 0x8000), not a bool, so it has its own branch
    if(setupData->paramName.equals("nopmother")) {
        const bool bOn = setupData->paramValue.equals("on");
        if(!bOn && !setupData->paramValue.equals("off")) {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = (meshcom_settings.node_sset3 & 0x8000) ? "on" : "off";
            return;
        }
        snprintf(message_text, sizeof(message_text), "--nopmother %s", bOn ? "on" : "off");
        commandAction(message_text, bPhoneReady);
        setupData->returnValue = (meshcom_settings.node_sset3 & 0x8000) ? "on" : "off";
        setupData->returnCode = (((meshcom_settings.node_sset3 & 0x8000) != 0) == bOn) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        return;
    }

    // NOTIFY-01: alarm (stored 0/1) and polarity (stored 0 high / 1 low) are set with words
    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    if(setupData->paramName.equals("beepalarm")) {
        const bool bOn = setupData->paramValue.equals("on");
        if(!bOn && !setupData->paramValue.equals("off")) {   // unknown word: refuse, change nothing
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = (meshcom_settings.node_beep_alarm != 0) ? "on" : "off";
            return;
        }
        snprintf(message_text, sizeof(message_text), "--beep alarm %s", bOn ? "on" : "off");
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = ((meshcom_settings.node_beep_alarm != 0) == bOn)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = (meshcom_settings.node_beep_alarm != 0) ? "on" : "off";
        return;
    }
    if(setupData->paramName.equals("beepdm") || setupData->paramName.equals("beepgroup")) {
        const bool bDm = setupData->paramName.equals("beepdm");
        const uint8_t &off = bDm ? meshcom_settings.node_beep_dm_off : meshcom_settings.node_beep_grp_off;
        const bool bOn = setupData->paramValue.equals("on");
        if(!bOn && !setupData->paramValue.equals("off")) {   // unknown word: refuse, change nothing
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = (off != 1) ? "on" : "off";
            return;
        }
        snprintf(message_text, sizeof(message_text), "--beep %s %s", bDm ? "dm" : "group", bOn ? "on" : "off");
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = ((off != 1) == bOn)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = (off != 1) ? "on" : "off";
        return;
    }
    if(setupData->paramName.equals("beepmeldm") || setupData->paramName.equals("beepmelgroup") || setupData->paramName.equals("beepmelalarm")) {
        const char *kind = setupData->paramName.equals("beepmeldm") ? "dm" : setupData->paramName.equals("beepmelgroup") ? "group" : "alarm";
        const uint8_t &mel = (kind[0] == 'd') ? meshcom_settings.node_beep_mel_dm : (kind[0] == 'g') ? meshcom_settings.node_beep_mel_grp : meshcom_settings.node_beep_mel_alm;
        if(setupData->paramValue.length() != 1) {   // one digit, or nothing changes
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = String((int)mel);
            return;
        }
        snprintf(message_text, sizeof(message_text), "--beep melody %s %s", kind, setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (String((int)mel) == setupData->paramValue)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String((int)mel);
        return;
    }
    if(setupData->paramName.equals("beeppol")) {
        const bool bLow = setupData->paramValue.equals("low") || setupData->paramValue.equals("on");   // the page switch sends on = active low
        const bool bHigh = setupData->paramValue.equals("high") || setupData->paramValue.equals("off");
        if(!bLow && !bHigh) {   // unknown word: refuse, change nothing
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = (meshcom_settings.node_beep_pol != 0) ? "low" : "high";
            return;
        }
        snprintf(message_text, sizeof(message_text), "--beep pol %s", bLow ? "low" : "high");
        commandAction(message_text, bPhoneReady);
        beepOutputApply();
        setupData->returnCode = ((meshcom_settings.node_beep_pol != 0) == bLow)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = (meshcom_settings.node_beep_pol != 0) ? "low" : "high";
        return;
    }
    #endif

    if(setupData->paramName.equals("manualcommand")) {        
        snprintf(message_text, sizeof(message_text), "%s", setupData->paramValue.c_str());                             // set command string
        
        if(memcmp(message_text, "&&", 2) == 0)
            memcpy(message_text, "--", 2);

        commandAction(message_text, bPhoneReady);                                                                      // try to execute the command
        setupData->returnCode = WS_RETURNCODE_OKAY;                                                                    // we can not check if that command was valid (at the moment)
        setupData->returnValue = "";                                                                                   // send back empty string
        return;
    } else

    #if defined(HAS_ETHERNET)

        if(setupData->paramName.equals("netmode")) {

            if(setupData->paramValue.equals("on")) {
                snprintf(message_text, sizeof(message_text), "--netmode eth");
            } else {
                snprintf(message_text, sizeof(message_text), "--netmode wifi");
            }

            commandAction(message_text, bPhoneReady);

            setupData->returnCode = WS_RETURNCODE_OKAY;
            setupData->returnValue = meshcom_settings.node_netmode == 1 ? "eth" : "wifi";
            return;

        } else

    #endif

    if(setupData->paramName.equals("setcall")) {        
        snprintf(message_text, sizeof(message_text), "--setcall %s", setupData->paramValue.c_str());                   // set command string
        commandAction(message_text, bPhoneReady);                                                                      // try to execute the command
        // --setcall speichert das Rufzeichen in Grossbuchstaben und mit
        // kanonisch geschriebener SSID. Der Vergleich muss deshalb gegen dieselbe Form
        // laufen wie die, die der Knoten ablegt -- sonst meldet die GUI
        // "Value could not be set.", obwohl das Rufzeichen gesetzt wurde.
        String sWanted = setupData->paramValue;
        sWanted.trim();
        sWanted.toUpperCase();
        normalizeOwnCall(sWanted);
        setupData->returnCode = strcmp(meshcom_settings.node_call, sWanted.c_str())==0?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;    //check if new parameter was accepted, return with corresponding code
        setupData->returnValue = meshcom_settings.node_call;                                                           // send back the current used value
        return;
    } else

    if(setupData->paramName.equals("setvia")) {        
        snprintf(message_text, sizeof(message_text), "--via %s", setupData->paramValue.c_str());                   // set command string
        commandAction(message_text, bPhoneReady);                                                                      // try to execute the command
        // --via legt die Liste getrimmt, in Grossbuchstaben und "NONE" als leer
        // ab. Gegen dieselbe Form vergleichen -- sonst meldet die GUI bei
        // "dk8vw-99" oder "none" FAIL, obwohl der Wert uebernommen wurde.
        String sWanted = viaCanonical(setupData->paramValue);
        setupData->returnCode = strcmp(meshcom_settings.node_via, sWanted.c_str())==0?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;    //check if new parameter was accepted, return with corresponding code
        setupData->returnValue = meshcom_settings.node_via;                                                           // send back the current used value
        return;
    } else

    // TZ-01: POSIX TZ rule (e.g. CET-1CEST,M3.5.0,M10.5.0/3). Validation lives in
    // --settz (tzParse); the web path only routes the value, like utcoffset above.
    // Empty value or "none" clears the rule and falls back to the fixed UTC offset.
    // The 39-char guard matches node_tz (char[40]); an over-long value never reaches
    // commandAction. A literal '+' in a raw URL decodes to a space (form encoding);
    // the page's setvalue() uses encodeURIComponent, which sends it as %2B.
    if(setupData->paramName.equals("tz")) {
        String sTz = setupData->paramValue;
        sTz.trim();
        if(sTz.length() == 0)
            sTz = "none";

        if(sTz.length() > 39) {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = String(meshcom_settings.node_tz);
            return;
        }

        snprintf(message_text, sizeof(message_text), "--settz %s", sTz.c_str());
        commandAction(message_text, bPhoneReady);

        bool bTzOk = sTz.equalsIgnoreCase("none") ? (meshcom_settings.node_tz[0] == 0) : sTz.equals(meshcom_settings.node_tz);
        setupData->returnCode = bTzOk?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_tz);
        return;
    } else

    if(setupData->paramName.equals("display")) {
        snprintf(message_text, sizeof(message_text), "--display %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = bDisplayOff == (setupData->paramValue.compareTo("off")==0)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = bDisplayOff?"off":"on";
        return;
    } else

    #if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
    if(setupData->paramName.equals("boardled")) {   // LED-08: same toggle row as the console
        // WEB-LED-01: off | flash | steady; the old "on" (= flash) is still accepted
        const int want = setupData->paramValue.equals("steady") ? BOARD_LED_MODE_STEADY
                       : (setupData->paramValue.equals("flash") || setupData->paramValue.equals("on")) ? BOARD_LED_MODE_FLASH : BOARD_LED_MODE_OFF;
        snprintf(message_text, sizeof(message_text), "--board led %s", want == BOARD_LED_MODE_STEADY ? "steady" : want == BOARD_LED_MODE_FLASH ? "on" : "off");
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (boardLedModeGet() == want)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = boardLedModeName(boardLedModeGet());
        return;
    } else
    #endif

    #if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
    if(setupData->paramName.equals("chargeled")) {  // LED-08: on = auto (follows charging), off = dark
        snprintf(message_text, sizeof(message_text), "--charge led %s", setupData->paramValue.equals("on") ? "on" : "off");
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (bCHARGE_LED == setupData->paramValue.equals("on"))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = bCHARGE_LED?"on":"off";
        return;
    } else
    #endif

    if(setupData->paramName.equals("mesh")) {
        snprintf(message_text, sizeof(message_text), "--mesh %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = bMESH == (setupData->paramValue.compareTo("on")==0)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = bMESH?"on":"off";
        return;
    } else

    // RM-07 (#1189): RM1 remote management, routed through "--remotemgmt on|off"; read-back is node_rm
    if(setupData->paramName.equals("rm")) {
        snprintf(message_text, sizeof(message_text), "--remotemgmt %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = ((meshcom_settings.node_rm == 1) == (setupData->paramValue.compareTo("on")==0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = (meshcom_settings.node_rm == 1)?"on":"off";
        return;
    } else

#if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
    // TBEAM1W-UVLO-01: low-battery deep sleep, routed through "--lowbattsleep on|off"; read-back is node_lowbattsleep.
    if(setupData->paramName.equals("lowbattsleep")) {
        snprintf(message_text, sizeof(message_text), "--lowbattsleep %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = ((meshcom_settings.node_lowbattsleep == 1) == (setupData->paramValue.compareTo("on")==0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = (meshcom_settings.node_lowbattsleep == 1)?"on":"off";
        return;
    } else
#endif

    // BF-01: RM strict security (brute-force protection), routed through "--rmstrictsecurity on|off";
    // read-back is node_rmstrict. Console and web only, never over RM.
    if(setupData->paramName.equals("rmstrict")) {
        snprintf(message_text, sizeof(message_text), "--rmstrictsecurity %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = ((meshcom_settings.node_rmstrict == 1) == (setupData->paramValue.compareTo("on")==0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = (meshcom_settings.node_rmstrict == 1)?"on":"off";
        return;
    } else

#if defined(ESP32)
    // AU web GUI (D1-D3): the web select offers notify (prod), notify (dev) and a greyed "auto (coming soon)".
    // aumode prod|dev sets "--autoupdate notify" and "--updchan <ch>"; "off" and "auto" are refused here (auto
    // is console-only and blocked in this build, off no longer exists). Read-back: "auto" while the console
    // set auto (the select shows it greyed and selected), else the stored channel.
    // "autoupdate" and "updchan" below stay for Web API compatibility; autoupdate refuses auto and off.
    if(setupData->paramName.equals("aumode")) {
        const bool auProd = setupData->paramValue.equalsIgnoreCase("prod");
        const bool auDev = setupData->paramValue.equalsIgnoreCase("dev");
        if(auProd || auDev) {
            snprintf(message_text, sizeof(message_text), "--autoupdate notify");
            commandAction(message_text, bPhoneReady);
            if(meshcom_settings.node_autoupd == 1) {
                snprintf(message_text, sizeof(message_text), "--updchan %s", auDev ? "dev" : "prod");
                commandAction(message_text, bPhoneReady);
            }
        }
        const char *cur = (meshcom_settings.node_autoupd == 2) ? "auto" : (meshcom_settings.node_updchan ? "dev" : "prod");
        setupData->returnCode = ((auProd || auDev) && meshcom_settings.node_autoupd == 1 && setupData->paramValue.equalsIgnoreCase(cur))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = cur;
        return;
    } else

    if(setupData->paramName.equals("autoupdate")) {
        // only "notify" is accepted from the web: auto is console-only (blocked build), off was removed
        if(setupData->paramValue.equalsIgnoreCase("notify")) {
            snprintf(message_text, sizeof(message_text), "--autoupdate notify");
            commandAction(message_text, bPhoneReady);
        }
        const char *cur = (meshcom_settings.node_autoupd == 2) ? "auto" : "notify";
        setupData->returnCode = setupData->paramValue.equalsIgnoreCase(cur)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        if(setupData->paramValue.equalsIgnoreCase("auto"))
            setupData->returnCode = WS_RETURNCODE_FAIL;
        setupData->returnValue = cur;
        return;
    } else

    // Install schedule (src/fw_schedule.h): the value is validated by the console rung (--autoupdate delay|day|time),
    // read-back is the stored state.
    if(setupData->paramName.equals("audelay")) {
        snprintf(message_text, sizeof(message_text), "--autoupdate delay %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        int want = -1;
        setupData->returnCode = (fwSchedParseDelay(setupData->paramValue.c_str(), &want) && want == meshcom_settings.node_audelay)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_audelay);
        return;
    } else

    if(setupData->paramName.equals("auday")) {
        snprintf(message_text, sizeof(message_text), "--autoupdate day %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        int want = -1;
        setupData->returnCode = (fwSchedParseDay(setupData->paramValue.c_str(), &want) && want == meshcom_settings.node_auday)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = auSchedDayName(meshcom_settings.node_auday);
        return;
    } else

    if(setupData->paramName.equals("autime")) {
        snprintf(message_text, sizeof(message_text), "--autoupdate time %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        int want = -1;
        setupData->returnCode = (fwSchedParseTime(setupData->paramValue.c_str(), &want) && want == meshcom_settings.node_autime)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = auSchedTimeText(meshcom_settings.node_autime);
        return;
    } else

    if(setupData->paramName.equals("updchan")) {
        snprintf(message_text, sizeof(message_text), "--updchan %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        const char *cur = meshcom_settings.node_updchan ? "dev" : "prod";
        setupData->returnCode = setupData->paramValue.equalsIgnoreCase(cur)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = cur;
        return;
    } else
#endif

    if(setupData->paramName.equals("setlat")) {
        snprintf(message_text, sizeof(message_text), "--setlat %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        // node_lat ist double, der nRF52-Core hat kein String::toDouble(): ein
        // float-Vergleich scheitert fuer fast jede Koordinate (49.997 != 49.9970016f).
        // atof() liefert auf beiden Cores double; fabs(), weil --setlat negative
        // Werte als Betrag plus 'S'/'W' ablegt.
        setupData->returnCode = webCoordMatches(meshcom_settings.node_lat, setupData->paramValue.c_str()) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_lat,6);
        return;
    } else

    if(setupData->paramName.equals("setlon")) {
        snprintf(message_text, sizeof(message_text), "--setlon %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        // node_lon ist double, der nRF52-Core hat kein String::toDouble(): ein
        // float-Vergleich scheitert fuer fast jede Koordinate (49.997 != 49.9970016f).
        // atof() liefert auf beiden Cores double; fabs(), weil --setlon negative
        // Werte als Betrag plus 'S'/'W' ablegt.
        setupData->returnCode = webCoordMatches(meshcom_settings.node_lon, setupData->paramValue.c_str()) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_lon,6);
        return;
    } else

    if(setupData->paramName.equals("symid")) {
        snprintf(message_text, sizeof(message_text), "--symid %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (meshcom_settings.node_symid == setupData->paramValue.charAt(0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = meshcom_settings.node_symid;
        return;
    } else
    
    if(setupData->paramName.equals("symcd")) {
        snprintf(message_text, sizeof(message_text), "--symcd %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (meshcom_settings.node_symcd == setupData->paramValue.charAt(0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = meshcom_settings.node_symcd;
        return;
    } else

    // WX-01: strict parse, decimal comma and tolerance compare stay explicit
    #if defined(ENABLE_WIND)
    if(setupData->paramName.equals("windpin")) {
        // B5: space/tab trimmed, then exactly one whole number 0..48 ("5x", "abc", "+5", "1e1" refuse)
        const char *ps = setupData->paramValue.c_str();
        size_t pn = setupData->paramValue.length();
        mcTrimSpan(&ps, &pn);
        int32_t pin = 0;
        bool bOneInt = mcParseInt(ps, pn, 0, 48, &pin);
        if(bOneInt) {
            snprintf(message_text, sizeof(message_text), "--windpin %d", (int)pin);
            commandAction(message_text, bPhoneReady);
        }
        setupData->returnCode = (bOneInt && meshcom_settings.node_wind_pin == pin)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_wind_pin);
        return;
    } else

    if(setupData->paramName.equals("windcal")) {
        // B5: trimmed, 1..3 decimals, comma or point, 0.1..100.0 ("1.5abc", "nan", "1e1", "1.2345" refuse); the console line
        // gets the value back from the thousandths (mcFormatDec3 keeps the sign of -0.5; a split into integer and fraction loses it)
        const char *ps = setupData->paramValue.c_str();
        size_t pn = setupData->paramValue.length();
        mcTrimSpan(&ps, &pn);
        int32_t calMilli = 0;
        char value[16];
        bool bOneFloat = mcParseDec3(ps, pn, 100, 100000, &calMilli) && mcFormatDec3(calMilli, value, sizeof(value)) > 0;
        const float cal = (float)calMilli / 1000.0f;
        if(bOneFloat) {
            snprintf(message_text, sizeof(message_text), "--windcal %s", value);
            commandAction(message_text, bPhoneReady);
        }
        setupData->returnCode = (bOneFloat && fabsf(meshcom_settings.node_wind_cal - cal) < 0.005f)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_wind_cal, 2);
        return;
    } else
    #endif

    if(setupData->paramName.equals("setgrc")) {        
        snprintf(message_text, sizeof(message_text), "--setgrc %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        // compare the six requested numbers (empty or missing = 0) with the stored ones; the command stores 0 for unusable input
        const char *p = setupData->paramValue.c_str();
        int wrong = 0;
        for(int iset=0;iset<6;iset++) {
            char *end = nullptr;
            const long want = strtol(p, &end, 10);
            while(*end == ' ')
                end++;
            if(wrong == 0 && ((*end != ';' && *end != '\0') || want != (long)meshcom_settings.node_gcb[iset]))
                wrong = iset + 1;
            const char *sep = strchr(end, ';');
            p = sep ? sep + 1 : "";
            setupData->returnValue +=  String(meshcom_settings.node_gcb[iset])+";";
        }
        if(wrong != 0)
            setupData->why = String("group ") + String(wrong) + " is not a number from 0 to 99999, it was stored as " +
                             String(meshcom_settings.node_gcb[wrong - 1]) + "; the other groups were saved";
        setupData->returnCode = wrong == 0 ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        return;
    } else

    if(setupData->paramName.equals("blockcall")) {
        // BLK-01: validate first; an invalid request never reaches the console command.
        String req = setupData->paramValue;
        req.trim();
        if(req.length() == 0)
            req = "none";

        char want[BLOCKLIST_CSV_MAX];
        char bad[BLOCKLIST_CSV_MAX];
        char have[BLOCKLIST_CSV_MAX];
        if(!blockListParse(req.c_str(), want, sizeof(want), bad, sizeof(bad)))
        {
            blockListGet(have, sizeof(have));
            setupData->returnCode = WS_RETURNCODE_FAIL;
            setupData->returnValue = have;
            return;
        }
        // the canonical list always fits the line; the raw request (spaces) may not
        snprintf(message_text, sizeof(message_text), "--blockcall %s", want[0] ? want : "none");
        commandAction(message_text, bPhoneReady);
        blockListGet(have, sizeof(have));
        setupData->returnCode = (strcmp(have, want)==0 && blockListLastSaveOk())?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = have;
        return;
    } else

    #if defined(ENABLE_MSGSTORE)
    // Stage 3 store node (docs/dm-stage3-wave-plan-20260914.md): five commands owned by sibling
    // C (command_functions.cpp), reached from the mailbox setup card the same way every other
    // setting here reaches its command -- through commandAction(), never a direct setter, so the
    // web GUI and the serial console can never drift apart (same discipline as maxhop above).
    if(setupData->paramName.equals("store")) {
        snprintf(message_text, sizeof(message_text), "--store %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (strcmp(msgstoreModeName(msgstoreMode()), setupData->paramValue.c_str())==0)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = msgstoreModeName(msgstoreMode());
        return;
    } else

    if(setupData->paramName.equals("storecall")) {
        snprintf(message_text, sizeof(message_text), "--storecall %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (strcmp(msgstoreListCsv(), setupData->paramValue.c_str())==0)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = msgstoreListCsv();
        return;
    } else

    if(setupData->paramName.equals("storetime")) {
        // B5: trimmed whole number 1..MSGSTORE_HOLD_MAX_H; a refusal never reaches the console line
        const char *ps = setupData->paramValue.c_str();
        size_t pn = setupData->paramValue.length();
        mcTrimSpan(&ps, &pn);
        int32_t hours = 0;
        const bool bHoursOk = mcParseInt(ps, pn, 1, MSGSTORE_HOLD_MAX_H, &hours);
        if(bHoursOk) {
            snprintf(message_text, sizeof(message_text), "--storetime %d", (int)hours);
            commandAction(message_text, bPhoneReady);
        }
        setupData->returnCode = (bHoursOk && (int)msgstoreHoldHours() == (int)hours)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String(msgstoreHoldHours());
        return;
    } else

    if(setupData->paramName.equals("storeslots")) {
        // B5: trimmed whole number 1..MSGSTORE_SLOTS_MAX; a refusal never reaches the console line
        const char *ps = setupData->paramValue.c_str();
        size_t pn = setupData->paramValue.length();
        mcTrimSpan(&ps, &pn);
        int32_t slots = 0;
        const bool bSlotsOk = mcParseInt(ps, pn, 1, MSGSTORE_SLOTS_MAX, &slots);
        if(bSlotsOk) {
            snprintf(message_text, sizeof(message_text), "--storeslots %d", (int)slots);
            commandAction(message_text, bPhoneReady);
        }
        setupData->returnCode = (bSlotsOk && (int)msgstoreSlots() == (int)slots)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = String(msgstoreSlots());
        return;
    } else

    if(setupData->paramName.equals("storenotice")) {
        snprintf(message_text, sizeof(message_text), "--storenotice %s", setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);
        setupData->returnCode = (msgstoreNotice() == (setupData->paramValue.compareTo("on")==0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = msgstoreNotice()?"on":"off";
        return;
    } else
    #endif

    if(setupData->paramName.equals("sendpos")) {
        // WEB-04: this used to be a copy-paste of the nomsgall block above it
        // and toggled bNoMSGtoALL instead of sending a position. sendpos is
        // a one-shot action, not a settable parameter -- fire it the same
        // way webFunctionCall()'s "sendpos" case does for the /callfunction/
        // endpoint the web UI's "Send Position" button already uses
        // (web_nodefunctioncalls.cpp), and report success once it has run.
        if(bDisplayTrack) {
            commandAction((char*)"--sendtrack", bPhoneReady);
        } else {
            commandAction((char*)"--sendpos", bPhoneReady);
        }
        const bool out = posSendDone();
        setupData->returnCode = out ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        setupData->returnValue = out ? "sent" : "nothing sent";
        return;
    } else

    /// ###################################### MCPIO ######################################
    if(setupData->paramName.substring(0,5).equals("mcpio")) {
        String port = setupData->paramName.substring(5);
        port.toUpperCase();

        if(port.length()!= 2) {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }

        snprintf(message_text, sizeof(message_text), "--setio %s %s", port.c_str(), setupData->paramValue.c_str());
        if(bDEBUG)   // not DBG_GEN: the line stays in every build, as before
            mlog('D', "web.param what=setio text=\"%s\"", message_text);
        commandAction(message_text, bPhoneReady);
        
        //MCP Module has 16 IO Ports named A0...7 and B0...7 ... but internally they are 0....15
        if((port.charAt(0)!='A' && port.charAt(0)!='B') || port.charAt(1)<'0' || port.charAt(1)>'7') {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }
        uint8_t t_io = (uint8_t)port.charAt(1) - 48;            //ASCII '0' is numarically 48
        if(port.charAt(0)=='B') t_io+=8;

        uint16_t bitmask = 1 << t_io;
        bool bOut =  ((bitmask & meshcom_settings.node_mcp17io) >0);           //compare bitmask


        setupData->returnCode = (bOut == (setupData->paramValue.compareTo("out")==0))?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = bOut?"out":"in";

        return;
    } else
    /// ###################################### GPIOCTL (GPIO-01 web switch) ######################################
    // Free-GPIO master: gpioctl=on|off (operator decision 2026-11-07). Same
    // effect as the console --gpiocontrol (setting, gpioCtlSetMaster: off releases every held pin, persisted), but no console
    // line is built. RM and the config import still cannot set it. Any other value -> FAIL (HTTP 422).
    if(webGuardIsGpioCtlParam(setupData->paramName.c_str())) {
#if defined(ESP32)
        const String &cv = setupData->paramValue;
        if(cv.equals("on") || cv.equals("off"))
        {
            const bool cOn = cv.equals("on");
            meshcom_settings.node_gpioctl = cOn ? 1 : 0;
            gpioCtlSetMaster(cOn);
            save_settings();
            setupData->returnCode = WS_RETURNCODE_OKAY;
            setupData->returnValue = cv;
        }
        else
            setupData->returnCode = WS_RETURNCODE_FAIL;
#else
        setupData->returnCode = WS_RETURNCODE_FAIL; // no gpio control on this chip
#endif
        return;
    } else
    /// ###################################### GPIO<N> (GPIO-01 Part B) ######################################
    // Free-GPIO switch: gpio<N>=on|off|in|release. The
    // answer comes straight from gpioCtlCommand() (GpioRes), nothing is built into a console line and nothing is persisted
    // (levels are RAM only). Refused (master off, pin not free) -> FAIL (HTTP 422). The master switch has no setparam.
    if(webGuardIsGpioParam(setupData->paramName.c_str())) {
#if defined(ESP32)
        const String &v = setupData->paramValue;
        GpioOp op = GPIO_OP_ON;
        bool opOk = true;
        if(v.equals("on")) op = GPIO_OP_ON;
        else if(v.equals("off")) op = GPIO_OP_OFF;
        else if(v.equals("in")) op = GPIO_OP_IN;
        else if(v.equals("release")) op = GPIO_OP_RELEASE;
        else opOk = false;
        const String num = setupData->paramName.substring(4);
        // B5: the pin number is a whole number 0..999 (atoi read "5x" as 5 and "" as 0); gpioCtlCommand refuses unknown pins
        const char *ps = num.c_str();
        size_t pn = num.length();
        mcTrimSpan(&ps, &pn);
        int32_t pinNo = 0;
        if(!opOk || num.length() > 3 || !mcParseInt(ps, pn, 0, 999, &pinNo))
        {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }
        PinClass why = PIN_FREE;
        int lvl = -1;
        const GpioRes gr = gpioCtlCommand((int)pinNo, op, &why, &lvl);
        // GPIO_NOT_HELD (release of a pin we do not hold) changed nothing and needs no hardware: the pin is as asked
        setupData->returnCode = (gr == GPIO_OK || gr == GPIO_NOT_HELD)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = v;
#else
        setupData->returnCode = WS_RETURNCODE_FAIL; // no gpio control on this chip
#endif
        return;
    } else
    /// ###################################### MCPOUT ######################################
    if(setupData->paramName.substring(0,6).equals("mcpout")) {
        String port = setupData->paramName.substring(6);
        port.toUpperCase();

        if(port.length() != 2)
        {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }

        // WEB-PIN-01: validate the port first; --setout silently ignores a pin that is
        // configured as input, so the answer must not be OKAY for it.
        //MCP Module has 16 IO Ports named A0...7 and B0...7 ... but internally they are 0....15
        uint16_t bitmask = 0;
        if(mcpout_check_port(port.c_str(), meshcom_settings.node_mcp17io, bitmask) != MCPOUT_PORT_OK)
        {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }

        snprintf(message_text, sizeof(message_text), "--setout %s %s", port.c_str(), setupData->paramValue.c_str());
        commandAction(message_text, bPhoneReady);

        // mc.js (Pins page) ignores returnValue and re-polls /pinstatus; the value is the
        // inverted command, i.e. the next switch action (legacy contract, unchanged).
        setupData->returnCode = WS_RETURNCODE_OKAY;
        setupData->returnValue = (setupData->paramValue.compareTo("on")==0)?"off":"on";

        return;
    } else
    /// ###################################### MCPNAME ######################################
    if(setupData->paramName.substring(0,7).equals("mcpname")) {
        String port = setupData->paramName.substring(7);
        port.toUpperCase();

        if(port.length()!= 2) {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }

        //MCP Module has 16 IO Ports named A0...7 and B0...7 ... but internally they are 0....15
        if((port.charAt(0)!='A' && port.charAt(0)!='B') || port.charAt(1)<'0' || port.charAt(1)>'7') {
            setupData->returnCode = WS_RETURNCODE_FAIL;
            return;
        }
        uint8_t t_io = (uint8_t)port.charAt(1) - 48;            //ASCII '0' is numarically 48
        if(port.charAt(0)=='B') t_io+=8;

        snprintf(meshcom_settings.node_mcp17t[t_io], sizeof(meshcom_settings.node_mcp17t[t_io]), "%s", setupData->paramValue.c_str());

        setupData->returnCode = (strcmp(meshcom_settings.node_mcp17t[t_io],setupData->paramValue.c_str()) == 0)?WS_RETURNCODE_OKAY:WS_RETURNCODE_FAIL;
        setupData->returnValue = meshcom_settings.node_mcp17t[t_io];

        save_settings();

        return;
    } else

    /// ###################################### MCPNAME ######################################
    if(setupData->paramName.substring(0,8).equals("mcpclear")) {

        snprintf(message_text, sizeof(message_text), "--setio clear");
        commandAction(message_text, bPhoneReady);

        save_settings();

        setupData->returnCode = WS_RETURNCODE_OKAY;
        setupData->returnValue = "";

        return;
    } else 

    /// ###################################### Indoor Temperature Offset ######################################
    if(setupData->paramName.equals("tempoffsetindoor")) {
        // B5: trimmed, 1..3 decimals, comma or point, -50.0..50.0 ("-0,5" is -0.5; "1.5abc", "nan", "1e1", "1.2345" refuse)
        const char *ps = setupData->paramValue.c_str();
        size_t pn = setupData->paramValue.length();
        mcTrimSpan(&ps, &pn);
        int32_t offMilli = 0;
        char value[16];
        bool bOneFloat = mcParseDec3(ps, pn, -50000, 50000, &offMilli) && mcFormatDec3(offMilli, value, sizeof(value)) > 0;
        const float offset = (float)offMilli / 1000.0f;
        if(bOneFloat) {
            // same rung as the console: the range check and save_settings() live there too
            snprintf(message_text, sizeof(message_text), "--tempoff in %s", value);
            commandAction(message_text, bPhoneReady);
        }
        setupData->returnCode = (bOneFloat && fabs(meshcom_settings.node_tempi_off - offset) < 0.001f) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_tempi_off);
        return;
    } else
    /// ###################################### Outdoor Temperature Offset ######################################
    if(setupData->paramName.equals("tempoffsetoutdoor")) {
        // B5: trimmed, 1..3 decimals, comma or point, -50.0..50.0 ("-0,5" is -0.5; "1.5abc", "nan", "1e1", "1.2345" refuse)
        const char *ps = setupData->paramValue.c_str();
        size_t pn = setupData->paramValue.length();
        mcTrimSpan(&ps, &pn);
        int32_t offMilli = 0;
        char value[16];
        bool bOneFloat = mcParseDec3(ps, pn, -50000, 50000, &offMilli) && mcFormatDec3(offMilli, value, sizeof(value)) > 0;
        const float offset = (float)offMilli / 1000.0f;
        if(bOneFloat) {
            // same rung as the console: the range check and save_settings() live there too
            snprintf(message_text, sizeof(message_text), "--tempoff out %s", value);
            commandAction(message_text, bPhoneReady);
        }
        setupData->returnCode = (bOneFloat && fabs(meshcom_settings.node_tempo_off - offset) < 0.001f) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        setupData->returnValue = String(meshcom_settings.node_tempo_off);
        return;
    } 





    //if nothing matches the parameter name, we assume that we do not know the request, so we telling the caller.
    setupData->returnCode =  WS_RETURNCODE_UNKNOWN;
    return;
}




/**
 * ###########################################################################################################################
 * REturns a value for the requested parameter 
 * It will return a code that correspondens to wether the parameter was known or not known
 * 
 * @param setupData a pointer to a struct that contains the parameter name and will contain the return code and return value
 */
void webSetup_getParam(setupStruct *setupData){
    setupData->returnCode = WS_RETURNCODE_OKAY;        //lets assume we know the parameter

    const WsParam *wsRow = wsFindParam(setupData->paramName);
    if(wsRow) {
        setupData->returnValue = wsReadback(*wsRow);
        return;
    }

    #if defined(ESP32)
    if(setupData->paramName.equals("aprswxcall")) {  // MCFW-WX1
        setupData->returnValue = String(meshcom_settings.node_aprswxcall);
        return;
    }
    if(setupData->paramName.equals("aprsispass")) {  // MCFW-WX1: write-only, never the value
        setupData->returnValue = meshcom_settings.node_aprsispass[0] ? "set" : "not set";
        return;
    }
    #endif
    if(setupData->paramName.equals("telemetry")) {   // TELE-WEB-02: values|parm|unit|ptime
        setupData->returnValue = String(meshcom_settings.node_values) + "|" + meshcom_settings.node_parm + "|" + meshcom_settings.node_unit + "|" + String(meshcom_settings.node_parm_time);
        return;
    }
    if(setupData->paramName.equals("posprec")) {     // WEB-UI-02 D2
        setupData->returnValue = posPrecisionName(meshcom_settings.node_pospre);
        return;
    }
    if(setupData->paramName.equals("nopmother")) {   // WEB-UI-02 D1
        setupData->returnValue = (meshcom_settings.node_sset3 & 0x8000) ? "on" : "off";
        return;
    }

    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    if(setupData->paramName.equals("beepalarm")) {
        setupData->returnValue = (meshcom_settings.node_beep_alarm != 0) ? "on" : "off";
        return;
    }
    if(setupData->paramName.equals("beepdm")) {
        setupData->returnValue = (meshcom_settings.node_beep_dm_off != 1) ? "on" : "off";
        return;
    }
    if(setupData->paramName.equals("beepgroup")) {
        setupData->returnValue = (meshcom_settings.node_beep_grp_off != 1) ? "on" : "off";
        return;
    }
    if(setupData->paramName.equals("beepmeldm")) {
        setupData->returnValue = String((int)meshcom_settings.node_beep_mel_dm);
        return;
    }
    if(setupData->paramName.equals("beepmelgroup")) {
        setupData->returnValue = String((int)meshcom_settings.node_beep_mel_grp);
        return;
    }
    if(setupData->paramName.equals("beepmelalarm")) {
        setupData->returnValue = String((int)meshcom_settings.node_beep_mel_alm);
        return;
    }
    if(setupData->paramName.equals("beeppol")) {
        setupData->returnValue = (meshcom_settings.node_beep_pol != 0) ? "low" : "high";
        return;
    }
    #endif

    if(setupData->paramName.equals("setcall")) {        
        setupData->returnValue = meshcom_settings.node_call;    // send back the current used value
        return;
    } else

    if(setupData->paramName.equals("setvia")) {        
        setupData->returnValue = meshcom_settings.node_via;    // send back the current used value
        return;
    } else

    if(setupData->paramName.equals("tz")) {     // TZ-01
        setupData->returnValue = String(meshcom_settings.node_tz);
        return;
    } else

    if(setupData->paramName.equals("display")) {
        setupData->returnValue = bDisplayOff?"off":"on";
        return;
    } else

    /* not used
    if(setupData->paramName.equals("small")) {
        setupData->returnValue = bSMALLDISPLAY?"on":"off";
        return;
    } else
    */

    #if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
    if(setupData->paramName.equals("boardled")) {
        setupData->returnValue = boardLedModeName(boardLedModeGet());   // WEB-LED-01: off | flash | steady
        return;
    } else
    #endif

    #if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
    if(setupData->paramName.equals("chargeled")) {
        setupData->returnValue = bCHARGE_LED?"on":"off";
        return;
    } else
    #endif

    if(setupData->paramName.equals("mesh")) {
        setupData->returnValue = bMESH?"on":"off";
        return;
    } else

    if(setupData->paramName.equals("rm")) {
        setupData->returnValue = (meshcom_settings.node_rm == 1)?"on":"off";
        return;
    } else

    if(setupData->paramName.equals("rmstrict")) {
        setupData->returnValue = (meshcom_settings.node_rmstrict == 1)?"on":"off";
        return;
    } else

#if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
    if(setupData->paramName.equals("lowbattsleep")) {
        setupData->returnValue = (meshcom_settings.node_lowbattsleep == 1)?"on":"off";
        return;
    } else
#endif

#if defined(ESP32)
    if(setupData->paramName.equals("aumode")) {       // AU-09 (#1187)
        setupData->returnValue = (meshcom_settings.node_autoupd == 2) ? "auto" : (meshcom_settings.node_updchan ? "dev" : "prod");
        return;
    } else

    if(setupData->paramName.equals("autoupdate")) {   // AU-09 (#1187)
        setupData->returnValue = (meshcom_settings.node_autoupd == 2) ? "auto" : "notify"; // never "off" (D1)
        return;
    } else

    if(setupData->paramName.equals("updchan")) {      // AU-09 (#1187)
        setupData->returnValue = meshcom_settings.node_updchan ? "dev" : "prod";
        return;
    } else

    if(setupData->paramName.equals("audelay")) {
        setupData->returnValue = String(meshcom_settings.node_audelay);
        return;
    } else

    if(setupData->paramName.equals("auday")) {
        setupData->returnValue = auSchedDayName(meshcom_settings.node_auday);
        return;
    } else

    if(setupData->paramName.equals("autime")) {
        setupData->returnValue = auSchedTimeText(meshcom_settings.node_autime);
        return;
    } else
#endif

    if(setupData->paramName.equals("setlat")) {
        setupData->returnValue = String(meshcom_settings.node_lat,6);
        return;
    } else

    if(setupData->paramName.equals("setlon")) {
        setupData->returnValue = String(meshcom_settings.node_lon,6);
        return;
    } else

    if(setupData->paramName.equals("symid")) {
        setupData->returnValue = meshcom_settings.node_symid;
        return;
    } else
    
    if(setupData->paramName.equals("symcd")) {
        setupData->returnValue = meshcom_settings.node_symcd;
        return;
    } else

    // WX-01
    #if defined(ENABLE_WIND)
    if(setupData->paramName.equals("windpin")) {
        setupData->returnValue = String(meshcom_settings.node_wind_pin);
        return;
    } else

    if(setupData->paramName.equals("windcal")) {
        setupData->returnValue = String(meshcom_settings.node_wind_cal, 2);
        return;
    } else
    #endif

    if(setupData->paramName.equals("setgrc")) {        
        for(int iset=0;iset<6;iset++) {
            setupData->returnValue +=  String(meshcom_settings.node_gcb[iset])+";";
        }
        return;
    } else

    if(setupData->paramName.equals("blockcall")) {
        char have[BLOCKLIST_CSV_MAX];
        blockListGet(have, sizeof(have));
        setupData->returnValue = have;
        return;
    } else

    #if defined(ENABLE_MSGSTORE)
    if(setupData->paramName.equals("store")) {
        setupData->returnValue = msgstoreModeName(msgstoreMode());
        return;
    } else

    if(setupData->paramName.equals("storecall")) {
        setupData->returnValue = msgstoreListCsv();
        return;
    } else

    if(setupData->paramName.equals("storetime")) {
        setupData->returnValue = String(msgstoreHoldHours());
        return;
    } else

    if(setupData->paramName.equals("storeslots")) {
        setupData->returnValue = String(msgstoreSlots());
        return;
    } else

    if(setupData->paramName.equals("storenotice")) {
        setupData->returnValue = msgstoreNotice()?"on":"off";
        return;
    } else
    #endif

    if(setupData->paramName.equals("tempoffsetindoor")) {
        setupData->returnValue = String(meshcom_settings.node_tempi_off);    
        return;
    } else

    if(setupData->paramName.equals("tempoffsetoutdoor")) {
        setupData->returnValue = String(meshcom_settings.node_tempo_off);    
        return;
    } else

    //if nothing matches the parameter name, we assume that we do not know the request, so we telling the caller.
    setupData->returnCode =  WS_RETURNCODE_UNKNOWN;
    return;
}
#endif
