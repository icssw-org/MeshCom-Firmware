// Internal header of the web page files (web_functions.cpp, web_page_*.cpp): the shared includes and the
// helpers that more than one of them uses. Not part of the web API (that is web_functions.h).
#ifndef _WEB_PAGE_COMMON_H_
#define _WEB_PAGE_COMMON_H_

#include "mc_text.h"
#include "num_parse.h"   // FORMAL-02 7b step 6 (B5): strict slot number of mboxpurge / mboxdeliver
#include "msg_body.h"      // CHARS-01: strip only the trailing {NNN ACK marker
#include "posinfo_next.h"   // POSINFO-NEXT-01: clamped NEXT countdown
#include "uptime_min.h"   // wrap-safe 16-bit uptime minutes (NBR stamps)
#include "telemetry_parm.h"   // TELE-WEB-01: TEL_LIST_MAX_ITEMS, TEL_VALUE_KEYWORDS
#include "node_position.h"   // nodeSignedLat/Lon: own position as signed degrees (#1279)
#include <Arduino.h>

#include <configuration.h>
#include <debugconf.h>
#include "pin_status_json.h" // GET /pinstatus: pure JSON formatter
#include "pin_assign_json.h" // GET /pinassign: pure JSON formatter
#include "gpio_status_json.h" // GET /gpiostatus: pure JSON formatter
#include "gpio_control.h"      // GPIO-01 Part B: state of the free-GPIO control (glue calls ESP32 only)
#include "web_functions.h"
#include "spectral_sweep.h" // B8: spectrum sweep on "Scan now", last result rendered by the page
#include "web_io.h"      // FORMAL-02 7b step 7: webReadBody, the shared body reader
#include "web_config.h"  // FORMAL-02 9g: sub_config_download/upload, WEB_TIMEOUT_TIME
#include "web_request.h" // FORMAL-02 web step 3: request-head accumulator of work_webpage()
#include "web_query.h"   // FORMAL-02 web step 5a: webQueryFirst for setparam / getparam
#include "web_route.h"   // FORMAL-02 web step 4: route table, the router of work_webpage
#include "web_oled_shot.h"
#include "web_txbuf.h"     // WEB-TX-01: webTxBeginChunked in send_http_header
#include "esp32/netif_mtu.h" // NMTU-01 (lwIP part ESP32 only)
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <applink.h>      // HAS_APPLINK, bAPPLINK: AppLink switch and info line
#include <time.h>
#include <vector>
#include <ctype.h>
#include <lora_setchip.h>
#include <rtc_functions.h>
#include <time_functions.h>
#include <maxhop.h>         // CS-02: drop-down values for the text hop limit

// WEB-UI-02: names of the two temperature sources, as the firmware fills them.
// Main sensor -> node_temp, offset node_tempi_off (BMP280/BME280/BME680/BMP390/AHT20); second sensor ->
// node_temp2, offset node_tempo_off (DS18B20 on 1-Wire, SHT21). Default: main -> indoor /T=, second ->
// outdoor /O=; the swap select of the position frame builder (--tempswap on, TEMP-SWAP-01) exchanges the two tags.
static inline String webTempMainName()
{
    String n;
    if (bBMPON) n += n.length() ? "/BMP280" : "BMP280";
    if (bBMEON) n += n.length() ? "/BME280" : "BME280";
    if (bBME680ON) n += n.length() ? "/BME680" : "BME680";
    #if defined(ENABLE_BMP390)
    if (bBMP3ON) n += n.length() ? "/BMP390" : "BMP390";
    #endif
    #if defined(ENABLE_AHT20)
    if (bAHT20ON) n += n.length() ? "/AHT20" : "AHT20";
    #endif
    #if defined(LPS33)
    if (bLPS33) n += n.length() ? "/LPS33" : "LPS33";
    #endif
    if (dht_found)   // --onewire on drives both buses; name the DHT only once it has answered
    {
        if (n.length()) n += "/";
        n += (meshcom_settings.node_dht_type == 22) ? "DHT22" : "DHT11";
    }
    return n;   // empty: no main sensor switched on
}
static inline String webTempSecondName()
{
    String n;
    if (bONEWIRE) n += "DS18B20";
    #if defined(ENABLE_SHT21)
    if (bSHT21ON) n += n.length() ? "/SHT21" : "SHT21";
    #endif
    return n;   // empty: no second sensor switched on
}
#include <config_json.h>   // CS-03: config download/upload as one JSON object
#include <loop_breadcrumb.h> // INS-05: loopCrumbClear() before a deliberate reboot
#include <ArduinoJson.h>    // JSN-01: call_function()/setparam()/getparam() JSON escaping
#include <txring_functions.h> // WQ-01: LoRa queue panel -- txRingPrioCounts()
#include <setlog_lines.h>      // WQ-01: LoRa queue panel -- setlogDedupWindowMin()
#include "track_warning.h"    // TRK-01: Warnhinweis-Text neben dem Track-Switch
#include "nbr_matrix.h"        // NBR-W2: Nachbarschaftsmatrix -- Datenquelle fuer die neue Neighbours-Seite
#include "nbr_views.h"         // W4b: MHeard/Pfad-Seiten lesen nur noch ueber die Abfrageschicht
#include <TinyGPSPlus.h>       // DIST auf der MHeard-Seite -- reine distanceBetween()-Rechnung, kein GPS-Modul noetig
#include "sto_notice.h"        // stage 4: stoHolder() for the messages-page held mark, all boards
#include "own_msg_status.h" // durable per-message delivery state for the messages-page tick
#include "rm_runtime.h"          // RM-07 (#1189): RmStats/g_rmStats for the info page RM row
#include <prod_lock.h>      // prodLockNormalise(): an imported file may hold values the setters now refuse
#include <blocked_calls.h> // BLK-01: info row + setup card
#include <instrument.h>     // INSTRUMENT_ENABLED
#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
#include <t-deck/tdeck_debug.h> // sub_screen_rgb565()
#endif
#include "web_server_gate.h" // WEB-STOP-01: stopWebserver() acts on a running server only
#include "watchdog_feed.h"  // meshcom_wdt_feed(): neighbour matrix rows run in the WDT-guarded loop task
#include "board_led.h"         // LED-08: ledFitted() for the setup controls and info rows
#include "pin_board.h"         // GPIO-01: pin policy with the board context (GET /pinassign)
#include "command_functions.h"   // commandAction() for setparam tdecktheme, applinkOnRefusal() for the setparam "why"
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
#include "t-deck/tdeck_palette.h" // TD-THEME-01 W3: tdeck_theme_parse/name (header only)
#include "t-deck/tdeck_helpers.h" // WEB-TD-01: brightnessMode/ActiveLevel/SetActiveLevel for the display controls
#include "daylight.h"            // WEB-TD-01: brightness_mode_* (BlMode names and segments)
#include <t-deck/lv_obj_functions.h> // WEB-TD-01: tdeck_refresh_SET_view() after setparam tdblbright
#endif
#include "charge_led_mode.h"   // LED-02: chargeLedModeName() for the info row
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
#include "esp32/esp32_pmu.h"    // LED-02: effective charge-LED mode (RM override)
#endif
#include "web_auth.h"           // WEB-AUTH-01: nonce login + cookie sessions
#include "command_dash.h"       // B7: commandFoldDashes(), the fold commandAction() runs before its "--" splitter
#include "web_guard.h"          // webGuardCorsAllowed, webGuardSetparamAllowed (the guard itself is off, WEB-GUARD-OFF-01)
#include "web_rm_util.h"       // RM GUI G1: rm_wipe / rm_wipe_string / rm_json_str shared with web_rm_page.cpp
#include "web_rm_page.h"       // RM GUI W2b: sub_page_remote(), rmScaffoldJs()
#include "web_rm_handlers.h"   // RM GUI W2a: /rmpasswd, /rmnodes, /rmheard, rmSendBySlot()
#include "web_rm_parse.h"      // RM GUI W2a: rmParseSendBody()
#if defined(ESP32)
#include "esp32/fw_update_net.h" // AU-09 (#1187): FwNetStatus/fwNetGetStatus for the info row and the update banner
#include "esp32/au_web.h"  // AU web GUI: auWebStatusJson for GET /austatus
#include "safeboot/safeboot_ver.h" // AU-12: AU_SAFEBOOT_MIN for the Firmware Update card footnote (header-only)
#ifndef MC_ENV_NAME
#define MC_ENV_NAME ""
#endif
#ifndef MC_BUILD_TAG
#define MC_BUILD_TAG ""
#endif
#endif
#include <url_decode.h>         // #1173: decodeURLPercentCoding() -- full percent-decoding of WebUI parameters
#include <charset_filter.h>     // #1173: UTF-8-safe cut of the 150-byte web message
#include "cet_age.h"           // WEB-TD-01: cetEpochFromFields() for the ticking page time
#include "clock.h"              // TZ-01: tzActiveAbbrev() -- flags an unparsable node_tz on the info page
#if defined(ENABLE_MSGSTORE)
#include <msgstore_api.h> // stage 3 store node: /?page=mailbox, mboxpurge/mboxdeliver, the setup card
#endif

#include "web_UIComponents.h"
#include "web_setup.h"
#include "web_nodefunctioncalls.h"
#include "web_commonServer.h"
#include "gw_link_status.h"
#include "gw_reg_runtime.h"
#include "gw_servers.h"
#if defined(NRF52_SERIES)
#include <RAK13800_W5100S.h> // IPAddress for nrf_eth.h
#include <nrf_eth.h>          // ethIsStaticConfigured()
#endif
#if defined(BOARD_RAK4630)
#include "w5100.h"          // #1183: W5100.readSn*/writeSnMSSR for the web socket's MSS
#endif

// shared across the page files, defined once in web_functions.cpp
extern bool web_cors_ok;
String htmlEscape(const String &input);

// Pins page + GET /pinstatus, /pinassign, /gpiostatus (web_page_pins.cpp), called from work_webpage()
void sub_page_pins();
// noinline: an inlined copy puts the JSON buffer in work_webpage's frame, i.e. on every web request
void __attribute__((noinline)) sub_pin_status();
void __attribute__((noinline)) sub_pin_assign();
void __attribute__((noinline)) sub_gpio_status();

#endif
