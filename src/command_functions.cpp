//2025-09-16 23:036
#include <stdarg.h>   // CMD-REFUSE-01: cmdRefuse()
#include "command_functions.h"
#include "posinfo_next.h"   // POSINFO-NEXT-01: clamped NEXT countdown
#include "uptime_min.h"   // wrap-safe 16-bit uptime minutes (NBR stamps)
#include "clock_valid.h"   // LIVE-HAZ-01: build-year clock validity
#include "auto_reboot.h"   // P-0423: announce-once auto-reboot plan
#include "num_parse.h"     // LIVE-HAZ-01 W7: mcDtValid
#include "netmode_label.h" // RAK-NETMODE-01: --info NETWORK label
#include "telemetry_parm.h" // TELE-WEB-01: --parm/--unit/--values validation
#include "capture_functions.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "pos_temp_slots.h"   // TEMP-DISP-01: tempReadingText
#include "beep.h"            // NOTIFY-01: --beep family, --beeptest (all boards; boards without an output compile stubs)
#include "lora_functions.h"   // RELAY-NOISE-01: relayNoiseInfo() for --info
#if defined(HAS_TFT)
#include "tft_display_functions.h"   // #1182: tftBacklight()
#endif
#include "printfdeb_functions.h"
#include "mc_board_id.h" // F4-1a: --id board marker
#include "command_match.h" // D2-10: commandMatches(), the ladder's matching rule
#include "command_dash.h"  // CMD-DASH-01: look-alike dashes (U+2212, U+2013, U+2014) -> "--"
#include "blocked_calls.h" // BLK-01: --blockcall
#include "command_toggles.h" // D2-06: the table-driven on/off toggles
#include "command_setters.h" // D2-07: numeric argument parse/range/store
#include "wx_pins.h"       // WX-01: wxPinAllowed() for --windpin
#include "aprs_is_client.h" // MCFW-WX1: aprsWxSendNow(), aprsWxRearm(), aprsIsAbort()
#include "aprs_is_format.h" // MCFW-WX1: aprsIsWxCall(), aprsIsCallValid()
#include "wifi_start_gate.h" // MCFW-WX1: wifiAprsWxWantsStart() for the --aprswx on warning
#ifdef ENABLE_LTR390
#include "ltr390.h"        // WX-01: UV sensor driver
#endif
#ifdef ENABLE_WIND
#include "wind_counter.h"  // WX-01: reed anemometer pulse counter
#endif
#include "node_position.h"    // DRY-01: hemisphere split / signed decode of the own position
#include "instrument.h"     // TEMPORARY -- measurement scaffolding, see src/instrument.h
#if defined(ESP32)
#include "instrument_probe.h" // TEMPORARY -- OTA-LOWHEAP-01 function heap probes
#include "instrument_heaptrace.h" // TEMPORARY -- OTA-LOWHEAP-01 serial allocation trace (--heaptrace mark)
#endif
#include "instrument_heapmark.h" // AU-33 --heapmarks (boot heap marks); inline no-ops off ESP32/INSTRUMENT
#include "batt_functions.h"
#include "batt_info.h"       // --info battery line: factor vs multiplier
#include "nbr_matrix.h"
#include "nbr_views.h"      // W4b: --mheard/--path lesen nur noch ueber die Abfrageschicht
#include <extudp_target.h>
#include <TinyGPSPlus.h>    // DIST fuer --mheard -- reine distanceBetween()-Rechnung, kein GPS-Modul noetig
#include "udp_functions.h"
#if defined(ESP32)
#include <esp32/esp32_main.h>   // TD-30: esp32SetBleEnabled / esp32SetWifiEnabled
#endif
#include "gw_servers.h"   // GWU: gwCodes(), gwSelectNet() for --setnet / --gateway srv
#include "pos_precision.h"  // WEB-UI-02 D2: --posprec
#include "pos_values.h"     // POSFRAME-BUILDER: --posvalues, value table and byte budget
#include "serial_command.h"   // serialLoraTxBusy()
#include "radio_units.h"   // RF-01..RF-03 unit conversions
#include "web_functions/web_auth.h" // WEB-AUTH-01: webAuthReset()
#include "extudp_functions.h"
#include "ntp_async.h"
#include "cet_restamp.h"   // CET-RESTAMP-01: --cetsrc bench probe (gpsNowUtcMs, GPS_NMEA_LATENCY_MS)
#include "serial_command.h"   // serialLoraTxBusy()
#include "ble_json_frame.h"
#include "ble_wx_json.h"   // fixed keys of the phone register W, jsonFinite()
#include "sens_valid.h"     // APP-SENS-01: VOK / VBAD masks of the register W
#include "ble_phone_drain.h"   // BLE-N1/N2: blePhoneStatsFormat(), g_blePhoneStats
#include "applink.h"           // AppLink: bAPPLINK, applinkSetPassword/ApplySetting/Status, APPLINK_SSET_WORD / APPLINK_SSET_BIT
#if defined(HAS_APPLINK)
#include "applink_ws.h"      // APPLINK_PORT
#endif
#include "ble_session.h"       // BLC-03: BleStats, g_bleStats, bleStatsFormat()
#include "rm_runtime.h"       // RM-06: RmStats, g_rmStats for the --info RM line
#include "board_led.h"       // LED-04/09/10: boardLedPinFree, ledFitted, ledNotFittedList
#include "charge_led_mode.h"  // CHG-01/02: SSET2_CHGLED_CFG marker for the charge LED rows
#include "rm_commands.h"      // RM_NAME_MAX / RM_ATXT_MAX: the --setname / --atxt clip lengths
#include "pos_text_budget.h"  // APRS-TXT-03: --info beacon text drop line
#include "charset_filter.h"   // charset_utf8_safe_truncate / charset_wire_field: the --atxt clip and the on-air notice
#include "rm_validate.h"      // RM GUI W1b: one password validator for --passwd, the web field and the sender
#include "i2c_scanner.h"
#include "ArduinoJson.h"
#include "configuration.h"
#include "configuration_global.h"
#if INSTRUMENT_ENABLED && MC_HAS_U8G2
#include "oled_shot.h"   // oledTextTest()
#include "clock_instrument.h"   // CLK-01 W0: --clockstat / --timesrc / --oledshot / --tdshot
#endif
#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
#include "t-deck/tdeck_pattern.h"   // DISP-PAT-01: --tdpattern
#endif
#include "regex_functions.h"
#include "ping_target.h"   // LRF 2.1: one ping-target rule
#include "lora_setchip.h"
#include "country_profile.h"   // RF-EU-RETIRE-01: countryCanonical()
#include "spectral_scan.h"
#include "spectral_sweep.h"   // SPECTRUM-CONSOLE-01: --spectrum goes through the guarded sweep
#include "rtc_functions.h"
#include "time_functions.h" // W4b: convertUNIXtoString() fuer --mheard
#include "maxhop.h"
#include "prod_lock.h"     // production-locked settings: gate + clamps, docs/production-locked-settings.md
#include "settings_sanitize.h" // #1132: resolve_tx_power sentinel normalization
#include "msgstore_settings.h" // store node settings persistence (stage 3, owner C)
#if defined(ENABLE_MSGSTORE)
#include "msgstore_api.h"      // store node core -- link stub off ENABLE_MSGSTORE boards (owner A)
#endif
#include "track_warning.h" // TRK-01: Warnhinweis bei aktivem Track
#ifdef ESP32
#include "net_console.h"
#include "kiss_functions.h"
#endif
#include "tinyxml_functions.h"
#include "clock.h"
#include "tz_rule.h" // TZ-01: tzParse(), tzRejectReason() for --settz
#include "esp32/netif_mtu.h" // NMTU-01: --mtu applies to live netifs (ESP32 part compiled out elsewhere)

#ifdef ESP32
#include "esp32/esp32_functions.h"
#include "esp32/esp32_sleep.h"
#include "rm_au.h"       // RM-UPDCHAN: auSetChannel() for --updchan
#include "esp32/fw_update_net.h" // AU-05 (#1187): fwNetStart/fwNetGetStatus for --update, --info AU line
#include "safeboot/safeboot_ver.h" // AU-12 (#1187): AU_SAFEBOOT_MIN for the capability refuse / status
#endif

#if defined(NRF52_SERIES)
#include "nrf52/settings_store_nrf52.h" // settingsStoreDump() -- --dumpsettings
#if HAS_NRF_ETH
#include <RAK13800_W5100S.h>            // IPAddress for nrf_eth.h
#endif
#include <nrf_eth.h>                    // ethIsStaticConfigured() for the GWU status helpers
// LRF W1c: boot counters of the RX-silence tracker (nrf52_main.cpp).
extern void rxSilenceGetStats(uint32_t *silences, uint32_t *longest_s, uint32_t *total_s);
// Heap figures for --info (nrf52_main.cpp): free now, free minimum seen by the heap monitor, largest free block.
extern uint32_t nrf52_getFreeHeap(void);
extern uint32_t nrf52_heapMinFree;
extern uint32_t nrf52_getMaxFreeBlock(void);
#endif
#if defined(ESP32)
// LRF W2b: boot counters of the RX-silence tracker (esp32/esp32_main.cpp).
extern void rxSilenceGetStats(uint32_t *silences, uint32_t *longest_s, uint32_t *total_s);
#endif
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
#include "esp32/esp32_pmu.h"
#endif
// Sensors
#include "bmx280.h"
#include "bmp390.h"
#include "aht20.h"
#include "sht21.h"
#include "mcu811.h"
#include "io_functions.h"
#include "softser_functions.h"
#include <onewire_functions.h>
#include <onebutton_functions.h>
#include "ina226_functions.h"
#include "ina226_cal.h"

// GPS
#include "gps_functions.h"
#include "alt_qnh.h"   // ALT_UNSET, altKnown (ALT-QNH wave 6)

#include "INA226.h"
//TEST #include "compress_functions.h"

// For display contrast control
#if !defined(BOARD_E290) && !defined(BOARD_WIRELESS_PAPER) && !defined(BOARD_E213) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_TRACKER) && !defined(BOARD_HELTEC_T114) && !defined(BOARD_T_ECHO) && !defined(BOARD_T5_EPAPER) && !defined(BOARD_T_DECK_PRO) && !defined(BOARD_T_CONNECT_PRO)
    #include <U8g2lib.h>
    extern U8G2 *u8g2;
#endif

#if defined(ENABLE_BMX680)
#include "bme680.h"
#endif

#if defined(WP_DISP)
// prepareToSleep()/loraToSleep() sind im jeweiligen Platform-Layer (Namespace Platform) definiert
// (WirelessPaper/ bzw. VisionMasterE213/power_controls.cpp). Forward-Deklaration statt
// schwergewichtigem Platform-Header-Include. prepareToSleep(): voller Deepsleep-Strom-Spar-Pfad.
namespace Platform { void prepareToSleep(); void loraToSleep(); }
#endif

unsigned long rebootAuto = 0;

// gps_functions.cpp instanziiert das TinyGPSPlus-Objekt unbedingt (auch ohne
// ENABLE_GPS); --mheard nutzt nur distanceBetween(), kein GPS-Modul noetig.
extern TinyGPSPlus gps;

// OTA Libs for ESP32 Partition Switching
#ifdef ESP32
#include <esp_ota_ops.h>
#include <esp_partition.h>
#include <esp_task_wdt.h>
#endif

// T114-DARK-01: --theme on the T114 reuses the T-Deck parser (pure header) and redraws the GPS page
#if defined(HAS_TFT_114)
#include <t-deck/tdeck_palette.h>
#include "t114_gps_page.h"
#include "t114_pos_list.h"
#include "t114_dm_list.h"
#include "t114_wx_page.h"
#endif

// libs for T-Deck view refresh
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
#include <t-deck/lv_obj_functions.h>
#include <t-deck/tdeck_debug.h>
#include <t-deck/tdeck_helpers.h>   // TD-23: --bl
#include <t-deck/tdeck_theme.h>     // TD-THEME-01: --theme
#include <SD.h>
#include <esp32/esp32_audio.h>
#ifdef HEAP_TEST
#include <SPIFFS.h>
#endif
#endif
#include "test_inject.h"
#include "loop_breadcrumb.h"   // F3: --info ...BOOT line
#include "gw_link_status.h"   // --info ...Server line
#include "gw_reg_runtime.h"   // --info ...REGISTRATION line
#include "fw_expiry_runtime.h"   // IDEE-08: --info firmware-age line
#include "nvs_diag.h"         // --info ...NVS line
#include "pin_board.h"        // GPIO-01: pin policy with the board context (after the variant includes)
#include "tbeam1w_pa_cap.h"   // TBEAM1W-PWR-02: --info shows the effective TX power (T-Beam 1W)
#include "gpio_control.h"     // GPIO-01 Part B: --gpio / --gpiocontrol (state machine; hardware glue on ESP32 only)
#include "sensor_refresh.h"    // SENS-07: sensorRefreshNow() for --wx
#include "lowpower_profile.h"  // PWR-02: MC_LP_SUPPORTED, lowpowerActive() for --lowpower and --info

#if defined(BOARD_T5_EPAPER)
#include <t5-epaper/t5epaper_extern.h>
#include <t5-epaper/t5epaper_main.h>
#endif

void sendNodeSetting();
void sendGpsJson();
void sendAPRSset();
void sendConfigFinish();

char print_buff[350];

uint8_t msg_buffer[MAX_MSG_LEN_PHONE];
char msg_detail[100];

bool bRxFromPhone = false;

size_t json_len = 0;

// After lora_setchip_meshcom() an ESP32 chip is in standby. Without a restart the node stays deaf until something else restarts the receiver:
// 4 to 14 s after "--txpower", 30 s after "--listen 5" (RXCMD-01, bench 2026-12-19). Not through the RX timeout: when the command cuts off a
// reception, the chip still reports a preamble, the timeout is put off several times and the node missed every frame for 10 s.
#if defined(ESP32)
static void rxRestartNow(void)
{
    if(!serialLoraTxBusy())     // a send: its end (or the TX watchdog) goes back to receive
        loraRxRearmAfterScan();
}
#endif

// Radio commands: write the chip now. not during a send, the end of every send applies the settings.
static void applyRadioSettings(void)
{
    lora_setchip_meshcom();
#ifdef ESP32
    rxRestartNow();     // nRF52: lora_setchip_meshcom() ends in receive
#endif
}

// JSN-01: shared sender for the BLE "register" builders below (TM/W/IO/I/SE/
// S1/SW/S2/G/SN/AN/SA/CONFFIN). All thirteen call sites used to
// serializeJson(doc, print_buff, measureJson(doc)) -- bounding the write by
// the *document*, not by sizeof(print_buff), so a document longer than the
// 350-byte scratch buffer overflowed it (the same BND-03 pattern
// src/ble_json_frame.h exists to prevent). The result was then clamped to
// MAX_MSG_LEN_PHONE-2 raw bytes, which can cut a multi-byte value mid-string
// and hand the phone JSON it cannot parse
// (docs/issue-ble-i-register-mtu-20260828.md).
//
// Fix: bleJsonFrameFailSoft() (src/ble_json_frame.h) bounds the ArduinoJson
// write by the frame buffer itself (never overflows), and -- if the
// *document* still does not fit the phone's real budget (BLE_JSON_PAYLOAD_MAX
// -- see configuration_global.h for why that is the effective limit, not
// MAX_MSG_LEN_PHONE-2) -- drops trailing optional fields and re-measures
// instead of truncating serialised bytes.
static void sendBleJsonRegister(JsonDocument &doc)
{
    memset(msg_buffer, 0, sizeof(msg_buffer));
    msg_buffer[0] = 0x44;
    uint16_t len = bleJsonFrameFailSoft(doc, msg_buffer, sizeof(msg_buffer), BLE_JSON_PAYLOAD_MAX);
    if (len > 1)
    {
        // EXTUDP register query: the frame goes to the EXTUDP reply (through the
        // secret filter), not to the BLE ring -- a connected phone must not see
        // frames it did not ask for. Phone frames below are unchanged.
        if (extRegSinkActive())
            extRegSinkFrame(msg_buffer + 1, len - 1);
        else
            addBLEComToOutBuffer(msg_buffer, len);
    }
}

#if defined(HAS_APPLINK)
// AppLink password set? (non-empty after the trailing-space strip, same rule as "--applink on")
static bool applinkPasswordSet(void)
{
    for(size_t i = 0; i < sizeof(meshcom_settings.node_passwd) && meshcom_settings.node_passwd[i] != 0x00; i++)
    {
        if(meshcom_settings.node_passwd[i] != ' ')
            return true;
    }
    return false;
}

#endif

// "--applink on" refusal reason, NULL when it would go through. One text for the console and the web switch
// (setparam "why"), so the web page can say why instead of "Value could not be set."
const char *applinkOnRefusal(void)
{
#if !defined(HAS_APPLINK)
    return "AppLink not available on this board";
#else
    if(!applinkPasswordSet())
        return "AppLink needs a password: set it first (Settings, External Interfaces, or --passwd)";
#if defined(NRF52_SERIES)
    if(bEXTUDP)
        return "RAK: --extudp off first (4 Ethernet sockets)";
#endif
    return NULL;
#endif
}

// APPLINK-STATE-01 (fork issue #4): the AppLink state as the web Info shows it. A cleared password keeps the
// "on" setting (contract state nopw, it resumes once a password is set), so "on" alone read as running.
const char *applinkStateLabel(void)
{
#if !defined(HAS_APPLINK)
    return "off";
#else
    if(!bAPPLINK)
        return "off";
    if(!applinkPasswordSet())
        return "on, stopped: no password";
#if defined(NRF52_SERIES)
    if(bEXTUDP)
        return "on, stopped: ext UDP on";
#endif
    return "on";
#endif
}

#if defined(HAS_APPLINK)
// --applink [on|off] from the phone: the resulting state as one JSON register frame.
static void sendApplinkJson(void)
{
    JsonDocument aldoc;
    aldoc["TYP"] = "AL";
    aldoc["ON"] = bAPPLINK ? 1 : 0;
    aldoc["IP"] = meshcom_settings.node_ip;
    aldoc["PORT"] = APPLINK_PORT;
    aldoc["PW"] = applinkPasswordSet() ? 1 : 0;
    aldoc["SES"] = applinkSessionUp() ? 1 : 0;
    sendBleJsonRegister(aldoc);
}
#endif

// Both the case-insensitive compare and the matching rule now live in
// src/command_match.h so that native_command_match can test them; this file
// is not compiled by any native env. See that header for the rule and why it
// changed.

// build date/time of this firmware as "YYYYMMDD-HHMMSS"
// __DATE__ = "Sep 25 2026" (day with leading space if < 10), __TIME__ = "11:06:03"
static void getBuildDate(char *buf, size_t len)
{
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char *build_date = __DATE__;
    const char *build_time = __TIME__;

    int month = 0;
    for (int i = 0; i < 12; i++)
    {
        if (strncmp(build_date, months + i * 3, 3) == 0)
        {
            month = i + 1;
            break;
        }
    }

    snprintf(buf, len, "%04d%02d%02d-%c%c%c%c%c%c",
        atoi(build_date + 7), month, atoi(build_date + 4),
        build_time[0], build_time[1], build_time[3], build_time[4], build_time[6], build_time[7]);
}

// CS-01: maxhop.h is Arduino-free (native test), configuration_global.h is not --
// so the default is written down twice. It must not drift.
static_assert(PRODLOCK_PING_INTERVAL == PING_INTERVAL && PRODLOCK_PING_MAX == PING_MAX &&
              PRODLOCK_MAX_HOP_POS == MAX_HOP_POS_DEFAULT && PRODLOCK_HOP_LIMIT == MAX_HOP_LIMIT,
              "prod_lock.h constants must mirror configuration_global.h");
static_assert(MAXHOP_TEXT_FALLBACK == MAX_HOP_TEXT_DEFAULT,
              "maxhop.h MAXHOP_TEXT_FALLBACK and configuration_global.h MAX_HOP_TEXT_DEFAULT differ");
static_assert(MAXHOP_TEXT_MAX < MAX_HOP_LIMIT,
              "the serial --maxhop range must stay inside the on-air hop limit");

#ifdef ESP32
// AU-08 (#1187): the one place that reboots into Safeboot. `--ota-update` (operator), the AU
// handover in esp32_main.cpp (auTick) and `--update apply` all end here, so there is exactly
// one copy of the sequence. Safeboot applies a staged update if it finds an FWS2 record,
// otherwise it starts the OTA web page. Declared in esp32/fw_update_net.h. Returns false, without
// restarting, if there is no Safeboot partition or it cannot be made the boot partition.
static const char *s_auSafebootWhy = "";   // OTA-BTN-01: reason of the last refusal
const char *auSafebootRefuseWhy(void) { return s_auSafebootWhy; }
void auSafebootRefuseReset(void) { s_auSafebootWhy = ""; }

bool auRebootToSafeboot(void)
{
    s_auSafebootWhy = "";
    // AU-16: refuse before any display, otadata or NVS write; callers check fwNetBootloaderQio() to
    // tell this from "no safeboot partition". No override.
    if(!fwNetBootloaderQio())
    {
        s_auSafebootWhy = "dio";
        Serial.printf("[ERR];safeboot;bootloader_dio;renew with the web flasher\n");
        return false;
    }
    const esp_partition_t* partition = esp_partition_find_first(esp_partition_type_t::ESP_PARTITION_TYPE_APP, esp_partition_subtype_t::ESP_PARTITION_SUBTYPE_APP_FACTORY, "safeboot");
    if (!partition)
    {
        s_auSafebootWhy = "nopart";
        Serial.printf("[ERR];safeboot;nopart\n");
        return false;
    }

    // AU-08 R1: a boot partition that did not take must not be followed by a restart: the node
    // would reboot into the app again and, with a staged record, hand over again at every boot.
    if (esp_ota_set_boot_partition(partition) != ESP_OK)
    {
        s_auSafebootWhy = "bootset";
        Serial.printf("[ERR];safeboot;bootset\n");
        return false;
    }

    // OTA-EPD-01: the display comes after the boot switch and nothing blocks. On e-paper boards startDisplay() runs a
    // full plus a fast panel refresh (several seconds, busy wait with yield() only); the old order (display, a
    // blocking 2 s wait, then the switch) let the 5 s loop watchdog abort the node before the switch, so it came back in
    // the app. Now even a watchdog reset lands in Safeboot. The e-paper keeps the text without power.
    esp_task_wdt_reset();
    if((bWEBSERVER || bGATEWAY) && meshcom_settings.node_hasIPaddress)
        startDisplay((char*)"OTA using WiFi", meshcom_settings.node_ip, meshcom_settings.node_gw);
    else
        startDisplay((char*)"OTA starting as AP", (char*)"192.168.4.1", (char*)"255.255.255.0");
    esp_task_wdt_reset();

    applinkCloseEx(1001, "ota", 0, NULL, NULL);   // AppLink: bye, the reboot into safeboot is certain now (waits for the bye to leave)
    loopCrumbClear();   // INS-05: deliberate reboot into safeboot
    esp_restart();
    return true;   // not reached
}

// OTA-LOWHEAP-01 / AU-30: restart into the app for the verify boot (NVS "vfy" armed by the caller). Declared in
// esp32/fw_update_net.h. The log line leaves before the restart.
[[noreturn]] void auRestartForVerify(void)
{
    Serial.flush();
    loopCrumbClear();   // INS-05: deliberate restart
    esp_restart();
}
#endif

int commandCheck(char *msg, char *command)
{
    return commandMatches(msg, command) ? 0 : -1;
}

// GWU: codes of the enabled gateway server rows as "OE/DL/IT/HC/HB".
static void gwCodesList(char *out, size_t outlen, char sep)
{
    char codes[8][3];
    int n = gwCodes(codes, 8);
    out[0] = 0;
    for(int i = 0; i < n; i++)
    {
        if(i > 0 && strlen(out) + 1 < outlen)
        {
            size_t l = strlen(out);
            out[l] = sep;
            out[l + 1] = 0;
        }
        strncat(out, codes[i], outlen - strlen(out) - 1);
    }
}

// GWU: own address and effective mode for the status output. nRF52 STATIC-IP node: the address is
// the configured node_ownip and the stored 0 follows it (44er -> Hamnet), exactly as startFIXUDP
// does (gwEffectiveMode). Everything else: the node's current address, mode as stored.
static uint8_t gwStatusMode(uint8_t ip[4])
{
    unsigned int a[4] = {0, 0, 0, 0};
    bool staticLegacy = false;
    const char *ipText = meshcom_settings.node_ip;
#if defined(NRF52_SERIES)
    if(ethIsStaticConfigured())
    {
        staticLegacy = true;
        ipText = meshcom_settings.node_ownip;
    }
#endif
    for(int i = 0; i < 4; i++)
        ip[i] = 0;
    if(sscanf(ipText, "%u.%u.%u.%u", &a[0], &a[1], &a[2], &a[3]) == 4)
    {
        for(int i = 0; i < 4; i++)
            ip[i] = (uint8_t)a[i];
    }
    return gwEffectiveMode((uint8_t)meshcom_settings.node_hamnet_only, ip, staticLegacy);
}

// GWU: network actually used for the stored mode and the own address.
static const char *gwNetInUse(void)
{
    uint8_t ip[4];
    const uint8_t mode = gwStatusMode(ip);
    return (gwSelectNet(mode, ip) == GW_NET_HAMNET) ? "hamnet" : "inet";
}

// GWU: stored network mode as text (0 unset/legacy, 1 Hamnet, 3 Internet, else auto).
static const char *gwModeText(void)
{
    switch(meshcom_settings.node_hamnet_only)
    {
        case 0:
        {
            // static 44er nRF52 node: the legacy rule really selects the Hamnet
            uint8_t ip[4];
            return (gwStatusMode(ip) == 1) ? "Hamnet (not set, legacy: static 44er)" : "Internet (not set, legacy)";
        }
        case 1: return "Hamnet";
        case 3: return "Internet";
        default: return "auto";
    }
}

#if defined(ENABLE_MSGSTORE)
// --storecall entry validator: A-Z0-9, optional "-SSID" (1..99), <= 9 chars
// before the SSID part (MSGSTORE_CALL_MAX - 1, msgstore_api.h). Mutates the
// token in place to its uppercase form on success.
static bool storeCallEntryValid(char *call)
{
    for(char *p = call; *p; p++)
        *p = (char)toupper((unsigned char)*p);

    size_t len = strlen(call);
    if(len == 0 || len > MSGSTORE_CALL_MAX - 1)
        return false;

    char *dash = strchr(call, '-');
    char *base_end = dash ? dash : call + len;

    if(base_end == call)
        return false;

    for(char *p = call; p < base_end; p++)
    {
        if(!isalnum((unsigned char)*p))
            return false;
    }

    if(dash != NULL)
    {
        char *ssid = dash + 1;
        size_t ssid_len = strlen(ssid);
        if(ssid_len == 0 || ssid_len > 2)
            return false;

        for(char *p = ssid; *p; p++)
        {
            if(!isdigit((unsigned char)*p))
                return false;
        }

        int ssidVal = atoi(ssid);
        if(ssidVal < 1 || ssidVal > 99)
            return false;
    }

    return true;
}

// Prints the current mode/slots/time/notice line, bench-parseable (raw
// Serial.printf, like --maxhop's [MAXHOP] line -- printfdeb() strips ';'
// outside CSV mode).
static void storePrintState(void)
{
    Serial.printf("[STORE];mode;%s;slots;%u;time;%u;notice;%s\n",
        msgstoreModeName(msgstoreMode()), (unsigned)msgstoreSlots(), (unsigned)msgstoreHoldHours(),
        msgstoreNotice() ? "on" : "off");
}

// Applies a new store mode, persists it, and -- when arming the store for
// the first time (off -> anything else) -- prints the RAM/24-7 warning and
// the current free heap first, verbatim per the stage 3 brief.
static void storeApplyMode(enum MsgStoreMode newMode)
{
    enum MsgStoreMode prevMode = msgstoreMode();

    msgstoreConfigure(newMode, msgstoreSlots(), msgstoreHoldHours());
    msgstoreSettingsSave();

    if(prevMode == MSGSTORE_OFF && newMode != MSGSTORE_OFF)
    {
        Serial.printf("[STORE];warning;this node must run 24/7 on continuous power; "
                       "stored messages live in RAM only and a reboot discards all of "
                       "them without notice\n");

#if defined(ESP32)
        Serial.printf("[STORE];heap;%u\n", (unsigned)ESP.getFreeHeap());
#else
        extern int dbgHeapTotal(void);   // src/instrument.cpp:19 precedent
        extern int dbgHeapUsed(void);
        Serial.printf("[STORE];heap;%u\n", (unsigned)(dbgHeapTotal() - dbgHeapUsed()));
#endif
    }

    storePrintState();
}
#endif // ENABLE_MSGSTORE

// ---------------------------------------------------------------------------
// D2-06: the 70 table-driven on/off toggles. See src/command_toggles.h for the
// column meanings and for why the mask is stored as an and/or pair.
// ---------------------------------------------------------------------------

static void tg_post_setlog_off() { memset(LogCallsign, 0x00, sizeof(LogCallsign)); }
// pinCanAssign()/pinRepairLoaded() (src/pin_policy.h) still take the 0 = "no default" sentinel; pinBoardDefault() now
// returns -1 for none (0 is a real GPIO). Keep their behaviour: hand them the old value, never -1.
static inline int pinBoardDefaultLegacy(PinFunc f) { const int d = pinBoardDefault(f); return d < 0 ? 0 : d; }
// GPIO-01 Part B: function wins. A pin that gets assigned / enabled for 1-Wire, button, analog or anemometer is
// released from --gpio control first (pinMode INPUT, state dropped). Nothing on nRF52.
static void gpioFnWins(PinFunc f)
{
#if defined(ESP32)
    // the stored pin and the one in use now (the button pin is read at boot, they differ until a restart)
    const int p = pinBoardEffective(f);
    if(p >= 0) gpioCtlReleasePin(p);   // -1 = none, 0 is GPIO 0
    const int u = pinBoardInUse(f);
    if(u >= 0 && u != p) gpioCtlReleasePin(u);
#else
    (void)f;
#endif
}
static void tg_post_button_on() { gpioFnWins(PIN_FN_BUTTON); init_onebutton(); }
static void tg_post_button_off() { deinit_onebutton(); }   // BTN-OFF-01 (P-0345): detach now, not at the next reboot
static void tg_post_680_off() { bme680_found = false; }
static void tg_post_811_off() { mcu811_found = false; }
// EXT-02 (second half): --extudp off used to leave hasExternIPaddress (and
// the UdpExtern socket itself) untouched, so the flag that gates both
// startExternUDP()'s early return and getExternUDP()'s receive path stayed
// stale. resetExternUDP() is exactly the right routine -- it stops the
// socket and only reopens if bEXTUDP is (still) true. toggleApply() writes
// *row.flag (bEXTUDP here) unconditionally before running post(), whether or
// not TG_POST_FIRST is set (see command_toggles.h), so by the time this runs
// bEXTUDP is already false and resetExternUDP() will not reopen the socket.
// TG_POST_FIRST is therefore not needed on this row: it only reorders post()
// against the *sset mask write / save_settings(), neither of which
// resetExternUDP() depends on.
static void tg_post_extudp_off() { resetExternUDP(); }
// F6: the HEY destination ("HG" vs "H") is how neighbours learn the gateway
// flag. Web ("--gateway %s") and BLE reach this row through commandAction()
// too, so this one hook covers serial, BLE and web.
static void tg_post_gateway() { heyGatewayChanged(); }
#if defined BOARD_T5_EPAPER
static void tg_post_t5_on() { disp_next_power(true); }
static void tg_post_t5_off() { disp_next_power(false); }
#endif
#if defined(ANALOG_PIN)
static void tg_post_analog_check_on() { gpioFnWins(PIN_FN_ANALOG); initAnalogPin(); }
#endif
#if defined (ENABLE_INA226)
static void tg_post_ina226_on() { setupINA226(); }
static void tg_post_ina226_off() { ina226_found = false; }
#endif
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
// both rows are TG_POST_FIRST: the CFG marker must be in node_sset2 before save_settings() (CHG-01/02)
static void tg_post_charge_led_on() { meshcom_settings.node_sset2 |= SSET2_CHGLED_CFG; setChargeLedOn(true); }
static void tg_post_charge_led_off() { meshcom_settings.node_sset2 |= SSET2_CHGLED_CFG; setChargeLedOn(false); }
#endif
#if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
#ifndef BOARD_LED_ACTIVE_LOW
    #define BOARD_LED_ACTIVE_LOW 0
#endif
static void tg_post_board_led_off()
{
    meshcom_settings.node_sset4 &= ~BOARD_LED_STEADY_BIT;   // WEB-LED-01: off forgets steady
#if defined(BOARD_LED)   // a NeoPixel-only board (LED_PIN/LED_PIXEL) has no plain pad to drive low
    if(!boardLedPinUsable()) return;   // OneWire/DHT owns the pad (T-Beam GPIO4): never write it
#if defined(REMOTE_LED_PIN)
    if(bRemoteLed) return;   // keep an RM `led on` lit
#endif
    digitalWrite(BOARD_LED, BOARD_LED_ACTIVE_LOW);
#endif
}
// WEB-LED-01: "on" = flash, "steady" = persistent steady-on (node_sset4 0x4000); both run before the mask/save
static void tg_post_board_led_flash() { meshcom_settings.node_sset4 &= ~BOARD_LED_STEADY_BIT; }
static void tg_post_board_led_steady() { meshcom_settings.node_sset4 |= BOARD_LED_STEADY_BIT; }
#endif
#if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
static void tg_post_gps_on()
{
    gpsInitDone = false;
    init_loop_function();
    // bGPSON is already true here (TG_FLAG_TRUE sets the flag before a TG_POST_FIRST post). ENABLE_GPS builds
    // re-power through WZ_GPS_Init() (gpsInitDone=false); the others (FakeTec, RAK4631) never compile it, so a
    // GPS cut by `--gps off` would stay dead until reboot: power it back on here, as the variant describes it.
    #if !defined(ENABLE_GPS)
    WZ_GPS_Reset();
    #endif
}
#endif
#if defined(ENABLE_LTR390)
static void tg_post_uv_on() { wxMeanReset(&wx_uv_mean); posUvInvalidate(&wx_uv_state); ltr390_found = ltr390Begin(); }   // fresh window on switch-on; no /S= before the first new reading
static void tg_post_uv_off() { ltr390End(); ltr390_found = false; posUvInvalidate(&wx_uv_state); }
#endif
// GPIO-01: every setter that assigns one of the four pins asks the policy. Prints one line and returns true
// when the pin is refused; the caller restores the old value. 0 = board default / off always passes, 99 is the
// documented "no button" sentinel of --button gpio.
static bool pinSetterRefuses(PinFunc f, const char *fn, int pin)
{
    if(f == PIN_FN_BUTTON && pin == 99) return false;
    if(pinCanAssign(pinBoardContext(f), f, pin, pinBoardDefaultLegacy(f))) return false;
    printfdeb("%s gpio %i refused: %s\n", fn, pin, pinClassName(pinClassify(pinBoardContext(f), pin)));
    return true;
}

#if defined(ENABLE_WIND)
// WX-01 / GPIO-01: may the anemometer take this pin? Thin wrapper over the pin policy (src/pin_policy.h) with the
// board's real context (src/pin_board.h: reserved variant macros, other functions' pins, chip, octal PSRAM).
// Refused: radio/ETH/SD/I2C/GPS/button/display/power pins of the board, flash, console, USB, octal PSRAM, pins
// the chip does not have, strapping, claimed and (no pull-up) input-only pins. Pin 0 = off is always accepted.
bool wxWindPinOk(int pin)
{
    return pinCanAssign(pinBoardContext(PIN_FN_WIND), PIN_FN_WIND, pin, pinBoardDefaultLegacy(PIN_FN_WIND));
}
static void tg_post_wind_on()
{
    wxMeanReset(&wx_wind_mean);   // fresh window on switch-on (telemetry may be inactive, see TLM-03)
    wxGustReset(&wx_wind_gust);
    #if defined(ESP32)
    wxAprsWindReset(&wx_aprs_wind);   // POS-CFG-01 wave 4: the APRS-IS window starts fresh too
    #endif
    gpioFnWins(PIN_FN_WIND);
    if(meshcom_settings.node_wind_pin == 0) { printfdeb("wind on, but no pin set: use --windpin <gpio>\n"); return; }
    if(!pinBoardLoadedUsable(PIN_FN_WIND, meshcom_settings.node_wind_pin)) { printfdeb("wind pin %i not allowed on this board\n", meshcom_settings.node_wind_pin); return; }
    windBegin(meshcom_settings.node_wind_pin);
}
static void tg_post_wind_off() { windEnd(); }
#endif
#if defined(ESP32)
// Review findings 3/4 became WEBUI-EXT-APRSWX B.7: "--aprswx on" is refused up front (aprsWxRefuseNow()) when the passcode,
// the Wi-Fi name or the WX call is missing, so this hook only re-arms the timer. A node that already had aprswx on
// and lacks something gets the warning once per boot from aprsWxLoop().
static void tg_post_aprswx_on()
{
    aprsWxRearm();
}
static void tg_post_aprswx_off() { aprsIsAbort(); }
#endif
#if defined(ENABLE_AHT20)
static void tg_post_aht20_on() { aht20_found = false; setupAHT20(false); }
static void tg_post_aht20_off() { aht20_found = false; }
#endif
#if defined(ENABLE_SHT21)
static void tg_post_sht21_on() { sht21_found = false; setupSHT21(false); }
static void tg_post_sht21_off() { sht21_found = false; }
#endif
#if defined(ENABLE_SOFTSER)
static void tg_post_softser_on() { setupSOFTSER(); }
#endif
#if INSTRUMENT_ENABLED
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
static void tg_post_spitrace_on() { tdeck_dbg_spitrace(true); }
static void tg_post_spitrace_off() { tdeck_dbg_spitrace(false); }
static void tg_post_redrawlog_on() { tdeck_dbg_redrawlog(3); }
static void tg_post_redrawlog_off() { tdeck_dbg_redrawlog(0); }
static void tg_post_redrawlog_refr() { tdeck_dbg_redrawlog(1); }
static void tg_post_redrawlog_obj() { tdeck_dbg_redrawlog(2); }
static void tg_post_drawer_on() { tdeck_dbg_drawer(true); }
static void tg_post_drawer_off() { tdeck_dbg_drawer(false); }
static void tg_post_balledge_on() { tdeck_dbg_balledge(true); }
static void tg_post_balledge_off() { tdeck_dbg_balledge(false); }
static void tg_post_flushfix_on() { tdeck_dbg_flushfix(true); }
static void tg_post_flushfix_off() { tdeck_dbg_flushfix(false); }
static void tg_post_tft_on() { tdeck_dbg_tft(1); }
static void tg_post_tft_off() { tdeck_dbg_tft(0); }
#endif
#endif

// --nbrrelay off|count|on (Nachbarschaftsmatrix Stufe 2, docs/nbr-wichtigkeit-konzept.md
// Abschnitt 5 und 5.8 Punkt 4): zwei Bits in node_sset4 -- 0x0800 "rechnen und zaehlen"
// (bNBRRELAY), 0x1000 "Abbruch und Backoff nach Fall anwenden" (bNBRCANCEL). on setzt beide,
// count nur das erste, off keines. Die Nachlaeufer halten die beiden Laufzeitflags konsistent,
// weil eine Tabellenzeile nur EIN Flag schreibt.
// Bits seit 2026-09-25 verschoben (docs/nbr-stage2-campaign.md "Bit layout since
// 2026-09-25"): 0x0020/0x0040 kollidierten mit upstream KISS/TCP auf demselben
// Feld. Die Boot-Migration der Altbits entfiel mit dem KISS-Merge (fork-neo-test
// 5180eef4): Bestandsknoten setzen ihre NBR-Schalter einmal neu.
static void tg_post_nbrrelay_off()   { bNBRCANCEL = false; }
static void tg_post_nbrrelay_count() { bNBRCANCEL = false; }
static void tg_post_nbrrelay_on()    { bNBRRELAY = true; }

static const ToggleRow COMMAND_TOGGLES[] =
{
    { "--setinfo off",        &bDisplayInfo,         nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_ECHO_LN },
    { "--setinfo on",         &bDisplayInfo,         nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_FLAG_TRUE | TG_ECHO_LN },
    { "--setcont off",        &bDisplayCont,         &meshcom_settings.node_sset,     0x0000BFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_ECHO_F },
    { "--setcont on",         &bDisplayCont,         &meshcom_settings.node_sset,     0xFFFFFFFF,   0x4000,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_ECHO_LN },
    { "--setlog off",         &bDisplayLog,          &meshcom_settings.node_sset4,    0x00007FFB,   0x00000000,   tg_post_setlog_off,            TG_DIRTY_NONE,   TG_SAVE | TG_ECHO_F | TG_POST_FIRST },
    { "--setlog on",          &bDisplayLog,          &meshcom_settings.node_sset4,    0xFFFFFFFF,   0x0004,       tg_post_setlog_off,            TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_ECHO_LN | TG_POST_FIRST },
    { "--setretx off",        &bDisplayRetx,         nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_ECHO_LN },
    { "--setretx on",         &bDisplayRetx,         nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_FLAG_TRUE | TG_ECHO_LN },
    { "--shortpath off",      &bSHORTPATH,           &meshcom_settings.node_sset,     0x0000FBFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_ECHO_LN },
    { "--shortpath on",       &bSHORTPATH,           &meshcom_settings.node_sset,     0xFFFFFFFF,   0x0400,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_ECHO_F },
    { "--button on",          &bButtonCheck,         &meshcom_settings.node_sset,     0xFFFFFFFF,   0x0010,       tg_post_button_on,             TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--button off",         &bButtonCheck,         &meshcom_settings.node_sset,     0x0000FFEF,   0x00000000,   tg_post_button_off,            TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--nomsgall on",        &bNoMSGtoALL,          &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0002,       nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--390 off",            &bBMP3ON,              &meshcom_settings.node_sset3,    0xFFFFFFEF,   0x00000000,   nullptr,                       TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
    { "--680 off",            &bBME680ON,            &meshcom_settings.node_sset2,    0xFFFFFFFB,   0x00000000,   tg_post_680_off,               TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
    { "--811 off",            &bMCU811ON,            &meshcom_settings.node_sset2,    0xFFFFFFF7,   0x00000000,   tg_post_811_off,               TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
    { "--nomsgall off",       &bNoMSGtoALL,          &meshcom_settings.node_sset3,    0xFFFFFFFD,   0x00000000,   nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--nopmother on",       nullptr,               &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x8000,       nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--nopmother off",      nullptr,               &meshcom_settings.node_sset3,    0xFFFF7FFF,   0x00000000,   nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--gateway on",         &bGATEWAY,             &meshcom_settings.node_sset,     0xFFFFFFFF,   0x1000,       tg_post_gateway,               TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--gateway off",        &bGATEWAY,             &meshcom_settings.node_sset,     0xFFFFEFFF,   0x00000000,   tg_post_gateway,               TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--ackinfo on",         &bAckInfo,             nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--ackinfo off",        &bAckInfo,             nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_BLE_ECHO },
    { "--applinkdebug on",    &bAPPLINKDEBUG,        nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--applinkdebug off",   &bAPPLINKDEBUG,        nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_BLE_ECHO },
    { "--webserver off",      &bWEBSERVER,           &meshcom_settings.node_sset2,    0xFFFFFFBF,   0x00000000,   nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--mesh on",            &bMESH,                &meshcom_settings.node_sset2,    0xFFFFFFDF,   0x00000000,   nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--mesh off",           &bMESH,                &meshcom_settings.node_sset2,    0xFFFFFFFF,   0x0020,       nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
    { "--extudp off",         &bEXTUDP,              &meshcom_settings.node_sset,     0xFFFFDFFF,   0x00000000,   tg_post_extudp_off,            TG_DIRTY_WIFI,   TG_SAVE | TG_BRETURN },
    { "--debug on",           &bDEBUG,               &meshcom_settings.node_sset,     0xFFFFFFFF,   0x0008,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--debug off",          &bDEBUG,               &meshcom_settings.node_sset,     0xFFFFFFF7,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_BLE_ECHO },
    { "--txcapture on",       &bTXCAPTURE,           &meshcom_settings.node_sset4,    0xFFFFFFFF,   0x0008,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--txcapture off",      &bTXCAPTURE,           &meshcom_settings.node_sset4,    0xFFFFFFF7,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_BLE_ECHO },
    { "--nbrdebug on",        &bNBRDEBUG,            &meshcom_settings.node_sset4,    0xFFFFFFFF,   0x0400,       nbrDebugApply,                 TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--nbrdebug off",       &bNBRDEBUG,            &meshcom_settings.node_sset4,    0xFFFFFBFF,   0x00000000,   nbrDebugApply,                 TG_DIRTY_NONE,   TG_SAVE | TG_BLE_ECHO },
    { "--nbrrelay off",       &bNBRRELAY,            &meshcom_settings.node_sset4,    0xFFFFE7FF,   0x00000000,   tg_post_nbrrelay_off,          TG_DIRTY_NONE,   TG_SAVE | TG_BLE_ECHO },
    { "--nbrrelay count",     &bNBRRELAY,            &meshcom_settings.node_sset4,    0xFFFFEFFF,   0x0800,       tg_post_nbrrelay_count,        TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--nbrrelay on",        &bNBRCANCEL,           &meshcom_settings.node_sset4,    0xFFFFFFFF,   0x1800,       tg_post_nbrrelay_on,           TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    // --nbrsym on|off (Stufe 2, Symmetrie-Annahme): 0x2000 in node_sset4, invertiert
    // gespeichert ("aus" setzt das Bit) -- jeder bestehende Knoten startet damit ohne
    // Migration mit sym an, derselbe Trick wie bei --mesh (Zeilen oben). Keine
    // Neuberechnung noetig: die Relay-Entscheidung liest bNBRSYM je Frame neu.
    { "--nbrsym on",          &bNBRSYM,              &meshcom_settings.node_sset4,    0xFFFFDFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--nbrsym off",         &bNBRSYM,              &meshcom_settings.node_sset4,    0xFFFFFFFF,   0x2000,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_BLE_ECHO },
    // --msgwake on|off (T114-DARK-01, D3): 0x8000 in node_sset, inverted ("off" sets the bit), so an
    // existing node starts with msgwake on = today's behaviour. Off: a message does not light a display
    // that is switched off (dispMsgWakes(), sendDisplayText()); it is still stored and read by button/app.
    // Every literal AND-mask on node_sset keeps bit 15 for this reason (0x7xxx -> 0xFxxx).
    { "--msgwake on",         &bMsgWake,             &meshcom_settings.node_sset,     0xFFFF7FFF,   0x00000000,   nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_FLAG_TRUE },
    { "--msgwake off",        &bMsgWake,             &meshcom_settings.node_sset,     0xFFFFFFFF,   0x8000,       nullptr,                       TG_DIRTY_NODE,   TG_SAVE },
    { "--viadebug on",        &bDisplayVia,          nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--viadebug off",       &bDisplayVia,          nullptr,                         0xFFFFFFFF,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_BLE_ECHO },
    // Upstream d93c05a0/31ef8648: the phone gets SN + SN1, not a text echo the
    // app shows as chat. TG_DIRTY_NODE WITHOUT TG_BRETURN: the caller sends
    // sendNodeSetting() at once and returns. With TG_BRETURN the input would
    // run on into the later if-chains of the ladder, where the argument rung
    // "via " also matches "via on" and stores "ON" as the via call (bench
    // DK5EN-1 2026-09-25; toggle_table_lint.py check 9).
    { "--via on",             &bVIA,                 &meshcom_settings.node_sset2,    0xFFFFFFFF,   0x4000,       nullptr,                       TG_DIRTY_NODE,   TG_SAVE | TG_FLAG_TRUE },
    { "--via off",            &bVIA,                 &meshcom_settings.node_sset2,    0xFFFFBFFF,   0x00000000,   nullptr,                       TG_DIRTY_NODE,   TG_SAVE },
    { "--bledebug on",        &bBLEDEBUG,            &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0004,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--bledebug off",       &bBLEDEBUG,            &meshcom_settings.node_sset3,    0xFFFFFFFB,   0x00000000,   nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_BLE_ECHO },
#if defined BOARD_T5_EPAPER
    { "--t5 on",              nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_t5_on,                 TG_DIRTY_NONE,   0 },
    { "--t5 off",             nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_t5_off,                TG_DIRTY_NONE,   0 },
#endif
#if defined(ANALOG_PIN)
    { "--analog filter on",   &bAnalogFilter,        &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0040,       nullptr,                       TG_DIRTY_ANALOG, TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--analog filter off",  &bAnalogFilter,        &meshcom_settings.node_sset3,    0xFFFFFFBF,   0x00000000,   nullptr,                       TG_DIRTY_ANALOG, TG_SAVE | TG_BRETURN },
    { "--analog check on",    &bAnalogCheck,         &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0008,       tg_post_analog_check_on,       TG_DIRTY_ANALOG, TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--analog check off",   &bAnalogCheck,         &meshcom_settings.node_sset3,    0xFFFFFFF7,   0x00000000,   nullptr,                       TG_DIRTY_ANALOG, TG_SAVE | TG_BRETURN },
#endif
#if defined (ENABLE_INA226)
    { "--ina226 on",          &bINA226ON,            &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0800,       tg_post_ina226_on,             TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--ina226 off",         &bINA226ON,            &meshcom_settings.node_sset3,    0xFFFFF7FF,   0x00000000,   tg_post_ina226_off,            TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
    { "--charge led on",      &bCHARGE_LED,          &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0001,       tg_post_charge_led_on,         TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE | TG_POST_FIRST },
    { "--charge led off",     &bCHARGE_LED,          &meshcom_settings.node_sset3,    0xFFFFFFFE,   0x00000000,   tg_post_charge_led_off,        TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_POST_FIRST },
#endif
#if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
    { "--board led on",       &bUSER_BOARD_LED,      &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0080,       tg_post_board_led_flash,       TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE | TG_POST_FIRST },
    { "--board led steady",   &bUSER_BOARD_LED,      &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0080,       tg_post_board_led_steady,      TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE | TG_POST_FIRST },
    { "--board led off",      &bUSER_BOARD_LED,      &meshcom_settings.node_sset3,    0xFFFFFF7F,   0x00000000,   tg_post_board_led_off,         TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_POST_FIRST },
#endif
#if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    { "--gps on",             &bGPSON,               &meshcom_settings.node_sset,     0xFFFFFFFF,   0x0040,       tg_post_gps_on,                TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE | TG_POST_FIRST },
#endif
#if defined(ESP32)
    // MCFW-WX1: APRS-IS weather. node_aprswx is a plain 0/1 int; Wi-Fi comes up through the service block in esp32loop()
    { "--aprswx on",          &bAPRSWX,              &meshcom_settings.node_aprswx,   0xFFFFFFFF,   0x0001,       tg_post_aprswx_on,             TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--aprswx off",         &bAPRSWX,              &meshcom_settings.node_aprswx,   0xFFFFFFFE,   0x00000000,   tg_post_aprswx_off,            TG_DIRTY_NODE,   TG_SAVE | TG_BRETURN },
#endif
#if defined(ENABLE_LTR390)
    { "--uv on",              &bUVON,                &meshcom_settings.node_wx_flags, 0xFFFFFFFF,   0x0001,       tg_post_uv_on,                 TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--uv off",             &bUVON,                &meshcom_settings.node_wx_flags, 0xFFFFFFFE,   0x00000000,   tg_post_uv_off,                TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if defined(ENABLE_WIND)
    { "--wind on",            &bWINDON,              &meshcom_settings.node_wx_flags, 0xFFFFFFFF,   0x0002,       tg_post_wind_on,               TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--wind off",           &bWINDON,              &meshcom_settings.node_wx_flags, 0xFFFFFFFD,   0x00000000,   tg_post_wind_off,              TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if defined(ENABLE_AHT20)
    { "--aht20 on",           &bAHT20ON,             &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0020,       tg_post_aht20_on,              TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--aht20 off",          &bAHT20ON,             &meshcom_settings.node_sset3,    0xFFFFFFDF,   0x00000000,   tg_post_aht20_off,             TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if defined(ENABLE_SHT21)
    { "--sht21 on",           &bSHT21ON,             &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0400,       tg_post_sht21_on,              TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--sht21 off",          &bSHT21ON,             &meshcom_settings.node_sset3,    0xFFFFFBFF,   0x00000000,   tg_post_sht21_off,             TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if defined(LPS33)
    { "--lps33 on",           &bLPS33,               &meshcom_settings.node_sset2,    0xFFFFFFFF,   0x0002,       nullptr,                       TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--lps33 off",          &bLPS33,               &meshcom_settings.node_sset2,    0xFFFFFFFD,   0x00000000,   nullptr,                       TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if defined(ENABLE_SOFTSER)
    { "--softserdebug on",    &bSOFTSERDEBUG,        &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0100,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--softserread on",     &bSOFTSERREAD,         &meshcom_settings.node_sset2,    0xFFFFFFFF,   0x0200,       nullptr,                       TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
    { "--softser on",         &bSOFTSERON,           &meshcom_settings.node_sset2,    0xFFFFFFFF,   0x0400,       tg_post_softser_on,            TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--softser off",        &bSOFTSERON,           &meshcom_settings.node_sset2,    0xFFFFFBFF,   0x00000000,   nullptr,                       TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
#endif
#if INSTRUMENT_ENABLED
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    { "--spitrace on",        nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_spitrace_on,           TG_DIRTY_NONE,   0 },
    { "--spitrace off",       nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_spitrace_off,          TG_DIRTY_NONE,   0 },
    { "--redrawlog on",       nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_redrawlog_on,          TG_DIRTY_NONE,   0 },
    { "--redrawlog off",      nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_redrawlog_off,         TG_DIRTY_NONE,   0 },
    { "--redrawlog refr",     nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_redrawlog_refr,        TG_DIRTY_NONE,   0 },
    { "--redrawlog obj",      nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_redrawlog_obj,         TG_DIRTY_NONE,   0 },
    { "--drawer on",          nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_drawer_on,             TG_DIRTY_NONE,   0 },
    { "--drawer off",         nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_drawer_off,            TG_DIRTY_NONE,   0 },
    { "--balledge on",        nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_balledge_on,           TG_DIRTY_NONE,   0 },
    { "--balledge off",       nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_balledge_off,          TG_DIRTY_NONE,   0 },
    { "--flushfix on",        nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_flushfix_on,           TG_DIRTY_NONE,   0 },
    { "--flushfix off",       nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_flushfix_off,          TG_DIRTY_NONE,   0 },
    { "--tft on",             nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_tft_on,                TG_DIRTY_NONE,   0 },
    { "--tft off",            nullptr,               nullptr,                         0xFFFFFFFF,   0x00000000,   tg_post_tft_off,               TG_DIRTY_NONE,   0 },
#endif
#endif
};

static const size_t COMMAND_TOGGLES_N = sizeof(COMMAND_TOGGLES) / sizeof(COMMAND_TOGGLES[0]);

// RM GUI: the ONE place that changes node_passwd (console --passwd and the web Remote page). pw must already
// have passed rmPasswordProblemN() (the callers do); nullptr, "" or "none" clears the password (open access).
// Re-keys the net console 2323 and KISS (ESP32), saves the settings. Every change (set or clear) lifts
// the RM receiver lockout (the operator at the node may always unlock it); clearing the password also
// switches remote management off (same statement as --remotemgmt off), persisted by the one save below.
void nodePasswdApply(const char *pw)
{
    if(pw == nullptr || pw[0] == 0x00 || strcmp(pw, "none") == 0)
    {
        memset(meshcom_settings.node_passwd, 0, sizeof(meshcom_settings.node_passwd));
        #if defined(ESP32) && !defined(DISABLE_NET_CONSOLE)
        netConsoleSetPassword("");
        #endif
        #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
        kissSetPassword("");
        #endif
        applinkSetPassword("");
        if(bAPPLINK)
            printfdeb("...AppLink stopped: no password\n");
        printfdeb("...net console password cleared (open access)\n");
        // D6: KISS auth without a password is never on; clear it here, the save below persists it
        if(bKISSAUTH || (meshcom_settings.node_sset4 & 0x0080))
        {
            bKISSAUTH = false;
            meshcom_settings.node_sset4 &= ~0x0080;
            printfdeb("...KISS auth off: no password\n");
        }
        meshcom_settings.node_rm = 0;
        Serial.printf("[RM];off;passwd_cleared\n");
    }
    else
    {
        snprintf(meshcom_settings.node_passwd, sizeof(meshcom_settings.node_passwd), "%-14.14s", pw);
        #if defined(ESP32) && !defined(DISABLE_NET_CONSOLE)
        netConsoleSetPassword(meshcom_settings.node_passwd);
        #endif
        #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
        kissSetPassword(meshcom_settings.node_passwd);
        #endif
        applinkSetPassword(meshcom_settings.node_passwd);
    }

    rmRuntimeReceiverUnlock();
    save_settings();
}

#if defined(ESP32)
// Install schedule (src/fw_schedule.h): the three settings and the plan. Shown only; nothing installs by itself.
static __attribute__((noinline)) void auSchedPrint(void)
{
    static const char *const dayName[] = {"off", "mon", "tue", "wed", "thu", "fri", "sat", "sun"};
    const int day = (meshcom_settings.node_auday >= 0 && meshcom_settings.node_auday <= 7) ? meshcom_settings.node_auday : 0;
    const int tm = (meshcom_settings.node_autime >= 0 && meshcom_settings.node_autime <= 1439) ? meshcom_settings.node_autime : FWSCHED_TIME_DEFAULT;
    const int dl = (meshcom_settings.node_audelay >= 0 && meshcom_settings.node_audelay <= FWSCHED_DELAY_MAX) ? meshcom_settings.node_audelay : FWSCHED_DELAY_DEFAULT;
    // one Serial.print of a stack buffer: Print::printf mallocs above 64 B, which starves NimBLE on the classic ESP32
    char ln[220];
    snprintf(ln, sizeof(ln), "[AU];sched;delay;%d;day;%s;time;%02d:%02d\n", dl, dayName[day], tm / 60, tm % 60);
    Serial.print(ln);
    FwSchedView v;
    if(fwNetSchedGet(v))
    {
        static const char *const stn[] = {"none", "clock", "waiting", "due"};
        snprintf(ln, sizeof(ln), "[AU];sched;state;%s;install;%s;left;%dd%dh;tag;%s\n", stn[v.out.state], v.when, (int)v.out.daysLeft, (int)v.out.hoursLeft, v.tag);
        Serial.print(ln);
        snprintf(ln, sizeof(ln), "[AU];sched;notice;%s\n", v.text);
        Serial.print(ln);
    }
    else
        Serial.printf("[AU];sched;state;none\n");
}
// verb alone or verb + blanks + value; *val points at the value ("" when absent)
static bool auSchedVerb(const char *arg, const char *verb, const char **val)
{
    const size_t n = strlen(verb);
    if(strncasecmp(arg, verb, n) != 0 || (arg[n] != '\0' && arg[n] != ' '))
        return false;
    const char *p = arg + n;
    while(*p == ' ')
        p++;
    *val = p;
    return true;
}
// "--autoupdate delay|day|time <v>" and "--autoupdate status": the install schedule (src/fw_schedule.h). Persisted;
// nothing installs by itself (D14). True when the argument was one of these (answered, valid or not).
// noinline: its locals stay out of the (already large) commandAction frame.
static __attribute__((noinline)) bool auSchedCommand(const char *arg)
{
    const char *av = nullptr;
    int sv = 0;
    if(auSchedVerb(arg, "delay", &av))
    {
        if(*av == '\0')
        {
            Serial.printf("[ERR];autoupdate;delay needs a value 0-7 (days after the release)\n");
            return true;
        }
        if(!fwSchedParseDelay(av, &sv))
        {
            Serial.printf("[ERR];autoupdate;delay must be 0-7 (days after the release)\n");
            return true;
        }
        meshcom_settings.node_audelay = sv;
    }
    else if(auSchedVerb(arg, "day", &av))
    {
        if(*av == '\0')
        {
            Serial.printf("[ERR];autoupdate;day needs a value: off, mon, tue, wed, thu, fri, sat or sun\n");
            return true;
        }
        if(!fwSchedParseDay(av, &sv))
        {
            Serial.printf("[ERR];autoupdate;day must be off, mon, tue, wed, thu, fri, sat or sun\n");
            return true;
        }
        meshcom_settings.node_auday = sv;
    }
    else if(auSchedVerb(arg, "time", &av))
    {
        if(*av == '\0')
        {
            Serial.printf("[ERR];autoupdate;time needs a value HH:MM (00:00-23:59)\n");
            return true;
        }
        if(!fwSchedParseTime(av, &sv))
        {
            Serial.printf("[ERR];autoupdate;time must be HH:MM (00:00-23:59)\n");
            return true;
        }
        meshcom_settings.node_autime = sv;
    }
    else if(strcasecmp(arg, "status") == 0)
    {
        Serial.printf("[AU];mode;%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify");
        auSchedPrint();
        return true;
    }
    else
        return false;
    save_settings();
    auSchedPrint();
    return true;
}
#endif

void commandAction(char *msg_text, int iphone, bool rxFromPhone)
{
    bRxFromPhone = rxFromPhone;

    bool ble=false;
    
    if(iphone == 1)
        ble=true;

    // CMD-DASH-01: before the splitter looks for "--". Writes only when a non-ASCII dash is present,
    // so the (char*)"--..." literals some callers pass are never touched.
    commandFoldDashes(msg_text);

    // loop more commands from one string
    // --setcall OE3WAS-10 --setpwd 12345678 --setssid Drei_H288A_24G_yAFG --webserver on --button gpio 12 --button on ......
    if(bDisplayCont && bDisplayInfo)
    {
        printfdeb("");
        printfdeb("START CHECK:");
    }

    int inext = 0;
    for(int ipos=2; ipos<(int)strlen(msg_text); ipos++)
    {
        if(memcmp(msg_text+ipos, "--", 2) == 0)
        {
            memset(msg_detail, 0x00, sizeof(msg_detail));
            if(ipos-inext < (int)sizeof(msg_detail))
                memcpy(msg_detail, msg_text+inext, ipos-inext);

            if(bDisplayCont)
            {
                printfdeb("MORE:<%s>\n",msg_detail);
            }

            commandAction(msg_detail, ble);

            inext = ipos;
        }
    }

    // only one command
    if(inext > 0)
    {
        memset(msg_detail, 0x00, sizeof(msg_detail));
        
        size_t detail_len = strlen(msg_text) - inext;
        if (detail_len > sizeof(msg_detail) - 1)
            detail_len = sizeof(msg_detail) - 1;
        memcpy(msg_detail, msg_text + inext, detail_len);
        msg_detail[detail_len] = '\0';

        if(bDisplayCont && bDisplayInfo)
        {
            printfdeb("MORE:<%s>\n", msg_detail);
        }

        commandAction(msg_detail, ble);
}
    else
    {
        if(bDisplayCont && bDisplayInfo)
        {
            printfdeb("ONE:<%s>\n", msg_text);
        }

        commandAction(msg_text, ble);
    }

    bRxFromPhone = false;
}

// CMD-REFUSE-01: true while commandAction() runs a command that came over the phone link (BLE or App Link).
// printfdeb() reaches serial and the net console only, so without this a phone never learns why a value was refused.
static bool s_cmdFromPhone = false;

// Phone half of a refusal: the text as a "response" frame; trailing newline dropped in place (no second buffer
// on the deep commandAction stack).
static void cmdRefusePhone(char *text)
{
    if(!s_cmdFromPhone)
        return;

    size_t n = strlen(text);
    while(n > 0 && (text[n - 1] == '\n' || text[n - 1] == '\r'))
        text[--n] = '\0';
    addBLECommandBack(text);
}

// CMD-REFUSE-01: a refused argument (out of range, not a number) is told on serial/console AND to the phone.
static void cmdRefuse(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void cmdRefuse(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    printfdeb("%s", buf);
    cmdRefusePhone(buf);
}

// POSFRAME-BUILDER D10: the old on/off switches edit the builder list. add = letters to append (on) or remove (off);
// only called while posValsInUse(node_posvals). Over budget: told, the list stays as it is, false.
static bool posValsAlias(const char *add, bool on)
{
    char nw[16];
    if(!posValsEdit(meshcom_settings.node_posvals, add, on, nw, sizeof(nw)))
        return false;
    if(on)
    {
        size_t a = 0, nl = 0, g = 0;
        bool t = false;
        posBudgetInputs(&a, &nl, &g, &t);
        const PosBudget b = posBudgetCheck(nw, a, nl, g, t, NULL);
        if(b.over > 0)
        {
            char why[120];
            posBudgetReason(why, sizeof(why), b);
            cmdRefuse("posvalues: %s, ignored\n", why);
            return false;
        }
    }
    memcpy(meshcom_settings.node_posvals, nw, strlen(nw) + 1);
    return true;
}

// POSFRAME-BUILDER: the values the budget left out of the frame the node would send now, as keywords ("" = none).
// A fresh dry build refreshes the record first, so it never shows an older frame (a phone position does not write it).
static void posValsLeftOutKw(char *out, size_t cap)
{
    char dropped[16];
    buildOwnPositionPayload(true, dropped, sizeof(dropped));
    out[0] = 0;
    if(posValsDroppedLast()[0] != 0)
        posValsToKw(posValsDroppedLast(), out, cap);
}

/**
 * D2-07: one wording for "that argument was not a number", used by every setter.
 *
 * It has to be separate from each rung's range message. Folding the parse
 * failure into the range test looked tidier and lies: a rejected "--txpower abc"
 * then answers "txpower 0 dBm not between -9 and max 22", and 0 IS between -9
 * and 22. The user is told the wrong thing about their input.
 */
static void cmdArgNotNumber(const char *label, const char *arg)
{
    cmdRefuse("%s: <%s> is not a number\n", label, arg);
}

// DRY-01: the one own-position setter behind --setlat/--setlon/--setalt, the BLE phone frames and the
// RM "pos" write. Lat/lon are range-checked (-90..90, -180..180) and stored as magnitude + hemisphere
// letter; on reject nothing is touched. Saving is the caller's job (nodeSetPosition() does it on request).
bool nodeSetLat(double lat)
{
    double mag;
    char hem;
    if(!nodeLatSplit(lat, mag, hem))
        return false;
    double old = meshcom_settings.node_lat;
    char old_c = meshcom_settings.node_lat_c;
    meshcom_settings.node_lat = mag;
    meshcom_settings.node_lat_c = hem;
    // GPS-11: a changed manual position restarts the filter, a resent unchanged one does not
    gpsPosFilterManualSet(old, old_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c);
    return true;
}

bool nodeSetLon(double lon)
{
    double mag;
    char hem;
    if(!nodeLonSplit(lon, mag, hem))
        return false;
    double old = meshcom_settings.node_lon;
    char old_c = meshcom_settings.node_lon_c;
    meshcom_settings.node_lon = mag;
    meshcom_settings.node_lon_c = hem;
    gpsPosFilterManualSet(meshcom_settings.node_lat, meshcom_settings.node_lat_c, old, old_c);   // GPS-11
    return true;
}

// The one writer of a TYPED altitude (web, --setalt, BLE phone frame, T-Deck setup, RM pos). It stores the value,
// the altitude filter / barometer reference follow it at once (GPS-03/F7, ALT-QNH wave 6: the barometer base pressure
// is reset together with the base altitude). ALT_UNSET (-1) clears: "not set", nothing is seeded and the barometer
// bases are forgotten on every sensor, so no barometric altitude is shown or sent. The caller range-checks.
// The config import (config_json.cpp) does NOT use this: it writes node_alt straight into the settings.
void nodeSetAlt(int alt)
{
    meshcom_settings.node_alt = alt;
    nodeAltLiveReset();   // the typed value wins and reseeds the GPS average until the GPS settles again

    if(!altKnown(alt))
    {
        baroBaseClear();
        return;
    }

#ifdef ENABLE_GPS
    WZ_GPS_AltSeed((float)alt);
#else
    baroBaseRelatch((float)alt);
#endif
}

// All three fields; nothing is touched when lat or lon is out of range.
bool nodeSetPosition(double lat, double lon, int alt, bool save)
{
    if(!nodeLatValid(lat) || !nodeLonValid(lon))
        return false;

    nodeSetLat(lat);
    nodeSetLon(lon);
    nodeSetAlt(alt);

    if(save)
        save_settings();

    return true;
}

// Serial/console report of a rejected --setlat/--setlon (same style as the --setalt range reject).
static void cmdPosRange(const char *label, const char *range, const char *msg_text, bool ble)
{
    printfdeb("%s out of range (%s), ignored\n", label, range);

    if(ble)
    {
        addBLECommandBack((char*)msg_text);
    }
}

// P-0423: arm the console auto-reboot (rebootAuto deadline, last arm wins) and tell the real delay once per command line.
static void armAutoReboot(uint32_t delay_ms, bool announce)
{
    static uint32_t s_announcedAt = 0;   // deadline of the last announced arm
    uint32_t deadline = (uint32_t)rebootAuto;
    const bool print = autoRebootArm(&deadline, &s_announcedAt, (uint32_t)millis(), delay_ms, announce);
    rebootAuto = deadline;
    if(print)
        printfdeb("Auto. Reboot after %u sec.", (unsigned)((delay_ms + 999) / 1000));
}

// Auto-reboot after a --setown* change once ip/gw/ms are either all set or all empty (the setown* rungs).
static void cmdOwnNetRebootCheck()
{
    if((strlen(meshcom_settings.node_ownip) >= 7 && strlen(meshcom_settings.node_owngw) >= 7 && strlen(meshcom_settings.node_ownms) >= 7) ||
       (strlen(meshcom_settings.node_ownip) < 7 && strlen(meshcom_settings.node_owngw) < 7 && strlen(meshcom_settings.node_ownms) < 7))
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, true);
        #endif
    }
}

// Same for --setssid/--setpwd (inline: only referenced outside BOARD_RAK4630, avoids -Wunused-function there).
inline void cmdWifiRebootCheck()
{
    if((strlen(meshcom_settings.node_pwd) > 1 && strlen(meshcom_settings.node_ssid) > 1) ||
       (strlen(meshcom_settings.node_pwd) == 0 && strlen(meshcom_settings.node_ssid) == 0))
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, true);
        #endif
    }
}

// Copy a --setssid/--setpwd argument; "none" clears the field.
inline void cmdWifiCredSet(char *dst, size_t dstSize, const char *arg)
{
    snprintf(dst, dstSize, "%s", arg);

    if(is_equ(dst, "none"))
        memset(dst, 0x00, dstSize);
}

// --sethamnet/--setinet/--setnet: store the mode, echo to the app, save and schedule the reboot (bInfo stays in the rung).
static void cmdSetHamnetOnly(int mode, bool ble, const char *msg_text)
{
    meshcom_settings.node_hamnet_only = mode;

    if(ble)
    {
        addBLECommandBack((char*)msg_text);
    }

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, false);
    #endif
}

// --help text of --updchan: the dev channel exists only in fork builds (fw_update.h)
#if defined(MC_AU_DEV_CHANNEL)
#define AU_UPDCHAN_HELP "prod/dev       update source: prod icssw-org, dev DK5EN"
#else
#define AU_UPDCHAN_HELP "prod           update source: icssw-org releases"
#endif

void commandAction(char *umsg_text, bool ble)
{
    // CMD-REFUSE-01: refusals of this command go back to the phone when it came from there; restored on return
    // (a nested call from a button or RM must not clear the flag of the command around it).
    struct CmdPhoneScope
    {
        bool prev;
        explicit CmdPhoneScope(bool b) : prev(s_cmdFromPhone) { s_cmdFromPhone = b; }
        ~CmdPhoneScope() { s_cmdFromPhone = prev; }
    } cmdPhoneScope(ble);

    // -info
    // -set-owner

    char msg_text[300];
    char _owner_c[300];
    double dVar=0.0;
    int iVar = 0;
    bool bArgOk = false;   // D2-07: did the numeric argument parse at all? Folded
                           // into each setter's reject path, because a bad argument
                           // must never reach a persisted setting -- see
                           // src/command_setters.h.
    float fVar=0.0;

    commandFoldDashes(umsg_text);   // CMD-DASH-01: callers that skip the splitter (web GUI, RM, T-Deck)

    String sVar = umsg_text;
    sVar.trim();

    // copying the contents of the
    // string to char array

    bool bInfo=false;
    bool bPos=false;
    bool bShowPos=false;
    bool bWeather=false;
    bool bTelemetry=false;
    bool bIO=false;
    bool bReturn=false;
    bool bSensSetting=false;
    bool bWifiSetting=false;
    bool bNodeSetting=false;
    bool bAnalogSetting=false;

    if(bBLEDEBUG && ble)
    {
        if(sVar.startsWith("--aprsis pass"))
            printfdeb("commandAction [--aprsis pass ***] ble:%i\n", ble);
        else
            printfdeb("commandAction [%s] ble:%i\n", sVar.c_str(), ble);
    }

    if(memcmp(sVar.c_str(), "--", 2) != 0)
    {
        if(ble)
        {
            snprintf(print_buff, sizeof(print_buff), "--wrong command %s\n", sVar.c_str());
            addBLECommandBack(print_buff);
        }

        printfdeb("\nMeshCom %-4.4s%-1.1s Client\n...wrong command %s\n", SOURCE_VERSION, SOURCE_VERSION_SUB, sVar.c_str());

        return;
    }
    else
    {
        snprintf(msg_text, sizeof(msg_text), "%s", sVar.c_str());
    }

    // D2-06: the table-driven on/off toggles are consulted before the rest of
    // the ladder. Hoisting them is only safe because D2-10 made matching
    // exact-token; it was then checked mechanically in both directions (no row
    // is intercepted by an earlier rung, no row steals a later rung's input).
#if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
    // LED-04: the heartbeat must not take a pad OneWire/DHT owns (T-Beam: both GPIO4). Refuse before the row saves.
    if(commandMatches(msg_text+2, "board led on") && !boardLedPinUsable())
    {
        printfdeb("\n--board led refused: LED pin is used by OneWire/DHT (see --info, --owgpio)\n");
        return;
    }
    if(commandMatches(msg_text+2, "board led steady") && !boardLedPinUsable())   // WEB-LED-01: same refusal as "on"
    {
        printfdeb("\n--board led refused: LED pin is used by OneWire/DHT (see --info, --owgpio)\n");
        return;
    }
#endif
#if defined(NRF52_NO_ETH)
    // No uplink in this build: refuse before the row saves the flag and announces HG to the
    // neighbours. "--gateway off" stays allowed so a stale flag from older firmware can be cleared.
    if(commandMatches(msg_text+2, "gateway on"))
    {
        printfdeb(NRF52_NO_ETH_MSG);
        return;
    }
#endif
#if defined(ESP32)
    // MCFW-WX1 (review finding 2, option B): the WX call must be set and differ from the node call. Refuse before the row saves.
    if(commandMatches(msg_text+2, "aprswx on"))
    {
        const char *awWhy = aprsWxRefuseNow();
        if(awWhy != NULL)
        {
            printfdeb("\n--aprswx refused: %s\n", awWhy);
            return;
        }
    }
#endif
    // Production lock: locked settings and the never-settable auto update mode are refused here,
    // in the inner function, so console, web, BLE and every chained sub-command pass the gate.
    {
        const char *lockedName = prodLockRefuses(msg_text+2, INSTRUMENT_ENABLED != 0);
        if(lockedName != NULL)
        {
            snprintf(print_buff, sizeof(print_buff), "[ERR];locked;%s\n", lockedName);
            Serial.print(print_buff);
            if(ble)
                addBLECommandBack(print_buff);
            return;
        }
    }

    ToggleAction tgact = toggleApply(COMMAND_TOGGLES, COMMAND_TOGGLES_N, msg_text+2);

    if(tgact.matched)
    {
        if(tgact.echo)
        {
            // The rungs echoed one literal beginning with '\n'; rebuild it from
            // the row name so the table needs no second string.
            char tgecho[48];
            snprintf(tgecho, sizeof(tgecho), "\n%s", tgact.name + 2);

            if(tgact.echo & TG_ECHO_LN)
                printlndeb(tgecho);
            else
                printfdeb("%s", tgecho);
        }

        if(tgact.save)
            save_settings();

        if(ble)
        {
            switch(tgact.dirty)
            {
                case TG_DIRTY_NODE:   bNodeSetting = true;   break;
                case TG_DIRTY_SENS:   bSensSetting = true;   break;
                case TG_DIRTY_ANALOG: bAnalogSetting = true; break;
                case TG_DIRTY_WIFI:   bWifiSetting = true;   break;
                default: break;
            }

            if(tgact.ble_echo)
                addBLECommandBack((char*)tgact.name);
        }

        // After the save, exactly as the rungs had it -- see command_toggles.h.
        if(tgact.post_after)
            tgact.post_after();

        if(!tgact.breturn)
        {
            // A node-settings row that must not fall through (see "--via on"):
            // answer the phone here, as the tail's bNodeSetting branch would.
            if(ble && tgact.dirty == TG_DIRTY_NODE)
                sendNodeSetting();

            return;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"utcoff") == 0)
    {
        // LIVE-HAZ-01 W7: parse into a temp; only a finite value in -12..14 (as config_json.h node_utcof) is taken
        float fUtcoff = 0.0f;
        const bool bUtcParsed = (sscanf(msg_text+9, "%f", &fUtcoff) == 1 && isfinite(fUtcoff) && fUtcoff >= -12.0f && fUtcoff <= 14.0f);
        if(bUtcParsed)
            meshcom_settings.node_utcoff = fUtcoff;
        else
            printfdeb("utcoff: value must be -12.0 .. 14.0, setting unchanged\n");
        // TODO: adapt node_time accordingly!

        // TZ-01 D1: a manual offset wins over a TZ rule -- the rule would
        // otherwise overwrite this value again within a minute. Only a value
        // that actually parsed clears the rule.
        if(bUtcParsed && meshcom_settings.node_tz[0] != '\0')
        {
            meshcom_settings.node_tz[0] = '\0';
            printfdeb("utcoff: TZ rule cleared, fixed offset %.1f h\n", meshcom_settings.node_utcoff);
        }

        if(bBLEDEBUG)
            printfdeb("[COMMAND]utcoff:%f\n", meshcom_settings.node_utcoff);

        if(ble)
        {
            sendNodeSetting();
            sendGpsJson();
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"settz") == 0)
    {
        // TZ-01: --settz <POSIX rule>  e.g. CET-1CEST,M3.5.0,M10.5.0/3
        //        --settz none (or no argument): back to the fixed --utcoff
        // The rule is validated first; a refused rule changes nothing.
        const char *tzArg = msg_text+7;
        while(*tzArg == ' ')
            tzArg++;

        if(*tzArg == '\0' || casecmp((char*)tzArg, (char*)"none") == 0)
        {
            // node_utcoff keeps its current (last derived) value
            meshcom_settings.node_tz[0] = '\0';

            printfdeb("TZ none, fixed UTC%+.1f\n", meshcom_settings.node_utcoff);
        }
        else
        {
            TzRule tzCheck;

            if(!tzParse(tzArg, &tzCheck))
            {
                printfdeb("settz: rejected <%s>: %s\n", tzArg, tzRejectReason(tzArg));

                return;
            }

            snprintf(meshcom_settings.node_tz, sizeof(meshcom_settings.node_tz), "%s", tzArg);

            tzApplyNow();

            const char *tzAbbr = tzActiveAbbrev();
            printfdeb("TZ %s, now %s UTC%+.1f\n", meshcom_settings.node_tz, tzAbbr ? tzAbbr : "?", meshcom_settings.node_utcoff);
        }

        if(ble)
        {
            sendNodeSetting();
            sendGpsJson();
        }

        save_settings();

        return;
    }
    else
#if defined(WP_DISP) or defined(BOARD_E290)
    if(commandCheck(msg_text+2, (char*)"rotate ") == 0)
    {
        // --rotate 0/90/180/270 : persistenter Display-Dreh-Offset (Grad), board-uebergreifend
        // ADDITIV auf die Werks-Basisrotation. "--rotate " = 9 Zeichen -> Wert ab msg_text+9.
        // Nur Wireless Paper + Vision Master E213. Hinweis: 0/180 = Querformat, 90/270 = Hochformat.
        int iRot = -1;
        if(!cmdArgInt(msg_text+9, &iRot))
            iRot = -1;   // LIVE-HAZ-01: not a number -> the usage branch below

        if(iRot == 0 || iRot == 90 || iRot == 180 || iRot == 270)
        {
            meshcom_settings.node_disp_rot = iRot;   // -> NVS via save_settings()
            g_dispRotOffset = iRot;                  // sofort im laufenden Betrieb wirksam

            save_settings();

            if(bBLEDEBUG)
                printfdeb("[COMMAND]rotate: display offset -> %i deg\n", iRot);

            // Neue Rotation SOFORT anwenden (gleiche Quelle wie beim Boot), DANN Voll-Refresh:
            // sendDisplayHead(true) ruft fastmodeOff() -> voller Panel-Refresh (V1.1 LCMEN kann
            // kein Partial-Update). Reihenfolge zwingend: erst drehen, dann zeichnen.
            applyDisplayRotation();
            sendDisplayHead(true);
        }
        else
        {
            if(bBLEDEBUG)
                printfdeb("[COMMAND]rotate: ungueltiger Wert %i (erlaubt: 0/90/180/270)\n", iRot);
        }

        return;
    }
    else
#endif
    if(commandCheck(msg_text+2, (char*)"settime") == 0)
    {
        // 2025.02.27 13:18:24
        String strSetTime = msg_text+10;

        uint16_t Year = (uint16_t)strSetTime.substring(0, 4).toInt();
        uint16_t Month = (uint16_t)strSetTime.substring(5, 7).toInt();
        uint16_t Day = (uint16_t)strSetTime.substring(8, 10).toInt();

        uint16_t Hour = (uint16_t)strSetTime.substring(11, 13).toInt();
        uint16_t Minute = (uint16_t)strSetTime.substring(14, 16).toInt();
        uint16_t Second = (uint16_t)strSetTime.substring(17).toInt();

        // set the clock
        #if defined(ENABLE_RTC)
        if(bRTCON)
        {
            // LIVE-HAZ-01 W7: gate before the RTC chip is written (build-year floor, 2099 cap, calendar fields)
            McDateTime mcDt;
            if(!mcClockYearValid(Year, mcBuildYear(__DATE__)) || !mcDtValid(Year, Month, Day, Hour, Minute, Second, &mcDt))
            {
                printfdeb("settime: invalid date/time, RTC unchanged\n");
                return;
            }
            setRTCNow(Year, Month, Day, Hour, Minute, Second);
            
            DateTime utc = getRTCNow();

            DateTime now (utc + TimeSpan(meshcom_settings.node_utcoff * 60 * 60));

            meshcom_settings.node_date_year = now.year();
            meshcom_settings.node_date_month = now.month();
            meshcom_settings.node_date_day = now.day();

            meshcom_settings.node_date_hour = now.hour();
            meshcom_settings.node_date_minute = now.minute();
            meshcom_settings.node_date_second = now.second();
        }
        else
        #endif
        {
            // check valid Date & Time

            McDateTime mcDt;   // LIVE-HAZ-01 W7: field ranges next to the year check
            if(mcClockYearValid(Year, mcBuildYear(__DATE__)) && mcDtValid(Year, Month, Day, Hour, Minute, Second, &mcDt))
            {
                CLK_SRC("CMD");
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, Year, Month, Day, Hour, Minute, Second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"HAND");
            }
        }

        MyClock.CheckEvent();
            
        syncNodeDateFromClock();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"maxv") == 0)
    {
        float fMaxv = 0.0F;
        if(!cmdArgFloat(msg_text+7, &fMaxv) || !isfinite(fMaxv) || fMaxv < 0.0f || fMaxv > 20.0f)   // LIVE-HAZ-01: setting unchanged; range as config_json.h
        {
            printlndeb("Wrong MAXV value");

            return;
        }

        meshcom_settings.node_maxv = fMaxv;

        setMaxBatt(meshcom_settings.node_maxv * 1000.0F);

        if(ble)
        {

            // MAXV lives in the info JSON ("I"): send it, so the app shows the stored value
            bInfo = true;
        }

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"posshot") == 0)
    {
        posinfo_shot = true;

        bReturn=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"postime ") == 0)    // sec
    {
        bArgOk = cmdArgInt(msg_text+10, &iVar);

        if(!bArgOk) { cmdArgNotNumber("postime", msg_text+10); return; }

        // 0 = default interval (POSINFO_INTERVAL), 1..299 -> 300 (5 minutes), > 86400 -> one day:
        // the settings schema row (config_json.h) ends there, a larger value would be clamped
        // to it silently on the next boot. One source for the bounds: prod_lock.h.
        meshcom_settings.node_postime = prodClampPostime(iVar);

        if(meshcom_settings.node_postime > 0)
            posinfo_interval = meshcom_settings.node_postime;
        else
            posinfo_interval = POSINFO_INTERVAL;

        if(ble)
        {
            addBLECommandBack((char*)msg_text);
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"volt on") == 0 || commandCheck(msg_text+2, (char*)"proz off") == 0)
    {
        bDisplayVolt = true;

        meshcom_settings.node_sset |= 0x0001;

        if(ble)
        {
            addBLECommandBack((char*)msg_text);
        }

        save_settings();
        if(ble)
            sendNodeSetting();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"proz on") == 0 || commandCheck(msg_text+2, (char*)"volt off") == 0)
    {
        bDisplayVolt = false;

        meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFFFE;

        if(ble)
        {
            addBLECommandBack((char*)msg_text);
        }

        save_settings();
        if(ble)
            sendNodeSetting();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setlog ") == 0)
    {
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+9);
        
        sVar = _owner_c;
        sVar.trim();
        sVar.toUpperCase();

        if(!checkRegexCall(sVar))
        {
            printfdeb("\n[ERR]..Callsign <%s> not valid%s\n", sVar.c_str(), callRejectHint(sVar).c_str());
            return;
        }

        snprintf(LogCallsign, sizeof(LogCallsign), "%s", sVar.c_str());

        bDisplayLog=true;

        meshcom_settings.node_sset4 |= 0x0004;

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"cleanflash") == 0)
    {
        meshcom_settings.node_cleanflash = 1;
        
        save_settings();

        if(ble)
        {
            addBLECommandBack((char*)"--reboot now");
        }

        applinkCloseEx(1001, "reboot", 15, NULL, NULL);   // AppLink: bye before the link drops

        delay(2000);
        
        #ifdef ESP32
            loopCrumbClear();   // INS-05: deliberate reboot, no LAST_LOOP_SECTION at the next boot
            ESP.restart();
        #endif
        
        #if defined NRF52_SERIES
            NVIC_SystemReset();     // resets the device
        #endif

        return;
    }
    else
    #if defined(NRF52_SERIES)
    // --dfu: in den UF2-Bootloader neu starten, das Board meldet sich dann als
    // USB-Laufwerk (RAK4631) und laesst sich per Datei-Kopie flashen.
    //
    // Warum das existiert: der UF2-Bootloader wird sonst nur per Doppeldruck auf
    // Reset oder per 1200-Baud-Touch auf der USB-CDC erreicht. Beides faellt aus,
    // wenn die CDC-Verbindung haengt -- dann bleibt nur physischer Zugriff aufs
    // Geraet. Ueber diesen Befehl geht es auch per BLE oder Netz-Konsole.
    //
    // Der eigentliche Sprung passiert verzoegert im Loop (bEnterDfu), damit die
    // Quittung noch rausgeht; ein Reset direkt hier verschluckt sie.
    if(commandCheck(msg_text+2, (char*)"dfu") == 0)
    {
        if(ble)
        {
            addBLECommandBack((char*)"--dfu now");
        }

        printfdeb("...starte in den UF2-Bootloader, Board meldet sich als USB-Laufwerk\n");

        bEnterDfu = true;
        armAutoReboot(2000, false);   // 2 s, damit BLE/Seriell die Quittung noch senden

        return;
    }
    else
    #endif
    #if defined(NRF52_SERIES)
    // --dumpsettings: print the contents of the nRF52 keyed settings
    // store file to the console (passwords and bt_code masked, SEC-DUMP-01). Bench diagnostic for the boot-2 settings
    // loss investigated in docs/w3-settings-verdict.md -- DO_DEBUG 0
    // compiles out every DEBUG_MSG on the migration/save/load path, so this
    // is currently the only way to see what actually reached flash, as
    // opposed to --info, which only ever shows the in-RAM struct.
    if(commandCheck(msg_text+2, (char*)"dumpsettings") == 0)
    {
        bool ok = settingsStoreDump();

        if(ble)
        {
            snprintf(print_buff, sizeof(print_buff), "--dumpsettings %s\n", ok ? "ok" : "failed");
            addBLECommandBack(print_buff);
        }

        return;
    }
    else
    #endif
    if(commandCheck(msg_text+2, (char*)"reboot") == 0)
    {
        if(ble)
        {
            addBLECommandBack((char*)"--reboot now");
        }

        #ifndef DISABLE_NET_CONSOLE
        if(bNETCONSOLE)
        {
            stopNetConsole();
        }
        #endif

        applinkCloseEx(1001, "reboot", 15, NULL, NULL);   // AppLink: bye before the link drops

        delay(3000);

        #ifdef ESP32
            loopCrumbClear();   // INS-05: deliberate reboot, no LAST_LOOP_SECTION at the next boot
            ESP.restart();
        #endif
        
        #if defined NRF52_SERIES
            NVIC_SystemReset();     // resets the device
        #endif

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"spectrum") == 0)
    {
        
        // SPECTRUM-CONSOLE-01: same guarded run as the web "Scan now" (busy check, RX disarm,
        // re-arm); the old direct radio scan call could cut a running TX/RX and left RX unarmed.
        // T-Deck Pro and boards without the scan patch answer "SCAN ERR unsupported".
        (void)spectralSweepConsole(Serial);

        #ifdef ESP32
            //ESP.restart();
        #endif
        
        #if defined NRF52_SERIES
            //NVIC_SystemReset();     // resets the device
        #endif

        return;
    }
#ifdef ESP32
    else
    if(commandCheck(msg_text+2, (char*)"ota-update") == 0)
    {
        // OTA-SAFEBOOT-01 (#1300), operator D1 (b): an old Safeboot is reported, the update proceeds
        if(fwManualOtaDecide(fwNetSafebootVersion(), AU_SAFEBOOT_MIN, fwNetSafebootOld()) == FWOTA_WARN_OLD)
        {
            Serial.printf("[AU];ota-update;note;safeboot_too_old;ver;%d;need;%d;nocap;%d;proceeding\n", fwNetSafebootVersion(), AU_SAFEBOOT_MIN, fwNetSafebootOld() ? 1 : 0);
            Serial.printf("[AU];note;flash once with the web flasher to install the new Safeboot\n");
        }
        // AU-30: Safeboot applies any record it finds; one whose dry run is still pending must not reach it unproven
        {
            FwStageRecord _vrec;
            if(fwNetLoadRecord(_vrec) && fwNetVerifyPending(_vrec.tag))
            {
                fwNetClearRecord();
                Serial.printf("[AU];ota-update;dropped_unverified;%s\n", _vrec.tag);
            }
        }
        auRebootToSafeboot();   // returns only without a safeboot partition (or AU-16: DIO bootloader, already reported)

        return;
    }
#endif
    else
    if(commandCheck(msg_text+2, (char*)"help") == 0)
    {

        if(ble)
        {
            //snprintf(print_buff, sizeof(print_buff), "--MeshCom %-4.4s%-1.1s commands\n--info show info\n--reboot  Node reboot\n--pos show lat/lon/alt/time info\n--sendpos send pos now\n--sendtrack send LORAAprs now\n", SOURCE_VERSION, SOURCE_VERSION_SUB);
            //addBLECommandBack(print_buff);
        }
//        else
        {
            // Every line below sits under the same preprocessor guard as its
            // handler in commandAction() -- copied verbatim, not re-derived --
            // so --help never advertises a command this image does not build
            // (INS-01/INS-04/DOC-02). tools/help_parity_lint.py checks that.
            printfdeb("MeshCom %-4.4s%-1.1s commands   (a/b = pick one, <x> = value)\n", SOURCE_VERSION, SOURCE_VERSION_SUB);
            delay(100);

            printdeb("\n== Show ==\n--info                  node info\n--id                    board identity (env, hwid, build tag)\n--pos                   lat/lon/alt/time\n--weather               temp/hum/press (alias --wx)\n--lora                  LoRa settings\n--mheard                heard stations, 12 h (alias --mh)\n--path                  routes per sender (alias --hey)\n--neighbours            neighbour matrix (alias --nbr)\n--msgid                 message-id counter\n--io                    IO config\n--showI2C               scan I2C bus\n--seset                 show sensor settings\n--wifiset               show WiFi settings\n--nodeset               show node settings\n--analogset             show analog settings\n--tel                   show telemetry settings\n--aprsset               show APRS settings\n--regex <call>          test callsign against the validator\n");
            #ifndef DISABLE_NET_CONSOLE
            printdeb("--netconsole            net console status\n");
            #endif
            printdeb("--lowpower on/off       low-power relay: no WiFi/Ethernet/display/GPS, POS hourly; light sleep on Heltec V3 (Heltec V3, RAK4631; saved, after reboot; --lowpower shows state)\n");
            #if defined(ESP32)
            printdeb("--wifi on/off           WiFi radio (T-Deck, saved)\n--ble on/off            BLE advertising (T-Deck, saved)\n--wifistat              WiFi link/counters\n--udpstat               MeshCom UDP RX/TX counters\n");
            #endif
            #if defined(NRF52_SERIES)
            printdeb("--ethstat               Ethernet link/counters\n--dumpsettings          dump settings store (secrets masked)\n");
            #endif
            delay(100);

            printdeb("\n== Node ==\n--setcall <call>        callsign (OE0XXX-1)\n--setname <name>/none   operator first name (alias --operatorname)\n--setctry 0-99          country -> LoRa preset\n--setgrc 9;..9;         groups\n--utcoff -12..14        UTC offset h (clears --settz)\n--settz <rule>|none    POSIX TZ rule, e.g. CET-1CEST,M3.5.0,M10.5.0/3\n--settime yyyy.mm.dd hh:mm:ss  set clock (UTC)\n");
            #if defined(ENABLE_RTC)
            printdeb("--setrtc d.m.yyyy h:m:s  set RTC chip\n");
            #endif
            printdeb("--btcode 999999         BLE pairing code\n--bleshort              BLE advertising short, reboots\n--blelong               BLE advertising long, reboots\n--all                   display: all frames\n--msg                   display: messages only\n--save                  write settings to flash\n--reboot                reboot\n--deepsleep             enter deep sleep\n--cleanflash            wipe settings flash (recovery)\n");
            #if defined(NRF52_SERIES)
            printdeb("--dfu                   reboot into UF2 bootloader\n");
            #endif
            #ifdef ESP32
            printdeb("--ota-update            reboot into safeboot OTA\n");
            #endif
            #if defined(ESP32)
            printdeb("--autoupdate notify      firmware update mode (ESP32)\n--autoupdate status      mode and planned install\n--autoupdate delay 0-7   planned install: days after the release (default 3)\n--autoupdate day off|mon..sun  planned install on a weekday (replaces the delay)\n--autoupdate time HH:MM  planned install time (default 03:00); shown only, nothing installs by itself\n--updchan " AU_UPDCHAN_HELP "\n");
            printdeb("--update check/install/status/apply  firmware update now (ESP32)\n");
            #endif
            printdeb("--conffin               send config-finished to app\n");
            delay(100);

            printdeb("\n== LoRa / mesh ==\n--txpower 99            TX power dBm\n--txfreq 999.999        TX frequency MHz\n--txbw 999              bandwidth kHz\n--txsf 6-12             spreading factor\n--txcr 5-8              coding rate 4/x\n");
            // --maxhop: printfdeb needed here for the %i/%i substitution.
            printfdeb("--maxhop %d-%-13dtext hop limit (no value: show)\n", MAXHOP_TEXT_MIN, MAXHOP_TEXT_MAX);
            // "--store" alone (no value: show) is the one rung that compiles
            // on every board (command_ladder_lint.py does not know
            // ENABLE_MSGSTORE is mutually exclusive with anything, so the
            // handler is one unconditional rung with a guarded body -- see
            // commandAction()); its own mention must stay unguarded too, or
            // help_parity_lint.py's guard-parity check (D) fires on the
            // boards where the modal --store lines below do not compile.
            printdeb("--store                 mailbox status (no value: show)\n");
            #if defined(ENABLE_MSGSTORE)
            printdeb("--store off/own/list/heard store-node mode\n--storecall <list>/none store-node call list (list mode)\n--storetime 1-168       store-node hold hours (no value: show)\n--storeslots 1-50       store-node mailbox slots (no value: show)\n--storenotice on/off    sender-visible custody notice\n--stor on/off           announce mailbox calls to the server (STOR, default off)\n--mbox                  store-node mailbox contents\n");
            #endif
            printdeb("--mesh on/off           relay foreign frames\n");
            printdeb("--blockcall <list>/none  blocked calls, dropped and not relayed (CALL = all SSIDs)\n");
            printdeb("--remotemgmt on/off     remote management via LoRa (RM1, needs --passwd)\n");
            printdeb("--rmstrictsecurity on/off  RM brute-force protection (default off): per-sender lockout,\n"
                     "                          receiver rate limits and sender spacing/budget. Off = no punishment.\n"
                     "                          Caution: an off sender can push an on target into its lockout.\n"
                     "                          Hammering it also drops that sender's counter mark (one extra sync).\n");
            #ifndef BOARD_RAK4630
            #if defined(RELAY_SWITCH)
            printdeb("--relay on/off          board relay output (GPIO)\n");
            #endif
            #endif
            printdeb("--shortpath on/off      short path\n--via on/off/<call>     via callsign\n");
            #if defined(SX126X_V3) || defined(SX1262_E290) || defined(SX1262X) || defined(SX126X) || \
                defined(SX1262_V3) || defined(USING_SX1262) || defined(BOARD_RAK4630)
            printdeb("--setboostedgain on/off boosted RX gain\n");
            #endif
            printdeb("--sendpos               send position now\n--sendtrack             send track/APRS beacon now\n--sendhey               send HEY beacon now\n--sendtele              send telemetry now\n--posshot               one-shot position now\n--postime 300..86400    position interval s (0 = default)\n--posvalues <list>      position frame values in send order: press,hum,temp,onewire,baroalt,qnh,gasres,co2,vbus,vcurrent,uvindex,digital; none = mandatory parts only, off = classic frame\n");
            delay(100);

            printdeb("\n== Neighbour matrix ==\n--nbrreset              clear matrix\n--nbrcheck              consistency check\n--nbrrelay off/count/on relay decision: off / log only / active\n--nbrsym on/off         assume symmetric links\n");
            delay(100);

            printdeb("\n== APRS ==\n--symid <c>             symbol table\n--symcd <c>             symbol code\n--aprscomment <t>/none  comment (alias --atxt), up to 39 bytes stored, first 25 bytes go on air\n--aprsmc <call>         APRS destination call (default APRSMC)\n--track on/off          SmartBeaconing\n");
            #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
            printdeb("--gps on/off            GPS chip\n");
            #ifndef BOARD_T_DECK_PRO
            printdeb("--gps reset             GPS factory reset\n");
            #endif
            printdeb("--gps autosymbol/fixsymbol  symbol source\n");
            #endif
            printdeb("--setlat 44.12345       latitude\n--setlon 016.12345      longitude\n--setalt 999            altitude m (with GPS: seeds the filter)\n--setublox <cmd>        u-blox GPS passthrough\n--setl76k <cmd>         L76K GPS passthrough\n");
            delay(100);

            printdeb("\n== Network ==\n");
            #ifndef BOARD_RAK4630
            printdeb("--setssid <ssid>/none   WLAN SSID\n--setpwd <pwd>/none     WLAN password\n--wifiap on/off         WLAN access point\n");
            #endif
            printdeb("--mtu 1280-1500         MTU, default 1280 (alias --ethmtu)\n");
            printdeb("--wifitxpower 2-20      WiFi TX power dBm\n--setownip a.b.c.d      static IP\n--setowngw a.b.c.d      gateway\n--setownms a.b.c.d      netmask\n--setowndns a.b.c.d     DNS server\n--setownntp a.b.c.d     NTP server\n");
            #ifndef BOARD_RAK4630
            #if defined(HAS_ETHERNET)
            printdeb("--netmode wifi/eth      network interface\n");
            #endif
            #endif
            printdeb("--gateway on/off/pos/nopos  MeshCom gateway\n");
            {
                char _gwl[24];
                gwCodesList(_gwl, sizeof(_gwl), '/');
                printfdeb("--gateway srv %s  gateway server, reboots\n", _gwl);
                #if INSTRUMENT_ENABLED
                printdeb("--gateway lab <host[:port]>  lab server (instrumentation), reboots; --gateway srv OE restores\n");
                #endif
            }
            printdeb("--setudpcall <call>     UDP callsign\n--setnet auto/inet/hamnet  gateway network (auto: Hamnet if own IP is 44.x)\n--setnet                show network mode\n--sethamnet on/off      deprecated alias of --setnet hamnet/inet\n--setinet on/off        deprecated alias of --setnet inet/hamnet\n--extudp on/off         external UDP\n--extudpip a.b.c.d/none external UDP peer\n--nopmother on/off      foreign DMs reach no output (ext UDP, KISS)\n--posprec exact|0.01|0.1|1|10  own position rounded to this step (arc minutes)\n--webserver on/off      web server\n--webpwd <pwd>/none     web password\n--webtimer 0            reset web session timer\n");
            #ifndef DISABLE_NET_CONSOLE
            printdeb("--netconsole on/off     console on TCP 2323\n");
            #endif
            printdeb("--passwd <pwd>/none     net console password\n");
            #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
            printdeb("--kiss on/off           KISS/TCP port 8001\n--kiss tx on/off        KISS may transmit\n--kiss meta on/off      KISS metadata frames\n--kiss auth on/off      KISS authentication\n");
            #endif
            printdeb("--applink on/off       AppLink (app over LAN, port 8002)\n--applink              AppLink status\n");
            #if defined(ESP32) || defined(NRF52_SERIES)
            printdeb("--udplog on/off         one [UDP] line per datagram\n");
            #endif
            delay(100);

            printdeb("\n== Sensors / battery ==\n");
            #if defined(ENABLE_BMX280)
            printdeb("--bmp on                use BMP280\n--bme on                use BME280\n--680 on                use BME680\n--811 on                use CCS811\n");
            #endif
            #if defined(ENABLE_BMP390)
            printdeb("--390 on                use BMP390\n");
            #endif
            printdeb("--bmx off               BMx280/390/680 off\n--bmp off               BMx280/390 off\n--bme off               BMx280/390 off\n--680 off               BME680 off\n--390 off               BMP390 off\n--811 off               CCS811 off\n");
            #if defined (ENABLE_BMX280)
            printdeb("--setpress              latch QNH at current altitude\n");
            #endif
            #if defined(ENABLE_AHT20)
            printdeb("--aht20 on/off          AHT20\n");
            #endif
            #if defined(ENABLE_SHT21)
            printdeb("--sht21 on/off          SHT21\n");
            #endif
            // WX-01: --windpin/--windcal exist on every board (boards without the sensor code answer
            // "not supported"); the on/off switches only where the COMMAND_TOGGLES rows are built
            #if defined(ENABLE_LTR390)
            printdeb("--uv on/off             UV sensor\n");
            #endif
            #if defined(ENABLE_WIND)
            printdeb("--wind on/off           anemometer\n");
            #endif
            printdeb("--windpin 99            anemometer GPIO (ESP32)\n--windcal 2.4           km/h per Hz (ESP32)\n");
            #if defined(ESP32)
            printdeb("--aprswx on/off         APRS-IS weather over Wi-Fi (--aprswx = status)\n--aprswxint 10          minutes between reports (5..1440)\n--aprswxcall X          WX call-SSID, required, not the node call (- = clear)\n--aprswxfields LIST     report values: wind,gust,t:main|t:second,hum,b:qnh|b:station (no argument = show)\n--aprsis server H|port P|pass N   APRS-IS server/port/passcode\n--sendaprswx            send one report now\n");
            #endif
            printdeb("--gpiocontrol on/off    free GPIO control master (ESP32)\n--gpio list            free GPIOs and levels\n--gpio 13 on/off/in/release  drive, read, free a pin\n");
            printdeb("--tempswap on/off       main sensor as outdoor /O=\n");
            #if defined(LPS33)
            printdeb("--lps33 on/off          LPS33\n");
            #endif
            #ifdef OneWire_GPIO
            printdeb("--onewire on/off        1-Wire DSxxxx\n--onewire gpio 99       1-Wire pin\n--dht 11|22             1-Wire DHT type\n");
            #endif
            #if defined (ENABLE_INA226)
            printdeb("--ina226 tx on/off      INA226 values in the position frame\n");
            printdeb("--ina226 on/off         INA226\n--shunt 9.999           INA226 shunt ohms\n--imax 9.9              INA226 max current A\n--isamp 9               INA226 sample count\n");
            #endif
            #if defined(ANALOG_PIN)
            printdeb("--analog gpio 99        analog pin\n--analog factor 9.9     analog factor\n--analog alpha 9.9      analog filter alpha\n--analog slope 9.999    analog slope 0-9.999\n--analog offset 999     analog offset mV\n--analog atten 0-3      ADC attenuation\n--analog filter on/off  analog filter\n--analog check on/off   analog check\n");
            #endif
            printdeb("--batt factor 9.9       battery ADC factor\n--maxv 9.99             100% battery voltage\n--lowbattsleep on/off   deep sleep on low battery (T-Beam 1W)\n--volt on/off           show battery voltage\n--proz on/off           show battery percent\n--tempoff in/out 9.9    temperature offset\n--button on/off         user button check\n");
            #ifndef BOARD_T_DECK_PRO
            printdeb("--button gpio 99        user button pin\n");
            #endif
            printdeb("--setio a0-b7 in/out    MCP IO pin mode\n--setio clear           clear MCP IO config\n--setout a0-b7 on/off   MCP output\n");
            delay(100);

            printdeb("\n== Telemetry ==\n--parm tm1,..,tm5       value names (unused: blank)\n--unit tm1,..,tm5       units (unused: blank)\n--format 1,1,1,1,1      decimals (unused: 0)\n--eqns 0,1,0,...        equations, 15 values\n--values press,hum,temp,onewire,co2  value sources\n--ptime 5..120          telemetry interval min\n--posparmkeep on/off   with --parm set: position frame keeps battery, altitude, neighbours\n--uvtag on/off         UV index /S= in the position frame (LTR390; default off)\n");
            delay(100);

            printdeb("\n== Display ==\n--display on/off        display\n--nomsgall on/off       hide '*' messages\n--contrast 1-255        OLED contrast\n--msgwake on/off        message wakes an off display\n");
            #if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
            printdeb("--beep on/off          beeper: tone for a message, DM = callsign in Morse\n--beep alarm on/off    repeat the alarm for a DM or the emergency group\n--beep time 10..3600  alarm timeout s\n--beep emgrp <n>       emergency group (0 = none)\n--beep test|clear      test alarm / end the alarm\n--beeptest <Hz> [ms]  test tone\n");
            #if defined(BOARD_T_DECK_PRO)
            printdeb("                       T-Deck Pro: no button click ends an alarm, only clear or the timeout\n");
            #endif
            #if defined(ESP32)
            printdeb("--beep pin <gpio>      beeper pin (0 = none)\n--beep led <gpio>      beep LED pin (0 = none)\n--beep pol high|low   output polarity\n");
            #endif
            #endif
            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            printdeb("--beep                 T-Deck: the message sound is switched with --mute\n");
            #endif
            printdeb("--relaynoise on/off    relay hold grows with the own receiver noise\n");
            #if defined(HAS_TFT_114)
            printdeb("--theme auto|dark|light  display theme (auto = light)\n");
            #endif
            #if defined(WP_DISP) or defined(BOARD_E290)
            printdeb("--rotate 0/90/180/270   e-ink rotation\n");
            #endif
            #if defined BOARD_T5_EPAPER
            printdeb("--t5 on/off             e-paper power\n");
            #endif
            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            printdeb("--mute on/off           sound off\n--persistflash on/off   positions to flash\n--persistsd on/off      positions to SD\n--immediatesave on/off  save at once\n");
            #endif
            printdeb("--persiststat           NVS-only values\n");
            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            printdeb("--keylock on/off        SYM+K lock\n");
            printdeb("--bl                    backlight state\n--bl auto on/off        day/night switch\n--bl mode auto|day|night  display mode\n--bl day|night 1-16     saved level\n--theme auto|dark|light  display theme\n--chatfont s|m|l        chat text 12/14/16 px\n");
            #endif
            #if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
            printdeb("--board led off|on|steady  board LED: off, flash (on) or steady\n");
            #endif
            #if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
            printdeb("--charge led on/off     charge indicator LED\n");
            #endif
            delay(100);

            printdeb("\n== Debug ==\n--debug on/off          debug output\n--debug csv/man         output format\n--debug en/de           output language\n--bledebug on/off       BLE debug\n--loradebug on/off      LoRa debug\n--txcapture on/off      TX capture\n--nbrdebug on/off       neighbour debug\n--viadebug on/off       via debug\n--wxdebug on/off        weather debug\n--gpsdebug on/off       GPS debug (also 2/0)\n--gpsfilter on/off      GPS position filter (not saved)\n--ackinfo on/off        show who ACKed (not saved)\n--applinkdebug on/off   AppLink login/session log (not saved)\n--setinfo on/off        LoRa info lines on serial\n--setcont on/off        verbose serial output\n--setretx on/off        retransmit info on serial\n--setlog on/off/<call>  log one callsign\n");
            #if defined(ENABLE_SOFTSER)
            printdeb("--softser on/off        soft serial\n--softser send          soft serial send\n--softser app/app0      soft serial app\n--softser baud 9600     soft serial baud\n--softser rxpin 99      soft serial RX pin\n--softser txpin 99      soft serial TX pin\n--softser fixpegel 9.9  fixed level\n--softser fixpegel2 9.9 fixed level 2\n--softser fixtemp 9.9   fixed temperature\n--softserdebug on/off   soft serial debug\n--softserread on/off    show soft serial RX\n");
            #endif
            printdeb("--pingcall <call>       ping target\n--pingtime 99           ping interval s (fixed in release builds)\n--pingmax 99/max        ping count limit (fixed in release builds)\n--ping start/stop       start/stop pinging\n--spectrum              spectral scan\n");
            #ifdef HEAP_TEST
            printdeb("--spiffs reset          format SPIFFS\n");
            #endif
            #if MC_DIAG
            printdeb("--specstart 999.9       scan start MHz (fixed in release builds)\n--specend 999.9         scan end MHz (fixed in release builds)\n--specstep 9.9          scan step MHz (fixed in release builds)\n--specsamples 500-2048  scan samples (fixed in release builds)\n");
            #endif
            delay(100);

            // INS-01/INS-04: these bench/instrument commands live only inside
            // the INSTRUMENT_ENABLED block in commandAction() and do not exist
            // in a normal board build, so --help must not advertise them there.
            #if INSTRUMENT_ENABLED
            printdeb("\n== Bench (instrument build) ==\n--injectmsg <grp|call> <text>  queue a text as if received via LoRa\n--injectraw <hex>  feed a raw frame through the real RX path (decodeAPRS/dedup/relay)\n--loratx <n> <ms>  queue n test TX frames (max 20) at ms intervals (min 100)\n--injecttempnan on|off  feed a NaN temperature into the position frame\n");
            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            printdeb("--redrawlog on/off/refr/obj, --uistat, --tab list/<n>, --drawer on/off, --playtone start/msg/<file>, --tft on/off/state, --screencrc\n--spitrace on/off, --touch tap <x> <y> [ms] / down <x> <y> / up\n");
            #endif
            printdeb("--ntpsync  request an immediate NTP refresh now\n--battprobe [n]  raw battery divider ADC capture, n cycles 1-10 (~7.5 s each)\n\n");
            #if defined(ESP32)   // the marks exist only on ESP32 (src/instrument_heapmark.h)
            printdeb("--heapmarks  replay the [HMARK] internal-heap marks of the boot steps and tasks, then a fresh mark (AU-33)\n");
            #endif
            printdeb("--udphold [status|outage on|off]  server outage hold ring, outage = behave as if the server were dead\n");
            #if MC_HAS_U8G2
            printdeb("--oledtext [-10] [-t<s>] <text>  show UTF-8 test text on the OLED (fold + fonts as messages; -10 = 10x20; held 60 s or -t<s>), no TX\n");
            #endif
            printdeb("--clockstat, --timesrc all|cet|none, --oledshot, --tdshot  CLK-01 display-clock instrumentation (RAM only; --tdshot T-Deck only)\n");
            printdeb("(bench/instrument commands -- this is an INSTRUMENT_ENABLED=1 measurement build, see src/instrument.h -- not listed individually here)\n");
            delay(100);
            #endif
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"info") == 0)
    {
        bInfo=true;
    }
    else
    // F4-1a: board identity marker (web flasher autodetect). Reading
    // mc_board_id here also keeps the object alive through --gc-sections.
    if(commandCheck(msg_text+2, (char*)"id") == 0)
    {
        char idline[128];
        mcBoardIdLine(idline, sizeof(idline), BOARD_HARDWARE, &mc_board_id);
        printlndeb(idline);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"all") == 0)
    {
        printlndeb("all on");

        bPosDisplay=true;

        meshcom_settings.node_sset |= 0x0004;

        if(ble)
        {
            addBLECommandBack((char*)"--all on");
        }

        save_settings();

        return;
    }
    else
    // Read-only probe for the W3 counter migration (counters_store.h). node_msgid
    // is deliberately neither a settings_schema row nor a config_json export
    // (src/settings_schema.h, src/config_json.h both say why), so until this
    // command existed the only way to observe the counter was to originate a
    // frame and read the id back off the air -- which means transmitting just to
    // run a bench check. Field diagnostic, NOT part of the INSTRUMENT_ENABLED
    // surface below: the upgrade it exists to verify happens on shipped images.
    //
    // MUST stay ahead of the "msg" case directly below: commandCheck() truncates
    // the input to the length of the command word (it is a prefix match), so
    // "--msgid" reaches "msg" first and would silently be executed as "--msg on".
    //
    // Raw Serial.printf, not DEBUG_MSG: DO_DEBUG 0 compiles every DEBUG_MSG away,
    // and this has to answer on a normal build.
    if(commandCheck(msg_text+2, (char*)"msgid") == 0)
    {
        Serial.printf("[SETST];counters;msgid;%d\n", meshcom_settings.node_msgid);

        if(ble)
        {
            snprintf(print_buff, sizeof(print_buff), "--msgid %d\n", meshcom_settings.node_msgid);
            addBLECommandBack(print_buff);
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"msg") == 0)
    {
        printlndeb("msg on");

        bPosDisplay=false;
        
        meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFFFB;

        if(ble)
        {
            addBLECommandBack((char*)"--msg on");
        }

        save_settings();

        return;
    }
    

    else
    if(commandCheck(msg_text+2, (char*)"display on") == 0)
    {
        bDisplayOff=false;
        bDisplayIsOff=false;
        bPosDisplay=true;

        meshcom_settings.node_sset = (meshcom_settings.node_sset & 0xFFFD) | 0x0004;   // both off + set bDisplyOff

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();

        sendDisplayHead(false);

        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        // TM-33 (b) / upstream #690: sendDisplayHead() is the U8g2 path and a
        // no-op on the T-Deck -- the command never touched the TFT. Now it
        // wakes the panel; keys and touch keep waking it as before.
        tft_on();
        #endif
    }
    else
    if(commandCheck(msg_text+2, (char*)"display off") == 0)
    {
        bDisplayOff=true;
        bDisplayIsOff=true;
        
        meshcom_settings.node_sset |= 0x0002;   // both off + set bDisplyOff

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();

        pageHold = 0;   // P-0384: a browse click holds the page for 5 s; --display off must not wait for it

        sendDisplayHead(false);

        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        tft_off();      // TM-33 (b): backlight off + panel sleep, like the 30 s timeout
        #endif

        #if defined(HAS_TFT)
        // #1182: sendDisplayHead() returns early while pageHold > 0 or bSetDisplay is set
        // and never reaches the "#C" path -- darken the backlight here as well.
        tftBacklight();
        #endif
    }
    else
    if(commandCheck(msg_text+2, (char*)"deepsleep") == 0)
    {
        // NB: vEXT_CTRL (dead, no variant defines the lowercase macro) and the
        // BOARD_HELTEC/_V3/_V4 Vext-off block that used to live here have moved
        // into esp32EnterDeepSleep() (src/esp32/esp32_sleep.cpp), which the
        // generic ESP32 branch below now calls. GPS_SWITCH stays here: it also
        // has to fire on the WP_DISP (Vision Master E213) branch just below,
        // which is out of scope for this pass and must not change.
        applinkCloseEx(1001, "deepsleep", 0, NULL, NULL);   // AppLink: bye; wake is by button, no known duration

        #if defined(GPS_SWITCH)
            digitalWrite(GPS_SWITCH, LOW);   // externes GPS im deepsleep ausschalten, Flashwerte aber für wakeup bestehen lassen
        #endif

        #if defined(NRF52_SERIES)
            // Issue 962 (docs/issue-962-deepsleep-verdict.md, section 6.4):
            // real nRF52 System OFF for all three nRF52 boards (RAK4631,
            // Heltec T114, T-Echo). Replaces the old T114-only bDEEP_SLEEP
            // toggle (soft-off, needed a second --deepsleep call to "wake")
            // and the RAK4631 no-op (this command did nothing at all for
            // it). See src/nrf52/nrf52_sleep.cpp for the sequence; wake is a
            // button press, USB plug-in, or RESET -- not a second
            // --deepsleep call.
            extern void nrf52EnterDeepSleep();
            nrf52EnterDeepSleep();
        #else
            #if defined(WP_DISP)
            beepSleep();           // NOTIFY-01: power-off tones first, while VEXT still feeds the beeper; waits until played
            // GRAU-FIX (v.a. Akku-leer-Pfad): Bei fast leerem Akku konkurriert der energiehungrige
            // E-Ink-Voll-Refresh (OTP-Waveform) mit dem noch laufenden SX1262-RX (~mehrere mA) um die
            // schwache Akkuspannung -> der interne Display-Boost schwingt nicht an, der Refresh wird
            // grau. Daher den LoRa-Chip ZUERST schlafen legen und der Akkuspannung kurz Zeit zum
            // Erholen geben (beim manuellen Deepsleep mit voller Spannung schadet der Vorlauf nicht).
            Platform::loraToSleep();
            delay(200);   // LiPo erholt sich nach Lastwegnahme
            // E-Ink vor dem Schlafen sichtbar loeschen (sonst bleibt das letzte Bild stehen und
            // der Deepsleep ist am bistabilen Panel nicht erkennbar). #992.
            wpShowDeepSleep();
            // PRG-Button (GPIO0, active LOW) als Aufweckquelle armieren. Ohne Wakeup-Quelle
            // schlaeft der ESP32-S3 nach dem Deepsleep bis zum Power-Cycle/RESET - das bistabile
            // E-Ink bliebe scheinbar fuer immer eingefroren. Mit ext1 weckt ein Tastendruck.
            // Wakeup-Quelle(n): immer GPIO0 (PRG/BOOT) + der TATSAECHLICH konfigurierte
            // Bedien-Button (iButtonPin; E213 = GPIO21 aus node_button_pin, WP = GPIO0). Beide
            // active LOW. Ohne den Bedien-Button wuerde ein per Long-Press (USER-Taste) ausgeloester
            // Deepsleep an genau dieser Taste NICHT mehr aufwecken. iButtonPin 0..21 = RTC-faehiger
            // GPIO (ESP32-S3 ext1); 99 = kein Button -> nur GPIO0.
            uint64_t wake_mask = (1ULL << 0);
            if (iButtonPin < 22) wake_mask |= (1ULL << iButtonPin);
            // Per Long-Press ausgeloest ist die Taste hier noch gedrueckt (attachLongPressStart);
            // ein ANY_LOW-Wake auf einem bereits LOW liegenden Pin feuert sofort. Bisher hat nur
            // der E-Ink-Refresh oben die Zeit bis zum Loslassen ueberbrueckt -- jetzt explizit.
            esp32WaitButtonRelease();
            esp_sleep_enable_ext1_wakeup(wake_mask, ESP_EXT1_WAKEUP_ANY_LOW);
            // Schlafstrom senken. Kurzes Settle, damit der E-Ink-Voll-Refresh aus wpShowDeepSleep()
            // sicher fertig ist, dann prepareToSleep(): SX1262 -> SLEEP (sonst Dauer-RX ~5 mA),
            // VEXT (Display-/LoRa-Versorgung) aus, LoRa-Pins hochohmig -> Ziel ~18 uA. Ohne das
            // entlaedt der "Deepsleep" den Akku weiter. WP und E213 nutzen dieselbe Sequenz.
            delay(100);
            Platform::prepareToSleep();
            #endif
            #if defined(WP_DISP)
            #if defined(REMOTE_LED_PIN)
            remoteLedForceOff();   // RM `led on` must not outlive the node
            #endif
            boardLedForceOff();    // LED-12: the heartbeat flasher goes dark too
            loopCrumbClear();   // INS-05: deliberate sleep, RTC memory survives it -- cleared last,
                                // after the button wait and e-ink refresh that could still trip the WDT
            esp_deep_sleep_start();
            #else
            // Issue 962 / Option A: every other ESP32 board -- radio to
            // sleep, display off, PMU LoRa/GPS rails off, button wake
            // armed, then esp_deep_sleep_start(). See esp32_sleep.cpp.
            esp32EnterDeepSleep();
            #endif
        #endif

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"contrast ") == 0)
    {
        #if !defined(BOARD_E290) && !defined(BOARD_WIRELESS_PAPER) && !defined(BOARD_E213) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_HELTEC_T114) && !defined(BOARD_T_ECHO) && !defined(BOARD_T5_EPAPER) && !defined(BOARD_T_DECK_PRO) && !defined(BOARD_T_CONNECT_PRO)
        int contrast_value = atoi(msg_text + 11);  // "--" + "contrast " = 2 + 9 = 11
        if(contrast_value <= 0) contrast_value = 1;
        if(contrast_value > 255) contrast_value = 255;

        meshcom_settings.node_contrast = contrast_value;

        save_settings();
        
        #endif

        #if defined(BOARD_TRACKER)
        printfdeb("[DISP]...Contrast set to %d\n", contrast_value);

        if(ble)
        {
            char response[40];
            snprintf(response, sizeof(response), "Contrast set to %d", contrast_value);
            addBLECommandBack(response);
        }
        
        #elif !defined(BOARD_E290) && !defined(BOARD_WIRELESS_PAPER) && !defined(BOARD_E213) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_TRACKER) && !defined(BOARD_HELTEC_T114) && !defined(BOARD_T_ECHO) && !defined(BOARD_T5_EPAPER) && !defined(BOARD_T_DECK_PRO) && !defined(BOARD_T_CONNECT_PRO)
        if(u8g2 != NULL)
        {
            u8g2->setContrast(contrast_value);
            printfdeb("[DISP]...Contrast set to %d\n", contrast_value);

            if(ble)
            {
                char response[40];
                snprintf(response, sizeof(response), "Contrast set to %d", contrast_value);
                addBLECommandBack(response);
            }
        }
        else
        {
            printfdeb("[DISP]...Display not initialized");
        }
        #else
        printfdeb("[DISP]...Contrast not supported on this display");
        #endif

        bReturn = true;
    }
    #ifdef HEAP_TEST
    else
    if(commandCheck(msg_text+2, (char*)"spiffs reset") == 0)
    {
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        printlndeb("...SPIFFS format start");
        SPIFFS.format();
        printlndeb("...SPIFFS format done");
        #else
        printlndeb("[DISP]...SPIFFS  not supported on this hardware");
        #endif

        bReturn = true;
    }
    #endif
    #ifndef BOARD_T_DECK_PRO
    else
    if(commandCheck(msg_text+2, (char*)"button gpio ") == 0)
    {
        int ibt = meshcom_settings.node_button_pin;

        if(!cmdArgInt(msg_text+14, &meshcom_settings.node_button_pin))
            meshcom_settings.node_button_pin = -1;   // LIVE-HAZ-01: not a number -> the range check below refuses and restores

        if(meshcom_settings.node_button_pin < 0 || meshcom_settings.node_button_pin > 99)
        {
            printlndeb("Wrong BUTTON GPIO PIN only >= 0 and <= 99");
            
            meshcom_settings.node_button_pin = ibt;

            return;
        }

        #if defined(NRF52_SERIES)
        if(meshcom_settings.node_button_pin != 0 && mcPinReservedNrf52840(meshcom_settings.node_button_pin))
        {
            printlndeb("BUTTON GPIO refused: reserved on nRF52 (32 kHz crystal or reset)");

            meshcom_settings.node_button_pin = ibt;

            return;
        }
        #endif

        if(pinSetterRefuses(PIN_FN_BUTTON, "button", meshcom_settings.node_button_pin))
        {
            meshcom_settings.node_button_pin = ibt;

            return;
        }

        gpioFnWins(PIN_FN_BUTTON);

        save_settings();

        if(ble)
        {
            bSensSetting=true;
        }

        bReturn = true;

        // GPIO-02: OneButton reads iButtonPin once at boot; the running button stays on its pin,
        // the new pin applies after a restart (/pinassign shows restart=1).
        printlndeb("BUTTON GPIO stored, restart needed to apply");
    }
    #endif
    else
    #if defined(ANALOG_PIN)
    if(commandCheck(msg_text+2, (char*)"analog gpio ") == 0)
    {
        int iap = meshcom_settings.node_analog_pin;

        if(!cmdArgInt(msg_text+14, &meshcom_settings.node_analog_pin))
            meshcom_settings.node_analog_pin = -1;   // LIVE-HAZ-01: not a number -> the range check below refuses and restores

        if(meshcom_settings.node_analog_pin <= 0 || meshcom_settings.node_analog_pin >= 99)
        {
            printfdeb("Wrong ANALOG GPIO PIN only > 0 and < 99");
            
            meshcom_settings.node_analog_pin = iap;

            return;
        }

        #if defined(NRF52_SERIES)
        if(mcPinReservedNrf52840(meshcom_settings.node_analog_pin))
        {
            printfdeb("ANALOG GPIO refused: reserved on nRF52 (32 kHz crystal or reset)");

            meshcom_settings.node_analog_pin = iap;

            return;
        }
        #endif

        if(pinSetterRefuses(PIN_FN_ANALOG, "analog", meshcom_settings.node_analog_pin))
        {
            meshcom_settings.node_analog_pin = iap;

            return;
        }

        gpioFnWins(PIN_FN_ANALOG);

        save_settings();

        if(ble)
        {
            bAnalogSetting=true;
        }

        bReturn = true;

        initAnalogPin();
    }
    else
    if(commandCheck(msg_text+2, (char*)"analog factor ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+16, &dVar);

        if(!bArgOk) { cmdArgNotNumber("analog factor", msg_text+16); return; }


        //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

        meshcom_settings.node_analog_faktor=dVar;

        save_settings();

        if(ble)
        {
            bAnalogSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"analog alpha ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+15, &dVar);

        if(!bArgOk) { cmdArgNotNumber("analog alpha", msg_text+15); return; }


        //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

        meshcom_settings.node_analog_alpha=dVar;

        save_settings();

        if(ble)
        {
            bAnalogSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"analog slope ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+15, &dVar);

        if(!bArgOk) { cmdArgNotNumber("analog slope", msg_text+15); return; }

        if(dVar < 0 || dVar >= 10.)
        {
            printfdeb("ADCSlope only between 0 and 9.999");
            return ;
        }

        meshcom_settings.node_analog_slope=dVar;

        save_settings();

        if(ble)
        {
            bAnalogSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"analog offset ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+16, &dVar);

        if(!bArgOk) { cmdArgNotNumber("analog offset", msg_text+16); return; }

        if(dVar < 0 || dVar >= 1000.0)
        {
            printfdeb("ADCOffset only between 0 and 999 [mV]");
            return ;
        }

        meshcom_settings.node_analog_offset=dVar;

        save_settings();

        if(ble)
        {
            bAnalogSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"analog atten ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+15, &dVar);

        if(!bArgOk) { cmdArgNotNumber("analog atten", msg_text+15); return; }

        if(dVar < 0 || dVar > 3)
        {
            printfdeb("ADCAttenuator only between 0 and 3");
            return ;
        }

        analogSetAttenuation(adc_attenuation_t(dVar));  // [OE3WAS] setzen
        meshcom_settings.node_analog_atten=dVar;

        save_settings();

        if(ble)
        {
            bAnalogSetting=true;
        }

        bReturn = true;
    }
    else
    #endif

    #if defined (ENABLE_INA226)
    if(commandCheck(msg_text+2, (char*)"shunt ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+8, &dVar);

        if(!bArgOk) { cmdArgNotNumber("shunt", msg_text+8); return; }

        //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

        if(!ina226cal::shuntInRange((float)dVar))
        {
            printfdeb("INA226 Rs (shunt) %.3f .. %.3f Ω\n", ina226cal::kMinShuntOhm, ina226cal::kMaxShuntOhm);
            return;
        }

        meshcom_settings.node_shunt=dVar;

        // INA226-CAL-01: the shunt is hardware and wins; lower imax so imax * shunt <= 81.9 mV,
        // otherwise the chip stays uncalibrated and reads 0 mA
        if(!ina226cal::pairOk(meshcom_settings.node_imax, meshcom_settings.node_shunt))
        {
            meshcom_settings.node_imax = ina226cal::effectiveImax(meshcom_settings.node_imax, meshcom_settings.node_shunt);
            printfdeb("INA226 imax lowered to %.2f A to fit R(shunt) %.3f Ω\n", meshcom_settings.node_imax, meshcom_settings.node_shunt);
        }

        save_settings();

        if(bINA226ON)
            setupINA226();

        if(ble)
        {
            bSensSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"imax ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+7, &dVar);

        if(!bArgOk) { cmdArgNotNumber("imax", msg_text+7); return; }

        //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

        // INA226-CAL-01: imax * shunt must stay <= 81.9 mV for the configured shunt
        float imaxLim = ina226cal::imaxLimit(meshcom_settings.node_shunt);
        if(!ina226cal::pairOk((float)dVar, meshcom_settings.node_shunt))
        {
            printfdeb("INA226 maxCurrent %.2f .. %.2f A for R(shunt) %.3f Ω\n", ina226cal::kMinImaxA, imaxLim, meshcom_settings.node_shunt);
            return;
        }

        meshcom_settings.node_imax=dVar;

        save_settings();

        if(bINA226ON)
            setupINA226();

        if(ble)
        {
            bSensSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"isamp ") == 0)
    {
        bArgOk = cmdArgIntBase(msg_text+8, 0, &iVar);   // "%i" is auto-base

        if(!bArgOk) { cmdArgNotNumber("isamp", msg_text+8); return; }

        //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

        if(iVar < 0 || iVar > 7)
        {
            printfdeb("INA226 Samples 0...7\n");
            return;
        }

        meshcom_settings.node_isamp=iVar;

        save_settings();

        if(ble)
        {
            bSensSetting=true;
        }

        bReturn = true;
    }
    else
    #endif
    if(commandCheck(msg_text+2, (char*)"batt factor ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+14, &dVar);

        if(!bArgOk) { cmdArgNotNumber("batt factor", msg_text+14); return; }


        //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

        meshcom_settings.node_analog_batt_faktor=dVar;

        fBattFaktor = dVar;

        save_settings();

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"track on") == 0)
    {
        bDisplayTrack=true;

        // TRK-01: Warnhinweis bei jeder Bedienung ausgeben, auch wenn Track schon an war
        printfdeb(TRACK_WARNING_SERIAL "\n");

        if(meshcom_settings.node_pingcall[0] != 0x00)
        {
            printfdeb("[PING]...warning: ping is now suppressed while TRACK mode is active\n");
        }

        track_to_meshcom_timer=0;   // damit auch alle 5 minuten zu MeshCom gesendet wird wenn TRACK ON

        meshcom_settings.node_sset |= 0x0020;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"track off") == 0)
    {
        bDisplayTrack=false;

        meshcom_settings.node_sset &= ~0x0020;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        posinfo_interval = POSINFO_INTERVAL;

        save_settings();

        sendDisplayHead(true);
    }
    else
    #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    if(commandCheck(msg_text+2, (char*)"gps off") == 0)
    {
        gpsDetected = false;
        
        bGPSON=false;
        
        init_loop_function();

        WZ_GPS_Deactivate();    // GPS off, as the variant's configuration.h describes (no-op log on boards without a switch)
        
        meshcom_settings.node_sset &= ~0x0040;

        bDisplayTrack=false;
        
        meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFFDF;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        posinfo_interval = POSINFO_INTERVAL;

        save_settings();
    }
    if(commandCheck(msg_text+2, (char*)"gps autosymbol") == 0)
    {
        bGPSAutosymbol = true;
        
        meshcom_settings.node_sset3 |= 0x1000;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"gps fixsymbol") == 0)
    {
        bGPSAutosymbol = false;

        meshcom_settings.node_sset3 &= ~0x1000;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();
    }
    else
    #ifndef BOARD_T_DECK_PRO
    if(commandCheck(msg_text+2, (char*)"gps reset") == 0)
    {
        WZ_GPS_Reset();    // GPS power cycle / reset pulse as the variant describes it

        gpsInitDone = false;

        // A-9 ist hier WIDERLEGT und braucht kein bReturn: der Zweig kehrt
        // sofort zurueck und erreicht den bReturn-Konsumenten am Ende von
        // commandAction() gar nicht erst. Ein "wrong command" kann also nicht
        // entstehen -- auf Hardware gegengeprueft, das Log enthaelt keines.
        // Ein bReturn = true waere hier ein toter Store.
        //
        // Was bleibt: ueber BLE gibt dieser Zweig keine Rueckmeldung, weil er
        // kein addBLECommandBack() ruft. Auf der seriellen Konsole ist die
        // GPS-Init-Ausgabe die Rueckmeldung. Welcher Text an die App gehen
        // soll, ist eine Produktentscheidung und nicht Teil einer
        // Aufraeumwelle.
        return;
    }
    else
    #endif
    #endif
    if(commandCheck(msg_text+2, (char*)"bleshort") == 0)
    {
        if(ble)
        {
            addBLECommandBack((char*)"--bleshort");
        }

        bBLElong=false;
        
        meshcom_settings.node_sset = meshcom_settings.node_sset & 0xF7FF;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, false); // 5 Sekunden
        #endif

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"blelong") == 0)
    {
        if(ble)
        {
            addBLECommandBack((char*)"--blelong");
        }

        bBLElong=true;
        
        meshcom_settings.node_sset |= 0x0800;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, false); // 5 Sekunden
        #endif

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"save") == 0)
    {
        save_settings();

        return;
    }
    else

    #if defined(ENABLE_BMX280)
    if(commandCheck(msg_text+2, (char*)"bmp on") == 0)
    {
        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        // BMx280 and BME680 share same addresses - only one can be used
        if(bBME680ON)
        {
            printfdeb("BME680 and BMx280 can't be used together!");
        }
        else
        {
            bBMPON = true;
            bBMEON = false;
            bmx_found = false;
            
            meshcom_settings.node_sset |= 0x0080;
            meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFEFF;   // BME280 off

            save_settings();

            #if defined(ENABLE_BMX280)
                setupBMX280(false);
            #endif
        }
    }
    else
    if(commandCheck(msg_text+2, (char*)"bme on") == 0)
    {
        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        // BMx280 and BME680 share same addresses - only one can be used
        if(bBME680ON)
        {
            printfdeb("BME680 and BMx280 can't be used together!");
        }
        else
        {
            bBMPON = false;
            bBMEON = true;
            bmx_found = false;
            
            meshcom_settings.node_sset |= 0x0100;
            meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFF7F;   // BMP280 off

            save_settings();

            #if defined(ENABLE_BMX280)
                setupBMX280(false);
            #endif
        }
    }
    else
    if(commandCheck(msg_text+2, (char*)"680 on") == 0)
    {
        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        // BMx280 and BME680 share same addresses - only one can be used
        if(bBMPON || bBMEON)
        {
            printfdeb("BME680 and BMP or BME can't be used together!");
        }
        else
        {
            bBME680ON=true;
            bme680_found=false;

            meshcom_settings.node_sset2 |= 0x0004;

            save_settings();

            #if defined(ENABLE_BMX680)
                setupBME680();
            #endif
        }
    }
    else
    if(commandCheck(msg_text+2, (char*)"811 on") == 0)
    {
        bMCU811ON=true;
        mcu811_found=false;
        
        meshcom_settings.node_sset2 |= 0x0008;

        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        save_settings();

        #if defined(ENABLE_MC811)
            setupMCU811();
        #endif
    }
    else
    #endif

    #if defined(ENABLE_BMP390)
    if(commandCheck(msg_text+2, (char*)"390 on") == 0)
    {
        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        bBMP3ON = true;
        bmp3_found = false;
        
        meshcom_settings.node_sset3 |= 0x0010;

        save_settings();

        #if defined(ENABLE_BMP390)
            setupBMP390(false);
        #endif
    }
    else
    #endif



    if(commandCheck(msg_text+2, (char*)"bmx off") == 0 || commandCheck(msg_text+2, (char*)"bme off") == 0 || commandCheck(msg_text+2, (char*)"bmp off") == 0)
    {
        bBMPON=false;
        bBMEON=false;
        bBMP3ON=false;
        bmx_found=false;
        bmp3_found=false;
        
        meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFE7F;   // BME280/BMP280 off
        meshcom_settings.node_sset3 &= ~0x0010;   // BMP390 off (only bit 0x0010; 0x8000 NOPMOTHER and the upper bits stay)

        // N-28: "--bmx" ist das Sammelkommando, und die Hilfe sagt seit jeher
        // "--bmx BME/BMP/680 off". Der BME680 wurde davon aber nie erfasst.
        // Folge: wer der Hilfe folgte und danach "--bme on" gab, bekam
        // "BME680 and BMx280 can't be used together!" und stand ohne Sensor da.
        // Nur das Sammelkommando raeumt mit auf -- "--bme off" und "--bmp off"
        // meinen weiterhin genau ihren Chip. Kollateralschaden gibt es keinen:
        // BME680 und BMx280 teilen sich die Adressen und koennen ohnehin nie
        // gleichzeitig aktiv sein.
        if(commandCheck(msg_text+2, (char*)"bmx off") == 0)
        {
            bBME680ON = false;
            bme680_found = false;
            meshcom_settings.node_sset2 &= ~0x0004;   // BME680 off
        }

        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        save_settings();
    }
    // TBEAM1W-UVLO-01: --lowbattsleep on|off, low-battery deep sleep (src/batt_uvlo.h). Persisted (ESP32 NVS key
    // node_lbsleep). Boards without BAT_UVLO_SUPPORT in their variant (and nRF52) answer "not supported".
    else
    if(commandCheck(msg_text+2, (char*)"lowbattsleep ") == 0)
    {
    #if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
        char ltok[4] = {0};
        char lextra[4] = {0};
        const int ln = sscanf(msg_text+15, "%3s %3s", ltok, lextra);
        if(ln == 1 && strcasecmp(ltok, "on") == 0)
            meshcom_settings.node_lowbattsleep = 1;
        else
        if(ln == 1 && strcasecmp(ltok, "off") == 0)
            meshcom_settings.node_lowbattsleep = 0;
        else
        {
            printfdeb("lowbattsleep: use on or off\n");
            return;
        }
        printfdeb("\nlowbattsleep:%s\n", meshcom_settings.node_lowbattsleep ? "on" : "off");
        bReturn = true;
        save_settings();
    #else
        printfdeb("lowbattsleep not supported on this board\n");
        return;
    #endif
    }
    // GPIO-01 Part B: --gpiocontrol / --gpio. Every board answers; only ESP32 has the code (nRF52: "not on this board").
    else
    if(commandCheck(msg_text+2, (char*)"gpiocontrol ") == 0)
    {
    #if defined(ESP32)
        const char *ga = msg_text+14;
        // exact tokens like --gpio: "on" | "off", nothing after ("on foo", "onx" are refused)
        char ctok[4] = {0};
        char cextra[4] = {0};
        const int gn = sscanf(ga, "%3s %3s", ctok, cextra);
        if(gn == 1 && strcasecmp(ctok, "on") == 0)
        {
            meshcom_settings.node_gpioctl = 1;
            gpioCtlSetMaster(true);
        }
        else
        if(gn == 1 && strcasecmp(ctok, "off") == 0)
        {
            meshcom_settings.node_gpioctl = 0;
            gpioCtlSetMaster(false);
        }
        else
        {
            printfdeb("gpiocontrol: use on or off\n");
            return;
        }
        printfdeb("\ngpiocontrol:%s\n", meshcom_settings.node_gpioctl ? "on" : "off");
        bReturn = true;
        save_settings();
    #else
        printfdeb("gpio control: not on this board\n");
        return;
    #endif
    }
    else
    if(commandCheck(msg_text+2, (char*)"gpio ") == 0)
    {
    #if defined(ESP32)
        const char *ga = msg_text+7;
        bReturn = true;
        // exact tokens: "list" | "<n> on|off|in|release", nothing after (no "listen", "13on", trailing garbage)
        char gtok[12] = {0};
        char gop[10] = {0};
        char gextra[4] = {0};
        const int gn = sscanf(ga, "%11s %9s %3s", gtok, gop, gextra);
        if(gn == 1 && strcasecmp(gtok, "list") == 0)
        {
            GpioPinRow rows[8];
            const size_t n = gpioCtlSnapshot(rows, 8);
            printfdeb("gpio control: %s\n", gpioCtlMaster() ? "on" : "off");
            if(n == 0) printfdeb("gpio: no pin offered on this board\n");
            for(size_t i = 0; i < n; i++)
            {
                if(rows[i].level < 0) printfdeb("gpio %i %s %s -\n", (int)rows[i].pin, pinClassName((PinClass)rows[i].cls), gpioDirName((GpioDir)rows[i].dir));
                else printfdeb("gpio %i %s %s %i\n", (int)rows[i].pin, pinClassName((PinClass)rows[i].cls), gpioDirName((GpioDir)rows[i].dir), (int)rows[i].level);
            }
            return;
        }
        bool gdigits = gtok[0] != 0 && strlen(gtok) <= 3;
        for(const char *d = gtok; *d && gdigits; d++)
            if(*d < '0' || *d > '9') gdigits = false;
        if(gn != 2 || !gdigits)
        {
            printfdeb("gpio: use list, <n> on/off/in/release\n");
            return;
        }
        const int gpin = atoi(gtok);
        GpioOp op;
        if(strcasecmp(gop, "on") == 0) op = GPIO_OP_ON;
        else if(strcasecmp(gop, "off") == 0) op = GPIO_OP_OFF;
        else if(strcasecmp(gop, "in") == 0) op = GPIO_OP_IN;
        else if(strcasecmp(gop, "release") == 0) op = GPIO_OP_RELEASE;
        else { printfdeb("gpio: use list, <n> on/off/in/release\n"); return; }
        PinClass why = PIN_FORBIDDEN;
        int lvl = -1;
        const GpioRes gr = gpioCtlCommand(gpin, op, &why, &lvl);
        if(gr == GPIO_REFUSED_MASTER) printfdeb("gpio %i refused: master off\n", gpin);
        else if(gr == GPIO_REFUSED_CLASS) printfdeb("gpio %i refused: %s\n", gpin, pinClassName(why));
        else if(gr == GPIO_NOT_HELD) printfdeb("gpio %i not held\n", gpin);
        else if(op == GPIO_OP_IN) printfdeb("gpio %i in: %i\n", gpin, lvl);
        else printfdeb("gpio %i %s\n", gpin, gop);
    #else
        printfdeb("gpio control: not on this board\n");
    #endif
    }
    // WX-01 (upstream #999): outside the OneWire block, so every board answers
    else
    if(commandCheck(msg_text+2, (char*)"windpin ") == 0)
    {
    #if defined(ENABLE_WIND)
        int newPin = meshcom_settings.node_wind_pin;
        CmdSetResult setres = cmdStoreInt(msg_text+10, &newPin, 0.0, 48.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("windpin", msg_text+10); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("windpin %i out of range (0..48), ignored\n", iVar);
            return;
        }

        if(pinSetterRefuses(PIN_FN_WIND, "windpin", newPin))
            return;

        meshcom_settings.node_wind_pin = newPin;

        gpioFnWins(PIN_FN_WIND);

        if(ble)
        {
            bSensSetting = true;
        }

        printfdeb("\nwindpin:%i\n", meshcom_settings.node_wind_pin);

        bReturn = true;

        save_settings();

        if(bWINDON)
        {
            windEnd();
            if(meshcom_settings.node_wind_pin != 0)
                windBegin(meshcom_settings.node_wind_pin);
        }
    #else
        // WX-01: wind and UV exist on ESP32 boards with the sensor code only
        printfdeb("windpin not supported on this board\n");
        return;
    #endif
    }
    else
    if(commandCheck(msg_text+2, (char*)"windcal ") == 0)
    {
    #if defined(ENABLE_WIND)
        CmdSetResult setres = cmdStoreFloat(msg_text+10, &meshcom_settings.node_wind_cal, 0.1, 100.0, &fVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("windcal", msg_text+10); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("windcal %.2f out of range (0.1..100 km/h per Hz), ignored\n", fVar);
            return;
        }

        if(ble)
        {
            bSensSetting = true;
        }

        printfdeb("\nwindcal:%.2f km/h per Hz\n", meshcom_settings.node_wind_cal);

        bReturn = true;

        save_settings();
    #else
        // WX-01: wind and UV exist on ESP32 boards with the sensor code only
        printfdeb("windcal not supported on this board\n");
        return;
    #endif
    }
    // MCFW-WX1: APRS-IS weather over Wi-Fi (ESP32 only). The passcode is stored but never echoed.
    #if defined(ESP32)
    else
    if(commandMatchesBare(msg_text+2, "aprswx"))   // bare status only: "aprswx on/off" are TG_BRETURN toggle rows (#1288)
    {
        char wxc[16];
        bool callok = aprsIsWxCall(wxc, sizeof(wxc), meshcom_settings.node_aprswxcall, meshcom_settings.node_call);
        printfdeb("\naprswx:%s int:%i min call:%s server:%s:%i pass:%s\n", bAPRSWX ? "on" : "off", meshcom_settings.node_aprswxint,
                  callok ? wxc : "(not set: --aprswxcall CALL-SSID)", meshcom_settings.node_aprsisserver, meshcom_settings.node_aprsisport,
                  meshcom_settings.node_aprsispass[0] ? "***" : "(none: server drops reports)");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprswxfields") == 0)
    {
        // WEBUI-EXT-APRSWX B.5: which values go into the report; no argument shows the state
        const char *arg = msg_text+14;
        while(*arg == ' ') arg++;
        if(arg[0] == 0x00)
        {
            char cur[APRSWX_FIELDS_BUF];
            aprsWxFieldsToString(aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld), cur, sizeof(cur));
            printfdeb("\naprswxfields:%s\n", cur);
            return;
        }
        size_t n = strlen(arg);
        while(n > 0 && arg[n-1] == ' ') n--;
        char list[64];
        if(n >= sizeof(list))
        {
            cmdRefuse("aprswxfields refused: %s\n", APRSWX_WHY_LONG);
            return;
        }
        memcpy(list, arg, n);
        list[n] = 0x00;

        uint8_t fmask = 0;
        char canon[APRSWX_FIELDS_BUF];
        const char *fwhy = NULL;
        if(!aprsWxFieldsParse(list, &fmask, canon, sizeof(canon), &fwhy))
        {
            cmdRefuse("aprswxfields refused: %s\n", fwhy);
            return;
        }
        snprintf(meshcom_settings.node_aprswxfld, sizeof(meshcom_settings.node_aprswxfld), "%s", canon);
        printfdeb("\naprswxfields:%s\n", canon);
        bReturn = true;
        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprswxint ") == 0)
    {
        int newInt = meshcom_settings.node_aprswxint;
        CmdSetResult setres = cmdStoreInt(msg_text+12, &newInt, 5.0, 1440.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("aprswxint", msg_text+12); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("aprswxint %i out of range (5..1440 min), ignored\n", iVar);
            return;
        }

        meshcom_settings.node_aprswxint = newInt;
        printfdeb("\naprswxint:%i min\n", newInt);
        bReturn = true;
        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprswxcall ") == 0)
    {
        // "-" (or nothing) clears it; aprswx then refuses to start a cycle (skip:nocall)
        const char *arg = msg_text+13;
        while(*arg == ' ') arg++;

        if(arg[0] == 0x00 || strcmp(arg, "-") == 0)
        {
            meshcom_settings.node_aprswxcall[0] = 0x00;
        }
        else
        {
            size_t n = strlen(arg);
            while(n > 0 && arg[n-1] == ' ') n--;

            // Review finding 1: only a call that survives the APRS-IS header ("CALL>APRS,TCPIP*:") is stored
            char wxc[16];
            if(n == 0 || n >= sizeof(meshcom_settings.node_aprswxcall) || n >= sizeof(wxc))
            {
                printfdeb("aprswxcall: 1..9 characters (CALL or CALL-SSID), ignored\n");
                return;
            }
            for(size_t i = 0; i < n; i++)
                wxc[i] = (char)toupper((unsigned char)arg[i]);
            wxc[n] = 0x00;

            if(!aprsIsCallValid(wxc))
            {
                printfdeb("aprswxcall: letters/digits only, 1..6 plus optional -SSID (1..2), ignored\n");
                return;
            }
            if(strcmp(wxc, meshcom_settings.node_call) == 0)
            {
                printfdeb("aprswxcall: must differ from the node call %s (the MeshCom server already reports that call), ignored\n", meshcom_settings.node_call);
                return;
            }
            memcpy(meshcom_settings.node_aprswxcall, wxc, n + 1);
        }

        printfdeb("\naprswxcall:%s\n", meshcom_settings.node_aprswxcall[0] ? meshcom_settings.node_aprswxcall : "(not set)");
        bReturn = true;
        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprsis server ") == 0)
    {
        const char *arg = msg_text+16;
        while(*arg == ' ') arg++;
        size_t n = strlen(arg);
        while(n > 0 && arg[n-1] == ' ') n--;

        if(n == 0 || n >= sizeof(meshcom_settings.node_aprsisserver) || memchr(arg, ' ', n) != NULL)
        {
            printfdeb("aprsis server: 1..39 characters, no spaces\n");
            return;
        }
        memcpy(meshcom_settings.node_aprsisserver, arg, n);
        meshcom_settings.node_aprsisserver[n] = 0x00;

        printfdeb("\naprsis server:%s\n", meshcom_settings.node_aprsisserver);
        bReturn = true;
        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprsis port ") == 0)
    {
        int newPort = meshcom_settings.node_aprsisport;
        CmdSetResult setres = cmdStoreInt(msg_text+14, &newPort, 1.0, 65535.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("aprsis port", msg_text+14); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("aprsis port %i out of range (1..65535), ignored\n", iVar);
            return;
        }

        meshcom_settings.node_aprsisport = newPort;
        printfdeb("\naprsis port:%i\n", newPort);
        bReturn = true;
        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprsis pass ") == 0)
    {
        // digits, optionally a leading '-' ("-1" = receive only); never echoed or logged
        const char *arg = msg_text+14;
        while(*arg == ' ') arg++;
        size_t n = strlen(arg);
        while(n > 0 && arg[n-1] == ' ') n--;

        bool ok = n > 0 && n < sizeof(meshcom_settings.node_aprsispass);
        for(size_t i = 0; ok && i < n; i++)
            ok = isdigit((unsigned char)arg[i]) || (i == 0 && arg[i] == '-' && n > 1);

        if(!ok)
        {
            printfdeb("aprsis pass: expected the numeric APRS-IS passcode (max 15 characters)\n");
            return;
        }
        memcpy(meshcom_settings.node_aprsispass, arg, n);
        meshcom_settings.node_aprsispass[n] = 0x00;

        printfdeb("\naprsis pass:***\n");
        bReturn = true;
        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"sendaprswx") == 0)
    {
        const char *awWhy = aprsWxRefuseNow();
        if(awWhy != NULL)
        {
            printfdeb("--sendaprswx refused: %s\n", awWhy);
            return;
        }
        if(aprsWxSendNow())
            printfdeb("aprswx: sending\n");
        return;
    }
    #else
    // Not a commandCheck() rung on purpose (toggle_table_lint.py ignores #if guards)
    else
    if(commandMatches(msg_text+2, "aprswx on") || commandMatches(msg_text+2, "aprswx off") || commandMatches(msg_text+2, "aprswx")
       || commandMatches(msg_text+2, "sendaprswx") || commandMatches(msg_text+2, "aprsis server ")
       || commandMatches(msg_text+2, "aprsis port ") || commandMatches(msg_text+2, "aprsis pass ")
       || commandMatches(msg_text+2, "aprswxint ") || commandMatches(msg_text+2, "aprswxcall ") || commandMatches(msg_text+2, "aprswxfields"))
    {
        printfdeb("aprswx not supported on this board\n");
        return;
    }
    #endif
    #if !defined(ENABLE_WIND)
    // Not a commandCheck() rung on purpose: toggle_table_lint.py ignores #if guards, and the
    // COMMAND_TOGGLES rows for this command exist only when the sensor code is built, so the
    // rows and this answer never compile into the same image.
    else
    if(commandMatches(msg_text+2, "wind on") || commandMatches(msg_text+2, "wind off"))
    {
        printfdeb("wind not supported on this board\n");
        return;
    }
    #endif
    #if !defined(ENABLE_LTR390)
    // Not a commandCheck() rung on purpose: toggle_table_lint.py ignores #if guards, and the
    // COMMAND_TOGGLES rows for this command exist only when the sensor code is built, so the
    // rows and this answer never compile into the same image.
    else
    if(commandMatches(msg_text+2, "uv on") || commandMatches(msg_text+2, "uv off"))
    {
        printfdeb("uv not supported on this board\n");
        return;
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"tempswap on") == 0 || commandCheck(msg_text+2, (char*)"tempswap off") == 0)
    {
        // TEMP-SWAP-01: main sensor temperature as outdoor /O=, DS18B20 as indoor /T= (every board)
        meshcom_settings.node_temp_swap = (commandCheck(msg_text+2, (char*)"tempswap on") == 0) ? 1 : 0;

        if(ble)
        {
            bSensSetting = true;
        }

        printfdeb("\ntempswap: %s\n", meshcom_settings.node_temp_swap ? "on" : "off");

        bReturn = true;

        save_settings();
    }
#ifdef OneWire_GPIO
    else
    if(commandCheck(msg_text+2, (char*)"onewire on") == 0)
    {
        bONEWIRE=true;
        one_found=false;
        dht_found=false;

        gpioFnWins(PIN_FN_ONEWIRE);

        meshcom_settings.node_sset2 |= 0x0001;

        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        save_settings();

        if(bONEWIRE)
        {
            init_onewire_ds18();
            init_onewire_dht();
        }
    }
    else
    if(commandCheck(msg_text+2, (char*)"onewire off") == 0)
    {
        bONEWIRE=false;
        one_found=false;
        dht_found=false;
        dht_probe_left = 0;   // DHT-PROBE-01: no probe while one-wire is off
        
        meshcom_settings.node_sset2 &= ~0x0001;

        if(ble)
        {
            bSensSetting = true;
        }

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"onewire gpio ") == 0)
    {
        const int iowold = meshcom_settings.node_owgpio;
        CmdSetResult setres = cmdStoreInt(msg_text+15, &meshcom_settings.node_owgpio, 0.0, 99.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("onewire gpio", msg_text+15); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("onewire gpio %i out of range (0..99), ignored\n", iVar);
            return;
        }

        // Pin 2 is used for powering peripherals on RAK4630
        #ifdef BOARD_RAK4630
        if(meshcom_settings.node_owgpio <= 2)
        {
            printfdeb("GPIO 0-2 not supported on RAK4630 (reserved)");
            meshcom_settings.node_owgpio = iowold;
            return;
        }
        #endif

        if(pinSetterRefuses(PIN_FN_ONEWIRE, "onewire", meshcom_settings.node_owgpio))
        {
            meshcom_settings.node_owgpio = iowold;
            return;
        }

        gpioFnWins(PIN_FN_ONEWIRE);

        if(ble)
        {
            bSensSetting = true;
        }

        printfdeb("\nonewire gpio:%i\n", meshcom_settings.node_owgpio);

        bReturn = true;

        save_settings();

        if(bONEWIRE)
        {
            init_onewire_ds18();
            init_onewire_dht();
        }
    }
    else
    if(commandCheck(msg_text+2, (char*)"dht ") == 0)
    {
        // SENS-04: DHT type, 11 or 22; anything else is refused and the stored value stays.
        int idht = 0;
        CmdSetResult setres = cmdStoreInt(msg_text+6, &idht, 0.0, 99.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("dht", msg_text+6); return; }

        if(setres == CMD_SET_RANGE || !dht_type_valid(idht))
        {
            cmdRefuse("dht type must be 11 or 22, ignored\n");
            return;
        }

        meshcom_settings.node_dht_type = idht;

        if(ble)
        {
            bSensSetting = true;
        }

        printfdeb("\ndht type:%i\n", meshcom_settings.node_dht_type);

        bReturn = true;

        save_settings();

        if(bONEWIRE)
        {
            init_onewire_dht();
        }
    }
#endif
    #if defined (ENABLE_BMX280)
    else
    if(commandCheck(msg_text+2, (char*)"setpress") == 0)
    {
        // GPS-04/F9: nicht direkt schreiben -- baroBaseRelatch() zieht JEDE
        // vorhandene Basishoehe nach (BMx280 und BME680), der direkte Griff
        // auf fBaseAltidude liess die des BME680 stehen.
        // ALT-QNH wave 6: re-anchors on the current altitude; the base pressure is reset inside the relatch
        // (bmxBaseSet/bme680BaseSet) and re-anchored on the next read.
        if(altKnown(nodeAltNow()))
        {
            baroBaseRelatch((float)nodeAltNow());
            printfdeb("\nBase altitude re-anchored at %i m, base pressure follows on the next reading\n", nodeAltNow());
        }
        else
            printfdeb("\nAltitude not set, base not changed (set it with --setalt)\n");

        if(ble)
        {
            addBLECommandBack((char*)msg_text);
        }

        return;
    }
    #endif
    else
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    // TD-19: the keyboard lock (SYM+K on the T-Deck keyboard) gates touch and
    // keyboard delivery to LVGL and stops both from waking the panel, while
    // the trackball keeps working -- from the outside that looks like dead
    // touch plus a "crashed" dark screen. The flag persists in flash and was
    // only clearable on the keyboard itself; this gives a serial/BLE/2323
    // recovery path. tft_on()/tft_off() mirror the keyboard toggle
    // (tdeck_main.cpp keypad_read, SYM+K).
    if(commandCheck(msg_text+2, (char*)"keylock on") == 0)
    {
        meshcom_settings.node_keyboardlock = true;
        tft_off();
        save_settings();
        printlndeb("...KEYLOCK on");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"keylock off") == 0)
    {
        meshcom_settings.node_keyboardlock = false;
        tft_on();
        save_settings();
        printlndeb("...KEYLOCK off");
        return;
    }
    else
    #endif
    if(commandCheck(msg_text+2, (char*)"gateway pos") == 0)
    {
        bGATEWAY_NOPOS=false;
        
        meshcom_settings.node_sset2 = meshcom_settings.node_sset2 & 0xFFFFFEFF;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"gateway nopos") == 0)
    {
        bGATEWAY_NOPOS=true;
        
        meshcom_settings.node_sset2 |= 0x0100;

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();
    }
#if INSTRUMENT_ENABLED
    // BULK-PR-01 Q4: the lab gateway setter is instrumentation only; a stored LB still resolves.
    else
    if(commandCheck(msg_text+2, (char*)"gateway lab ") == 0)
    {
        // F1: lab hub for DK5EN-98 instrumentation. host or IPv4, optional :port.
        char _labhost[sizeof(meshcom_settings.node_gwlab)];
        bool _labip = false;
        uint8_t _labipv[4];
        uint16_t _labport = 0;
        char _labarg[sizeof(meshcom_settings.node_gwlab)];
        snprintf(_labarg, sizeof(_labarg), "%s", msg_text+14);

        if(!gwParseLab(_labarg, _labhost, sizeof(_labhost), &_labip, _labipv, &_labport)
           || strlen(msg_text+14) >= sizeof(meshcom_settings.node_gwlab))
        {
            printfdeb("\nGateway lab fault <%s> use host, a.b.c.d or host:port\n", msg_text+14);
            return;
        }

        snprintf(meshcom_settings.node_gwlab, sizeof(meshcom_settings.node_gwlab), "%s", _labarg);
        snprintf(meshcom_settings.node_gwsrv, sizeof(meshcom_settings.node_gwsrv), "%s", GW_LAB_CODE);

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();

        if(bGATEWAY)
        {
            #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
            printfdeb("Gateway lab %s. ", meshcom_settings.node_gwlab);
            armAutoReboot(5000, true); // 5 Sekunden
            #endif
        }
    }
#endif
    else
    if(commandCheck(msg_text+2, (char*)"gateway srv ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+14);

        String strCtry = _owner_c;
        strCtry.toUpperCase();

        char _gwcodes[8][3];
        int _gwn = gwCodes(_gwcodes, 8);
        bool _gwok = false;
        for(int _gi = 0; _gi < _gwn; _gi++)
        {
            if(strCtry == _gwcodes[_gi])
                _gwok = true;
        }

        if(!_gwok)
        {
            char _gwl[24];
            gwCodesList(_gwl, sizeof(_gwl), ',');
            printfdeb("\nGateway-Server fault <%s> please only %s\n", strCtry.c_str(), _gwl);
            return;
        }

        snprintf(meshcom_settings.node_gwsrv, sizeof(meshcom_settings.node_gwsrv), "%s", strCtry.c_str());

        if(ble)
        {
            bNodeSetting=true;
        }

        bReturn = true;

        save_settings();

        if(bGATEWAY)
        {
            #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
            armAutoReboot(5000, true); // 5 Sekunden
            #endif
        }
    }
    else
    #ifndef DISABLE_NET_CONSOLE
    if(commandCheck(msg_text+2, (char*)"netconsole on") == 0)
    {
        bNETCONSOLE=true;
        meshcom_settings.node_sset2 |= 0x1000;

        save_settings();
        if(ble)
            sendNodeSetting();

        snprintf(_owner_c, sizeof(_owner_c), "on (%s port 2323)", meshcom_settings.node_ip);
        printfdeb("...net console %s\n", _owner_c);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"netconsole off") == 0)
    {
        bNETCONSOLE=false;
        meshcom_settings.node_sset2 = meshcom_settings.node_sset2 & 0xFFFFEFFF;

        save_settings();
        if(ble)
            sendNodeSetting();

        printfdeb("...net console off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"netconsole") == 0)
    {
        // show current net console status; return early to prevent match against --tls... handler
        snprintf(_owner_c, sizeof(_owner_c), "on (%s port 2323)", meshcom_settings.node_ip);
        printfdeb("...net console is %s\n", bNETCONSOLE ? _owner_c : "off");
        return;
    }
    else
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    if(commandCheck(msg_text+2, (char*)"kiss on") == 0)
    {
        bKISS = true;
        meshcom_settings.node_sset4 |= 0x0010;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP on (%s port %d)\n", meshcom_settings.node_ip, KISS_TCP_PORT);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss off") == 0)
    {
        bKISS = false;
        meshcom_settings.node_sset4 &= ~0x0010;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss tx on") == 0)
    {
        bKISSTX = true;
        meshcom_settings.node_sset4 |= 0x0020;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP TX on\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss tx off") == 0)
    {
        bKISSTX = false;
        meshcom_settings.node_sset4 &= ~0x0020;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP TX off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss meta on") == 0)
    {
        bKISSMETA = true;
        meshcom_settings.node_sset4 |= 0x0040;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP RxMeta on\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss meta off") == 0)
    {
        bKISSMETA = false;
        meshcom_settings.node_sset4 &= ~0x0040;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP RxMeta off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss auth on") == 0)
    {
        // D6: without a node password the auth would not be enforced; refuse instead of a silent "on"
        if(meshcom_settings.node_passwd[0] == 0x00 || meshcom_settings.node_passwd[0] == ' ')
        {
            cmdRefuse("kiss auth on: set the node password first (--passwd)\n");
            return;
        }
        bKISSAUTH = true;
        meshcom_settings.node_sset4 |= 0x0080;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP auth on\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss auth off") == 0)
    {
        bKISSAUTH = false;
        meshcom_settings.node_sset4 &= ~0x0080;
        save_settings();
        if(ble)
            sendNodeSetting();
        printfdeb("...KISS/TCP auth off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"kiss") == 0)
    {
        printfdeb("...KISS/TCP is %s", bKISS ? "on" : "off");
        if(bKISS)
            printfdeb(" (%s port %d)", meshcom_settings.node_ip, KISS_TCP_PORT);
        printfdeb("  TX:%s  RxMeta:%s  Auth:%s\n", bKISSTX ? "on" : "off", bKISSMETA ? "on" : "off", bKISSAUTH ? "on" : "off");
        {
            // KISS-RATE-01 (P9): admission counters of the TX gate
            uint32_t kAcc = 0, kInt = 0, kBud = 0, kBusy = 0, kRetry = 0, kAir = 0;
            kissRateCounters(&kAcc, &kInt, &kBud, &kBusy, &kRetry, &kAir);
            printfdeb("...KISS TX gate accepted %u / refused: interval %u budget %u busy %u retry %u / airtime used %u ms\n",
                      (unsigned)kAcc, (unsigned)kInt, (unsigned)kBud, (unsigned)kBusy, (unsigned)kRetry, (unsigned)kAir);
        }
        return;
    }
    else
    #endif
    // AppLink: "applink on"/"applink off" first, the bare form (status) last. The web switch reaches
    // this through commandAction("--applink on|off"), so refusals and persistence are the same.
    // Boards without AppLink (T114, T-Echo: no WiFi, no Ethernet) answer "not available" (operator 2026-11-21).
    if(commandCheck(msg_text+2, (char*)"applink on") == 0)
    {
        const char *_alWhy = applinkOnRefusal();
        #if !defined(HAS_APPLINK)
        printfdeb("...%s\n", _alWhy);
        #else
        if(_alWhy != NULL)
        {
            printfdeb("...%s\n", _alWhy);
        }
        else
        {
            bAPPLINK = true;
            APPLINK_SSET_WORD(meshcom_settings) = applinkSettingWrite(APPLINK_SSET_WORD(meshcom_settings), true);
            save_settings();
            applinkApplySetting();
            if(ble)
                sendNodeSetting();
            printfdeb("...AppLink on (port 8002)\n");
        }
        if(ble)
            sendApplinkJson();
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"applink off") == 0)
    {
        #if !defined(HAS_APPLINK)
        printfdeb("...AppLink not available on this board\n");
        #else
        // A3: sent over AppLink itself, the session closes below; its JSON reply would wait in the ring for the next owner
        const bool _viaNet = phoneLinkOwnedBy(&g_phoneLink, PL_NET);
        bAPPLINK = false;
        APPLINK_SSET_WORD(meshcom_settings) = applinkSettingWrite(APPLINK_SSET_WORD(meshcom_settings), false);
        save_settings();
        applinkApplySetting();
        if(ble && !_viaNet)
            sendNodeSetting();
        printfdeb("...AppLink off\n");
        if(ble && !_viaNet)
            sendApplinkJson();
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"applink") == 0)
    {
        #if !defined(HAS_APPLINK)
        printfdeb("...AppLink not available on this board\n");
        #else
        char _alst[160];
        applinkStatus(_alst, sizeof(_alst));
        printfdeb("...%s\n", _alst);
        if(ble)
            sendApplinkJson();
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"webserver on") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        bReturn = true;
        #else
        #ifndef BOARD_RAK4630
        if(meshcom_settings.node_netmode == 0 && strlen(meshcom_settings.node_ssid) < 3)
        {
            printfdeb("Please set SSID first");
        }
        else
        #endif
        {
            bWEBSERVER=true;
            meshcom_settings.node_sset2 |= 0x0040;    // mask 0x0040

            bWIFIAP=false;
            meshcom_settings.node_sset2 &= ~0x0080;    // mask 0x0080

            if(ble)
            {
                bNodeSetting=true;
            }


            save_settings();
        }

        bReturn = true;
        #endif
    }
    else
    if(commandCheck(msg_text+2, (char*)"webpwd ") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        return;
        #endif
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+9);
        sVar = _owner_c;

        sVar.trim();

        if(sVar == "none")
            sVar = "";

        if(sVar.length() > sizeof(meshcom_settings.node_webpwd) - 1)
            sVar = sVar.substring(0, sizeof(meshcom_settings.node_webpwd) - 1);

        snprintf(meshcom_settings.node_webpwd, sizeof(meshcom_settings.node_webpwd), "%s", sVar.c_str());
        webAuthReset(); // WEB-AUTH-01: a new web password drops every session and nonce

        if(ble)
        {
            addBLECommandBack((char*)msg_text);
        }

        save_settings();

        // resend SN/SN1 so the app shows the new web password (WSPWD in SN1)
        if(ble)
        {
            sendNodeSetting();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"webtimer 0") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        return;
        #endif
        web_timer = 0;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setname ") == 0 || commandCheck(msg_text+2, (char*)"operatorname ") == 0)
    {
        if(commandCheck(msg_text+2, (char*)"operatorname ") == 0)
            cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+15);
        else
            cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+10);

        sVar = _owner_c;

        sVar.trim();

        if(sVar == "none")
            sVar = "";

        // node_name is split from the position comment on the LAST '#' in
        // the comment region (decodeAPRSPOS(), aprs_structures.h:pos_name)
        // -- a '#' inside the name itself would make that split ambiguous,
        // so strip it here, the only user-input write path (the web GUI
        // delegates to this same handler).
        sVar.replace("#", "");

        if(sVar.length() > RM_NAME_MAX)
            sVar = sVar.substring(0, RM_NAME_MAX);

        snprintf(meshcom_settings.node_name, sizeof(meshcom_settings.node_name), "%s", sVar.c_str());

        if(ble)
        {
            sendAPRSset();
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"extudp on") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        #else
        if((int)strlen(meshcom_settings.node_extern) < 7)
        {
            printfdeb("\nPlease set EXPUDP IP first\n");
        }
        #if defined(NRF52_SERIES)
        else if(bAPPLINK)
        {
            printfdeb("...RAK: --applink off first (4 Ethernet sockets)\n");
        }
        #endif
        else
        {
            bEXTUDP=true;

            meshcom_settings.node_sset = meshcom_settings.node_sset | 0x02000;   //

            if(ble)
            {
                bWifiSetting=true;
            }

            save_settings();
        }
        #endif

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"extudpip") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        return;
        #endif
        // max. 40 char
        msg_text[50]=0x00;

        // EXT-01: "--extudpip" with no argument used to read past the terminator
        // into stale buffer content ("EXT IP 5 t=219029" seen on the bench);
        // an argument-less call clears the field like "none".
        snprintf(meshcom_settings.node_extern, sizeof(meshcom_settings.node_extern), "%s", (strlen(msg_text) > 11) ? msg_text+11 : "none");

        if(is_equ(meshcom_settings.node_extern, "none"))
        {
            memset(meshcom_settings.node_extern, 0x00, sizeof(meshcom_settings.node_extern));
        }
        else
        {
            // EXT-03: no broadcast/multicast target (a 255.255.255.255 was seen in
            // the field: every heard frame went to the whole LAN); own IP as before
            ExtudpTargetVerdict tv = extudp_target_check(meshcom_settings.node_extern, meshcom_settings.node_ip, meshcom_settings.node_subnet);
            if(tv != EXTUDP_TARGET_OK)
            {
                printfdeb("\nEXTERNAL-IP:%s refused - %s\n", meshcom_settings.node_extern, extudp_target_reason(tv));
                snprintf(meshcom_settings.node_extern, sizeof(meshcom_settings.node_extern), "%s", "");
                extudpRequestPeerRefresh();   // EXT-PEER-01: the field is empty now, stop sending to the old peer
                return;
            }
        }

        if(ble)
        {
            bWifiSetting=true;
        }

        save_settings();

        extudpRequestPeerRefresh();   // EXT-PEER-01: socket task re-resolves apip, see extudp_functions.cpp

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"debug csv") == 0)
    {
        bDEBUGCSV=true;

        meshcom_settings.node_sset4 = meshcom_settings.node_sset4 | 0x0001;

        if(ble)
        {
            addBLECommandBack((char*)"--debug csv");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"debug man") == 0)
    {
        bDEBUGCSV=false;

        meshcom_settings.node_sset4 &= ~0x0001;

        if(ble)
        {
            addBLECommandBack((char*)"--debug man");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"debug en") == 0)
    {
        bDEBUGEN=true;

        meshcom_settings.node_sset4 = meshcom_settings.node_sset4 | 0x0002;

        if(ble)
        {
            addBLECommandBack((char*)"--debug en");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"debug de") == 0)
    {
        bDEBUGEN=false;

        meshcom_settings.node_sset4 &= ~0x0002;

        if(ble)
        {
            addBLECommandBack((char*)"--debug de");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"loradebug on") == 0)
    {
        bLORADEBUG=true;
        bDisplayInfo=true;
        bDisplayRetx=true;

        meshcom_settings.node_sset = meshcom_settings.node_sset | 0x0200;   //

        if(ble)
        {
            addBLECommandBack((char*)"--loradebug on");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"loradebug off") == 0)
    {
        bLORADEBUG=false;
        bDisplayInfo=false;
        bDisplayRetx=false;

        meshcom_settings.node_sset &= ~0x0200;   //

        if(ble)
        {
            addBLECommandBack((char*)"--loradebug off");
        }

        save_settings();

        
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"via ") == 0)
    {
        sVar = viaCanonical(String(msg_text+6));

        // max 39 chars
        // OE1KBC-24,OE1KFR-12

        // leer (auch "NONE") loescht (Web-GUI "setvia" mit geleertem Feld)
        if(sVar.length() == 0)
        {
            memset(meshcom_settings.node_via, 0x00, sizeof(meshcom_settings.node_via));
        }
        else
        {
            if(!checkViaList(sVar))
            {
                printfdeb("\n[ERR]..Via <%s> not valid\n", sVar.c_str());
                return;
            }

            snprintf(meshcom_settings.node_via, sizeof(meshcom_settings.node_via), "%s", sVar.c_str());
            meshcom_settings.node_via[39] = 0x00;
        }

        save_settings();

        if(ble)
            sendNodeSetting();

        return;
    }
    #if defined(SX126X_V3) || defined(SX1262_E290) || defined(SX1262X) || defined(SX126X) || \
        defined(SX1262_V3) || defined(USING_SX1262) || defined(BOARD_RAK4630)
    else
    if(commandCheck(msg_text+2, (char*)"setboostedgain on") == 0)
    {
        bBOOSTEDGAIN = true;

        meshcom_settings.node_sset2 |=  0x0800;

        if(ble)
        {
             bInfo=true;
        }
 
        bReturn = true;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, true); // 5 Sekunden
        #endif

    }
    else
    if(commandCheck(msg_text+2, (char*)"setboostedgain off") == 0)
    {
        bBOOSTEDGAIN = false;

         meshcom_settings.node_sset2 &= ~0x0800;

        if(ble)
        {
             bInfo=true;
        }
 
        bReturn = true;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, true); // 5 Sekunden
        #endif
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"wxdebug on") == 0)
    {
        bWXDEBUG=true;

        meshcom_settings.node_sset3 = meshcom_settings.node_sset3 | 0x0200;

        printfdeb("[CMD] wxdebug on");

        if(ble)
        {
            addBLECommandBack((char*)"--wxdebug on");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"wxdebug off") == 0)
    {
        bWXDEBUG=false;

        meshcom_settings.node_sset3 &= ~0x0200;

        printfdeb("[CMD] wxdebug off");

        if(ble)
        {
            addBLECommandBack((char*)"--wxdebug off");
        }

        save_settings();

        return;
    }
    else
    // GPS-11: --gpsfilter on|off, runtime only (not saved); a change resets the filter
    if(commandCheck(msg_text+2, (char*)"gpsfilter on") == 0 || commandCheck(msg_text+2, (char*)"gpsfilter off") == 0)
    {
        bool bOn = (commandCheck(msg_text+2, (char*)"gpsfilter on") == 0);

        gpsPosFilterSetEnabled(bOn);

        #ifdef ENABLE_GPS
        printfdeb("--gpsfilter %s (not saved)\n", bOn ? "on" : "off");
        #else
        // RAK4631 (ENABLE_RAK_GPS) and T-Deck Pro read GPS outside WZ_GPS_Loop(): no position filter yet
        printfdeb("--gpsfilter: no position filter on this board\n");
        #endif

        if(ble)
        {
            addBLECommandBack(bOn ? (char*)"--gpsfilter on" : (char*)"--gpsfilter off");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"gpsdebug 2") == 0 || commandCheck(msg_text+2, (char*)"gpsdebug on") == 0)
    {
        iGPSDEBUG=2;
        meshcom_settings.node_gpsdebug = 2;

        if(ble)
        {
            addBLECommandBack((char*)"--gpsdebug on");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"gpsdebug 0") == 0 || commandCheck(msg_text+2, (char*)"gpsdebug off") == 0)
    {
        iGPSDEBUG=0;
        meshcom_settings.node_gpsdebug = 0;

        if(ble)
        {
            addBLECommandBack((char*)"--gpsdebug off");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"gpsdebug ") == 0)
    {
        int iGpsDbgNew = 0;
        if(!cmdArgInt(msg_text+11, &iGpsDbgNew))   // LIVE-HAZ-01: not a number -> unchanged
        {
            printlndeb("Wrong GPSDEBUG value");

            return;
        }

        iGPSDEBUG = iGpsDbgNew;
        meshcom_settings.node_gpsdebug = iGPSDEBUG;

        if(ble)
        {
            addBLECommandBack((char*)"--gpsdebug on");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setublox ") == 0)
    {
        if(memcmp(msg_text+11, "on", 2) == 0)
        {
            bGPSUBLOX = true;
            meshcom_settings.node_sset3 |= 0x2000;
        }
        else
        {
            bGPSUBLOX = false;
            meshcom_settings.node_sset3 &= ~0x2000;
        }
        

        save_settings();

        return;
    }

    if(commandCheck(msg_text+2, (char*)"setl76k ") == 0)
    {
        if(memcmp(msg_text+10, "on", 2) == 0)
        {
            bGPSL76K = true;
            meshcom_settings.node_sset3 |= 0x4000;
        }
        else
        {
            bGPSL76K = false;
            meshcom_settings.node_sset3 &= ~0x4000;
        }

        save_settings();

        return;
    }

#if defined(ENABLE_SOFTSER)
    else
    if(commandCheck(msg_text+2, (char*)"softserdebug off") == 0)
    {
        bSOFTSERDEBUG=false;

        meshcom_settings.node_sset3 &= ~0x0100;

        if(ble)
        {
            addBLECommandBack((char*)"-softserdebug off");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softserread off") == 0)
    {
        bSOFTSERREAD=false;

        meshcom_settings.node_sset2 &= ~0x0200;

        if(ble)
        {
            addBLECommandBack((char*)"-softserread off");
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser send") == 0)
    {
        // "--softser send" without argument: msg_text+15 would lie past the terminator
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), strlen(msg_text) > 15 ? msg_text+15 : "");

        sendSOFTSER(_owner_c);

        return;
    }
    else
    // Order here is no longer load-bearing (OPT-D3, closed by D2-10). It used to
    // be: commandCheck() was a prefix match, so "softser app" swallowed every
    // "softser app0" and iNextTelemetry=0 below never ran. Matching is exact-token
    // now -- the character after the name must end the token -- so "softser app"
    // does not match "softser app0" whatever the order. Left adjacent for reading.
    if(commandCheck(msg_text+2, (char*)"softser app0") == 0)
    {
        iNextTelemetry = 0;

        strSOFTSER_BUF="";

        bSOFTSER_APP = true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser app") == 0)
    {
        strSOFTSER_BUF="";

        bSOFTSER_APP = true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser baud ") == 0)
    {
        int iSsNew = 0;
        if(!cmdArgInt(msg_text+15, &iSsNew) || iSsNew < 0 || iSsNew > 1000000)   // LIVE-HAZ-01: range of config_json node_ss_bd
        {
            printlndeb("Wrong SOFTSER baud only >= 0 and <= 1000000");

            return;
        }

        meshcom_settings.node_ss_baud = iSsNew;

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser rxpin ") == 0)
    {
        int iSsNew = 0;
        if(!cmdArgInt(msg_text+16, &iSsNew) || iSsNew < 0 || iSsNew > 99)   // LIVE-HAZ-01: range of config_json node_ss_rx
        {
            printlndeb("Wrong SOFTSER rxpin only >= 0 and <= 99");

            return;
        }

        meshcom_settings.node_ss_rx_pin = iSsNew;

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser txpin ") == 0)
    {
        int iSsNew = 0;
        if(!cmdArgInt(msg_text+16, &iSsNew) || iSsNew < 0 || iSsNew > 99)   // LIVE-HAZ-01: range of config_json node_ss_tx
        {
            printlndeb("Wrong SOFTSER txpin only >= 0 and <= 99");

            return;
        }

        meshcom_settings.node_ss_tx_pin = iSsNew;

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser fixpegel ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        strSOFTSERAPP_FIXPEGEL=msg_text+19;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser fixpegel2 ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        strSOFTSERAPP_FIXPEGEL2=msg_text+20;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"softser fixtemp ") == 0)
    {
        // max. 40 char
        msg_text[22]=0x00;

        strSOFTSERAPP_FIXTEMP=msg_text+18;

        return;
    }
#endif

    else
    if(commandCheck(msg_text+2, (char*)"passwd ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+9);

        // RM GUI: strip trailing blanks as every key derivation does, then reject (never truncate) a password
        // that RM would silently ignore: leading blank, longer than 14, non-printable or non-ASCII.
        {
            size_t pwl = strlen(_owner_c);
            while(pwl > 0 && _owner_c[pwl - 1] == ' ')
                _owner_c[--pwl] = 0x00;

            if(strcmp(_owner_c, "none") != 0)
            {
                const RmPasswdProblem pwp = rmPasswordProblemN(_owner_c, pwl);
                if(pwp != RM_PW_OK)
                {
                    printfdeb("...passwd refused: %s\n", rmPasswordProblemText(pwp));
                    return;
                }
            }
        }

        nodePasswdApply(_owner_c);   // already validated above; "none" clears

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"passwd") == 0)
    {
        // --passwd without argument: show current status (never print the actual password)
        bool hasPasswd = (meshcom_settings.node_passwd[0] != 0x00 && meshcom_settings.node_passwd[0] != ' ');
        printfdeb("...passwd is %s\n", hasPasswd ? "SET" : "EMPTY (open access)");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"btcode ") == 0)
    {
        int new_bt_code = 0;
        if(!cmdArgInt(msg_text+9, &new_bt_code))   // LIVE-HAZ-01: garbage must not read as 0 = security off
        {
            printfdeb("Wrong BT Code only >= 100000 and <= 999999\n");
            return;
        }

        // 000000 disables BLE security — only allowed on an already-authenticated connection
        if(new_bt_code == 0)
        {
            // strtol reads "0abc" or "0x1E240" as 0 too: security off only for an argument of 1..6 zeros
            const char *z = msg_text+9;
            while(*z == ' ' || *z == '\t')
                z++;
            const size_t nz = strspn(z, "0");
            const char *ze = z + nz;
            while(*ze == ' ' || *ze == '\t' || *ze == '\r' || *ze == '\n')
                ze++;
            if(nz == 0 || nz > 6 || *ze != 0)
            {
                printfdeb("Wrong BT Code only >= 100000 and <= 999999\n");
                return;
            }

            printfdeb("BT Code reset to 000000 - BLE security disabled\n");

        }
        else if(new_bt_code < 100000 || new_bt_code > 999999)
        {
            printfdeb("Wrong BT Code only >= 100000 and <= 999999\n");
            return;
        }

        meshcom_settings.bt_code = new_bt_code;

        save_settings();

        if(ble)
        {
            bInfo=true;
        }

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"pos") == 0)
    {
        bPos=true;
        bShowPos=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"tempoff in ") == 0)
    {
        CmdSetResult setres = cmdStoreFloat(msg_text+13, &meshcom_settings.node_tempi_off, -50.0, 50.0, &fVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("tempoff in", msg_text+13); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("tempoff in %.1f out of range (-50..50 °C), ignored\n", fVar);
            return;
        }

        save_settings();

        if(ble)
        {
            bWeather=true;
        }
        else
            return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"tempoff out ") == 0)
    {
        CmdSetResult setres = cmdStoreFloat(msg_text+14, &meshcom_settings.node_tempo_off, -50.0, 50.0, &fVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("tempoff out", msg_text+14); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("tempoff out %.1f out of range (-50..50 °C), ignored\n", fVar);
            return;
        }

        save_settings();

        if(ble)
        {
            bWeather=true;
        }
        else
            return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"weather") == 0 || commandCheck(msg_text+2, (char*)"wx") == 0)
    {
        sensorRefreshNow(millis());   // SENS-07: fresh read before the report (rate-limited)
        bWeather=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"sendhey") == 0)
    {
        sendHeyShot();   // FL-02: 30 s floor on the command path, trickle keeps sendHey()

        if(ble)
        {
            addBLECommandBack((char*)"--posted");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"sendpos") == 0)
    {
        sendPosition(0x9999, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl);

        if(ble)
        {
            addBLECommandBack((char*)"--posted");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"sendtele") == 0)
    {
        sendPosition(0xEEEE, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl);

        if(ble)
        {
            addBLECommandBack((char*)"--posted");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"sendtrack") == 0)
    {
        sendPosition(0xFFFF, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl);

        if(ble)
        {
            addBLECommandBack((char*)"--posted");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"symid ") == 0)
    {
        _owner_c[0] = meshcom_settings.node_symid;

        meshcom_settings.node_symid=msg_text[8];

        bool bSymbolTable = false;
        if(meshcom_settings.node_symid == '/' || meshcom_settings.node_symid == '\\')
            bSymbolTable = true;
        else
        if(meshcom_settings.node_symid >= '0' && meshcom_settings.node_symid <= '9')
            bSymbolTable = true;
        else
        if(meshcom_settings.node_symid >= 'A' && meshcom_settings.node_symid <= 'Z')
            bSymbolTable = true;

        if(!bSymbolTable)
        {
            printfdeb("Symbol Table nur / \\ 0-9 A-Z");
            meshcom_settings.node_symid = _owner_c[0];
        }

        save_settings();

        if(ble)
            sendAPRSset();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"symcd ") == 0)
    {
        _owner_c[0] = meshcom_settings.node_symcd;

        meshcom_settings.node_symcd=msg_text[8];

        bool bSymbolCode = false;
        if(meshcom_settings.node_symcd >= '!' && meshcom_settings.node_symcd <= '}')
            bSymbolCode = true;

        if(!bSymbolCode)
        {
            printfdeb("Symbol Code nur >= ! && <= }");
            meshcom_settings.node_symcd = _owner_c[0];
        }

        save_settings();

        if(ble)
            sendAPRSset();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"atxt ") == 0 || commandCheck(msg_text+2, (char*)"aprscomment ") == 0)
    {
        if(commandCheck(msg_text+2, (char*)"aprscomment ") == 0)
            cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+14);
        else
            cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+7);

        sVar = _owner_c;

        sVar.trim();

        if(sVar == "none")
            sVar = "";

        // APRS-TXT-02: byte cap, but never inside a UTF-8 sequence
        if(sVar.length() > RM_ATXT_MAX)
            sVar = sVar.substring(0, charset_utf8_safe_truncate(sVar.c_str(), sVar.length(), RM_ATXT_MAX));

        snprintf(meshcom_settings.node_atxt, sizeof(meshcom_settings.node_atxt), "%s", sVar.c_str());

        // APRS-TXT-02 (D3 A): up to 39 bytes are stored, APRS_ATXT_WIRE_MAX go on air
        {
            char cwire[sizeof(meshcom_settings.node_atxt)];
            size_t icut = 0;
            charset_wire_field(meshcom_settings.node_atxt, cwire, sizeof(cwire), APRS_ATXT_WIRE_MAX, &icut);
            if(icut > 0)
                printfdeb("\n[ATXT] %u bytes stored, only the first %u bytes go on air\n", (unsigned)strlen(meshcom_settings.node_atxt), (unsigned)strlen(cwire));
        }

        if(ble)
        {
            sendAPRSset();
        }

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setcall ") == 0)
    {
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+10);
        
        sVar = _owner_c;
        sVar.trim();
        sVar.toUpperCase();

        if(!checkRegexCall(sVar))
        {
            printfdeb("\n[ERR]..Callsign <%s> not valid%s\n", sVar.c_str(), callRejectHint(sVar).c_str());
            return;
        }

        // "-01" ist dieselbe Station wie "-1", und "-0" dasselbe wie keine SSID.
        // Hier einmal geradeziehen, bevor es gespeichert wird und auf die Luft
        // geht. Ein Rufzeichen ohne SSID bleibt zulaessig.
        if(!normalizeOwnCall(sVar))
        {
            printfdeb("\n[ERR]..Callsign <%s> too long with SSID\n", sVar.c_str());
            return;
        }

        // Same callsign and shortname as already set: confirm it, but no flash write and no reboot.
        bool bSameCall = (strcmp(meshcom_settings.node_call, sVar.c_str()) == 0);

        snprintf(meshcom_settings.node_call, sizeof(meshcom_settings.node_call), "%s", sVar.c_str());


        String sShort = convertCallToShort(meshcom_settings.node_call);
        bSameCall = bSameCall && sShort.equals(meshcom_settings.node_short);
        snprintf(meshcom_settings.node_short, sizeof(meshcom_settings.node_short), "%.5s", sShort.c_str());

        printfdeb("Call:%s Short:%s set\n", meshcom_settings.node_call, meshcom_settings.node_short);

        if(bSameCall)
            return;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, false); // 15 Sekunden
        #endif
        
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setudpcall ") == 0)
    {
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+13);
        
        sVar = _owner_c;
        sVar.trim();
        sVar.toUpperCase();

        if(!checkRegexCall(sVar))
        {
            printfdeb("\n[ERR]..UDP-Callsign <%s> not valid%s\n", sVar.c_str(), callRejectHint(sVar).c_str());
            return;
        }

        snprintf(meshcom_settings.node_lora_call, sizeof(meshcom_settings.node_lora_call), "%s", sVar.c_str());


        printfdeb("UDP-Call:%s set\n", meshcom_settings.node_lora_call);

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"pingcall ") == 0)
    {
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), msg_text+11);
        
        sVar = _owner_c;
        sVar.trim();
        sVar.toUpperCase();

        if(sVar.compareTo("NONE") == 0)
        {
            sVar = "";

            printfdeb("Ping-Call cleared\n");
        }
        else
        {
            const PingTargetReason pingReason = pingTargetCheck(sVar.c_str(), meshcom_settings.node_call);
            if(pingReason != PING_TARGET_OK)
            {
                printfdeb("\n[ERR]..Ping-Callsign <%s> not valid (%s)\n", sVar.c_str(), pingTargetReasonText(pingReason));
                return;
            }
        }

        snprintf(meshcom_settings.node_pingcall, sizeof(meshcom_settings.node_pingcall), "%s", sVar.c_str());

         if(meshcom_settings.node_pingcall[0] == 0x00)
            meshcom_settings.node_pingtime = 0;
        else
        {
            if(meshcom_settings.node_pingtime == 0)
                meshcom_settings.node_pingtime = PING_INTERVAL;
        }

        if(bDisplayTrack && meshcom_settings.node_pingcall[0] != 0x00)
        {
            printfdeb("[PING]...warning: TRACK mode active, ping will not be sent (--track off to enable ping)\n");
        }

        save_settings();

        return;
    }
    else
    // POS-CFG-01 wave 3: --uvtag on|off = the UV index goes into the position frame as /S= (node_uvtag).
    if(commandCheck(msg_text+2, (char*)"uvtag on") == 0)
    {
        if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("S", true))
            return;
        meshcom_settings.node_uvtag = true;
        save_settings();
        printdeb("--uvtag on\n");
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"uvtag off") == 0)
    {
        if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("S", false))
            return;
        meshcom_settings.node_uvtag = false;
        save_settings();
        printdeb("--uvtag off\n");
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    // POS-PARM-01: --posparmkeep on|off = with --parm set the position frame keeps /B= /A= /N (node_posparmk).
    if(commandCheck(msg_text+2, (char*)"posparmkeep on") == 0)
    {
        meshcom_settings.node_posparmk = true;
        save_settings();
        printdeb("--posparmkeep on\n");
        if(posValsInUse(meshcom_settings.node_posvals))
            printdeb("posparmkeep: no effect on the builder frame, mandatory parts are always sent\n");
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"posparmkeep off") == 0)
    {
        meshcom_settings.node_posparmk = false;
        save_settings();
        printdeb("--posparmkeep off\n");
        if(posValsInUse(meshcom_settings.node_posvals))
            printdeb("posparmkeep: no effect on the builder frame, mandatory parts are always sent\n");
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    #if defined(ENABLE_INA226)
    // EXTUDP-STATUS-01 (decision 17 D2): --ina226 tx on|off = the INA226 values go into the position frame (node_inatx).
    // A plain bool setting, not a bit of the toggle table's flag words, so it is a rung of its own.
    if(commandCheck(msg_text+2, (char*)"ina226 tx on") == 0)
    {
        if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("UI", true))
            return;
        meshcom_settings.node_inatx = true;
        save_settings();
        printdeb("--ina226 tx on\n");
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"ina226 tx off") == 0)
    {
        if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("UI", false))
            return;
        meshcom_settings.node_inatx = false;
        save_settings();
        printdeb("--ina226 tx off\n");
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    #endif
    // POSFRAME-BUILDER: --posvalues <list>|none|off = the values of the position frame, in send order; alone it shows them.
    if(commandCheck(msg_text+2, (char*)"posvalues") == 0)
    {
        const char *_pva = msg_text + 11;
        while(*_pva == ' ')
            _pva++;

        char kw[POS_VALS_KW_MAX];
        size_t a = 0, nl = 0, g = 0;
        bool t = false;
        posBudgetInputs(&a, &nl, &g, &t);

        if(*_pva == 0)
        {
            const bool builder = posValsInUse(meshcom_settings.node_posvals);
            posValsToKw(meshcom_settings.node_posvals, kw, sizeof(kw));
            if(builder)
            {
                const PosBudget b = posBudgetCheck(meshcom_settings.node_posvals, a, nl, g, t, NULL);
                printfdeb("--posvalues %s (up to %d of %d bytes)\n", kw[0] ? kw : "none", b.maxTotal, POS_TEXT_BUDGET);
            }
            else
                printfdeb("--posvalues off (classic frame)\n");
            if(builder)
            {
                char left[POS_VALS_KW_MAX];
                posValsLeftOutKw(left, sizeof(left));
                if(left[0] != 0)
                    printfdeb("left out of the frame now: %s\n", left);
            }
            return;
        }

        char letters[16];
        char perr[48];
        if(!posValsParse(_pva, letters, sizeof(letters), perr, sizeof(perr)))
        {
            cmdRefuse("posvalues: %s, ignored\n", perr);
            return;
        }

        if(letters[0] == 0)
        {
            meshcom_settings.node_posvals[0] = 0;
            save_settings();
            printdeb("posvalues: off (classic frame)\n");
            if(ble)
                bSensSetting = true;
            return;
        }

        const PosBudget b = posBudgetCheck(letters, a, nl, g, t, NULL);
        if(b.over > 0)
        {
            char why[120];
            posBudgetReason(why, sizeof(why), b);
            cmdRefuse("posvalues: %s, ignored\n", why);
            return;
        }

        memcpy(meshcom_settings.node_posvals, letters, strlen(letters) + 1);
        save_settings();
        posValsToKw(letters, kw, sizeof(kw));
        printfdeb("posvalues: %s (letters %s, up to %d of %d bytes)\n", kw[0] ? kw : "none", letters, b.maxTotal, POS_TEXT_BUDGET);
        if(ble)
            bSensSetting = true;
        return;
    }
    else
    // WEB-UI-02 D2: --posprec exact|0.01|0.1|1|10 rounds the own position (pos_precision.h); alone it prints the current step.
    if(commandCheck(msg_text+2, (char*)"posprec") == 0)
    {
        const char *_ppa = msg_text + 9;
        while(*_ppa == ' ')
            _ppa++;

        if(*_ppa == 0)
        {
            const int cur = (meshcom_settings.node_pospre >= 0 && meshcom_settings.node_pospre < POSPRE_COUNT) ? meshcom_settings.node_pospre : 0;
            printfdeb("--posprec %s\n", POSPRE_NAMES[cur]);
            return;
        }

        int ppv = 0;
        if(!posPrecisionParse(_ppa, &ppv))
        {
            cmdRefuse("posprec <%s>: use exact|0.01|0.1|1|10\n", _ppa);
            return;
        }

        meshcom_settings.node_pospre = ppv;
        save_settings();
        printfdeb("--posprec %s\n", POSPRE_NAMES[ppv]);
        return;
    }
    else
    // RELAY-NOISE-HOLD-01 (decision 20 P8): --relaynoise on|off, default on; the state is in --info (RELAYNOISE).
    if(commandCheck(msg_text+2, (char*)"relaynoise on") == 0)
    {
        meshcom_settings.node_relaynoise = true;
        save_settings();
        printdeb("--relaynoise on\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"relaynoise off") == 0)
    {
        meshcom_settings.node_relaynoise = false;
        save_settings();
        printdeb("--relaynoise off\n");
        return;
    }
    else
    #if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
    // NOTIFY-01 (decision 12 V1-V12): --beep on|off|pin|pol|led|alarm|time|emgrp|test|clear. A change of on/off, pin,
    // polarity or LED re-applies the output at once (beepOutputApply(): a running alarm stops, the idle level is set).
    if(commandCheck(msg_text+2, (char*)"beep on") == 0)
    {
        meshcom_settings.node_beep = true;
        save_settings();
        beepOutputApply();
        printdeb("--beep on\n");
    #if defined(ESP32)
        if(meshcom_settings.node_beep_pin <= 0)
            printdeb("--beep on, but no pin set: use --beep pin <gpio>\n");
    #endif
        if(ble)
            sendNodeSetting();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep off") == 0)
    {
        meshcom_settings.node_beep = false;
        save_settings();
        beepOutputApply();
        printdeb("--beep off\n");
        if(ble)
            sendNodeSetting();
        return;
    }
    else
    #if defined(ESP32)
    if(commandCheck(msg_text+2, (char*)"beep pin ") == 0)
    {
        int newPin = meshcom_settings.node_beep_pin;
        CmdSetResult setres = cmdStoreInt(msg_text+11, &newPin, 0.0, 48.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep pin", msg_text+11); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("beep pin %i out of range (0..48), ignored\n", iVar);
            return;
        }

        if(pinSetterRefuses(PIN_FN_BUZZER, "beep pin", newPin))
            return;

        gpioFnWins(PIN_FN_BUZZER);

        meshcom_settings.node_beep_pin = newPin;
        save_settings();
        beepOutputApply();
        printfdeb("beep pin:%i\n", meshcom_settings.node_beep_pin);
        return;
    }
    else
    #endif
    #if defined(ESP32)
    if(commandCheck(msg_text+2, (char*)"beep led ") == 0)
    {
        int newPin = meshcom_settings.node_beep_led;
        CmdSetResult setres = cmdStoreInt(msg_text+11, &newPin, 0.0, 48.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep led", msg_text+11); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("beep led %i out of range (0..48), ignored\n", iVar);
            return;
        }

        if(pinSetterRefuses(PIN_FN_BEEPLED, "beep led", newPin))
            return;

        gpioFnWins(PIN_FN_BEEPLED);

        meshcom_settings.node_beep_led = newPin;
        save_settings();
        beepOutputApply();
        printfdeb("beep led:%i\n", meshcom_settings.node_beep_led);
        return;
    }
    else
    #endif
    #if defined(ESP32)
    if(commandCheck(msg_text+2, (char*)"beep pol ") == 0)
    {
        sVar = msg_text+11;
        sVar.trim();
        sVar.toLowerCase();

        if(sVar.compareTo("high") == 0)
            meshcom_settings.node_beep_pol = 0;
        else
        if(sVar.compareTo("low") == 0)
            meshcom_settings.node_beep_pol = 1;
        else
        {
            printdeb("--beep pol high|low\n");
            return;
        }

        save_settings();
        beepOutputApply();
        printfdeb("beep pol:%s\n", meshcom_settings.node_beep_pol ? "low" : "high");
        return;
    }
    else
    #endif
    if(commandCheck(msg_text+2, (char*)"beep alarm on") == 0)
    {
        meshcom_settings.node_beep_alarm = 1;
        save_settings();
        printdeb("--beep alarm on\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep alarm off") == 0)
    {
        meshcom_settings.node_beep_alarm = 0;
        save_settings();
        beepAlarmClear();   // a running alarm ends with the switch
        printdeb("--beep alarm off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep time ") == 0)
    {
        int newTime = meshcom_settings.node_beep_time;
        CmdSetResult setres = cmdStoreInt(msg_text+12, &newTime, 10.0, 3600.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep time", msg_text+12); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("beep time %i out of range (10..3600 s), ignored\n", iVar);
            return;
        }

        meshcom_settings.node_beep_time = newTime;
        save_settings();
        printfdeb("beep time:%i s\n", meshcom_settings.node_beep_time);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep emgrp ") == 0)
    {
        int newGrp = meshcom_settings.node_beep_emgrp;
        CmdSetResult setres = cmdStoreInt(msg_text+13, &newGrp, 0.0, 99999.0, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep emgrp", msg_text+13); return; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("beep emgrp %i out of range (0..99999), ignored\n", iVar);
            return;
        }

        meshcom_settings.node_beep_emgrp = newGrp;
        save_settings();
        printfdeb("beep emgrp:%i\n", meshcom_settings.node_beep_emgrp);
        if(newGrp != 0)
            printdeb("beep emgrp: group messages of that group raise the emergency alarm, also when --setgrp does not list it\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep test") == 0)
    {
        beepAlarmTest();   // one DM cycle with the own call, then one emergency cycle; works with the alarm off
        printdeb("--beep test\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep clear") == 0)
    {
        printdeb(beepAlarmClear() ? "--beep clear: alarm ended\n" : "--beep clear: no alarm running\n");
        return;
    }
    else
    // --beeptest <Hz> [ms]: one test tone on the beeper, to find out which pitches it plays well
    if(commandCheck(msg_text+2, (char*)"beeptest ") == 0)
    {
        int bf = 0, bd = 200;
        if(sscanf(msg_text+11, "%d %d", &bf, &bd) < 1 || bf < 100 || bf > 8000 || bd < 1 || bd > 2000)
        {
            printdeb("--beeptest <100..8000 Hz> [1..2000 ms]\n");
            return;
        }
        beepTone((uint16_t)bf, (uint16_t)bd);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"beep") == 0)
    {
        printfdeb("...BEEP %s / alarm %s / time %i s / emgrp %i\n", meshcom_settings.node_beep ? "on" : "off", meshcom_settings.node_beep_alarm ? "on" : "off", meshcom_settings.node_beep_time, meshcom_settings.node_beep_emgrp);
        return;
    }
    else
    #endif
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    // NOTIFY-01 P4: the T-Deck plays its sound file, --mute is its switch; the --beep family is not offered
    // (after the beeper block: both blocks never compile into one build, command_ladder_lint BOARD_EXCLUSIVE_GUARDS)
    if(commandCheck(msg_text+2, (char*)"beep") == 0)
    {
        printdeb("--beep: the T-Deck plays its sound file, use --mute\n");
        return;
    }
    else
    #endif
    if(commandCheck(msg_text+2, (char*)"pingtime ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+11, &iVar);

        if(!bArgOk) { cmdArgNotNumber("pingtime", msg_text+11); return; }

        // The main loop pings only at node_pingtime > 29, so 15..29 would be stored but never sent.
        meshcom_settings.node_pingtime = prodLockPingtimeValid(iVar) ? iVar : PING_INTERVAL;

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"ping start") == 0)
    {
        if(meshcom_settings.node_pingmax < 1)
        {
            meshcom_settings.node_pingmax = PING_MAX;
        }

        bReturn = true;

        meshcom_settings.node_pingcount = meshcom_settings.node_pingmax;
        bPingSend = false;   // PING-STOP-01: no stale in-flight ping -> no spurious PONG FAILED on the first tick

        if(bDisplayTrack)
        {
            printfdeb("[PING]...warning: TRACK mode active, ping will not be sent (--track off to enable ping)\n");
        }

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"ping stop") == 0)
    {
        meshcom_settings.node_pingcount = 0;
        bPingSend = false;   // PING-STOP-01

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"pingmax max") == 0)
    {
        meshcom_settings.node_pingmax = PING_MAX;   // was 100, above the PING_MAX upper bound of the setter

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"pingmax ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+10, &iVar);

        if(!bArgOk) { cmdArgNotNumber("pingmax", msg_text+10); return; }

        meshcom_settings.node_pingmax = (iVar < 1 || iVar > PING_MAX) ? PING_MAX : iVar;

        bReturn = true;

        save_settings();
    }
    else
    // Issues #1183/#1190: user MTU on every board (key node_ethmtu). On RAK it is applied as
    // MSS = MTU - 40 on the next listening socket (web_functions.cpp); elsewhere via the netif
    // MTU. Unlike --pingmax a bad value is rejected, not reset: a typo must not silently
    // change the path MTU. --ethmtu is the old name, kept as an alias with its own offset.
    if(commandCheck(msg_text+2, (char*)"mtu ") == 0 || commandCheck(msg_text+2, (char*)"ethmtu ") == 0)
    {
        const bool bMtuShort = (commandCheck(msg_text+2, (char*)"mtu ") == 0);
        const char *mtuArg = bMtuShort ? msg_text+6 : msg_text+9;
        const CmdSetResult res = cmdStoreInt(mtuArg, &meshcom_settings.node_ethmtu, 1280, 1500, &iVar);

        if(res == CMD_SET_NAN) { cmdArgNotNumber(bMtuShort ? "mtu" : "ethmtu", mtuArg); return; }

        if(res == CMD_SET_RANGE)
        {
            cmdRefuse("mtu %i not between 1280 and 1500, ignored\n", iVar);

            if(ble)
            {
                addBLECommandBack((char*)msg_text);
            }

            return;
        }

        printfdeb("set mtu to %i (MSS %i)\n", meshcom_settings.node_ethmtu, meshcom_settings.node_ethmtu - 40);

        #if defined(ESP32)
        // NMTU-01: live netifs take it now (new TCP connections); the event hooks
        // re-apply it on the next link-up.
        netif_mtu::applyConfiguredMtu(meshcom_settings.node_ethmtu);
        #endif

        if(ble)
        {
            bNodeSetting = true;
        }

        bReturn = true;

        save_settings();
    }
    else

#ifndef BOARD_RAK4630
    if(commandCheck(msg_text+2, (char*)"setssid ") == 0)
    {
        // max. 32 char
        msg_text[10+32]=0x00;

        cmdWifiCredSet(meshcom_settings.node_ssid, sizeof(meshcom_settings.node_ssid), msg_text+10);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        cmdWifiRebootCheck();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setpwd ") == 0)
    {
        // max. 63 char
        msg_text[63+9]=0x00;

        cmdWifiCredSet(meshcom_settings.node_pwd, sizeof(meshcom_settings.node_pwd), msg_text+9);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        cmdWifiRebootCheck();

        return;
    }
    else
    
    #if defined(HAS_ETHERNET)
        // --- network or wifi mode ---
        if(commandCheck(msg_text+2, (char*)"netmode wifi") == 0)
        {
            meshcom_settings.node_netmode = 0;

            printfdeb("[CMD] netmode -> WiFi");

            save_settings();

            armAutoReboot(5000, false);

            bReturn = true;
        }
        else
        if(commandCheck(msg_text+2, (char*)"netmode eth") == 0)
        {
            meshcom_settings.node_netmode = 1;

            printfdeb("[CMD] netmode -> Ethernet");
            //printfdeb("node_netmode=%d\n", meshcom_settings.node_netmode); // solo per debug

            save_settings();

            armAutoReboot(5000, false);

            bReturn = true;
        } 
        else

    #endif

    #if defined(RELAY_SWITCH)
        // --- network or wifi mode ---
        if(commandCheck(msg_text+2, (char*)"relay on") == 0)
        {
            meshcom_settings.node_relay = meshcom_settings.node_relay | 0x0001;

            pinMode(RELAY_SWITCH, OUTPUT);
            digitalWrite(RELAY_SWITCH, LOW);

            printfdeb("[CMD] relay on");

            save_settings();

            bReturn = true;
        }
        else
        if(commandCheck(msg_text+2, (char*)"relay off") == 0)
        {
            meshcom_settings.node_relay &= ~0x0001;   // mask 0x0001;

            pinMode(RELAY_SWITCH, OUTPUT);
            digitalWrite(RELAY_SWITCH, HIGH);

            printfdeb("[CMD] relay off");

            save_settings();

            bReturn = true;
        }
        else

    #endif

    if(commandCheck(msg_text+2, (char*)"wifiap on") == 0)
    {
        bWIFIAP=true;
        meshcom_settings.node_sset2  = meshcom_settings.node_sset2 | 0x0080;    // mask 0x0080

        bWEBSERVER=true;
        meshcom_settings.node_sset2  = meshcom_settings.node_sset2 | 0x0040;    // mask 0x0040

        bGATEWAY=false;
        meshcom_settings.node_sset &= ~0x1000;   // mask 0x1000
        heyGatewayChanged();                     // GW-02: neighbours learn HG->H now, same hook as tg_post_gateway

        if(ble)
        {
            bWifiSetting = true;
        }

        bReturn = true;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, true); // 5 Sekunden
        #endif
    }
    else
    if(commandCheck(msg_text+2, (char*)"wifiap off") == 0)
    {
        bWIFIAP=false;
        meshcom_settings.node_sset2 &= ~0x0080;    // mask 0x0080

        if(ble)
        {
            bWifiSetting = true;
        }

        bReturn = true;

        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, false); // 5 Sekunden
        #endif
    }
    else
#endif
#if defined(NRF52_NO_ETH)
    // The static IP set is read by the W5100S driver only; storing it here would just trigger
    // the auto-reboot below. The fields stay as they are so the settings layout is unchanged.
    if(commandMatches(msg_text+2, "setownip ") || commandMatches(msg_text+2, "setowndns ") ||
       commandMatches(msg_text+2, "setowngw ") || commandMatches(msg_text+2, "setownms ") ||
       commandMatches(msg_text+2, "setownntp "))
    {
        printfdeb(NRF52_NO_ETH_MSG);
        return;
    }
#endif
    if(commandCheck(msg_text+2, (char*)"setownip ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        snprintf(meshcom_settings.node_ownip, sizeof(meshcom_settings.node_ownip), "%s", msg_text+11);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        cmdOwnNetRebootCheck();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setowndns ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        snprintf(meshcom_settings.node_owndns, sizeof(meshcom_settings.node_owndns), "%s", msg_text+12);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        // Audit-Defekt 2 (Welle 1, Betreiberentscheidung 2026-09-12): --setowndns war das
        // EINZIGE der fuenf setown*-Kommandos ohne diesen Auto-Reboot -- setownip (:3975),
        // setowngw, setownms und setownntp haben ihn alle. Die Pruefung stand nur in einem
        // zweiten, unerreichbaren setowndns-Block weiter unten (commandCheck() ist ein
        // Praefix-Vergleich und kehrt beim ersten Treffer zurueck, der zweite Block lief
        // also nie). Dieser tote Block ist geloescht und die Pruefung hierher geholt, statt
        // die Asymmetrie mit ihm zu entsorgen. Der tote Block trug ausserdem msg_text+11
        // statt +12 -- das haette dem Wert ein Leerzeichen vorangestellt, "setowndns " belegt
        // die Indizes 2..11.
        cmdOwnNetRebootCheck();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setowngw ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        snprintf(meshcom_settings.node_owngw, sizeof(meshcom_settings.node_owngw), "%s", msg_text+11);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        cmdOwnNetRebootCheck();

        return;
    }
    if(commandCheck(msg_text+2, (char*)"setownms ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        snprintf(meshcom_settings.node_ownms, sizeof(meshcom_settings.node_ownms), "%s", msg_text+11);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        cmdOwnNetRebootCheck();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setownntp ") == 0)
    {
        // max. 40 char
        msg_text[50]=0x00;

        snprintf(meshcom_settings.node_ownntp, sizeof(meshcom_settings.node_ownntp), "%s", msg_text+12);

        if(ble)
        {
            bWifiSetting = true;
        }

        save_settings();

        cmdOwnNetRebootCheck();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"sethamnet on") == 0 || commandCheck(msg_text+2, (char*)"setinet off") == 0)
    {
        cmdSetHamnetOnly(1, ble, msg_text);

        bInfo=true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setinet on") == 0 || commandCheck(msg_text+2, (char*)"sethamnet off") == 0)
    {
        cmdSetHamnetOnly(3, ble, msg_text);

        bInfo=true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setnet auto") == 0 || commandCheck(msg_text+2, (char*)"setinet auto") == 0)
    {
        cmdSetHamnetOnly(2, ble, msg_text);

        bInfo=true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setnet inet") == 0)
    {
        cmdSetHamnetOnly(3, ble, msg_text);

        bInfo=true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setnet hamnet") == 0)
    {
        cmdSetHamnetOnly(1, ble, msg_text);

        bInfo=true;

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setnet") == 0)
    {
        const char *_nsa = msg_text + 8;
        while(*_nsa == ' ')
            _nsa++;

        if(*_nsa != 0)
            printfdeb("\n--setnet auto/inet/hamnet\n");
        else
            printfdeb("\nNetwork mode: %s (in use: %s)\n", gwModeText(), gwNetInUse());

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setlat ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+9, &dVar);

        if(!bArgOk) { cmdArgNotNumber("setlat", msg_text+9); return; }

        if(!nodeSetLat(dVar)) { cmdPosRange("setlat", "-90..90", msg_text, ble); return; }

        save_settings();
        
        bPos=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setlon ") == 0)
    {
        bArgOk = cmdArgDbl(msg_text+9, &dVar);

        if(!bArgOk) { cmdArgNotNumber("setlon", msg_text+9); return; }

        if(!nodeSetLon(dVar)) { cmdPosRange("setlon", "-180..180", msg_text, ble); return; }

        save_settings();
        
        bPos=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setalt ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+9, &iVar);

        if(!bArgOk) { cmdArgNotNumber("setalt", msg_text+9); return; }

        // GPS-03/F7: Ein Tippfehler darf die Hoehe nicht auf 0 klemmen -- das
        // hat frueher den Schaetzer auf 0 m geseedet UND die barometrische
        // Referenz auf 0 m nachgezogen. Unbrauchbare Eingabe wird verworfen.
        // ALT-QNH: negative altitudes are real (Dead Sea, below sea level); -1 clears ("not set", ALT_UNSET).
        if(iVar < -1000 || iVar > 40000)
        {
            printfdeb("alt out of range (-1000..40000 m, -1 = not set), ignored\n");

            if(ble)
            {
                addBLECommandBack((char*)msg_text);
            }

            return;
        }

        nodeSetAlt(iVar);

        if(altKnown(meshcom_settings.node_alt))
            printfdeb("set alt to %i m\n", meshcom_settings.node_alt);
        else
            printfdeb("alt cleared (not set)\n");

        save_settings();
        
        bPos=true;
    }
    #if defined(ENABLE_RTC)
    else
    if(commandCheck(msg_text+2, (char*)"setrtc ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+9);

        String rtcmsg = _owner_c;

        setRTCNow(rtcmsg);

        printlndeb("");
        printlndeb(getStringRTCNow());

        bPos=true;
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"io") == 0)
    {
        bIO=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setio clear") == 0)
    {
        meshcom_settings.node_mcp17io=0;
        meshcom_settings.node_mcp17out=0;
        meshcom_settings.node_mcp17in=0;

        for(int io=0;io<16;io++)
            memset(meshcom_settings.node_mcp17t[io], 0, 16);

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setout ") == 0)
    {
        iVar = 99;

        if(msg_text[9] == 'a' || msg_text[9] == 'b' || msg_text[9] == 'A' || msg_text[9] == 'B')
        {
            snprintf(_owner_c, sizeof(_owner_c), "%-1.1s", msg_text+10);
            if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01
                iVar = 99;
        }

        if(iVar >= 0 && iVar <= 7)
        {
            if(msg_text[9] == 'b' || msg_text[9] == 'B')
                iVar = iVar + 8;

            bool bSet = false;

            int mask = 0x0001 << iVar;

            //printfdeb("mask:%02X %02X meshcom_settings.node_mcp17io:%02X meshcom_settings.node_mcp17out:%04X\n", mask, (mask ^ 0xFFFF), meshcom_settings.node_mcp17io, meshcom_settings.node_mcp17out);

            if((meshcom_settings.node_mcp17io & mask) > 0)   // check PIN set to OUTPUT
            {
                snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+12);

                String strsep = _owner_c;
                
                strsep.toUpperCase();

                //printfdeb("strsep:%s\n", strsep.c_str());

                if(strsep.startsWith("HIGH") || strsep.startsWith("ON"))
                {
                    meshcom_settings.node_mcp17out = meshcom_settings.node_mcp17out | mask;

                    bSet = true;
                }
                else
                if(strsep.startsWith("LOW") || strsep.startsWith("OFF"))
                {
                    meshcom_settings.node_mcp17out = meshcom_settings.node_mcp17out & (mask ^ 0xFFFF);

                    bSet = true;
                }


                if(bSet)
                {
                    if(ble)
                    {
                        addBLECommandBack((char*)msg_text);
                    }

                    save_settings();

                    setupMCP23017();

                    delay(50);

                    loopMCP23017();
                }
        
                return;
            }
        }
    }
    else
    if(commandCheck(msg_text+2, (char*)"setio ") == 0)
    {
        iVar = 99;

        if(msg_text[8] == 'a' || msg_text[8] == 'b' || msg_text[8] == 'A' || msg_text[8] == 'B')
        {
            snprintf(_owner_c, sizeof(_owner_c), "%-1.1s", msg_text+9);
            if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01
                iVar = 99;
        }

        if(iVar >= 0 && iVar <= 7)
        {
            if(msg_text[8] == 'b' || msg_text[8] == 'B')
                iVar = iVar + 8;

            bool bSet = false;

            int mask = 0x0001 << iVar;

            snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+11);

            String strsep = _owner_c;
            
            strsep.toUpperCase();

            if(strsep.startsWith("IN"))
            {
                meshcom_settings.node_mcp17io = meshcom_settings.node_mcp17io & (mask ^ 0xFFFF);

                bSet = true;

                strsep = _owner_c;
                if(strsep.length() > 4)
                {
                    strsep = strsep.substring(3);
                    strsep.trim();

                    if(strsep.length() > 16)
                        strsep = strsep.substring(0, 15);

                    snprintf(meshcom_settings.node_mcp17t[iVar], sizeof(meshcom_settings.node_mcp17t[iVar]), "%s", strsep.c_str());
                }
            }
            else
            if(strsep.startsWith("OUT"))
            {
                meshcom_settings.node_mcp17io = meshcom_settings.node_mcp17io | mask;

                bSet = true;

                strsep = _owner_c;
                if(strsep.length() > 5)
                {
                    strsep = strsep.substring(4);
                    strsep.trim();

                    if(strsep.length() > 16)
                        strsep = strsep.substring(0, 15);

                    snprintf(meshcom_settings.node_mcp17t[iVar], sizeof(meshcom_settings.node_mcp17t[iVar]), "%s", strsep.c_str());
                }
            }


            if(bSet)
            {
                printfdeb("set io[%i] %s to mask[%04X]\n", iVar, meshcom_settings.node_mcp17t[iVar], meshcom_settings.node_mcp17io);

                if(ble)
                {
                    addBLECommandBack((char*)msg_text);
                }

                save_settings();

                setupMCP23017();
            }
    
            return;
        }

    }
    else
    if(commandCheck(msg_text+2, (char*)"setctry ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+10);

        String strCtry = _owner_c;
        strCtry.toUpperCase();

        iVar = getCountryID(strCtry);

        if(iVar < 0)
        {
            if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01: not a number stays "none"
                iVar = -1;
        }

        // RF-EU-RETIRE-01: EU is retired, --setctry EU sets EU8.
        iVar = countryCanonical(iVar);

        if(getCountry(iVar) == "none")
        {
            printfdeb("Country not allowed <%i>\n", iVar);
        }
        else
        {
            meshcom_settings.node_country=iVar;

            printfdeb("set country to %i <%s>\n", meshcom_settings.node_country, getCountry(iVar).c_str());

            if(ble)
            {
                bInfo = true;
            }

            bReturn=true;

            lora_setcountry(iVar);
            
            save_settings();

            #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
            armAutoReboot(15000, true); // 15 Sekunden
            #endif
        }
        
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"wifitxpower ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+14, &iVar);

        if(!bArgOk) { cmdArgNotNumber("wifitxpower", msg_text+14); return; }

        if(iVar < 2 || iVar > 20)
        {
            cmdRefuse("wifitxpower %i not between 2dBm and max 20 dBm\n", iVar);
        }
        else
        {
            meshcom_settings.node_wifi_power = iVar;

            printfdeb("set wifitxpower to %i dBm\n", iVar);

            save_settings();
            
            #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
            armAutoReboot(15000, true); // 15 Sekunden
            #endif
        }

        return;
    }
    else
    // CS-01: Hop-Limit fuer Textnachrichten, persistent. "--maxhop <1..6>" setzt,
    // "--maxhop" allein zeigt nur an. max_hop_pos ist bewusst nicht setzbar und
    // bleibt beim Compile-Default (Operator, 2026-08-30).
    if(commandCheck(msg_text+2, (char*)"maxhop ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+9);
        iVar = 0;
        if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01: 0 is out of range below
            iVar = 0;

        if(!maxHopTextValid(iVar))
        {
            cmdRefuse("maxhop %i not between %i and %i\n", iVar, MAXHOP_TEXT_MIN, MAXHOP_TEXT_MAX);
        }
        else
        {
            meshcom_settings.max_hop_text = iVar;

            printfdeb("set maxhop to %i\n", meshcom_settings.max_hop_text);

            if(ble)
            {
                sendNodeSetting();
            }

            save_settings();
        }

        // Rohes Serial.printf: printfdeb() entfernt ausserhalb des CSV-Modus die
        // Semikolons, die der Bench-Harness zum Auslesen braucht.
        Serial.printf("[MAXHOP];text;%d;pos;%d\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"maxhop") == 0)
    {
        printfdeb("maxhop %i (pos %i)\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);

        Serial.printf("[MAXHOP];text;%d;pos;%d\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);

        return;
    }
    else
    // BLK-01: call blocklist. Full write; "none" clears; no argument shows.
    // Not inside ENABLE_MSGSTORE. "blockcall" (exact) and "blockcall " (argument form) cannot shadow each other.
    if(commandCheck(msg_text+2, (char*)"blockcall ") == 0 || commandCheck(msg_text+2, (char*)"blockcall") == 0)
    {
        char blk[BLOCKLIST_CSV_MAX] = {0};
        char bad[BLOCKLIST_CSV_MAX] = {0};
        bool blkArg = (commandCheck(msg_text+2, (char*)"blockcall ") == 0);
        const char *blkIn = blkArg ? msg_text+12 : "";
        while(*blkIn == ' ')
            blkIn++;

        if(*blkIn != 0)
        {
            if(!blockListSet(blkIn, bad, sizeof(bad)))
            {
                Serial.printf("[ERR];blockcall;%s\n", bad);
                printfdeb("Blocked calls not changed, invalid entry %s (max %d)\n", bad, BLOCKLIST_MAX);
                return;
            }
            if(!blockListSave())
            {
                Serial.printf("[ERR];blockcall;save\n");
                printfdeb("Blocked calls set, but NOT saved to flash (lost at reboot)\n");
            }
        }

        blockListGet(blk, sizeof(blk));
        Serial.printf("[BLOCK];list;%s\n", blk);
        printfdeb("Blocked calls: %s\n", blk[0] ? blk : "none");

        return;
    }
    else
    // Store node (mailbox) settings, stage 3 (docs/dm-stage3-wave-plan-20260914.md)
    // + stage 4 sender-visible custody notice (docs/dm-stage4-plan-20260914.md).
    // T13: persisted through msgstore_settings.cpp's own keys/file, never
    // through struct s_meshcom_settings. commandCheck is a prefix match for
    // the trailing-space (argument) forms, so storecall/storetime/storeslots/
    // storenotice must be tested before the bare "store"/"storenotice" below --
    // "store" (5 chars) alone would otherwise not reach them, but "storenotice"
    // (11 chars) as an exact token would shadow "storenotice " if reordered.
#if defined(ENABLE_MSGSTORE)
    if(commandCheck(msg_text+2, (char*)"storecall ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+12);

        if(casecmp(_owner_c, (char*)"none") == 0)
        {
            msgstoreSetList("");
            msgstoreSettingsSave();
            Serial.printf("[STORE];list;\n");

            return;
        }

        char normalized[MSGSTORE_LIST_MAX * MSGSTORE_CALL_MAX] = {0};
        int count = 0;
        bool bad = false;

        char *tok = strtok(_owner_c, ",");
        while(tok != NULL)
        {
            while(*tok == ' ')
                tok++;

            size_t tl = strlen(tok);
            while(tl > 0 && tok[tl-1] == ' ')
                tok[--tl] = 0;

            count++;

            if(count > MSGSTORE_LIST_MAX || !storeCallEntryValid(tok))
            {
                bad = true;
                break;
            }

            if(normalized[0] != 0)
                strncat(normalized, ",", sizeof(normalized) - strlen(normalized) - 1);
            strncat(normalized, tok, sizeof(normalized) - strlen(normalized) - 1);

            tok = strtok(NULL, ",");
        }

        if(bad || count == 0)
        {
            Serial.printf("[ERR];storecall;invalid entry or more than %d entries\n", MSGSTORE_LIST_MAX);

            return;
        }

        msgstoreSetList(normalized);
        msgstoreSettingsSave();
        Serial.printf("[STORE];list;%s\n", msgstoreListCsv());

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storecall") == 0)
    {
        Serial.printf("[STORE];list;%s\n", msgstoreListCsv());

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storetime ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+12);
        iVar = 0;
        if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01: 0 is out of range below
            iVar = 0;

        if(iVar < 1 || iVar > MSGSTORE_HOLD_MAX_H)
        {
            Serial.printf("[ERR];storetime;%d not between 1 and %d\n", iVar, MSGSTORE_HOLD_MAX_H);
            {
                char why[64];
                snprintf(why, sizeof(why), "storetime %d not between 1 and %d", iVar, MSGSTORE_HOLD_MAX_H);
                cmdRefusePhone(why);   // CMD-REFUSE-01
            }

            return;
        }

        msgstoreConfigure(msgstoreMode(), msgstoreSlots(), (uint16_t)iVar);
        msgstoreSettingsSave();
        storePrintState();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storetime") == 0)
    {
        storePrintState();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storeslots ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+13);
        iVar = 0;
        if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01: 0 is out of range below
            iVar = 0;

        if(iVar < 1 || iVar > MSGSTORE_SLOTS_MAX)
        {
            Serial.printf("[ERR];storeslots;%d not between 1 and %d\n", iVar, MSGSTORE_SLOTS_MAX);
            {
                char why[64];
                snprintf(why, sizeof(why), "storeslots %d not between 1 and %d", iVar, MSGSTORE_SLOTS_MAX);
                cmdRefusePhone(why);   // CMD-REFUSE-01
            }

            return;
        }

        // Allowed while entries are held: the core caps its use at the new
        // value (docs/commands-store-node.md).
        msgstoreConfigure(msgstoreMode(), (uint8_t)iVar, msgstoreHoldHours());
        msgstoreSettingsSave();
        storePrintState();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storeslots") == 0)
    {
        storePrintState();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"store off") == 0)
    {
        storeApplyMode(MSGSTORE_OFF);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"store own") == 0)
    {
        storeApplyMode(MSGSTORE_OWN);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"store list") == 0)
    {
        storeApplyMode(MSGSTORE_LIST);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"store heard") == 0)
    {
        storeApplyMode(MSGSTORE_HEARD);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storenotice ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+14);

        if(casecmp(_owner_c, (char*)"on") == 0)
        {
            msgstoreSetNotice(true);
        }
        else if(casecmp(_owner_c, (char*)"off") == 0)
        {
            msgstoreSetNotice(false);
        }
        else
        {
            Serial.printf("[ERR];storenotice;must be on or off\n");

            return;
        }

        msgstoreSettingsSave();
        Serial.printf("[STORE];notice;%s\n", msgstoreNotice() ? "on" : "off");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"storenotice") == 0)
    {
        Serial.printf("[STORE];notice;%s\n", msgstoreNotice() ? "on" : "off");

        return;
    }
    else
    // SNF-D7 (#1188): STOR = announce the mailbox calls to the central server.
    // node_stor is an ordinary persisted setting (config_json.h row), default
    // off until the server operator approves. commandCheck() is exact-token:
    // "stor" never matches "store ..." and no --store* rung matches "stor", so
    // the --store family is order-independent. Between the two stor rungs the
    // argument form ("stor ") must stay first: the bare token also matches
    // "stor on" (a space ends the token).
    if(commandCheck(msg_text+2, (char*)"stor ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+7);

        if(casecmp(_owner_c, (char*)"on") == 0)
        {
            meshcom_settings.node_stor = 1;
        }
        else if(casecmp(_owner_c, (char*)"off") == 0)
        {
            meshcom_settings.node_stor = 0;
        }
        else
        {
            Serial.printf("[ERR];stor;must be on or off\n");

            return;
        }

        save_settings();
        Serial.printf("[STOR];%s\n", meshcom_settings.node_stor ? "on" : "off");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"stor") == 0)
    {
        Serial.printf("[STOR];%s\n", meshcom_settings.node_stor ? "on" : "off");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"mbox") == 0)
    {
        // F3 (fable-dm-stage4-verdict-20260914.md): matches the STAT path's
        // dmbuf[200] (loop_functions.cpp) -- msgstoreFormatLine() now carries
        // 15 numbers behind 94 bytes of literals, and 128 clamps the trailing
        // sto= field first on a store node that has been up for weeks.
        char line[200];
        msgstoreFormatLine(line, sizeof(line));
        Serial.printf("%s\n", line);

        int slots = msgstoreSlots();
        for(int islot=0; islot<slots; islot++)
        {
            const struct MsgStoreEntry *e = msgstoreEntry(islot);
            if(e == NULL)
                continue;

            unsigned long age_s = (unsigned long)((millis() - e->stored_ms) / 1000);

            // Never the payload text -- slot, dst, src, nnn, state, cycles.attempt, age.
            Serial.printf("[MBOX];%d;%s;%s;%u;%s;%u.%u;age;%lu\n",
                islot, e->dst, e->src, (unsigned)e->nnn, msgstoreStateName(e->state),
                (unsigned)e->cycles, (unsigned)e->attempt, age_s);
        }

        return;
    }
    else
#endif // ENABLE_MSGSTORE
    // Bare "store" is a single, unconditional rung on both build shapes --
    // command_ladder_lint.py's exact-duplicate check only recognises
    // NRF52_SERIES/ESP32 as mutually exclusive #if guards, not
    // ENABLE_MSGSTORE, so two separate "store" rungs (one per #if/#else
    // arm, as fork-main has it) would read as dead code. One rung, two
    // bodies instead.
    if(commandCheck(msg_text+2, (char*)"store") == 0)
    {
#if defined(ENABLE_MSGSTORE)
        storePrintState();
#else
        // Ineligible board (T-Beam and other classic-ESP32 boards): the
        // setters above do not exist here, so a web setparam must not fall
        // into "unknown command" for the bare form either.
        Serial.printf("[STORE];unavailable\n");
#endif

        return;
    }
    else
    // RM-06 (#1189): --remotemgmt switches the HMAC-authenticated RM1 remote-management
    // protocol (docs/concept-open-issues-20261004.md section 6.2 "Enable").
    // node_rm is an ordinary persisted setting (config_json.h row), default off;
    // all boards, not behind ENABLE_MSGSTORE. RM1 DMs are only acted on with
    // node_rm == 1 AND a non-empty node_passwd, so turning it on without a
    // password still stores the flag but warns. "remotemgmt" is not on the RM core's
    // allowlist (a positive list), so a remote RM1 command can never reach this rung.
    // commandCheck() is exact-token (no other rung matches "remotemgmt"); the
    // argument rung ("remotemgmt ") must stay above the bare one, because a
    // space ends the token and the bare rung would also match "remotemgmt on".
    if(commandCheck(msg_text+2, (char*)"remotemgmt ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+13);

        if(casecmp(_owner_c, (char*)"on") == 0)
        {
            meshcom_settings.node_rm = 1;
        }
        else if(casecmp(_owner_c, (char*)"off") == 0)
        {
            meshcom_settings.node_rm = 0;
        }
        else
        {
            Serial.printf("[ERR];remotemgmt;must be on or off\n");

            return;
        }

        save_settings();
        Serial.printf("[RM];%s\n", meshcom_settings.node_rm ? "on" : "off");

        if(meshcom_settings.node_rm && (meshcom_settings.node_passwd[0] == 0x00 || meshcom_settings.node_passwd[0] == ' '))
            Serial.printf("[RM];warn;no passwd, RM stays inactive\n");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"remotemgmt") == 0)
    {
        Serial.printf("[RM];%s\n", meshcom_settings.node_rm ? "on" : "off");

        return;
    }
    else
    // BF-01: --rmstrictsecurity switches the RM brute-force protection (node_rmstrict, default off):
    // the receiver's per-sender lockout (3 rejects in 90 s lock the sender for 5 min), the receiver
    // rate limits and the sender policy (unanswered budget, 10 s spacing, one-shot force). Off, only
    // the correctness checks (format, allowlist, tag, replay counter) reject. Known consequence of
    // the OFF default: a sender with the flag off does not hold back, so it can push a target with the
    // flag ON into its lockout. Console and web only: "rmstrictsecurity" is not on the RM allowlist
    // (a positive list), so a remote RM1 command can never reach this rung. The argument rung
    // ("rmstrictsecurity ") stays above the bare one, as for --remotemgmt.
    if(commandCheck(msg_text+2, (char*)"rmstrictsecurity ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+19);

        if(casecmp(_owner_c, (char*)"on") == 0)
        {
            meshcom_settings.node_rmstrict = 1;
        }
        else if(casecmp(_owner_c, (char*)"off") == 0)
        {
            meshcom_settings.node_rmstrict = 0;
        }
        else
        {
            Serial.printf("[ERR];rmstrictsecurity;must be on or off\n");

            return;
        }

        save_settings();
        Serial.printf("[RM];strict=%s\n", meshcom_settings.node_rmstrict ? "on" : "off");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"rmstrictsecurity") == 0)
    {
        Serial.printf("[RM];strict=%s\n", meshcom_settings.node_rmstrict ? "on" : "off");

        return;
    }
    // The leading `else` sits INSIDE the ESP32 block: on nRF52 the block is gone
    // and the chain continues with the txpower rung's own `else` below.
    #if defined(ESP32)
    // AU-03 (#1187): firmware auto update switches. ESP32 only -- the update path
    // (Safeboot) does not exist on nRF52. Both are ordinary persisted settings
    // (config_json.h rows); the scheduler that acts on them is a later wave. Neither
    // is on the RM allowlist (remote_cmd.cpp allowed() is a positive list), so a
    // remote RM1 command can never reach these rungs (RM sets the channel with its own
    // "upd chan" verb; both end in auSetChannel()). commandCheck() is exact-token:
    // "autoupdate" / "updchan" collide with no other rung (ladder has no "update*"
    // name). The argument rung ("autoupdate ") must stay above the bare one, because
    // a space ends the token and the bare rung would also match "autoupdate notify".
    else
    if(commandCheck(msg_text+2, (char*)"autoupdate ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+13);

        // install schedule: delay / day / time / status (auSchedCommand above commandAction)
        if(auSchedCommand(_owner_c))
            return;

        if(casecmp(_owner_c, (char*)"off") == 0)
        {
            // D1: off no longer exists; notify is the lowest mode. Nothing is changed or saved.
            Serial.printf("[ERR];autoupdate;off removed, use notify\n");

            return;
        }
        else if(casecmp(_owner_c, (char*)"notify") == 0)
        {
            meshcom_settings.node_autoupd = 1;
        }
        else if(casecmp(_owner_c, (char*)"auto") == 0)
        {
            // Unreachable in every build: the prodLockRefuses() gate in commandAction() answers
            // "--autoupdate auto" first. Kept as defence in depth (AU-12).
            // AU-12: auto may only be switched on while Safeboot can apply a staged update. Refuse
            // BEFORE the setting is touched or saved; off and notify never need Safeboot.
            if(!fwNetSafebootCapable())
            {
                if(!fwNetBootloaderQio())
                    Serial.printf("[ERR];autoupdate;bootloader_dio;renew with the web flasher\n");
                else
                {
                    Serial.printf("[ERR];autoupdate;safeboot_too_old;ver;%d;need;%d\n", fwNetSafebootVersion(), AU_SAFEBOOT_MIN);
                    Serial.printf("[AU];note;flash once with the web flasher to install the new Safeboot\n");
                }

                return;
            }
            meshcom_settings.node_autoupd = 2;
        }
        else
        {
            Serial.printf("[ERR];autoupdate;must be notify or auto\n");

            return;
        }

        save_settings();
        Serial.printf("[AU];mode;%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify");
        // WiFi STA is started at boot only (esp32_main.cpp gate); AU on a node without
        // any other network service needs one reboot to bring WiFi up.
        if(meshcom_settings.node_autoupd > 0 && !meshcom_settings.node_hasIPaddress)
            Serial.printf("[AU];note;WiFi not up -- reboot to start it for auto update\n");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"autoupdate") == 0)
    {
        Serial.printf("[AU];mode;%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify");
        auSchedPrint();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"updchan ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+10);

        uint8_t _uc;

        if(casecmp(_owner_c, (char*)"prod") == 0)
        {
            _uc = 0;
        }
        else if(casecmp(_owner_c, (char*)"dev") == 0)
        {
            _uc = 1;   // a build without MC_AU_DEV_CHANNEL answers RM_AU_NODEV below
        }
        else
        {
            Serial.printf("[ERR];updchan;must be prod or dev\n");

            return;
        }

        // RM-UPDCHAN: auSetChannel() is the one setter (validates, saves, clears the last check result)
        switch(auSetChannel(_uc))
        {
            case RM_AU_CHAN_OK:
                Serial.printf("[AU];chan;%s\n", meshcom_settings.node_updchan ? "dev" : "prod");
                break;
            case RM_AU_NODEV:
                Serial.printf("[ERR];updchan;no dev channel in this build\n");
                break;
            case RM_AU_BUSY:
                Serial.printf("[ERR];updchan;busy\n");
                break;
            default:   // RM_AU_UNSUPPORTED (FWNET_STUB builds)
                Serial.printf("[ERR];updchan;unsupported\n");
                break;
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"updchan") == 0)
    {
        Serial.printf("[AU];chan;%s\n", meshcom_settings.node_updchan ? "dev" : "prod");

        return;
    }
    // AU-05 (#1187): run the update steps now. "update " (argument form) is an exact
    // prefix, so it never matches "updchan" / "autoupdate" and vice versa. Not on the RM
    // allowlist. All three answer at once; the network job runs in the background, the
    // result is read with --update status.
    else
    if(commandCheck(msg_text+2, (char*)"update ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+9);

        FwNetStatus _au;
        fwNetGetStatus(_au);
        const bool _auBusy = (_au.state == FWS_BUSY);
        const bool _auNewer = _au.availNewer && _au.availTag[0] != '\0';

#if INSTRUMENT_ENABLED
        // bench only: --update stagelan <http://ip:port/path.autoupdate> <ilen> <tag>. The URL must be
        // plain http to a private IPv4 (fwLanUrlParse); not in a release build.
        if(strncmp(_owner_c, "stagelan ", 9) == 0)
        {
            char _lurl[200], _ltag[24];
            unsigned long _lilen = 0;
            _lurl[0] = '\0';
            _ltag[0] = '\0';
            if(_auBusy)
                Serial.printf("[ERR];update;busy\n");
            else if(sscanf(_owner_c + 9, "%199s %lu %23s", _lurl, &_lilen, _ltag) != 3)
                Serial.printf("[ERR];update;stagelan <http://ip:port/path.autoupdate> <ilen> <tag>\n");
            else if(!fwNetStartLan(_lurl, (uint32_t)_lilen, _ltag))
                Serial.printf("[ERR];update;stagelan not started (url not private http, bad ilen/tag, busy or no WiFi)\n");
            else
                Serial.printf("[AU];stagelan;started;%s\n", _ltag);
        }
        // bench only: --update heapgate <bytes> sets the free-heap threshold of the TLS gate (0 = default), RAM only
        else
        if(strncmp(_owner_c, "heapgate ", 9) == 0)
        {
            const unsigned long _hg = strtoul(_owner_c + 9, NULL, 10);
            fwNetSetHeapGateOverride((uint32_t)_hg);
            Serial.printf("[AU];heapgate;set;%lu\n", _hg);
        }
        // bench only (AU-31): --update drynomem arms a RAM-only one-shot: the next stage's dry run is skipped and fails
        // with nomem, so the deferral to a verify boot runs as for a real memory failure.
        else
        if(casecmp(_owner_c, (char*)"drynomem") == 0)
        {
            fwNetArmDryNomem();
            Serial.printf("[AU];drynomem;armed\n");
        }
        // bench only: --update bleguardcycle <n> runs n forced BLE stack deinit/reinit cycles (guard set and cleared),
        // one per second, from the update tick; prints [AU];bleguard;cycle;<i>;heap;<free>;blk;<largest>;resume;<0|1>
        // plus int/min/ablk/abytes/tasks/tmr_armed counters per cycle, and a baseline line with i=0 at the start.
        // --update bleguardcycle0 <n> is the control run: same tick and counters, no pause and no resume (resume;2).
        // Works on any ESP32 in an INSTRUMENT build (AU-20); otherwise classic ESP32 only.
        else
        if(strncmp(_owner_c, "bleguardcycle ", 14) == 0 || strncmp(_owner_c, "bleguardcycle0 ", 15) == 0)
        {
            const bool _bctl = _owner_c[13] == '0';
            const unsigned long _bn = strtoul(_owner_c + (_bctl ? 15 : 14), NULL, 10);
            #if !(AU_BLE_PAUSE || INSTRUMENT_ENABLED)
            (void)_bn; (void)_bctl;
            Serial.printf("[ERR];update;bleguardcycle: classic ESP32 only\n");
            #else
            extern bool auInstrBleGuardCycleCtl(uint16_t n);
            if(_auBusy)
                Serial.printf("[ERR];update;busy\n");
            else if(_bn < 1 || _bn > 100 || !(_bctl ? auInstrBleGuardCycleCtl((uint16_t)_bn) : auInstrBleGuardCycle((uint16_t)_bn)))
                Serial.printf("[ERR];update;bleguardcycle <1..100> (not while a guard or a cycle run is active)\n");
            else
                Serial.printf("[AU];bleguard;cycle;start;%lu%s\n", _bn, _bctl ? ";ctl" : "");
            #endif
        }
        // bench only: --update checknow makes the automatic check path due now
        else
        if(casecmp(_owner_c, (char*)"checknow") == 0)
        {
            auInstrCheckNow();
            Serial.printf("[AU];checknow;armed\n");
        }
        else
#endif
        // OTA-LOWHEAP-01 / AU-30: forget and unstage also exist in MC_AU_TEST bench builds (tools/mc_build_defines.py),
        // so repeated download runs need no INSTRUMENT image and no reflash between runs. Bench only: MC_AU_TEST is
        // never set in CI or release builds.
#if INSTRUMENT_ENABLED || defined(MC_AU_TEST)
        // bench only: --update forget clears fwstage/last, so the tag can be offered again
        if(casecmp(_owner_c, (char*)"forget") == 0)
            Serial.printf("[AU];forget;%s\n", fwNetForgetLast() ? "ok" : "failed");
        // bench only: --update unstage drops the staged record (NVS) so a download can be measured again
        else
        if(casecmp(_owner_c, (char*)"unstage") == 0)
        {
            fwNetClearRecord();
            Serial.printf("[AU];unstage;ok\n");
        }
        else
#endif
        if(casecmp(_owner_c, (char*)"check") == 0)
        {
            if(_auBusy || !fwNetStart(FWJ_CHECK, (uint8_t)meshcom_settings.node_updchan))
                Serial.printf("[ERR];update;check not started (busy or no WiFi)\n");
            else
                Serial.printf("[AU];check;started;chan;%s\n", meshcom_settings.node_updchan ? "dev" : "prod");
        }
        else if(casecmp(_owner_c, (char*)"install") == 0)
        {
            if(_auBusy)
            {
                Serial.printf("[ERR];update;busy\n");
            }
            else if(!fwNetBootloaderQio())
            {
                // AU-16: the handover is blocked anyway, so do not download (web "Download" lands here too)
                Serial.printf("[ERR];update;bootloader_dio;renew with the web flasher\n");
            }
            else if(_au.staged && _au.availTag[0] != '\0' && strcmp(_au.stagedTag, _au.availTag) == 0)
            {
                // before the availNewer test: staging records the tag as installed, so the
                // next CHECK can report "not newer" (undated running image) and this case would otherwise be unreachable
                Serial.printf("[AU];install;already_staged;%s\n", _au.stagedTag);
            }
            else if(_auNewer && !_au.installable)
            {
                // newer release without a matching .autoupdate asset and digest: nothing to download
                Serial.printf("[AU];install;no_asset;%s\n", _au.availTag);
            }
            else if(_auNewer)
            {
                if(fwNetStart(FWJ_DOWNLOAD, (uint8_t)meshcom_settings.node_updchan))
                    Serial.printf("[AU];install;started;%s;handover;%s\n", _au.availTag, "manual");
                else
                    Serial.printf("[ERR];update;install not started (busy or no WiFi)\n");
            }
            else
            {
#if AU_BLE_PAUSE
                // OTA-LOWHEAP-01 / AU-30: one user action, one BLE pause. With no phone on BLE the CHECK runs under the
                // guard with the DOWNLOAD chained (auGuardTick starts it only for an installable newer release), so the
                // heap freed by the pause and the AU buffer carry over instead of a second pause and a second click.
                // Loop task (console and the web "updinstall" button both run here), as auBleGuardRequest requires.
                if(!fwNetPhoneHeld() && !auBleGuardActive() && auBleGuardRequest(true))
                    Serial.printf("[AU];install;check_first;chain\n");
                else
#endif
                // nothing known to be newer yet: check first, the user retries when it is done
                if(fwNetStart(FWJ_CHECK, (uint8_t)meshcom_settings.node_updchan))
                    Serial.printf("[AU];install;check_first;retry_when_done\n");
                else
                    Serial.printf("[ERR];update;check not started (busy or no WiFi)\n");
            }
        }
        else if(casecmp(_owner_c, (char*)"apply") == 0)
        {
            // operator action (bench): hand over now, no update window, no idle / phone
            // test; the battery floor still applies (QA-AU-09). Needs a valid staged
            // record; fwNetLoadRecord() drops a stale one.
            FwStageRecord _rec;
            if(_auBusy)
            {
                Serial.printf("[ERR];update;busy\n");
            }
            else if(!fwNetLoadRecord(_rec))
            {
                Serial.printf("[AU];apply;nothing_staged\n");
            }
            else
            {
                // the operator may have updated Safeboot meanwhile: try even with the old-Safeboot flag
                if(!fwNetBootloaderQio())
                {
                    // AU-16: the Safeboot handover guard would refuse anyway; stop before the NVS marker
                    Serial.printf("[ERR];safeboot;bootloader_dio;renew with the web flasher\n");
                    return;
                }
                if(!fwBattOk(battHardwarePresent(), global_batt))
                {
                    // QA-AU-09: the erase + rewrite of ota_0 must not start on a weak battery
                    Serial.printf("[AU];apply;refuse;battery\n");
                    return;
                }
                if(fwNetSafebootOld())
                    Serial.printf("[AU];apply;note;old_safeboot_flag_set_trying_anyway\n");
                else if(!fwNetSafebootCapable())
                    Serial.printf("[AU];apply;note;safeboot_too_old;ver;%d;trying_anyway\n", fwNetSafebootVersion());
                if(fwNetVerifyPending(_rec.tag))
                {
                    // AU-30: the dry run was deferred (no memory after the download): run it on a verify boot first,
                    // which hands over itself when it passes
                    if(!fwNetArmVerifyBoot(_rec.tag))
                        Serial.printf("[ERR];update;nvs\n");
                    else
                    {
                        Serial.printf("[AU];apply;verify_boot;%s\n", _rec.tag);
                        auRestartForVerify();
                    }
                }
                else
                if(!fwNetMarkHandover(_rec.tag))   // before the reboot, as in the auto path
                {
                    Serial.printf("[ERR];update;nvs\n");
                }
                else
                {
                    Serial.printf("[AU];handover;%s\n", _rec.tag);
                    if(!auRebootToSafeboot())
                    {
                        fwNetUnmarkHandover();
                        if(fwNetBootloaderQio())   // AU-16: the DIO guard has reported itself
                            Serial.printf("[ERR];update;no safeboot partition\n");
                    }
                }
            }
        }
        else if(casecmp(_owner_c, (char*)"status") == 0)
        {
            Serial.printf("[AU];status;mode;%s;chan;%s;avail;%s;newer;%d;staged;%s;busy;%d;err;%s;safeboot;%s;sbver;%d;sbneed;%d;boot;%s;spi0;0x%08x\n",
                meshcom_settings.node_autoupd == 2 ? "auto" : "notify",
                meshcom_settings.node_updchan ? "dev" : "prod",
                _au.availTag[0] ? _au.availTag : "none",
                _au.availNewer ? 1 : 0,
                (_au.staged && _au.stagedTag[0]) ? _au.stagedTag : "none",
                _auBusy ? 1 : 0,
                _au.lastErr[0] ? _au.lastErr : "none",
                fwNetSafebootWhy(),
                fwNetSafebootVersion(), AU_SAFEBOOT_MIN,
                fwNetBootloaderQio() ? "qio" : "dio", (unsigned)fwNetSpi0Ctrl());
        }
        else
        {
            Serial.printf("[ERR];update;must be check, install, status or apply\n");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"update") == 0)
    {
        Serial.printf("[ERR];update;must be check, install, status or apply\n");

        return;
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"txpower ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+10, &iVar);

        if(!bArgOk) { cmdArgNotNumber("txpower", msg_text+10); return; }

        printdeb(iVar);

        if(iVar < TX_POWER_MIN || iVar > TX_POWER_MAX)
        {
            cmdRefuse("txpower %i dBm not between %i and max %i dBm\n", iVar, TX_POWER_MIN, TX_POWER_MAX);
        }
        else
        {
            meshcom_settings.node_power=iVar;

            printfdeb("set txpower to %i dBm\n", meshcom_settings.node_power);

            if(ble)
            {
                sendNodeSetting();
            }

            save_settings();

            applyRadioSettings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"txfreq ") == 0)
    {
        bArgOk = cmdArgFloat(msg_text+9, &fVar);

        if(!bArgOk) { cmdArgNotNumber("txfreq", msg_text+9); return; }

        // RF-04: LORA_BANDWIDTH is kHz on ESP32 but a bandwidth INDEX (0/1/2)
        // on nRF52 (OPT-D14) -- feeding it straight into this arithmetic
        // computed a different quantity per platform, on top of the /100.0
        // vs /1000.0 (kHz->MHz) factor-of-ten error shared with
        // lora_setchip.cpp's guard band. radioBwStoredToKhz() normalizes
        // first, same as that site.
        float bw_khz = radioBwStoredToKhz(LORA_BANDWIDTH, radioUnitsIndexed());
        // float vs double bounds refused 869.525 @ 250 kHz and 869.5875 @ 125 kHz: radioFreqInBand() has a 40 Hz tolerance
        if(!radioFreqInBand((double)fVar, bw_khz))
        {
            cmdRefuse("txfrequency %.4f MHz not within Band (guard %.4f MHz each side)\n", fVar, (bw_khz/2.0)/1000.0);
        }
        else
        {
            printfdeb("set txfrequency to %.4f MHz\n", fVar);

            // RF-05: the MHz -> Hz conversion was #ifdef BOARD_RAK4630, but
            // node_freq holds Hz on BOARD_RAK4630 || USE_HELTEC_T114 ||
            // BOARD_T_ECHO -- so T114 and T-Echo stored MHz where the rest of
            // the firmware reads Hz. Same mistake as RF-02, different field.
            meshcom_settings.node_freq = radioFreqMhzToStored(fVar, radioUnitsIndexed());

            if(ble)
            {
                addBLECommandBack((char*)msg_text);
            }

            save_settings();

            applyRadioSettings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"txbw ") == 0)
    {
        bArgOk = cmdArgFloat(msg_text+7, &fVar);

        if(!bArgOk) { cmdArgNotNumber("txbw", msg_text+7); return; }

        if((fVar != 125 && fVar != 250))
        {
            printfdeb("txbw %.0f MHz not 125 or 250 kHz\n", fVar);
        }
        else
        {
            // RF-01: node_bw holds kHz on the SX127x path and a bandwidth
            // index on the SX126x path (RAK4630/T114/T-Echo), where
            // lora_setchip_meshcom() hands it to Radio.SetRxConfig() raw.
            // Storing 125/250 there configured the radio with enum value
            // 125/250. lora_setcountry() always wrote the index, so the unit
            // of this field depended on which command last wrote it.
            meshcom_settings.node_bw = radioBwKhzToStored(fVar, radioUnitsIndexed());

            printfdeb("set txbw to %.0f kHz\n", radioBwStoredToKhz(meshcom_settings.node_bw, radioUnitsIndexed()));

            if(ble)
            {
                addBLECommandBack((char*)msg_text);
            }

            save_settings();

            applyRadioSettings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"txsf ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+7, &iVar);

        if(!bArgOk) { cmdArgNotNumber("txsf", msg_text+7); return; }

        if(iVar < 6 || iVar > 12)
        {
            printfdeb("txsf %i only 6 to 12\n", iVar);
        }
        else
        {
            meshcom_settings.node_sf=iVar;

            printfdeb("set txsf to %i\n", meshcom_settings.node_sf);

            if(ble)
            {
                addBLECommandBack((char*)msg_text);
            }

            save_settings();

            applyRadioSettings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"txcr ") == 0)
    {
        // 4/txcr --> 4/5 ... 4/8
        bArgOk = cmdArgInt(msg_text+7, &iVar);

        if(!bArgOk) { cmdArgNotNumber("txcr", msg_text+7); return; }

        if(iVar < 5 || iVar > 8)
        {
            printfdeb("txcr %i only 5 to 8 (4/5 to 4/8)\n", iVar);
        }
        else
        {
            printfdeb("set txcr to %i\n", iVar);

            if(ble)
            {
                addBLECommandBack((char*)msg_text);
            }

            // RF-02: this conversion was #ifdef BOARD_RAK4630, but the
            // index-unit radio path is BOARD_RAK4630 || USE_HELTEC_T114 ||
            // BOARD_T_ECHO -- so T114 and T-Echo stored 5..8 where the driver
            // reads a 1..4 coding-rate index.
            meshcom_settings.node_cr = radioCrDenomToStored(iVar, radioUnitsIndexed());

            save_settings();

            applyRadioSettings();
        }

        return;
    }
    ///////////////////////////////////////////////////////////////////////////
    //
    // spectrum parameter
    // 	float node_specstart = 432.0;
	//  float node_specend = 434.0;
	//  float node_specstep = 0.025;
	//  int node_specsamples = 2048;
    //
    // R3-11/D2-09: die vier Spektrum-Parameterkommandos haengen am selben
    // Schalter wie der Mitschnittring -- EIN Schalter fuer die Feld-Diagnose
    // statt zweier. MC_DIAG ist Vorgabe 1; nur E22_XML (die RAM-knappste
    // Variante) baut mit -D MC_DIAG=0 und verliert sie zusammen mit
    // --txcapture. Begruendung in configuration_global.h.
    //
    // Das einleitende `else` steht MIT im Block: faellt er weg, liefert die
    // naechste Gruppe ihr eigenes `else` (#if NRF52_SERIES bzw. #if ESP32,
    // beide direkt darunter, danach ein unbedingtes `else`). Genau die
    // Kollision, die in D2-06 fuenf Boards zerlegt hat.
    #if MC_DIAG
    else
    if(commandCheck(msg_text+2, (char*)"specstart ") == 0)
    {
        bArgOk = cmdArgFloat(msg_text+12, &fVar);

        if(!bArgOk) { cmdArgNotNumber("specstart", msg_text+12); return; }

        if(!radioFreqInBand((double)fVar, 0.0f))
        {
            cmdRefuse("Start-Frequency %.3f MHz not within Band\n", fVar);
        }
        else
        {
            printfdeb("set Start-Frequency to %.2f MHz\n", fVar);

            meshcom_settings.node_specstart=fVar;

            save_settings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"specend ") == 0)
    {
        bArgOk = cmdArgFloat(msg_text+10, &fVar);

        if(!bArgOk) { cmdArgNotNumber("specend", msg_text+10); return; }

        if(!radioFreqInBand((double)fVar, 0.0f))
        {
            cmdRefuse("End-Frequency %.3f MHz not within Band\n", fVar);
        }
        else
        {
            printfdeb("set End-Frequency to %.2f MHz\n", fVar);

            meshcom_settings.node_specend=fVar;

            save_settings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"specstep ") == 0)
    {
        bArgOk = cmdArgFloat(msg_text+11, &fVar);

        if(!bArgOk) { cmdArgNotNumber("specstep", msg_text+11); return; }

        if(!(fVar >= 0.1 && fVar <= 2.0))
        {
            printfdeb("Step-Frequency %.3f MHz max. 2.0 MHz\n", fVar);
        }
        else
        {
            printfdeb("set Step-Frequency to %.3f MHz\n", fVar);

            // OPT-D4: this wrote node_specsamples. The two spectrum setters had
            // their destinations swapped. Checked that the bug is not
            // self-cancelling before touching it: the consumers read both fields
            // correctly -- web_functions.cpp:2002 uses node_specstep as an MHz
            // divisor, :2048 passes node_specsamples as the sample count -- so
            // the defect was in the setters alone.
            meshcom_settings.node_specstep=fVar;

            save_settings();
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"specsamples ") == 0)
    {
        bArgOk = cmdArgIntBase(msg_text+14, 0, &iVar);   // "%i" is auto-base

        if(!bArgOk) { cmdArgNotNumber("specsamples", msg_text+14); return; }

        if(!(iVar >= 500 && iVar <= 2048))
        {
            printfdeb("Sampled %i (min. 500 - max. 2048)\n", iVar);
        }
        else
        {
            printfdeb("set Samples to %i MHz\n", iVar);

            meshcom_settings.node_specsamples=iVar;   // OPT-D4, was node_specstep

            save_settings();
        }

        return;
    }
    #endif // MC_DIAG
    //
    ///////////////////////////////////////////////////////////////////////////
    // Field diagnostics for gateway operators. Deliberately NOT part of the
    // INSTRUMENT_ENABLED bench surface below: a node in the field has to be
    // able to log its UDP / WiFi / Ethernet path without a special build.
    //
    #if defined(NRF52_SERIES)
    else
    if(commandCheck(msg_text+2, (char*)"ethstat") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        #else
        extern void ethStat();
        ethStat();
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"udplog on") == 0 || commandCheck(msg_text+2, (char*)"udplog off") == 0)
    {
        // TM-38 follow-up / TM-39: nRF52 parity for the per-datagram [UDP];rx/tx marker
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        #else
        extern bool bUDPLOG;
        bUDPLOG = (commandCheck(msg_text+2, (char*)"udplog on") == 0);
        Serial.printf("[UDP];log;%d\n", bUDPLOG ? 1 : 0);
        #endif
        return;
    }
    #endif
    #if defined(ESP32)
    else
    if(commandCheck(msg_text+2, (char*)"wifistat") == 0)
    {
        wifiStat();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"udpstat") == 0)
    {
        // RX/TX counters of the MeshCom UDP socket
        udpPrintStat();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"udplog on") == 0 || commandCheck(msg_text+2, (char*)"udplog off") == 0)
    {
        // one [UDP];rx / [UDP];tx line per datagram
        bUDPLOG = (commandCheck(msg_text+2, (char*)"udplog on") == 0);
        Serial.printf("[UDP];log;%d\n", bUDPLOG ? 1 : 0);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"wifi on") == 0 || commandCheck(msg_text+2, (char*)"wifi off") == 0)
    {
        // HL-01: the WLAN intent flag was GUI-only on the T-Deck
        bool on = (commandCheck(msg_text+2, (char*)"wifi on") == 0);
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        esp32SetWifiEnabled(on);   // TD-30: shared with the setup checkbox and the header icon
        #else
        Serial.printf("[WIFI];wifion;n/a;note;only the T-Deck gates WLAN on node_wifion (requested %d)\n", on ? 1 : 0);
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"ble on") == 0 || commandCheck(msg_text+2, (char*)"ble off") == 0)
    {
        // TD-30: BLE advertising on/off at runtime, persisted (T-Deck; the stack stays initialised)
        bool on = (commandCheck(msg_text+2, (char*)"ble on") == 0);
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
        meshcom_settings.node_bleon = on;
        save_settings();
        Serial.printf("[BLE ];bleon;%d\n", on ? 1 : 0);
        esp32SetBleEnabled(on);
        #else
        Serial.printf("[BLE ];bleon;n/a;note;only the T-Deck gates BLE on node_bleon (requested %d)\n", on ? 1 : 0);
        #endif
        return;
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"lowpower on") == 0 || commandCheck(msg_text+2, (char*)"lowpower off") == 0)
    {
        // PWR-02: low-power relay profile, stored now, latched at the next boot (WiFi/Ethernet, display and GPS off;
        // light sleep on the Heltec V3)
        bool on = (commandCheck(msg_text+2, (char*)"lowpower on") == 0);
        #if MC_LP_SUPPORTED
        meshcom_settings.node_lowpower = on;
        save_settings();
        printfdeb("[LPR];lowpower;%d;note;takes effect after reboot\n", on ? 1 : 0);
        #else
        printfdeb("[LPR];lowpower;n/a;note;only the Heltec V3 and the RAK4631 have the low-power relay profile (requested %d)\n", on ? 1 : 0);
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"lowpower") == 0)
    {
        // PWR-02: status form: stored setting and whether the profile runs now
        #if MC_LP_SUPPORTED
        printfdeb("[LPR];lowpower;stored;%d;active;%d\n", meshcom_settings.node_lowpower ? 1 : 0, lowpowerActive() ? 1 : 0);
        if(lowpowerKeptReason()[0])
            printfdeb("Low power hint: %s\n", lowpowerKeptReason());   // power hint
        #else
        printfdeb("[LPR];lowpower;n/a\n");
        #endif
        return;
    }
    else
    // --persiststat: every setting that is persisted but NEVER exported.
    //
    // settings_schema.h's SETTINGS_PERSIST_ONLY_LIST(_PLATFORM) rows are
    // deliberately absent from GET /config.json (config_json.h says why), so
    // the W3 upgrade check -- which diffs exactly that export -- is blind to
    // all 17 of them. That is the TD-19 trap in general form: a node can come
    // through a migration "byte-identical" on every exported field and still
    // have lost its keyboard lock. This command is the read-back that closes
    // it, so the set printed here must track those schema rows exactly.
    //
    // Field diagnostic, NOT part of the INSTRUMENT_ENABLED surface below: the
    // migration it exists to check happens on shipped images.
    //
    // The four common rows print on every board. The 13 T-Deck rows are
    // guarded with the SAME condition as their struct members
    // (meshcom_settings.h MESHCOM_SETTINGS_MEMBERS_TDECK) and their schema
    // rows -- including BOARD_T_DECK_PRO, which the old T-Deck-only copy of
    // this command left out even though the members exist there.
    //
    // The `stat` line keeps its exact HL-03/HL-04 wording and field order:
    // tools/bench and docs/bench captures grep for it verbatim.
    if(commandCheck(msg_text+2, (char*)"persiststat") == 0)
    {
        Serial.printf("[PERSIST];meta;fversion;%d;mversion;%d;cflash;%d;fwversion;%s\n",
                      meshcom_settings.node_fversion,
                      meshcom_settings.node_mversion,
                      meshcom_settings.node_cleanflash,
                      meshcom_settings.node_fwversion);

        Serial.printf("[PERSIST];sens;dht;%d\n", meshcom_settings.node_dht_type);   // SENS-04

        Serial.printf("[PERSIST];fwage;node_fwtday;%u\n", (unsigned)meshcom_settings.node_fwtday);   // IDEE-08 last trusted day, persist-only
        Serial.printf("[PERSIST];lowpower;%d\n", meshcom_settings.node_lowpower ? 1 : 0);   // PWR-02 low-power relay profile
        Serial.printf("[PERSIST];fwage;node_rtctrust;%d\n", meshcom_settings.node_rtctrust ? 1 : 0);   // IDEE-08 RTC last set from GPS/NTP

        Serial.printf("[PERSIST];sound;beep;%d\n", meshcom_settings.node_beep ? 1 : 0);   // T114 beeper (upstream #1347), member exists on every board
        Serial.printf("[PERSIST];sound;beepalarm;%d;beeptime;%d;beepemg;%d\n", meshcom_settings.node_beep_alarm, meshcom_settings.node_beep_time, meshcom_settings.node_beep_emgrp);   // NOTIFY-01
        #ifdef ESP32
        Serial.printf("[PERSIST];sound;beeppin;%d;beepled;%d;beeppol;%d\n", meshcom_settings.node_beep_pin, meshcom_settings.node_beep_led, meshcom_settings.node_beep_pol);   // NOTIFY-01
        #endif

        Serial.printf("[PERSIST];gw;gwrf;%d;gwrc;%s;gwlab;%s\n", meshcom_settings.node_gwrf, meshcom_settings.node_gwrc, meshcom_settings.node_gwlab);

        #if defined(ESP32) && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO))
        Serial.printf("[PERSIST];stat;flash;%d;sd;%d;immediate;%d;mute;%d\n",
                      meshcom_settings.node_persist_to_flash ? 1 : 0,
                      meshcom_settings.node_persist_to_sd ? 1 : 0,
                      meshcom_settings.node_immediate_save ? 1 : 0,
                      meshcom_settings.node_mute ? 1 : 0);

        Serial.printf("[PERSIST];ui;kblock;%d;bllock;%d;kllock;%d;kblsync;%d;map;%d;modus;%d;wifion;%d;blday;%d;blnight;%d;blauto;%d;bleon;%d;theme;%d;chatfont;%d;blfnight;%d\n",
                      meshcom_settings.node_keyboardlock ? 1 : 0,
                      meshcom_settings.node_backlightlock ? 1 : 0,
                      meshcom_settings.node_kbllightlock ? 1 : 0,
                      meshcom_settings.node_kbl_sync ? 1 : 0,
                      meshcom_settings.node_map,
                      meshcom_settings.node_modus,
                      meshcom_settings.node_wifion ? 1 : 0,
                      meshcom_settings.node_bl_day,
                      meshcom_settings.node_bl_night,
                      meshcom_settings.node_bl_auto ? 1 : 0,
                      meshcom_settings.node_bleon ? 1 : 0,
                      (int)meshcom_settings.node_tdeck_theme,
                      (int)meshcom_settings.node_tdeck_chatfont,
                      (int)meshcom_settings.node_bl_fnight);

        // One path per line: these are free-text char[128] and a ';' inside a
        // path would otherwise split a field of the line above.
        Serial.printf("[PERSIST];audio;start;%s\n", meshcom_settings.node_audio_start);
        Serial.printf("[PERSIST];audio;msg;%s\n", meshcom_settings.node_audio_msg);
        #endif

        return;
    }
    #if defined(HAS_TFT_114)
    // T114-DARK-01 (D1): --theme auto|dark|light on the T114. Same parser as the T-Deck (tdeck_theme_parse,
    // exact lower case); auto = light (no light sensor). Stored as node_sset2 0x2000 (set = dark), applied
    // live: an open button page is redrawn, a clock/status page on the next draw.
    if(commandCheck(msg_text+2, (char*)"theme ") == 0)
    {
        char arg[16];
        size_t n = 0;
        const char *a = msg_text + 2 + 6;
        while(*a == ' ')
            a++;
        while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
            arg[n++] = *a++;
        arg[n] = 0;
        const int t = tdeck_theme_parse(arg);
        if(t < 0)
        {
            printfdeb("[TFT];theme;error;arg;%s;allowed;auto|dark|light\n", arg);
            return;
        }
        bDisplayDark = (t == THEME_DARK);
        if(bDisplayDark)
            meshcom_settings.node_sset2 |= 0x2000;
        else
            meshcom_settings.node_sset2 &= ~0x2000;
        save_settings();
        // redraw what is on screen; an off display is redrawn by the click that wakes it
        if(!bDisplayIsOff)
        {
            if(t114GpsPageActive())
                t114GpsPageRedraw();
            else if(t114PosPageActive())
                t114PosPageRedraw();
            else if(t114DmPageActive())
                t114DmPageRedraw();
            else if(t114WxPageActive())
                t114WxPageRedraw();
            else if(iDisplayType != 0)
                sendDisplayHead(false);
        }
        // auto = light on the T114 (no light sensor): echo what is applied, the same word a later bare --theme prints
        printfdeb("[TFT];theme;%s;dark;%d\n", (t == THEME_AUTO) ? "auto (light)" : tdeck_theme_name((uint8_t)t), bDisplayDark ? 1 : 0);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"theme") == 0)
    {
        printfdeb("[TFT];theme;%s;dark;%d\n", bDisplayDark ? "dark" : "light", bDisplayDark ? 1 : 0);
        return;
    }
    #endif
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    // T-Deck field switches: mute and the three position-persistence flags.
    // Until 2026-09-13 they sat in the INSTRUMENT_ENABLED block below and were
    // therefore compiled out of every shipped image -- the GUI "Sound on"
    // switch (btn_soundon -> "--mute on/off") found no handler while --help
    // still advertised the commands. The bench-only UI hooks (--tft,
    // --screencrc, --playtone, ...) stay in the block below.
    else
    if(commandCheck(msg_text+2, (char*)"mute on") == 0)
    {
        // HL-03: node_mute wurde gesetzt, aber nie gespeichert -- nach dem
        // naechsten Reset stand der Ton wieder wie vorher. save_settings() hier,
        // damit der serielle Weg und der GUI-Schalter (der jetzt hierher zeigt)
        // dieselbe Wirkung haben.
        meshcom_settings.node_mute = true;
        audio_set_mute(true);
        save_settings();
        Serial.println("[AUDIO];mute;1");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"mute off") == 0)
    {
        meshcom_settings.node_mute = false;
        audio_set_mute(false);
        save_settings();
        Serial.println("[AUDIO];mute;0");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"persistflash on") == 0 ||
       commandCheck(msg_text+2, (char*)"persistflash off") == 0)
    {
        // HL-04: bis 2026-08-30 nur ueber den T-Deck-Schalter erreichbar
        meshcom_settings.node_persist_to_flash = (commandCheck(msg_text+2, (char*)"persistflash on") == 0);
        save_settings();
        Serial.printf("[PERSIST];flash;%d\n", meshcom_settings.node_persist_to_flash ? 1 : 0);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"persistsd on") == 0 ||
       commandCheck(msg_text+2, (char*)"persistsd off") == 0)
    {
        // HL-04. Der GUI-Schalter laedt nach dem Umschalten die Persistenz neu;
        // das muss der serielle Weg genauso tun, sonst arbeitet der Knoten bis
        // zum naechsten Reset mit dem alten Bestand weiter.
        meshcom_settings.node_persist_to_sd = (commandCheck(msg_text+2, (char*)"persistsd on") == 0);
        save_settings();
        loadPosPersistence();
        Serial.printf("[PERSIST];sd;%d\n", meshcom_settings.node_persist_to_sd ? 1 : 0);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"immediatesave on") == 0 ||
       commandCheck(msg_text+2, (char*)"immediatesave off") == 0)
    {
        // HL-04
        meshcom_settings.node_immediate_save = (commandCheck(msg_text+2, (char*)"immediatesave on") == 0);
        save_settings();
        Serial.printf("[PERSIST];immediate;%d\n", meshcom_settings.node_immediate_save ? 1 : 0);
        return;
    }
    else
    // TD-23: saved backlight levels and the auto day/night switch. Every form
    // answers with the [TFT];bl state line; a change is saved and applied at once.
    // The bare "bl" comes last: an exact token also matches "bl <argument>".
    if(commandCheck(msg_text+2, (char*)"bl auto on") == 0 ||
       commandCheck(msg_text+2, (char*)"bl auto off") == 0)
    {
        // on = mode auto, off = mode day (fixed day level)
        brightness_mode_flags(commandCheck(msg_text+2, (char*)"bl auto on") == 0 ? BL_MODE_AUTO : BL_MODE_DAY,
                              &meshcom_settings.node_bl_auto, &meshcom_settings.node_bl_fnight);
        save_settings();
        brightnessTick(true);
        tdeck_refresh_SET_view();
        return;
    }
    else
    // --bl mode auto|day|night (exact lower case): auto = day/night switching, day = fixed day level, night = fixed night level
    if(commandCheck(msg_text+2, (char*)"bl mode ") == 0)
    {
        char arg[16];
        size_t n = 0;
        const char *a = msg_text + 2 + 8;
        while(*a == ' ')
            a++;
        while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
            arg[n++] = *a++;
        arg[n] = 0;
        const int m = brightness_mode_parse(arg);
        if(m < 0)
        {
            Serial.printf("[TFT];bl;error;mode;%s;allowed;auto|day|night\n", arg);
            return;
        }
        brightness_mode_flags(m, &meshcom_settings.node_bl_auto, &meshcom_settings.node_bl_fnight);
        save_settings();
        brightnessTick(true);
        tdeck_refresh_SET_view();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"bl day ") == 0 ||
       commandCheck(msg_text+2, (char*)"bl night ") == 0)
    {
        const bool night = (commandCheck(msg_text+2, (char*)"bl night ") == 0);
        int seen = 0;
        int *dest = night ? &meshcom_settings.node_bl_night : &meshcom_settings.node_bl_day;
        if(cmdStoreInt(msg_text + (night ? 11 : 9), dest, 1, 16, &seen) != CMD_SET_OK)
        {
            Serial.printf("[TFT];bl;error;level;%d;range;1-16\n", seen);
            return;
        }
        save_settings();
        brightnessTick(true);
        tdeck_refresh_SET_view();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"bl") == 0)
    {
        brightnessLogState("show");
        return;
    }
    else
    // TD-THEME-01: --theme auto|dark|light. Stored, saved and applied live; bare --theme shows it.
    // The argument is matched exactly in lower case (tdeck_theme_parse); anything else is an error.
    if(commandCheck(msg_text+2, (char*)"theme ") == 0)
    {
        char arg[16];
        size_t n = 0;
        const char *a = msg_text + 2 + 6;
        while(*a == ' ')
            a++;
        while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
            arg[n++] = *a++;
        arg[n] = 0;
        int t = tdeck_theme_parse(arg);
        if(t < 0)
        {
            Serial.printf("[TFT];theme;error;arg;%s;allowed;auto|dark|light\n", arg);
            return;
        }
        meshcom_settings.node_tdeck_theme = (uint8_t)t;
        save_settings();
        tdeck_theme_reapply();
        tdeck_refresh_SET_view();
        Serial.printf("[TFT];theme;%s;dark;%d\n", tdeck_theme_name(meshcom_settings.node_tdeck_theme), tdeck_theme_is_dark() ? 1 : 0);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"theme") == 0)
    {
        Serial.printf("[TFT];theme;%s;dark;%d\n", tdeck_theme_name(meshcom_settings.node_tdeck_theme), tdeck_theme_is_dark() ? 1 : 0);
        return;
    }
    else
    // --chatfont s|m|l: chat bubble body text 12/14/16 px. Exact lower-case (tdeck_chatfont_parse); bare shows it.
    if(commandCheck(msg_text+2, (char*)"chatfont ") == 0)
    {
        char arg[16];
        size_t n = 0;
        const char *a = msg_text + 2 + 9;
        while(*a == ' ')
            a++;
        while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
            arg[n++] = *a++;
        arg[n] = 0;
        int t = tdeck_chatfont_parse(arg);
        if(t < 0)
        {
            Serial.printf("[TFT];chatfont;error;arg;%s;allowed;s|m|l\n", arg);
            return;
        }
        meshcom_settings.node_tdeck_chatfont = (uint8_t)t;
        save_settings();
        tdeck_chatfont_apply();
        tdeck_refresh_SET_view();
        Serial.printf("[TFT];chatfont;%s\n", tdeck_chatfont_name(meshcom_settings.node_tdeck_chatfont));
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"chatfont") == 0)
    {
        Serial.printf("[TFT];chatfont;%s\n", tdeck_chatfont_name(meshcom_settings.node_tdeck_chatfont));
        return;
    }
    #endif
    //
    ///////////////////////////////////////////////////////////////////////////
#if INSTRUMENT_ENABLED
    ///////////////////////////////////////////////////////////////////////////
    // TEMPORARY measurement commands -- see src/instrument.h. Removed together
    // with the rest of the scaffolding before the upstream PR.
    //
    // Order matters: commandCheck() is a prefix match, so "heap " (tagged form)
    // must be tested before the bare "heap".
    else
    #if defined(ESP32)
    // --autest [status|jump <+Nd|+Nh|+Nm|0>|release YYYY-MM-DD HH:MM|off]: install schedule bench hook (fw_update_net.cpp).
    // RAM only, cleared by a reboot. Moves the clock of the schedule evaluation only and injects a candidate release;
    // no install, no download, no reboot. "autest " before the bare "autest" (prefix match).
    if(commandCheck(msg_text+2, (char*)"autest ") == 0)
    {
        fwNetAutest(msg_text + 9);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"autest") == 0)
    {
        fwNetAutest("");
        return;
    }
    else
    #endif
    // --heapmarks: replay every [HMARK] boot/task heap mark kept since boot, then a fresh "now" mark. Before "heap".
    if(commandCheck(msg_text+2, (char*)"heapmarks") == 0)
    {
        instrument_heapmark_dump();
        instrument_heapmark("now");
        return;
    }
    else
    // --heaplog <s>: [INSTR-HEAP] every s seconds (0 = off). Before "heap" on purpose.
    if(commandCheck(msg_text+2, (char*)"heaplog ") == 0)
    {
        instrument_heaplog_set((uint32_t)atoi(msg_text + 10));
        printfdeb("[INSTR-HEAP];heaplog;set;%u\n", (unsigned)atoi(msg_text + 10));
        return;
    }
    else
    // --heapeat <kb>: hold <kb> KB of internal heap in 256 B chunks (0 = free). Before "heap" (prefix match).
    if(commandCheck(msg_text+2, (char*)"heapeat ") == 0)
    {
        instrument_heapeat((uint32_t)atoi(msg_text + 10));
        return;
    }
    else
    #if defined(ESP32)
    // --heaptrace mark <name>: marker line in the serial allocation trace (needs INSTR_HEAPTRACE build). Before "heap".
    if(commandCheck(msg_text+2, (char*)"heaptrace") == 0)
    {
        const char *a = msg_text + 11;
        while (*a == ' ')
            a++;
        if (!instrument_heaptrace_enabled())
            Serial.printf("[HT];unavailable\n"); // INSTRUMENT build without INSTR_HEAPTRACE
        else if (strncmp(a, "mark", 4) == 0 && (a[4] == '\0' || a[4] == ' '))
        {
            a += 4;
            while (*a == ' ')
                a++;
            instrument_heaptrace_mark(*a ? a : "mark");
            Serial.printf("[HT];mark;ok\n");
        }
        else
            Serial.printf("[HT];usage;--heaptrace mark <name>\n");
        return;
    }
    else
    // --heapwatch on|off|dump|clear: live internal-RAM allocation table (needs INSTR_HEAPWATCH build). Before "heap" (prefix match).
    if(commandCheck(msg_text+2, (char*)"heapwatch") == 0)
    {
        instrument_heapwatch(msg_text + 11);
        return;
    }
    else
    // --heapgap: map of free internal blocks and the bytes between them. Before "heap" (prefix match).
    if(commandCheck(msg_text+2, (char*)"heapgap") == 0)
    {
        instrument_heapgap();
        return;
    }
    else
    // --heapstep on [bytes]|off: [INSTR-STEP] each time internal free crosses a step (default 5120 B).
    if(commandCheck(msg_text+2, (char*)"heapstep") == 0)
    {
        instrument_heapstep(msg_text + 10);
        return;
    }
    else
    // --heapsites live|all: [INSTR-SITE] per allocation call site (needs INSTR_HEAPWATCH build).
    if(commandCheck(msg_text+2, (char*)"heapsites") == 0)
    {
        instrument_heapsites(msg_text + 11);
        return;
    }
    else
    // --heapowners [reset]: [INSTR-OWN] per owner (BLE, wifi, tcpip, loop, AU, TLS, ...): live, peak, range.
    if(commandCheck(msg_text+2, (char*)"heapowners") == 0)
    {
        instrument_heapowners(msg_text + 12);
        return;
    }
    else
    // --heapmap: [INSTR-MAP] every tracked internal block and the holes between them, by address.
    if(commandCheck(msg_text+2, (char*)"heapmap") == 0)
    {
        instrument_heapmap();
        return;
    }
    else
    // --heapprobe list|<id>|all: run one function and print its internal-RAM use ([INSTR-PROBE]).
    if(commandCheck(msg_text+2, (char*)"heapprobe") == 0)
    {
        instrument_heapprobe(msg_text + 11);
        return;
    }
    else
    #endif
    // --wifips none|min|max: esp_wifi_set_ps(), prints [INSTR-WIFIPS]
    if(commandCheck(msg_text+2, (char*)"wifips ") == 0)
    {
        instrument_wifips(msg_text + 9);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"heap ") == 0)
    {
        instrument_report_heap(msg_text + 7);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"heap") == 0)
    {
        instrument_report_heap("-");
        return;
    }
    else
    // --battprobe [n]: raw ADC capture of the switched Heltec battery divider (n cycles, 1..10),
    // see battProbeRun() in batt_function_old.cpp. Runs synchronously (~7.5 s per cycle).
    if(commandCheck(msg_text+2, (char*)"battprobe") == 0)
    {
        #if defined(USE_NEW_BATT)
        printfdeb("[BATTPROBE]|unsupported\n");
        #else
        int bpCycles = atoi(msg_text + 11);   // "--battprobe" is 11 chars; atoi skips the blank, 0/garbage -> clamped to 1
        battProbeRun(bpCycles);
        #endif
        return;
    }
    else
    // --airgap on|off: RAM-only bench instrument (plan 0.5). While set,
    // OnRxDone() drops every frame at the radio boundary and doTX() refuses
    // to transmit -- see src/instrument.h. Never persisted, so a reboot
    // always clears it. Order matters: "airgap on"/"airgap off" must be
    // tested before the bare "airgap" (commandCheck() is a prefix match).
    // --cetsrc: INSTRUMENT bench probe for CET-RESTAMP-01 (#1340). Prints the restamp time sources side by
    // side; on a node with NTP and a GPS fix, ntp_ms - gps_ms is the uncorrected NMEA latency (bench
    // calibration of GPS_NMEA_LATENCY_MS). Read-only.
    if(commandCheck(msg_text+2, (char*)"cetsrc") == 0)
    {
        uint64_t nMs = 0, gMs = 0;
        bool nOk = false, gOk = false;
        #if !(defined(NRF52_SERIES) && !(defined(HAS_NRF_ETH) && HAS_NRF_ETH))
        extern NtpAsync timeClient;
        nOk = timeClient.nowUtcMs(&nMs);
        #endif
        #if defined(ENABLE_GPS) || defined(ENABLE_RAK_GPS)
        gOk = gpsNowUtcMs(&gMs);
        #endif
        // seconds and ms separately: newlib-nano on nRF52 cannot format 64-bit values
        Serial.printf("[CET];src;ntp_ok;%d;ntp;%lu.%03lu;gps_ok;%d;gps;%lu.%03lu;diff_ms;%ld;lat_ms;%lu\n",
                      (int)nOk, (unsigned long)(nMs / 1000u), (unsigned long)(nMs % 1000u),
                      (int)gOk, (unsigned long)(gMs / 1000u), (unsigned long)(gMs % 1000u),
                      (nOk && gOk) ? (long)((int64_t)(nMs - gMs)) : 0L, (unsigned long)GPS_NMEA_LATENCY_MS);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"airgap on") == 0)
    {
        bAirgap = true;
        Serial.printf("[AIRGAP];on\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"airgap off") == 0)
    {
        bAirgap = false;
        Serial.printf("[AIRGAP];off\n");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"airgap") == 0)
    {
        Serial.printf("[AIRGAP];%s\n", bAirgap ? "on" : "off");
        return;
    }
    else
    // --- UI test hooks (T-Deck) and message injection -----------------------
    // --injectmsg <dst> <text>: enqueue a text message as if received via LoRa
    // --injectpos <call> <lat> <lon>   (decimal degrees, negative = S / W)
    // T-Deck: station onto the map; every other display board: position page
    // on the OLED via the same deferred-display path a LoRa frame takes.
    if(commandCheck(msg_text+2, (char*)"injectpos ") == 0)
    {
        char call[16] = {0};
        double lat = 0.0, lon = 0.0;
        if(sscanf(msg_text+12, "%15s %lf %lf", call, &lat, &lon) == 3)
        {
            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            // same two calls as a received POSITION frame (lora_functions.cpp),
            // so the injected station also reaches the POS table and, with
            // --persistsd on, /pos.dat -- the TD-15 bench seeds it this way.
            tdeck_add_pos_point(String(call), fabs(lat), lat < 0 ? 'S' : 'N', fabs(lon), lon < 0 ? 'W' : 'E');
            tdeck_add_to_pos_view(String(call), fabs(lat), lat < 0 ? 'S' : 'N', fabs(lon), lon < 0 ? 'W' : 'E', 0);
            Serial.printf("[INJECTPOS];ok;%s;%.5f;%.5f\n", call, lat, lon);
            #else
            inject_position(call, lat, lon, -60, 6);
            #endif
        }
        else
            Serial.println("[INJECTPOS];err;usage");
        return;
    }
    else
    // --btn click|double|triple|long : drive the OneButton handlers (OLED pages)
    if(commandCheck(msg_text+2, (char*)"btn ") == 0)
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        const char *what = msg_text + 6;
        if(strncmp(what, "click", 5) == 0)       { singleClick(); Serial.println("[BTN];click"); }
        else if(strncmp(what, "double", 6) == 0) { doubleClick(); Serial.println("[BTN];double"); }
        else if(strncmp(what, "triple", 6) == 0) { tripleClick(); Serial.println("[BTN];triple"); }
        else Serial.println("[BTN];err;usage (click|double|triple)");   // long = deepsleep, not for the bench
        #else
        Serial.println("[BTN];err;no button on this board");
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"oledstat") == 0)
    {
        oledStat();
        return;
    }
    else
    // --udphold [status | outage on|off]: server outage hold ring (bench, RAM only)
    if(commandCheck(msg_text+2, (char*)"udphold") == 0)
    {
        udpHoldBenchCommand(msg_text+2+7);
        return;
    }
    else
    // CLK-01 W0 (docs/campaign-clk-01-20261107.md): display-clock lag instrumentation, RAM only.
    // --clockstat prints one [CLOCK];stat line; --timesrc all|cet|none gates the clock sources;
    // --oledshot / --tdshot print the screen as base64 on the serial line. Nothing is transmitted.
    if(commandCheck(msg_text+2, (char*)"clockstat") == 0)
    {
        clockInstrCmdClockstat();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"timesrc") == 0)
    {
        clockInstrCmdTimesrc(msg_text+2+7);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"oledshot") == 0)
    {
        clockInstrCmdOledshot();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"tdshot") == 0)
    {
        clockInstrCmdTdshot();
        return;
    }
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    else
    // DISP-PAT-01: --tdpattern <0..4> [bl <1..16>] | off  full-screen contrast test pattern, nothing is transmitted.
    if(commandCheck(msg_text+2, (char*)"tdpattern") == 0)
    {
        tdeck_pattern_cmd(msg_text+2+9);    // "tdpattern" is 9 chars
        return;
    }
    #endif
    #if MC_HAS_U8G2
    else
    // --oledtext [-10] [-t<s>] <utf8 text>: show test text on the OLED, nothing is transmitted.
    // Same fold (Latin-1) and fonts as the message display; 6x10 by default, -10 = 10x20, wrapped.
    // Held <s> seconds (default 60, max 600), then the normal pages resume. A leading "-10"/"-t.."
    // is an option, never text. Shoot it with tools/bench/oled_screenshot.py.
    if(commandCheck(msg_text+2, (char*)"oledtext") == 0)
    {
        const char *p = msg_text + 10;       // "--oledtext" is 10 chars
        int oFont = 0, oHold = 60;
        for(;;)
        {
            while(*p == ' ') p++;
            if(strncmp(p, "-10", 3) == 0 && (p[3] == ' ' || p[3] == 0x00)) { oFont = 1; p += 3; }
            else if(strncmp(p, "-t", 2) == 0 && p[2] >= '0' && p[2] <= '9') { oHold = atoi(p + 2); p += 2; while(*p >= '0' && *p <= '9') p++; }
            else break;
        }
        char otext[170] = {0};
        snprintf(otext, sizeof(otext), "%s", p);
        size_t ol = strlen(otext);
        while(ol > 0 && (otext[ol-1] == '\n' || otext[ol-1] == '\r')) otext[--ol] = 0;
        int orc = oledTextTest(otext, oFont, oHold);
        Serial.printf("[OLEDTEXT];%s;font;%s;hold_s;%d\n", orc == 0 ? "ok" : (orc == 1 ? "no display" : "usage: --oledtext [-10] [-t<s>] <text>"),
                      oFont ? "10x20" : "6x10", oHold);
        return;
    }
    #endif
    #if defined(NRF52_SERIES)
    else
    if(commandCheck(msg_text+2, (char*)"ethdrop hw") == 0)
    {
        // ETH-06 bench hook: force the W5100S hardware-reset recovery path (DB0AIS 2026-11-14)
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        #else
        extern void ethDrop(bool forceHwReset);
        ethDrop(true);
        #endif
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"ethdrop") == 0)
    {
        // TM-35 bench hook: run the firmware's recovery path (resetDHCP), timed
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        #else
        extern void ethDrop(bool forceHwReset);
        ethDrop(false);
        #endif
        return;
    }
    #endif
    #if defined(ESP32)
    else
    if(commandCheck(msg_text+2, (char*)"wifidrop") == 0)
    {
        // TM-34 bench hook: driver-side disconnect + re-select, no config change
        wifiDrop();
        return;
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"oledlog on") == 0)
    {
        bOledLog = true;
        Serial.println("[OLED];log;1");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"oledlog off") == 0)
    {
        bOledLog = false;
        Serial.println("[OLED];log;0");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"injectmsg ") == 0)
    {
        char dst[32] = {0};
        const char *p = msg_text + 12;
        while(*p == ' ') p++;
        unsigned int di = 0;
        while(*p && *p != ' ' && di < sizeof(dst) - 1) dst[di++] = *p++;
        while(*p == ' ') p++;
        char text[220] = {0};
        snprintf(text, sizeof(text), "%s", p);
        size_t tl = strlen(text);
        while(tl > 0 && (text[tl-1] == '\n' || text[tl-1] == '\r')) text[--tl] = 0;
        inject_text_message(dst, text, NULL, -60, 8);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"injectraw ") == 0)
    {
        // TM-06(a): feeds hex through the REAL RX path (OnRxDone -> decodeAPRS
        // -> dedup/mheard/relay/display), unlike --injectmsg above. Markers:
        // [INJ];raw;err;<reason> immediately on a bad command, or
        // [INJ];raw;len;<bytes>;res;<decodeAPRS-return> once actually drained
        // (see test_inject_service() in lora_functions.cpp).
        test_inject_raw(msg_text + 12);
        return;
    }
    else
#if defined(ESP32) || defined(BOARD_RAK4630)
    // RX-DEAF-01/02 bench: --rxlatch sets is_receiving once, as a TX-gate IRQ-poll hit does
    // (esp32_main.cpp TX gate) or the nRF52 OnHeaderDetect() ISR latch (RX-DEAF-02); --rxlatch state only reads it. Both run in the loop task, like checkRX().
    if(commandCheck(msg_text+2, (char*)"rxlatch state") == 0)
    {
        Serial.printf("[INJ];rxlatch;state;%u\n", (unsigned)(bool)is_receiving);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"rxlatch") == 0)
    {
        const bool was = is_receiving;
        is_receiving = true;
        Serial.printf("[INJ];rxlatch;set;was;%u\n", (unsigned)was);
        return;
    }
    else
#endif
    if(commandCheck(msg_text+2, (char*)"injecttempnan on") == 0 || commandCheck(msg_text+2, (char*)"injecttempnan off") == 0)
    {
        // POS-NAN-01 bench: the temperature fed into PositionToAPRS() becomes NaN (RAM only)
        const bool on = commandCheck(msg_text+2, (char*)"injecttempnan on") == 0;
        test_inject_tempnan_set(on);
        Serial.printf("[INJ];tempnan;%u\n", (unsigned)on);
        return;
    }
    else
#if INSTRUMENT_ENABLED
    if(commandCheck(msg_text+2, (char*)"inject ") == 0)
    {
        // G9-HN bench (INSTRUMENT builds only, RAM only): "rxdrop <CALL>|off",
        // "fakegw <CALL>|off", "g9alias on|off". Calls are matched exactly (uppercase).
        if(!test_inject_command(msg_text+9))
            Serial.println("[INJ];inject;err;usage");
        return;
    }
    else
#endif
    if(commandCheck(msg_text+2, (char*)"loratx ") == 0)
    {
        // TM-06(b): non-blocking TX burst -- n frames (cap 20) at ms intervals
        // (floor 100) into the normal TX ring, for LoRa SPI/TX bench work.
        int n = 0, ms = 0;
        if(sscanf(msg_text+9, "%d %d", &n, &ms) == 2)
            test_inject_loratx(n, ms);
        else
            Serial.println("[INJ];loratx;err;usage");
        return;
    }
    else
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    if(commandCheck(msg_text+2, (char*)"touch ") == 0)
    {
        // --touch tap <x> <y> [ms] | --touch down <x> <y> | --touch up
        char subcmd[8] = {0};
        int  x = 0, y = 0, ms = 0;
        const int nf = sscanf(msg_text+8, "%7s %d %d %d", subcmd, &x, &y, &ms);   // LIVE-HAZ-01: subcmd alone, or with x y
        if((nf == 1 && strcmp(subcmd, "up") == 0) || nf >= 3)   // tap/down need coordinates
            tdeck_touch_inject(subcmd, x, y, ms);
        else
            Serial.println("[TOUCH];err;usage");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"uistat") == 0)
    {
        tdeck_dbg_uistat();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"tab list") == 0)
    {
        tdeck_dbg_tab_list();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"tab ") == 0)
    {
        int idx = -1;
        if(!cmdArgInt(msg_text+6, &idx))
            idx = -1;
        tdeck_dbg_tab(idx);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"key ") == 0)
    {
        // --key <text>   inject keyboard characters (\n = Enter, \b = Backspace)
        tdeck_dbg_key(msg_text+6);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"balledges") == 0)
    {
        tdeck_dbg_balledges(strstr(msg_text, "reset") != NULL);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"ball ") == 0)
    {
        // --ball <up|down|left|right|click> <n>
        char dir[8] = {0};
        int n = 0;
        if(sscanf(msg_text+7, "%7s %d", dir, &n) == 2)
            tdeck_dbg_ball(dir, n);
        else
            Serial.println("[BALL];err;usage");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"scroll ") == 0)
    {
        // --scroll <tab> <dy>   dy > 0 scrolls down, < 0 up
        int tab = 0, dy = 0;
        if(sscanf(msg_text+9, "%d %d", &tab, &dy) == 2)
            tdeck_dbg_scroll(tab, dy);
        else
            Serial.println("[SCROLL];err;usage");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"framedump") == 0)
    {
        tdeck_dbg_framedump_arm(true);   // dumps at the next full-screen flush
        tdeck_dbg_invalidate();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"blink ") == 0)
    {
        int n = 10;
        if(!cmdArgInt(msg_text+8, &n))
            n = 10;
        tdeck_dbg_blink(n);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"disptest") == 0)
    {
        // TM-41: --disptest [full|invert|colors|square|circle|triangle] [stride]
        char phase[16] = {0};
        int stride = 0;
        if(sscanf(msg_text+10, "%15s %d", phase, &stride) < 2)   // LIVE-HAZ-01
            stride = 0;
        tdeck_dbg_disptest(phase, stride);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"mapzoom in") == 0)
    {
        tdeck_dbg_mapzoom(1);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"mapzoom out") == 0)
    {
        tdeck_dbg_mapzoom(-1);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"reflush") == 0)
    {
        tdeck_dbg_reflush();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"invalidate") == 0)
    {
        tdeck_dbg_invalidate();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"sdtest") == 0)
    {
        unsigned long t0 = millis();
        bool ex = SD.exists("/mc_probe_does_not_exist");
        Serial.printf("[SDTEST];exists;%d;t_ms;%lu\n", ex ? 1 : 0, (unsigned long)(millis() - t0));
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"audiodbg ") == 0)
    {
        int iAudNew = 0;
        if(cmdArgInt(msg_text+11, &iAudNew))   // LIVE-HAZ-01: not a number -> mode unchanged
            audio_dbg_mode = iAudNew;
        Serial.printf("[AUDIO];dbg;mode;%d\n", audio_dbg_mode);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"tft state") == 0)
    {
        tdeck_dbg_tft(2);
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"screencrc") == 0)
    {
        tdeck_dbg_screencrc();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"playtone ") == 0)
    {
        char what[64] = {0};
        snprintf(what, sizeof(what), "%s", msg_text+11);
        size_t wl = strlen(what);
        while(wl > 0 && (what[wl-1] == '\n' || what[wl-1] == '\r' || what[wl-1] == ' ')) what[--wl] = 0;
        audio_play_tone(what);
        return;
    }
    else
#endif
    if(commandCheck(msg_text+2, (char*)"instreset") == 0)
    {
        instrument_reset();
        return;
    }
    #if (defined(ESP32) && !defined(DISABLE_NET_CONSOLE)) || defined(NRF52_SERIES)
    // DISABLE_NET_CONSOLE (E22_XML): kein WiFi-Include-Pfad und kein RAM-Budget
    // fuer den Bench-Hook -- der Block entfaellt dort komplett.
    //
    // nRF52 was added 2026-09-11: `bench_srvip` already linked there
    // (udp_functions.cpp is in the nRF52 build filter) but nothing read it, so
    // the board could only ever talk to a real MeshCom server -- it has no DNS
    // resolver on the Ethernet path and every branch of NrfETH::startUDP()
    // assigns a hardcoded literal. Without this the UDP-1990 golden captures
    // of the test plan's steps H6/H7 cannot be driven on RAK4631 at all.
    // The override is RAM-only on both platforms and must therefore be applied
    // in place, never across a reboot.
    else
    if(commandCheck(msg_text+2, (char*)"srvip ") == 0)
    {
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        return;
        #endif
        // TM-31 bench hook: MeshCom server override (0.0.0.0 clears), RAM only,
        // takes effect at the next startMeshComUDP() (--reboot or WiFi restart).
        extern IPAddress bench_srvip;
        #if defined(NRF52_SERIES)
        extern void nrfEthRestartUDP();
        #endif
        IPAddress ip;
        if(ip.fromString(msg_text+8))
        {
            bench_srvip = ip;
            // Octets, not ip.toString(): the nRF52 IPAddress (RAK13800_W5100S)
            // has no toString(). The rendered text is identical on both
            // platforms, so the console line stays byte-for-byte what it was.
            Serial.printf("[SRVIP];%i.%i.%i.%i;set\n", ip[0], ip[1], ip[2], ip[3]);
            // Re-run the UDP bring-up now so the override takes effect without a
            // reboot (the override lives in RAM only). Keyed on the driver state,
            // not on hasIPaddress: after the boot retry gave up, a driver-side
            // reconnect is never harvested (TM-34 F3 blind window, seen live
            // 2026-08-29: got_ip at 53 s, no startMeshComUDP() until the 5-min
            // restart) -- this hook doubles as the manual harvest for the bench.
            #if defined(ESP32)
            if(WiFi.status() == WL_CONNECTED)
            {
                extern WiFiUDP Udp;
                Udp.stop();
                startMeshComUDP();
            }
            else
                Serial.println("[SRVIP];note;WiFi not connected, applies at the next bring-up");
            #else
            // nRF52: apply now, exactly as the ESP32 branch does. The override
            // lives in RAM only, so "use --reboot" -- the first shape of this
            // hook -- destroyed the value before startUDP() could read it, and
            // the node went on talking to the hardcoded server. Re-entering
            // startUDP() from here is safe: it is public, and its normal
            // caller initethDHCP() runs in the same loop task that dispatches
            // this command.
            nrfEthRestartUDP();
            #endif
        }
        else
            Serial.println("[SRVIP];err;usage --srvip a.b.c.d");
        return;
    }
    #endif
    else
    if(commandCheck(msg_text+2, (char*)"ntpsync") == 0)
    {
        // NTP-01 bench hook: trigger an immediate NtpAsync refresh outside
        // the normal 15-min caller cadence (esp32_main.cpp / nrf52_main.cpp
        // both force requestNow() every 15 min, see docs/ntp-timing.md).
        // Shared across both platforms: exactly one `timeClient` global is
        // linked per build -- udp_functions.cpp on ESP32, nrf_eth.cpp on
        // nRF52, both guarded by their own #ifdef -- so a plain extern
        // resolves either way, same as bench_srvip above resolves only on
        // ESP32. The class is non-blocking by design (src/ntp_async.h): this
        // command only triggers the request, the outcome (ok/timeout/
        // txfail/kod) prints asynchronously off the [NTP];... markers
        // NtpAsync::loop()/tryConsume() already emit -- see
        // tools/bench/experiments/ntpsync.py, which parses exactly those.
        #if defined(NRF52_NO_ETH)
        printfdeb(NRF52_NO_ETH_MSG);
        return;
        #endif
        extern NtpAsync timeClient;

        if(!meshcom_settings.node_hasIPaddress)
        {
            Serial.println("[NTPSYNC];err;no IP address");
        }
        else if(timeClient.isPending())
        {
            // requestNow() only rewrites _nextDueMs -- while a request is
            // already in flight that has no effect until its own <=2.5s
            // timeout (ntp_async.h::isPending() doc comment). Report it
            // instead of silently doing nothing.
            Serial.println("[NTPSYNC];busy;request already in flight");
        }
        else
        {
            timeClient.requestNow();
            // NTP-01 Nachtrag (Bench-Regression): mit GPS-Fix pumpt der
            // 15-min-Block in esp32_main.cpp nicht -- ein Pump hier feuert
            // den Send sofort, danach haelt dort (!posinfo_fix ||
            // isPending()) den Block offen, bis ok/timeout gemeldet ist.
            timeClient.loop();
            Serial.println("[NTPSYNC];requested");
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"flashpoke ") == 0)
    {
        // TM-32 bench hook: write a raw (possibly out-of-range) radio value to
        // the settings and save -- the next boot must report [FLASH]...sanitized.
        char field[16] = {0};
        float fval = 0;
        if(sscanf(msg_text+12, "%15s %f", field, &fval) == 2)
        {
            bool ok = true;
            if(strcmp(field, "sf") == 0) meshcom_settings.node_sf = (int)fval;
            else if(strcmp(field, "cr") == 0) meshcom_settings.node_cr = (int)fval;
            else if(strcmp(field, "bw") == 0) meshcom_settings.node_bw = fval;
            else if(strcmp(field, "power") == 0) meshcom_settings.node_power = (int)fval;
            else if(strcmp(field, "freq") == 0) meshcom_settings.node_freq = fval;
            else if(strcmp(field, "country") == 0) meshcom_settings.node_country = (int)fval;
            else ok = false;
            if(ok)
            {
                save_settings();
                Serial.printf("[FLASHPOKE];%s;%g;saved\n", field, (double)fval);
            }
            else
                Serial.println("[FLASHPOKE];err;unknown field (sf|cr|bw|power|freq|country)");
        }
        else
            Serial.println("[FLASHPOKE];err;usage --flashpoke <field> <value>");
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"instr") == 0)
    {
        instrument_report_heap("instr");
        instrument_report_heapwifi();
        instrument_report_timing();
        instrument_report_gui();
        return;
    }
    ///////////////////////////////////////////////////////////////////////////
#endif
    else
    if(commandCheck(msg_text+2, (char*)"lora") == 0)
    {
        snprintf(print_buff, sizeof(print_buff), "--MeshCom %-4.4s%-1.1s\n...LoRa RF-Frequ: <%.4f MHz>\n...LoRa RF-Power: <%i dBm>\n...LoRa RF-BW:    <%.0f kHz>\n...LoRa RF-SF:    <%i>\n...LoRa RF-CR:    <4/%i>\n", SOURCE_VERSION, SOURCE_VERSION_SUB,
                getFreq(), getPower(), getBW(), getSF(), getCR());

        #if defined(BOARD_TBEAM_1W)
        {
            // TBEAM1W-PWR-02: setting, effective setting after the supply cap, estimated output
            char _ptxt[96];
            tbeam1wPowerText(_ptxt, sizeof(_ptxt), getPower(), tbeam1wCurrentCap(), tbeam1wCapBatteryBand());
            size_t _l = strlen(print_buff);
            snprintf(print_buff + _l, sizeof(print_buff) - _l, "...LoRa TX power:  <%s>\n", _ptxt);
        }
        #endif

        if(ble)
        {
            addBLECommandBack(print_buff);
        }
        else
        {
            printf("\n%s", print_buff+2);
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"mheard") == 0 || commandCheck(msg_text+2, (char*)"mh") == 0)
    {
        // W4b (docs/meshcom5-campaign.md Welle 4, Konzept 4.6/4.9): showMHeard()
        // ist mit mheard_functions.* weg -- Quelle ist nur noch die Topologie
        // (src/nbr_views.h), 12h-Fenster, neueste zuerst, dieselben Felder wie
        // die Web-MHeard-Seite (web_functions.cpp: sub_page_mheard()).
        uint16_t now_min = uptimeMin16();
        bool bClockValid = (mcClockYearValid(meshcom_settings.node_date_year, mcBuildYear(__DATE__)));
        unsigned long nowEpoch = bClockValid ? getUnixClock() : 0;

        uint8_t *mh_idx = (uint8_t *)malloc((size_t)NBR_MAX_ROWS);
        if(mh_idx == NULL)
        {
            printfdeb("[MH] not enough memory\n");
            return;
        }

        int mh_total = nbrMhRows(nbrMatrix, now_min, 12 * 60, mh_idx, NBR_MAX_ROWS);
        printfdeb("[MH] window=720min rows=%d\n", mh_total);

        int mh_shown = (mh_total < NBR_MAX_ROWS) ? mh_total : NBR_MAX_ROWS;
        for(int k = 0; k < mh_shown; k++)
        {
            NbrMhView v;
            if(!nbrMhGet(nbrMatrix, mh_idx[k], now_min, &v))
                continue;

            char ts[24];
            if(bClockValid)
            {
                // Sekunde aus dem Slot statt der Zeilenminute (Konzept 4.6).
                unsigned long base = nowEpoch - (nowEpoch % 60UL) - (unsigned long)v.age_min * 60UL;
                if(v.sec < 60)
                    base += v.sec;
                base += (unsigned long)(long)(meshcom_settings.node_utcoff * 3600.0);
                snprintf(ts, sizeof(ts), "%s", convertUNIXtoString(base).c_str());
            }
            else
            {
                snprintf(ts, sizeof(ts), "age %umin", (unsigned)v.age_min);
            }

            char rssiTxt[8];
            if(v.rssi == NBR_MH_RSSI_UNKNOWN)
                snprintf(rssiTxt, sizeof(rssiTxt), "NA");
            else
                snprintf(rssiTxt, sizeof(rssiTxt), "%d", (int)v.rssi);

            char snrTxt[8];
            if(v.snr == NBR_SNR_UNKNOWN)
                snprintf(snrTxt, sizeof(snrTxt), "NA");
            else
                snprintf(snrTxt, sizeof(snrTxt), "%d", (int)v.snr);

            char hmTxt[8];
            if(v.hm_snr == NBR_SNR_UNKNOWN)
                snprintf(hmTxt, sizeof(hmTxt), "NA");
            else
                snprintf(hmTxt, sizeof(hmTxt), "%d", (int)v.hm_snr);

            // DIST wie auf der Web-Seite aus der eigenen Position gerechnet,
            // 0/0 = unbekannt (dieselbe Regel wie src/mh_phone.h).
            char distTxt[12];
            bool haveOwnPos = !(meshcom_settings.node_lat == 0.0 && meshcom_settings.node_lon == 0.0);
            if(nbrPosKnown(v.lat, v.lon) && haveOwnPos)
                snprintf(distTxt, sizeof(distTxt), "%.1f", gps.distanceBetween(v.lat, v.lon, nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c), nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c)) / 1000.0);
            else
                snprintf(distTxt, sizeof(distTxt), "NA");

            char latTxt[12], lonTxt[12];
            if(nbrPosKnown(v.lat, v.lon))
            {
                double a = v.lat, o = v.lon;
                snprintf(latTxt, sizeof(latTxt), "%c%06.3f", (a < 0) ? 'S' : 'N', fabs(a));
                snprintf(lonTxt, sizeof(lonTxt), "%c%07.3f", (o < 0) ? 'W' : 'E', fabs(o));
            }
            else
            {
                snprintf(latTxt, sizeof(latTxt), "NA");
                snprintf(lonTxt, sizeof(lonTxt), "NA");
            }

            char altTxt[8];
            if(v.alt == NBR_MH_ALT_UNKNOWN)
                snprintf(altTxt, sizeof(altTxt), "NA");
            else
                snprintf(altTxt, sizeof(altTxt), "%d", (int)v.alt);

            printfdeb("[MH] call=%s %s typ=%s hw=%s mod=%01X/%01X rssi=%sdBm snr=%sdB dist=%skm ncnt=%u age=%umin hm=%sdB role=%c ex=%u nb=%u gw=%c lat=%s lon=%s alt=%sm\n",
                       v.call, ts, nbrPayloadTypeName(v.plt), nbrHardwareName(v.hw),
                       (v.mod >> 4), (v.mod & 0x0f), rssiTxt, snrTxt, distTxt, (unsigned)v.ncnt,
                       (unsigned)v.age_min, hmTxt, v.role ? v.role : '-', (unsigned)v.ex, (unsigned)v.nb,
                       v.gw ? 'Y' : 'N', latTxt, lonTxt, altTxt);
        }
        free(mh_idx);

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"path") == 0 || commandCheck(msg_text+2, (char*)"hey") == 0)
    {
        // W4b (Konzept 4.7, Abb. 11): eine Zeile je Absender aus
        // nbrRouteCount()/nbrRouteGet() -- kein Index-Array noetig, der
        // laufende Index geht direkt hinein. "via": bei einer 2-Hop-Zeile die
        // direkten Nachbarn B (schon in entry), bei einem Horizont-Eintrag die
        // Eintrittszeilen A, ergaenzt -- wo billig -- um die B's, ueber die
        // jedes A hereinkommt (dieselbe Logik wie sub_page_path() in
        // web_functions.cpp).
        uint16_t now_min = uptimeMin16();

        int path_total = nbrRouteCount(nbrMatrix, now_min);
        printfdeb("[PATH] rows=%d\n", path_total);

        for(int i = 0; i < path_total; i++)
        {
            NbrRouteView r;
            if(!nbrRouteGet(nbrMatrix, i, now_min, &r))
                continue;

            char via_buf[200] = {0}; // Weg-Text dieser Zeile, kein Zeilen-Array; Stack ist fuer 200 B gut
            int vpos = 0;
            for(int a = nbrMaskNext(r.entry, -1); a >= 0 && vpos >= 0 && vpos < (int)sizeof(via_buf); a = nbrMaskNext(r.entry, a))
            {
                NbrRowView av;
                const char *acall = nbrRowGet(nbrMatrix, a, &av) ? av.call : "?";

                if(r.is_row)
                { // 2-Hop-Zeile: entry IST schon die B-Menge (die direkten Nachbarn)
                    vpos += snprintf(via_buf + vpos, sizeof(via_buf) - vpos, "%s%s", (vpos > 0) ? "," : "", acall);
                    continue;
                }

                NbrMask viaB = nbrMaskAnd(nbrHearersMask(nbrMatrix, a, now_min), nbrDirectMask(nbrMatrix, now_min));
                if(nbrMaskEmpty(viaB))
                {
                    vpos += snprintf(via_buf + vpos, sizeof(via_buf) - vpos, "%s%s", (vpos > 0) ? "," : "", acall);
                    continue;
                }
                for(int b = nbrMaskNext(viaB, -1); b >= 0 && vpos >= 0 && vpos < (int)sizeof(via_buf); b = nbrMaskNext(viaB, b))
                {
                    NbrRowView bv;
                    const char *bcall = nbrRowGet(nbrMatrix, b, &bv) ? bv.call : "?";
                    vpos += snprintf(via_buf + vpos, sizeof(via_buf) - vpos, "%s%s>%s", (vpos > 0) ? "," : "", acall, bcall);
                }
            }

            printfdeb("[PATH] call=%s hops=%u g=%c age=%umin via=%s\n", r.call, (unsigned)r.hops, r.gw ? 'Y' : 'N', (unsigned)r.age_min, via_buf);
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"neighbours") == 0 || commandCheck(msg_text+2, (char*)"nbr") == 0)
    {
        uint16_t now_min = uptimeMin16();

        // Konzept 4.2/4.5: "leer" heisst wirklich noch nichts gehoert, nicht
        // nur ausserhalb des 720-min-Fensters -- Zeile 0 traegt vor der
        // ersten OnRxDone-Ausfuehrung (Lazy Init dort) noch kein Rufzeichen.
        // W2c CONTRACT: Zeile 0 nur noch ueber nbrRowGet() lesen -- das rows-
        // Feld der Matrix ist seit dem Kantenpool-Umbau nicht mehr oeffentlich.
        NbrRowView r0v;
        if(!nbrRowGet(nbrMatrix, 0, &r0v) || r0v.call[0] == 0x00)
        {
            printfdeb("[NBR] empty\n");
            return;
        }

        // N-22: eigener Static statt Stack -- der Loop-Task hat auf nRF52 nur
        // 4 KB, das Kommando laeuft ausschliesslich dort (Fix 9ce62aa0, frueher
        // an showMHeard() aus mheard_functions.cpp festgemacht, das mit W4b weg ist).
        // 300 statt 200: Zeile 0 mit 20 Hoerern plus Reichweite und Alter
        // liegt ueber 200 Zeichen, snprintf kappte dann stumm (Advisor L1).
        // nbr_buf bleibt static (fest 300 B, skaliert nicht mit NBR_MAX_ROWS).
        // W2c (Orchestrator-Review 2026-09-25, zweite Runde): nbr_rows[]/
        // ex_idx[] sind jetzt bis zu NBR_MAX_ROWS==128 (S3/nRF52) statt
        // vormals <= 21 -- zusammen 256 B, die NICHT permanent im BSS liegen
        // sollen (selten benutztes Kommando). Ein malloc()-Block statt zweier
        // static-Arrays, free() vor jedem Rueckkehrpunkt danach.
        static char nbr_buf[300];
        uint8_t *nbr_scratch = (uint8_t *)malloc(2 * (size_t)NBR_MAX_ROWS);
        if(nbr_scratch == NULL)
        {
            printfdeb("[NBR] not enough memory\n");
            return;
        }
        uint8_t *nbr_rows = nbr_scratch + 0 * NBR_MAX_ROWS;
        uint8_t *ex_idx = nbr_scratch + 1 * NBR_MAX_ROWS;

        uint8_t nbr_n = 0;
        nbr_rows[nbr_n++] = 0;

        for(int i = 1; i < NBR_MAX_ROWS; i++)
        {
            NbrRowView v;
            if(nbrRowGet(nbrMatrix, i, &v) && nbrFresh(v.last_min, now_min))
                nbr_rows[nbr_n++] = (uint8_t)i;
        }

        int ex_n = nbrExclusive(nbrMatrix, now_min, ex_idx, NBR_MAX_ROWS);

        if(ex_n == -1)
        {
            printfdeb("[NBR] window=%dmin rows=%d now=%d verdict=nothing-heard\n", NBR_WINDOW_MIN, nbr_n, now_min);
        }
        else if(ex_n > 0)
        {
            int vpos = snprintf(nbr_buf, sizeof(nbr_buf), "[NBR] window=%dmin rows=%d now=%d verdict=exclusive:",
                                 NBR_WINDOW_MIN, nbr_n, now_min);

            for(int i = 0; i < ex_n && i < NBR_MAX_ROWS && vpos > 0 && vpos < (int)sizeof(nbr_buf); i++)
            {
                NbrRowView ev;
                const char *ecall = nbrRowGet(nbrMatrix, ex_idx[i], &ev) ? ev.call : "?";
                vpos += snprintf(nbr_buf+vpos, sizeof(nbr_buf)-vpos, "%s%s", (i > 0) ? "," : "", ecall);
            }

            printfdeb("%s\n", nbr_buf);
        }
        else
        {
            printfdeb("[NBR] window=%dmin rows=%d now=%d verdict=redundant\n", NBR_WINDOW_MIN, nbr_n, now_min);
        }

        for(int k = 0; k < nbr_n; k++)
        {
            int flen = nbrFormatRow(nbrMatrix, nbr_rows[k], now_min, nbr_buf, sizeof(nbr_buf));
            if(flen > 0)
                printfdeb("[NBR] %s%s\n", nbr_buf, (flen >= (int)sizeof(nbr_buf)) ? " ..." : "");
        }

        free(nbr_scratch);
        return;
    }
    else
    // --nbrcheck: Konsistenz Masken <-> Kantenpool (nbrCheck(), nbr_matrix.h),
    // unabhaengig von --nbrdebug. 0/0/0/0 heisst konsistent.
    if(commandCheck(msg_text+2, (char*)"nbrcheck") == 0)
    {
        NbrCheck c;
        nbrCheck(nbrMatrix, &c);
        printfdeb("[NBR] check rows=%u edges=%u mask_extra=%u mask_missing=%u edge_bad=%u edge_dup=%u -> %s\n",
                  (unsigned)c.rows, (unsigned)c.edges, (unsigned)c.mask_extra, (unsigned)c.mask_missing,
                  (unsigned)c.edge_bad, (unsigned)c.edge_dup,
                  (c.mask_extra || c.mask_missing || c.edge_bad || c.edge_dup) ? "INCONSISTENT" : "ok");
        return;
    }

    if(commandCheck(msg_text+2, (char*)"nbrreset") == 0)
    {
        uint16_t now_min = uptimeMin16();

        nbrReset(nbrMatrix, now_min);

        printfdeb("[NBR] reset\n");

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"showi2c") == 0)
    {
        String stri2c = "not available";

        stri2c = scanI2C();

        snprintf(print_buff, sizeof(print_buff), "%s", stri2c.c_str());

        if(ble)
        {
            addBLECommandBack(print_buff);
        }
        else
        {
            printf("\n\n%s", print_buff);
        }

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"setgrc") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s;", msg_text+9);

        int igrc=1;
        String strdec = "";
        
        for(int iset=0;iset<6;iset++)
            meshcom_settings.node_gcb[iset]=0;

        for(int iset=0; iset<(int)strlen(_owner_c); iset++)
        {
            if(_owner_c[iset] == ';')
            {
                meshcom_settings.node_gcb[igrc-1] = strdec.toInt();
                
                // GRP 0...99999
                if(meshcom_settings.node_gcb[igrc-1] < 0 || meshcom_settings.node_gcb[igrc-1] > 99999)
                    meshcom_settings.node_gcb[igrc-1] = 0;

                strdec="";

                igrc++;
                if(igrc > 6)
                    break;
            }
            else
            {
                strdec.concat(_owner_c[iset]);
            }
        }

        if(ble)
        {
            bInfo = true;
        }

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"seset") == 0)
    {
        bSensSetting=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"wifiset") == 0)
    {
        bWifiSetting=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"nodeset") == 0)
    {
        bNodeSetting=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"analogset") == 0)
    {
        bAnalogSetting=true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprsmc ") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+9);

        String strCallSign = _owner_c;
        
        strCallSign.toUpperCase();
    
        snprintf(meshcom_settings.node_aprsmc, sizeof(meshcom_settings.node_aprsmc), "%s", strCallSign.c_str());

        save_settings();

        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"aprsset") == 0)
    {
        sendAPRSset();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"conffin") == 0)
    {
        sendConfigFinish();
        return;
    }
    else
    if(commandCheck(msg_text+2, (char*)"regex") == 0)
    {
        snprintf(_owner_c, sizeof(_owner_c), "%s", msg_text+8);

        String strCallSign = _owner_c;
        
        strCallSign.toUpperCase();
    
        if(checkRegexCall(strCallSign))
        {
            printfdeb("\n%s match\n", strCallSign.c_str());
        }
        else
        {
            printfdeb("\n%s no match\n", strCallSign.c_str());
        }

        return;
    }

    //////////////////////////////////////////////////////////////////////////////
    // telemetry settings
    else
    if(commandCheck(msg_text+2, (char*)"parm ") == 0)
    {
        // TELE-WEB-01: validate the raw argument before anything is cut; a refusal keeps the old value
        const char *why = NULL;

        if(!telLabelListOk(msg_text+7, &why))
        {
            cmdRefuse("parm: %s\n", why);
            return;
        }

        snprintf(meshcom_settings.node_parm, sizeof(meshcom_settings.node_parm), "%s", msg_text+7);

        save_settings();

        bReturn = true;
    }
    else
    if(commandCheck(msg_text+2, (char*)"unit ") == 0)
    {
        // TELE-WEB-01: validate the raw argument before anything is cut; a refusal keeps the old value
        const char *why = NULL;

        if(!telLabelListOk(msg_text+7, &why))
        {
            cmdRefuse("unit: %s\n", why);
            return;
        }

        snprintf(meshcom_settings.node_unit, sizeof(meshcom_settings.node_unit), "%s", msg_text+7);

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"format ") == 0)
    {
        // max. 50 char
        msg_text[59]=0x00;

        snprintf(meshcom_settings.node_format, sizeof(meshcom_settings.node_format), "%s", msg_text+9);

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"eqns ") == 0)
    {
        // max. 50 char
        msg_text[57]=0x00;

        snprintf(meshcom_settings.node_eqns, sizeof(meshcom_settings.node_eqns), "%s", msg_text+7);

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"values ") == 0)
    {
        // TELE-WEB-01: validate the raw argument before anything is cut; a refusal keeps the old value
#if defined(ENABLE_LTR390) || defined(ENABLE_WIND)
        const bool bWxBuilt = true;
#else
        const bool bWxBuilt = false;
#endif
        const char *why = NULL;

        if(!telValuesListOk(msg_text+9, bWxBuilt, &why))
        {
            cmdRefuse("values: %s\n", why);
            return;
        }

        snprintf(meshcom_settings.node_values, sizeof(meshcom_settings.node_values), "%s", msg_text+9);

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"ptime ") == 0)
    {
        bArgOk = cmdArgInt(msg_text+8, &iVar);

        if(!bArgOk) { cmdArgNotNumber("ptime", msg_text+8); return; }

        // nearest bound of 5..120 minutes; the old fallback TELEMETRY_INTERVAL is 30*60 and landed
        // at 1800 minutes (30 hours)
        meshcom_settings.node_parm_time = prodClampPtime(iVar);

        bReturn = true;

        save_settings();
    }
    else
    if(commandCheck(msg_text+2, (char*)"tel") == 0)
    {
        bTelemetry=true;
    }
    //
    //////////////////////////////////////////////////////////////////////////////

    if(bTelemetry)
    {
        if(ble)
        {
            JsonDocument tmdoc;
            tmdoc["TYP"] = "TM";
            tmdoc["PARM"] = meshcom_settings.node_parm;
            tmdoc["UNIT"] = meshcom_settings.node_unit;
            tmdoc["FORMAT"] = meshcom_settings.node_format;
            tmdoc["EQNS"] = meshcom_settings.node_eqns;
            tmdoc["VALES"] = meshcom_settings.node_values;
            tmdoc["PTIME"] = meshcom_settings.node_parm_time;

            sendBleJsonRegister(tmdoc); // JSN-01
        }

        if(!bRxFromPhone)
        {
            printfdeb("\n\nMeshCom %-4.4s%-1.1s\n", SOURCE_VERSION, SOURCE_VERSION_SUB);

            printfdeb("PARM:   %s\nUNIT:   %s\nFORMAT: %s\nEQNS:   %s\nVALUES: %s\nPTIME:  %i\n\n", meshcom_settings.node_parm, meshcom_settings.node_unit, meshcom_settings.node_format, meshcom_settings.node_eqns, meshcom_settings.node_values, meshcom_settings.node_parm_time);
            printfdeb("POSPARMKEEP: %s\n", meshcom_settings.node_posparmk ? "on" : "off");   // --posparmkeep
            {   // --posvalues
                char pvkw[POS_VALS_KW_MAX], pvleft[POS_VALS_KW_MAX];
                const bool pvuse = posValsInUse(meshcom_settings.node_posvals);
                posValsToKw(pvuse ? meshcom_settings.node_posvals : "", pvkw, sizeof(pvkw));   // "off" / "none" / list
                pvleft[0] = 0;
                if(pvuse)
                    posValsLeftOutKw(pvleft, sizeof(pvleft));
                printfdeb("POSVALUES: %s%s%s%s\n", pvkw, pvleft[0] ? " (left out: " : "", pvleft, pvleft[0] ? ")" : "");
            }
            printfdeb("UVTAG: %s%s\n\n", meshcom_settings.node_uvtag ? "on" : "off",   // --uvtag
#if defined(ENABLE_LTR390)
                      ""
#else
                      " (no UV sensor in this build)"
#endif
                      );
        }

        return;
    }
    else
    if(bWeather)
    {

        if(ble)
        {
            JsonDocument wdoc;

            bleWxFixedKeys(wdoc, meshcom_settings);   // every key always, 0 = no value (APP-INFO-QNH-01)
            {
                // APP-SENS-01: which quantities are valid now (VOK) and which a switched-on sensor fails to deliver (VBAD)
                uint16_t svok = 0, svbad = 0;
                sensMasksNow((uint32_t)millis(), &svok, &svbad);
                bleWxValidKeys(wdoc, svok, svbad);
            }
             
            // BLE-FB-01: live values for the app, read only (the telemetry windows belong to wx_telemetry.h and are
            // never reset here). A key is absent when the sensor is off or has no sample yet:
            //   UVI   UV index mean (--uv on, LTR390)
            //   WSPD  wind speed mean in km/h (--wind on)
            //   WGST  wind gust in km/h (--wind on)
            // W is ~139 JSON bytes typical; it must stay <= BLE_JSON_PAYLOAD_MAX 244 in the worst case.
            {
                float wxv = 0.0f;
                #if defined(ENABLE_LTR390)
                if(bUVON && wxMeanGet(&wx_uv_mean, &wxv))
                    wdoc["UVI"] = roundf(wxv * 10.0f) / 10.0f;
                #endif
                #if defined(ENABLE_WIND)
                if(bWINDON && wxMeanGet(&wx_wind_mean, &wxv))
                    wdoc["WSPD"] = roundf(wxv * 10.0f) / 10.0f;
                if(bWINDON && wxGustGet(&wx_wind_gust, &wxv))
                    wdoc["WGST"] = roundf(wxv * 10.0f) / 10.0f;
                #endif
                (void)wxv;
            }

            sendBleJsonRegister(wdoc); // JSN-01
        }

        if(!bRxFromPhone)
        {
            char cbme[10]={0};
            if(bBMPON || bBMEON)
                snprintf(cbme, sizeof(cbme), " (%s)", (bmx_found?"found":"error"));

            char cbmp3[10]={0};
            if(bBMP3ON)
                snprintf(cbmp3, sizeof(cbmp3), " (%s)", (bmp3_found?"found":"error"));

            char c680[10]={0};
            if(bBME680ON)
                snprintf(c680, sizeof(c680), " (%s)",  (bme680_found?"found":"error"));

            char c811[10]={0};
            if(bMCU811ON)
                snprintf(c811, sizeof(c811), " (%s)",  (mcu811_found?"found":"error"));

            char cAHT20[10]={0};
            if(bAHT20ON)
                snprintf(cAHT20, sizeof(cAHT20), " (%s)",  (aht20_found?"found":"error"));

            char cSHT21[10]={0};
            if(bSHT21ON)
                snprintf(cSHT21, sizeof(cSHT21), " (%s)",  (sht21_found?"found":"error"));

            char cone[10]={0};
            char cdht[16]={0};
            if(bONEWIRE)
            {
                snprintf(cone, sizeof(cone), " (%s)",  (one_found?"found":"error"));
                snprintf(cdht, sizeof(cdht), " (%s)",  dht_status_word(dht_found, dht_ok, dht_probe_left));
            }

            printfdeb("\n\nMeshCom %-4.4s%-1.1s\n...BMP280: %s / BME280: %s%s\n...BMP390: %s%s\n...BME680: %s%s\n...MCU811: %s%s\n...AHT20: %s%s\n...SHT21: %s%s\n...INA226: %s\n...LPS33: %s (RAK)\n", SOURCE_VERSION, SOURCE_VERSION_SUB,
            (bBMPON?"on":"off"), (bBMEON?"on":"off"), cbme, (bBMP3ON?"on":"off"), cbmp3, (bBME680ON?"on":"off"), c680, (bMCU811ON?"on":"off"), c811, (bAHT20ON?"on":"off"), cAHT20, (bSHT21ON?"on":"off"), cSHT21, (bINA226ON?"on":"off"), (bLPS33?"on":"off"));

            #if defined(ENABLE_LTR390)
            printfdeb("...LTR390: %s%s\n", (bUVON?"on":"off"), bUVON ? (ltr390_found ? " (found)" : " (error)") : "");
            #endif
            #if defined(ENABLE_WIND)
            if(bWINDON)
                printfdeb("...WIND: on (pin %i, cal %.2f)\n", meshcom_settings.node_wind_pin, meshcom_settings.node_wind_cal);
            else
                printfdeb("...WIND: off\n");
            #endif

            printfdeb("...ONEWIRE: %s (%i) DS18%s DHT%i%s\n", (bONEWIRE?"on":"off"), meshcom_settings.node_owgpio, cone, meshcom_settings.node_dht_type, cdht);

            #ifdef NTC_PIN
                printfdeb("...NTC-TEMP: %.1f °C  ...FAN: %s\n", meshcom_settings.node_ntctemp, meshcom_settings.node_fanon ? "on" : "off");
            #endif

            printfdeb("...TSWAP: %s\n", meshcom_settings.node_temp_swap ? "on" : "off");

            char ct[12], ct2[12];   // TEMP-DISP-01: "--" after a failed read, not the stale value
            printfdeb("...TEMP: %s °C off %.3f\n...TOUT: %s °C off %.3f\n...HUM: %.1f %%rH\n...QFE: %.1f hPa\n...QNH: %.1f hPa\n...ALT asl: %i m\n...GAS: %.1f kΩ\n...eCO2: %.0f ppm\n", 
            tempReadingText(ct, sizeof(ct), node_temp_ok, meshcom_settings.node_temp), meshcom_settings.node_tempi_off, tempReadingText(ct2, sizeof(ct2), node_temp2_ok, meshcom_settings.node_temp2), meshcom_settings.node_tempo_off, meshcom_settings.node_hum, meshcom_settings.node_press, meshcom_settings.node_press_asl, meshcom_settings.node_press_alt, meshcom_settings.node_gas_res, meshcom_settings.node_co2);
        }

        return;
    }
    else
    if(bIO)
    {
        if(ble)
        {
            // OE3WAS addition
            uint16_t t_io = meshcom_settings.node_mcp17io;
            uint16_t t_out = meshcom_settings.node_mcp17out;
            uint16_t t_in = meshcom_settings.node_mcp17in;

            // reset print buffer
            memset(print_buff, 0, sizeof(print_buff));
            
            String iooutA="";
            String iovalA="";
            String iooutB="";
            String iovalB="";

            for(int io=0;io<16;io++)
            {
                bool bOut = ((t_io & 0x0001) == 0x0001);
                bool bOutValue =((t_out & 0x0001) == 0x0001);
                bool bInValue = ((t_in & 0x0001) == 0x0001);

                if(io < 8) {
                    iooutA = iooutA + (bOut ? "1":"0");
                    iovalA = iovalA + (bOut ? (bOutValue ? "1":"0"):(bInValue ? "1":"0"));
                } else {
                    iooutB = iooutB + (bOut ? "1":"0");
                    iovalB = iovalB + (bOut ? (bOutValue ? "1":"0"):(bInValue ? "1":"0"));
                }
                t_io = t_io >> 1;
                t_out = t_out >> 1;
                t_in = t_in >> 1;
            }

            JsonDocument iodoc;
            iodoc["TYP"] = "IO";
            iodoc["MCP23017"] = bMCP23017;
            iodoc["AxOUT"] = iooutA;
            iodoc["AxVAL"] = iovalA;
            iodoc["BxOUT"] = iooutB;
            iodoc["BxVAL"] = iovalB;

            sendBleJsonRegister(iodoc); // JSN-01
        }

        if(!bRxFromPhone)
        {
            printfdeb("\n\nMeshCom %-4.4s%-1.1s\n...MCP17 %s\n", SOURCE_VERSION, SOURCE_VERSION_SUB,  (bMCP23017?"on":"off"));
            
            uint16_t t_io = meshcom_settings.node_mcp17io;
            uint16_t t_out = meshcom_settings.node_mcp17out;
            uint16_t t_in = meshcom_settings.node_mcp17in;

            for(int io=0;io<16;io++)
            {
                bool bOut=false;
                if((t_io & 0x0001) == 0x0001)
                    bOut=true;

                bool bOutValue=false;
                if((t_out & 0x0001) == 0x0001)
                    bOutValue=true;

                bool bInValue=false;
                if((t_in & 0x0001) == 0x0001)
                    bInValue=true;

                if(io < 8)
                    printfdeb("...MCP17[A%i]: %-3.3s", io, (bOut?"OUT":"IN"));
                else
                    printfdeb("...MCP17[B%i]: %-3.3s", io-8, (bOut?"OUT":"IN"));

                if(bOut)
                    printfdeb(" value %s %s\n", (bOutValue?"HIGH":"LOW "), meshcom_settings.node_mcp17t[io]);
                else
                    printfdeb(" value %s %s\n", (bInValue?"HIGH":"LOW "), meshcom_settings.node_mcp17t[io]);

                t_io = t_io >> 1;
                t_out = t_out >> 1;
                t_in = t_in >> 1;
            }
        }

        return;
    }
    else
    if(bInfo)
    {
        if(ble)
        {
            JsonDocument idoc;

            char fwver[20];
            snprintf(fwver, sizeof(fwver), "%-4.4s %-1.1s", SOURCE_VERSION, SOURCE_VERSION_SUB);

            char ctrycode[5];
            snprintf(ctrycode, sizeof(ctrycode), "%s", getCountry(meshcom_settings.node_country).c_str());

            idoc["TYP"] = "I";
            idoc["FWVER"] = fwver;
            idoc["CALL"] = meshcom_settings.node_call;
            idoc["ID"] = _GW_ID;
            idoc["HWID"] = BOARD_HARDWARE;
            idoc["MAXV"] = meshcom_settings.node_maxv;
            //TEST ist doppelt idoc["ATXT"] = meshcom_settings.node_atxt;
            idoc["BLE"] = (bBLElong ? "long" : "short");
            idoc["BATP"] = global_proz;
            idoc["BATV"] = global_batt/1000.0;
            idoc["GCB0"] = meshcom_settings.node_gcb[0];
            idoc["GCB1"] = meshcom_settings.node_gcb[1];
            idoc["GCB2"] = meshcom_settings.node_gcb[2];
            idoc["GCB3"] = meshcom_settings.node_gcb[3];
            idoc["GCB4"] = meshcom_settings.node_gcb[4];
            idoc["GCB5"] = meshcom_settings.node_gcb[5];
            idoc["CTRY"] = ctrycode;
            idoc["BOOST"] = bBOOSTEDGAIN;
            idoc["BPIN"] = meshcom_settings.bt_code;

            sendBleJsonRegister(idoc); // JSN-01

            // second info JSON, "I" is at the length limit
            JsonDocument idoc1;

            char bdate[16];     // "YYYYMMDD-HHMMSS"
            getBuildDate(bdate, sizeof(bdate));

            idoc1["TYP"] = "IS1";
            idoc1["BDATE"] = bdate;

            sendBleJsonRegister(idoc1);

            // BAT-04 (upstream #1073): third info register for live status, here the battery charge
            // state. Only sent when known, so boards without a PMU keep their I/IS1 burst unchanged.
            const BattChargeInfo bci = global_batt_charge;
            if(bci.state != BCS_UNKNOWN)
            {
                JsonDocument idoc2;

                idoc2["TYP"] = "IS2";
                idoc2["CHG"] = battChargeName(bci.state);
                if(bci.ma_valid)
                    idoc2["CHGMA"] = bci.ma;   // signed mA: + into the battery, - out of it

                sendBleJsonRegister(idoc2);
            }
        }

        if(!bRxFromPhone)
        {
            int ibt = meshcom_settings.node_button_pin;
            
            #if not defined(BOARD_T_DECK_PRO) && not defined(BOARD_T_CONNECT_PRO)
            if(ibt == 0)
                ibt = BUTTON_PIN;
            #endif

            printfdeb("");
            printfdeb("--MeshCom %-4.4s%-1.1s (build: %s / %s)\n...UPDATE: %s\n...Call: <%s> ...ID %08X ...NODE %i <%s> ...UTC-OFF %f [%s]\n...BATT %.2f V ...BATT %d %% ...MAXV %.3f V\n...TIME %li ms\n", 
                    SOURCE_VERSION, SOURCE_VERSION_SUB , __DATE__ , __TIME__ , meshcom_settings.node_update,
                    meshcom_settings.node_call, _GW_ID, BOARD_HARDWARE, nbrHardwareName(BOARD_HARDWARE), meshcom_settings.node_utcoff, cTimeSource, global_batt/1000.0, global_proz, meshcom_settings.node_maxv, millis());

            // IDEE-08: firmware age banner
            if(fwExpiryBannerText())
                printfdeb("...%s\n", fwExpiryBannerText());   // the warning text already carries the days

            // BAT-04: charge state line, only on boards that report one
            {
                const BattChargeInfo bci = global_batt_charge;
                if(bci.state != BCS_UNKNOWN)
                {
                    char chgbuf[40];
                    battChargeFormat(chgbuf, sizeof(chgbuf), bci);
                    printfdeb("...Charge: %s\n", chgbuf);
                }
            }

            printfdeb("...Flash-Version %i\n", meshcom_settings.node_fversion);

            {
                const char *tzAbbr = tzActiveAbbrev();
                printfdeb("...TZ %s ...TZOFF %+.1f h [%s]\n", (meshcom_settings.node_tz[0] ? meshcom_settings.node_tz : "none"), meshcom_settings.node_utcoff, (tzAbbr ? tzAbbr : "-"));
            }

            printfdeb("...NOMSGALL %s ...MESH %s ...BUTTON (%i) %s ...SOFTSER %s ... SOFTSERREAD %s\n...PASSWD <%s>\n",
                (bNoMSGtoALL?"on":"off"), (bMESH?"on":"off"), ibt, (bButtonCheck?"on":"off"), (bSOFTSERON?"on":"off"), (bSOFTSERREAD?"on":"off"), maskSecret(meshcom_settings.node_passwd));

            printfdeb("...DEBUG %s ...DEBUG %s\n", (bDEBUGCSV?"csv":"man"), (bDEBUGEN?"en":"de"));

            // LED-09: LED readback (charge LED shows the effective mode, "(RM x)" while an RM override is active)
            {
                const LedFitted lf = ledFittedNow();
                const char *bledTxt = !lf.board ? "not fitted" : !bUSER_BOARD_LED ? "off" : boardLedPinUsable() ? boardLedModeName(boardLedModeGet()) : (boardLedModeGet() == BOARD_LED_MODE_STEADY ? "steady (pin busy)" : "flash (pin busy)");   // WEB-LED-01; OneWire/DHT holds the pad
                printfdeb("...BOARD LED: %s\n", bledTxt);
                if(!lf.charge)
                    printfdeb("...CHARGE LED: not fitted\n");
                else
                {
                #if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
                    if(chargeLedOverrideActive())
                        printfdeb("...CHARGE LED: %s (RM %s)\n", bCHARGE_LED ? "auto" : "off", chargeLedModeName(chargeLedEffective()));
                    else
                #endif
                        printfdeb("...CHARGE LED: %s\n", bCHARGE_LED ? "auto" : "off");
                }
            }

            // TXCAPTURE steht hier, seit tools/meshlogger.py den Vorzustand jedes
            // Flags aus dieser Antwort liest und ein Flag, das er nicht findet,
            // beim Beenden unangetastet laesst. Vorher schaltete er --txcapture
            // blind aus; ohne diese Spalte bliebe es nach einem Lauf an.
            printfdeb("...DEBUG %s ...LORADEBUG %s ...NBRDEBUG %s ...TXCAPTURE %s ...GPSDEBUG %s/%i ...SOFTSERDEBUG %s\n...WXDEBUG %s ...BLEDEBUG %s"
            #if defined(ESP32)
                " ...CONSOLE_TXBUF %lu/%d"
            #endif
                "\n",
                (bDEBUG?"on":"off"), (bLORADEBUG?"on":"off"), (bNBRDEBUG?"on":"off"), (bTXCAPTURE?"on":"off"), (iGPSDEBUG?"on":"off"), iGPSDEBUG, (bSOFTSERDEBUG?"on":"off"),(bWXDEBUG?"on":"off"), (bBLEDEBUG?"on":"off")
            #if defined(ESP32)
                , (unsigned long)console_txbuf_bytes, console_txbuf_ok
            #endif
                );

            // Stufe 2 (docs/nbr-wichtigkeit-konzept.md 5.8 Punkt 4): Modus und die
            // fuenf Zaehler, damit ein Feldlauf ohne Web-Seite ablesbar bleibt.
            printfdeb("...NBRRELAY %s ...relays A %lu B %lu ...cancelled %lu ...possible %lu ...refused %lu ...NBRSYM %s\n",
                (bNBRCANCEL?"on":(bNBRRELAY?"count":"off")),
                (unsigned long)stat_nbr_relay_a, (unsigned long)stat_nbr_relay_b, (unsigned long)stat_nbr_cancel,
                (unsigned long)stat_nbr_cancel_possible, (unsigned long)stat_nbr_refuse_alone,
                (bNBRSYM?"on":"off"));

            #if defined(ESP32)
            // F3: why the node last booted, readable over the net console too.
            printfdeb("...BOOT %s\n", loopCrumbBootSummary());
            #endif

            if(rebootAuto != 0)
                printfdeb("...REBOOT pending in %u s\n", (unsigned)autoRebootSecondsLeft((uint32_t)rebootAuto, (uint32_t)millis()));
            
            printfdeb("...DisplayInfo %s ...DisplayCont %s ...DisplyLog %s ...contrast %i ...ackinfo %s\n",
                (bDisplayInfo?"on":"off"), (bDisplayCont?"on":"off"), (bDisplayLog?"on":"off"), meshcom_settings.node_contrast, (bAckInfo?"on":"off"));

            #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
            // TD-10: raw-mode verdict of the keyboard controller. "no" or a
            // lasting "unknown" after typing means the controller firmware
            // predates raw mode and keys cannot auto-repeat on this unit.
            printfdeb("...KBD raw-mode %s ...KEYLOCK %s\n", tdeck_kbd_raw_support_str(),
                (meshcom_settings.node_keyboardlock?"on":"off"));
            #endif

            printfdeb("...EXTUDP %s ...EXT IP %s ...NOPMOTHER %s (foreign DMs reach no output: ext UDP, KISS)\n", (bEXTUDP?"on":"off"), meshcom_settings.node_extern,
                    ((meshcom_settings.node_sset3 & 0x8000)?"on":"off"));

            printfdeb("...BTCODE %06i\n", meshcom_settings.bt_code);
            // BLE-N1/N2: phone TX counters appended to the BLE line -- s sent, r retried
            // (kept for the next window), d dropped after the retry cap, t frames longer
            // than MTU-3, e unread frames evicted from a phone ring, mtu = last MTU seen.
            char bleTxStats[72];
            blePhoneStatsFormat(&g_blePhoneStats, bleTxStats, sizeof(bleTxStats));

            {
                char _alst[160];
                applinkStatus(_alst, sizeof(_alst));
                if(_alst[0])
                    printfdeb("...%s\n", _alst);
            }

            printfdeb("...APRSMC: %s\n...ATXT: %s\n...NAME: %s\n...BLE : %s %s\n...DISPLAY %s\n...CTRY %s\n...FREQ %.4f MHz TXPWR %i dBm RXBOOST %s\n",
                    meshcom_settings.node_aprsmc, meshcom_settings.node_atxt, meshcom_settings.node_name, (bBLElong?"long":"short"), bleTxStats, (bDisplayOff?"off":"on"),
                    getCountry(meshcom_settings.node_country).c_str() , getFreq(), getPower(), (bBOOSTEDGAIN?"on":"off"));

            #if defined(BOARD_TBEAM_1W)
            {
                char _ptxt[96];   // TBEAM1W-PWR-02
                tbeam1wPowerText(_ptxt, sizeof(_ptxt), getPower(), tbeam1wCurrentCap(), tbeam1wCapBatteryBand());
                printfdeb("...TX power %s\n", _ptxt);
            }
            #endif

            printfdeb("...MSGWAKE %s\n", (bMsgWake?"on":"off"));   // T114-DARK-01
            #if defined(HAS_TFT_114)
            printfdeb("...THEME %s\n", (bDisplayDark?"dark":"light"));
            #endif

            // APRS-TXT-03 (D4 B0): only while the beacon is dropping comment and/or name
            {
                char _ptxt[80];
                if(posTextInfoLine(_ptxt, sizeof(_ptxt), POS_TEXT_BUDGET) > 0)
                    printfdeb("...%s\n", _ptxt);
            }

            #if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
            printfdeb("...BEEP %s / alarm %s / time %i s / emgrp %i", (meshcom_settings.node_beep?"on":"off"), (meshcom_settings.node_beep_alarm?"on":"off"), meshcom_settings.node_beep_time, meshcom_settings.node_beep_emgrp);
            #if defined(ESP32)
            printfdeb(" / pin %i / led %i / pol %s", meshcom_settings.node_beep_pin, meshcom_settings.node_beep_led, meshcom_settings.node_beep_pol ? "low" : "high");
            #endif
            printfdeb("\n");
            #endif
            {
                // RELAY-NOISE-HOLD-01: switch, estimate (dBm or none), sample count, age of the newest sample
                int16_t rnEst = 0; uint8_t rnN = 0; uint32_t rnAge = 0;
                const bool rnHave = relayNoiseInfo(&rnEst, &rnN, &rnAge);
                if(rnHave)
                    printfdeb("...RELAYNOISE %s / %i dBm / n %u / age %u s\n", meshcom_settings.node_relaynoise ? "on" : "off", (int)rnEst, (unsigned)rnN, (unsigned)rnAge);
                else
                    printfdeb("...RELAYNOISE %s / none / n %u / age %u s\n", meshcom_settings.node_relaynoise ? "on" : "off", (unsigned)rnN, (unsigned)rnAge);
            }
            #if MC_LP_SUPPORTED
            printfdeb("Low power: %s\n", lowpowerActive() ? (meshcom_settings.node_lowpower ? "on (active)" : "off (active until reboot)") : (meshcom_settings.node_lowpower ? "on (after reboot)" : "off"));   // PWR-02
            if(lowpowerKeptReason()[0])
                printfdeb("Low power hint: %s\n", lowpowerKeptReason());   // what still draws the battery
            #endif
            #if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
            printfdeb("...LOWBATTSLEEP %s (sleep below %.1f V, wake above %.1f V)\n", (meshcom_settings.node_lowbattsleep?"on":"off"), BAT_CUTOFF_VOLTAGE, BAT_RECOVER_VOLTAGE);   // TBEAM1W-UVLO-01
            #endif

            // BLC-03: BLE link counters (connects, disconnects by class, failed connects, advertising restarts).
            char bleLinkStats[128];
            bleStatsFormat(g_bleStats, bleLinkStats, sizeof bleLinkStats);
            printfdeb("...%s\n", bleLinkStats);

            // RM-06 (#1189): RM1 remote management -- switch plus the reject/accept counters.
            {
                const RmStats &rm = g_rmStats;
                unsigned long rmRej = (unsigned long)rm.rej_format + rm.rej_tag + rm.rej_replay + rm.rej_blocked +
                                      rm.rej_rate + rm.rej_lockout + rm.rej_disabled;
                printfdeb("...RM: %s strict=%s ok=%lu rej=%lu\n", meshcom_settings.node_rm ? "on" : "off",
                         meshcom_settings.node_rmstrict ? "on" : "off", (unsigned long)rm.ok, rmRej);
            }

            #if defined(NRF52_SERIES) || defined(ESP32)
            // LRF W1c/W2b: RX silences since boot (no RX event for RX_SILENCE_MS).
            {
                uint32_t rxsN = 0, rxsLongest = 0, rxsTotal = 0;
                rxSilenceGetStats(&rxsN, &rxsLongest, &rxsTotal);
                printfdeb("...RXSIL: silences=%lu longest=%lus total=%lus\n", (unsigned long)rxsN,
                         (unsigned long)rxsLongest, (unsigned long)rxsTotal);
            }
            #endif

            #if defined(ESP32)
            // AU-03 (#1187): firmware auto update mode and channel.
            printfdeb("...AU: %s chan=%s\n", meshcom_settings.node_autoupd == 2 ? "auto" : "notify",
                meshcom_settings.node_updchan ? "dev" : "prod");
            #ifndef MC_ENV_NAME
            #define MC_ENV_NAME ""
            #endif
            #ifndef MC_BUILD_TAG
            #define MC_BUILD_TAG ""
            #endif
            printfdeb("...AU env=%s tag=%s\n", MC_ENV_NAME, MC_BUILD_TAG[0] ? MC_BUILD_TAG : "(local)");
            {
                // AU-05: what the last check found and what is staged for the Safeboot apply
                FwNetStatus _auInfo;
                fwNetGetStatus(_auInfo);
                printfdeb("...AU avail=%s staged=%s\n", _auInfo.availTag[0] ? _auInfo.availTag : "none",
                    (_auInfo.staged && _auInfo.stagedTag[0]) ? _auInfo.stagedTag : "none");
            }
            #endif

            // CS-01: max_hop_text ist persistent und ueber --maxhop setzbar,
            // max_hop_pos bleibt der Compile-Default.
            printfdeb("...MAXHOP text %i / pos %i\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);
            printfdeb("...POSPRE %s\n", POSPRE_NAMES[(meshcom_settings.node_pospre >= 0 && meshcom_settings.node_pospre < POSPRE_COUNT) ? meshcom_settings.node_pospre : 0]);

#if defined(ENABLE_MSGSTORE)
            // Store node (mailbox), stage 3 + stage 4 notice --
            // docs/dm-stage3-wave-plan-20260914.md / dm-stage4-plan-20260914.md.
            printfdeb("...STORE mode=%s used=%d/%u time=%uh notice=%s stor=%s\n",
                msgstoreModeName(msgstoreMode()), msgstoreUsed(), (unsigned)msgstoreSlots(), (unsigned)msgstoreHoldHours(),
                (msgstoreNotice()?"on":"off"), (meshcom_settings.node_stor?"on":"off"));
#endif

            for(int ig=0;ig<6;ig++)
            {
                if(meshcom_settings.node_gcb[ig] > 0)
                {
                    if(ig == 0)
                        printfdeb("\n...");

                    printfdeb("GC-%i:%i ", ig+1, meshcom_settings.node_gcb[ig]);
                }
            }

            if(bVIA)
            {
                printfdeb("\n...VIA %s <%s>\n", (bVIA?"on":"off"), meshcom_settings.node_via);
            }

            if(meshcom_settings.node_pingcall[0] != 0x00 || meshcom_settings.node_pingtime > 0)
            {
                printfdeb("\n...PING  CALL %s Time:%i Max:%i Count:%i\n", meshcom_settings.node_pingcall, meshcom_settings.node_pingtime, meshcom_settings.node_pingmax, meshcom_settings.node_pingcount);
            }

            #if defined(RELAY_SWITCH)
                printfdeb("\n...RELAY %s\n", ((meshcom_settings.node_relay & 0x0001)?"on":"off"));
            #endif

            if(bSOFTSERON && meshcom_settings.node_ss_baud > 0)
            {
                printfdeb("\n...SS RX   %2i\n", meshcom_settings.node_ss_rx_pin);
                printfdeb("...SS TX   %2i\n", meshcom_settings.node_ss_tx_pin);
                printfdeb("...SS BAUD %i\n", meshcom_settings.node_ss_baud);
            }

            printfdeb("");

            if(bINA226ON)
            {
                printfdeb("\n...INA226\n");
                printfdeb("...vBUS     %.2f V\n", meshcom_settings.node_vbus);
                printfdeb("...vSHUNT   %.2f mV\n", meshcom_settings.node_vshunt);
                printfdeb("...vCURRENT %.1f mA\n", meshcom_settings.node_vcurrent);
                printfdeb("...vPOWER   %.1f mW\n", meshcom_settings.node_vpower);
                printfdeb("...INA226 TX %s\n", meshcom_settings.node_inatx ? "on" : "off");   // --ina226 tx
                printfdeb("");
            }

            if(bAnalogCheck)
            {
                if(meshcom_settings.node_analog_pin <= 0 || meshcom_settings.node_analog_pin >= 99)
                    printfdeb("\n...ANALOG PIN %i factor %.4f slope %.4f offset %.0f (GPIO not set, measurement paused)\n", meshcom_settings.node_analog_pin, meshcom_settings.node_analog_faktor, meshcom_settings.node_analog_slope, meshcom_settings.node_analog_offset);
                else
                    printfdeb("\n...ANALOG PIN %i factor %.4f slope %.4f offset %.0f\n", meshcom_settings.node_analog_pin, meshcom_settings.node_analog_faktor, meshcom_settings.node_analog_slope, meshcom_settings.node_analog_offset);
                printfdeb("...Value %.2f V\n", fAnalogValue);
                printfdeb("");
            }

            #ifdef BATTERY_PIN
                {
                    // new path uses the settable fBattFaktor, legacy path the ADC_MULTIPLIER
                    #if defined(USE_NEW_BATT)
                    const BattInfo bi = battInfoDecide(true, false, fBattFaktor, 0.0f);
                    #elif defined(ADC_MULTIPLIER) && (defined(BOARD_HELTEC_V3) || defined(BOARD_STICK_V3) || defined(BOARD_HELTEC_V4))
                    // only the switched-divider Heltec family measures with ADC_MULTIPLIER
                    // (batt_function_old.cpp BATT_FAMILY_HELTEC_SWITCHED); other legacy boards
                    // use their own constants and print no number
                    const BattInfo bi = battInfoDecide(false, true, fBattFaktor, (float)ADC_MULTIPLIER);
                    #else
                    const BattInfo bi = battInfoDecide(false, false, fBattFaktor, 0.0f);
                    #endif
                    if (bi.show)
                        printfdeb("\n...BATTERY PIN %i %s %.4f\n", BATTERY_PIN, bi.label, (double)bi.value);
                    else
                        printfdeb("\n...BATTERY PIN %i\n", BATTERY_PIN);
                }
            #endif

            #ifndef BOARD_T_ECHO
            printfdeb("\n...Webserver  %s", (bWEBSERVER?"on":"off"));
            printfdeb(" / Webpwd <%s>", maskSecret(meshcom_settings.node_webpwd));
            printfdeb(" / Gateway %s %s\n", (bGATEWAY?"on":"off"), (bGATEWAY_NOPOS?"nopos":""));

            #if defined(ESP32) && !defined(DISABLE_TLS_CONSOLE)
            printfdeb("...NETConsole %s\n", (bNETCONSOLE ? "on (port 2323)" : "off"));
            #endif

            #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
            printfdeb("...KISS/TCP   %s", (bKISS ? "on" : "off"));
            if(bKISS)
                printfdeb(" (port %d)", KISS_TCP_PORT);
            printfdeb(" / TX %s / RxMeta %s / Auth %s\n", (bKISSTX?"on":"off"), (bKISSMETA?"on":"off"), (bKISSAUTH?"on":"off"));
            #endif


            #ifndef BOARD_RAK4630
                printfdeb("...WIFI-AP    %s\n", (bWIFIAP?"on":"off"));
                if(bWIFIAP)
                {
                    printfdeb("...SSID <%s>", meshcom_settings.node_call);
                    printfdeb(" / PASSWORD <>\n");
                }
                else
                {
                    if(strlen(meshcom_settings.node_ssid) > 0)
                        printfdeb("...SSID <%s>", meshcom_settings.node_ssid);
                    else
                        printfdeb("...SSID <>");

                    if(strlen(meshcom_settings.node_pwd) > 0)
                        printfdeb(" / PASSWORD <%s>\n", maskSecret(meshcom_settings.node_pwd));
                    else
                        printfdeb(" / PASSWORD <>\n");
                }
            #endif

            if(!bWIFIAP)
            {
                if(strlen(meshcom_settings.node_ownip) >= 7 && strlen(meshcom_settings.node_owngw) >= 7 && strlen(meshcom_settings.node_ownms) >= 7)
                {
                    printfdeb("...OWNIP  address: %s\n", meshcom_settings.node_ownip);
                    printfdeb("...OWNMS  address: %s\n", meshcom_settings.node_ownms);
                    printfdeb("...OWNGW  address: %s\n", meshcom_settings.node_owngw);
                    printfdeb("...OWNDNS address: %s\n", meshcom_settings.node_owndns);
                    printfdeb("...OWNNTP address: %s\n", meshcom_settings.node_ownntp);
                }
            }

            printdeb("...NETWORK Mode:");
            // RAK-NETMODE-01 (#1289): on nRF52 the uplink is fixed by the build, not node_netmode.
#if defined(NRF52_SERIES)
#if defined(HAS_NRF_ETH) && HAS_NRF_ETH
            printlndeb(infoNetModeLabel(meshcom_settings.node_netmode, true, true));
#else
            printlndeb(infoNetModeLabel(meshcom_settings.node_netmode, true, false));
#endif
#else
            printlndeb(infoNetModeLabel(meshcom_settings.node_netmode, false, false));
#endif

            printfdeb("...hasIpAddress: %s\n", (meshcom_settings.node_hasIPaddress?"yes":"no"));
            printfdeb("...MTU          : %i (MSS %i)\n", meshcom_settings.node_ethmtu, meshcom_settings.node_ethmtu - 40);
            if(meshcom_settings.node_hasIPaddress || meshcom_settings.node_netmode == 1)
            {
                printfdeb("...IP address   : %s\n", meshcom_settings.node_ip);
                printfdeb("...SUBNET-MASK  : %s\n", meshcom_settings.node_subnet);
                if(!bWIFIAP)
                {
                    if(bGATEWAY)
                    {
                        printfdeb("...NET MODE      : %s (in use: %s)\n", gwModeText(), gwNetInUse());

                        if(strncmp(meshcom_settings.node_gwsrv, GW_LAB_CODE, 2) == 0)
                            printfdeb("...GW server    : LB %s\n", meshcom_settings.node_gwlab);
                        else
                            printfdeb("...GW server    : %s\n", meshcom_settings.node_gwsrv);
                    }

                    if(bGATEWAY || bWEBSERVER)
                    {
                        printfdeb("...GW address   : %s\n", meshcom_settings.node_gw);
                        printfdeb("...DNS address  : %s\n", meshcom_settings.node_dns);
                    }
                }
    
                if(!bWIFIAP)
                    printfdeb("...UDP-HBeat : %ld\n", millis() - meshcom_settings.node_last_upd_timer);
            }

            { // GW-LINK: server path (Internet/Hamnet) and whether it still answers; UDP-HBeat above is the last HB sent
                char gwl[96];
                gwLinkFormat(gwl, sizeof(gwl), bGATEWAY, meshcom_settings.node_hasIPaddress, millis());
                printfdeb("...Server       : %s\n", gwl);
            }
            if(gwRegBlocked())
                printfdeb("...REGISTRATION: failed\n");
            { // BLK-01
                char blk[BLOCKLIST_CSV_MAX];
                blockListGet(blk, sizeof(blk));
                printfdeb("...BLOCKED: %s (dropped %lu)\n", blk[0] ? blk : "none", (unsigned long)blockListDrops());
            }
            #ifdef ESP32
            printfdeb("...HEAP         : free %lu min %lu blk %lu\n", (unsigned long)ESP.getFreeHeap(),
                      (unsigned long)ESP.getMinFreeHeap(), (unsigned long)ESP.getMaxAllocHeap());
            #if defined(HAS_TFT)
            printfdeb("...TFT sprite   : %lu B%s\n", (unsigned long)tftSpriteBytes(), bDisplayOff ? " (display off)" : "");
            #endif
            #endif
            #if defined(NRF52_SERIES)
            // same line as on ESP32; "min" is the lowest value the heap monitor has seen
            printfdeb("...HEAP         : free %lu min %lu blk %lu\n", (unsigned long)nrf52_getFreeHeap(),
                      (unsigned long)nrf52_heapMinFree, (unsigned long)nrf52_getMaxFreeBlock());
            #endif
            #ifdef ESP32
            { // RM-NVS-01: NVS fill level (RM "remember password" fails when the 20 KB partition is full)
                NvsDiagStats nst;
                if(nvsDiagRead(nst))
                {
                    char nvl[64];
                    nvsDiagFormatInfo(nvl, sizeof(nvl), nst);
                    printfdeb("...NVS          : %s\n", nvl);
                }
                else
                    printfdeb("...NVS          : n/a\n");
            }
            #endif
            #endif
    
            sendDisplayHead(true);
        }

        return;
    }
    else
    if(bPos)
    {
        if(ble)
        {
            sendGpsJson();
        }

        if(!bRxFromPhone)
        {
            if(bShowPos)
            {
                printfdeb("\n\nMeshCom %-4.4s%-1.1s\n...LAT: %.4lf %c\n...LON: %.4lf %c\n...ALT: %s\n...SAT: %i - %s - HDOP %.1f\n...RATE: %i postime..%i\n...NEXT: %i sec\n...DIST: %.0lfm\n...DIRn:  %i°\n...DIRo:  %i°\n...DATE: %04i.%02i.%02i %02i:%02i:%02i %s [%s]\n", SOURCE_VERSION, SOURCE_VERSION_SUB,
                meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, (altKnown(nodeAltNow()) ? String(nodeAltNow()).c_str() : "not set"),
                (int)posinfo_satcount, (posinfo_fix?"fix":"nofix"), fposinfo_hdop, (int)posinfo_interval, meshcom_settings.node_postime, posinfoNextSeconds(millis(), (uint32_t)posinfo_timer, (uint32_t)posinfo_interval), posinfo_distance, (int)posinfo_direction, (int)posinfo_last_direction,
                meshcom_settings.node_date_year, meshcom_settings.node_date_month, meshcom_settings.node_date_day,meshcom_settings.node_date_hour, meshcom_settings.node_date_minute, meshcom_settings.node_date_second, getTimeZone().c_str(), cTimeSource);

                printfdeb("...SYMB: %c %c ..Auto %s\n...GPS: %s\n...Track: %s\n...SOFTSER: %s APP:%i\n...SOFTSERREAD: %s\n", meshcom_settings.node_symid, meshcom_settings.node_symcd, (bGPSAutosymbol?"on":"off"), (bGPSON?"on":"off"), (bDisplayTrack?"on":"off"), (bSOFTSERON?"on":"off"), SOFTSER_APP_ID, (bSOFTSERREAD?"on":"off"));
            }
        }

        return;
    }
    else
    if(bSensSetting)
    {
        int ibt = meshcom_settings.node_button_pin;

        #if not defined(BOARD_T_DECK_PRO) && not defined(BOARD_T_CONNECT_PRO)
        if(ibt == 0)
            ibt = BUTTON_PIN;
        #endif

        JsonDocument sensdoc;

        sensdoc["TYP"] = "SE";
        sensdoc["BME"] = bBMEON;
        sensdoc["BMP"] = bBMPON;
        sensdoc["BMP3"] = bBMP3ON;
        sensdoc["BMP3F"] = bmp3_found;
        sensdoc["AHT"] = bAHT20ON;
        sensdoc["AHTF"] = aht20_found;
        sensdoc["BMXF"] = bmx_found;
        sensdoc["680"] = bBME680ON;
        sensdoc["680F"] = bme680_found;
        sensdoc["811"] = bMCU811ON;
        sensdoc["811F"] = mcu811_found;
        sensdoc["SS"] = bSOFTSERON;
        sensdoc["LPS33"] = bLPS33;
        sensdoc["OW"] = bONEWIRE;
        sensdoc["OWPIN"] = meshcom_settings.node_owgpio;
        sensdoc["OWF"] = one_found;
        sensdoc["USERPIN"] = ibt;
        sendBleJsonRegister(sensdoc); // JSN-01

        JsonDocument sensdoc1;

        sensdoc1["TYP"] = "S1";
        // INA226 keys only when the build has the INA226 (the --ina226/--shunt/--imax/--isamp commands
        // exist then): the app shows its INA226 settings only if these keys are there
        #if defined(ENABLE_INA226)
        sensdoc1["INA226"] = ina226_found;
        sensdoc1["SHUNT"] = meshcom_settings.node_shunt;
        sensdoc1["IMAX"] = meshcom_settings.node_imax;
        sensdoc1["SAMP"] = meshcom_settings.node_isamp;
        #endif
        sensdoc1["SHT"] = bSHT21ON;
        sensdoc1["SHTF"] = sht21_found;
        #if defined(ENABLE_INA226)
        sensdoc1["226"] = bINA226ON;
        sensdoc1["226F"] = ina226_found;
        sensdoc1["226TX"] = meshcom_settings.node_inatx;   // EXTUDP-STATUS-01 D4: --ina226 tx
        #endif
        // WX-01: UV and wind keys sit in S1, not SE: SE alone is 241 of the BLE_JSON_PAYLOAD_MAX 244 JSON bytes in
        // the worst case, so +47..56 there would make bleJsonFrameFailSoft drop USERPIN. S1 with these keys: 199, 219 with WINDC (BLE-FB-01).
        // The sizes are re-computed from this source by test_command_setters (no ArduinoJson in that env).
        #if defined(ESP32)
        sensdoc1["UV"] = bUVON;
        #if defined(ENABLE_LTR390)
        sensdoc1["UVF"] = ltr390_found;
        #else
        sensdoc1["UVF"] = false;
        #endif
        sensdoc1["WIND"] = bWINDON;
        sensdoc1["WINDP"] = meshcom_settings.node_wind_pin;
        sensdoc1["WINDC"] = meshcom_settings.node_wind_cal;   // BLE-FB-01: --windcal km/h per Hz of reed pulses
        #endif

        sendBleJsonRegister(sensdoc1); // JSN-01

        return;
    }
    else
    if (bWifiSetting)
    {
        JsonDocument swdoc;

        swdoc["TYP"] = "SW";
        if(bWIFIAP)
        {
            swdoc["SSID"] = cBLEName;
            //KBC/KFR
            //swdoc["PW"] = "";
        }
        else
        {
            swdoc["SSID"] = meshcom_settings.node_ssid;
            //KBC/KFR
            //swdoc["PW"] = meshcom_settings.node_pwd;
        }
        swdoc["IP"] = meshcom_settings.node_ip;
        swdoc["GW"] = meshcom_settings.node_gw;     // IP GW Address
        swdoc["AP"] = bWIFIAP;
        swdoc["DNS"] = meshcom_settings.node_dns;
        swdoc["SUB"] = meshcom_settings.node_subnet;
        #if defined(HAS_APPLINK)
        // AppLink status for the app: last keys, so fail-soft trimming drops them first
        swdoc["AL"] = bAPPLINK ? 1 : 0;
        swdoc["ALPW"] = applinkPasswordSet() ? 1 : 0;
        #endif

        sendBleJsonRegister(swdoc); // JSN-01

        JsonDocument swdoc2;

        swdoc2["TYP"] = "S2";
        swdoc2["OWNIP"] = meshcom_settings.node_ownip;
        swdoc2["OWNGW"] = meshcom_settings.node_owngw;
        swdoc2["OWNMS"] = meshcom_settings.node_ownms;
        swdoc2["OWNDNS"] = meshcom_settings.node_owndns;
        swdoc2["OWNNTP"] = meshcom_settings.node_ownntp;
        swdoc2["EUDP"] = bEXTUDP;
        swdoc2["EUDPIP"] = meshcom_settings.node_extern;
        swdoc2["TXPOW"] = meshcom_settings.node_wifi_power;

        sendBleJsonRegister(swdoc2); // JSN-01

        return;
    }
    else
    if(bNodeSetting)
    {
        sendNodeSetting();

        return;
    }
    else
    if(bAnalogSetting)
    {
        sendAnalogSetting();

        return;
    }
    else
    if(bReturn)
    {

    }
    else
    {
        if(ble)
        {
            snprintf(print_buff, sizeof(print_buff), "--wrong command %s\n", msg_text);
            addBLECommandBack(print_buff);
        }

        printfdeb("\n...wrong command %s\n", msg_text);
    }
}


// sends back gps data to the phone
void sendGpsJson()
{
    const double d_lat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
    const double d_lon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);

    JsonDocument pdoc;

    pdoc["TYP"] = "G";
    pdoc["LAT"] = jsonFinite(d_lat);   // never null: the app calls toFixed() on it
    pdoc["LON"] = jsonFinite(d_lon);   // never null: the app calls toFixed() on it
    pdoc["ALT"] = nodeAltNow();   // -1 = not set (ALT_UNSET)
    pdoc["SAT"] = (int)posinfo_satcount;
    pdoc["SFIX"] = posinfo_fix;
    pdoc["HDOP"] = (int)fposinfo_hdop;
    pdoc["RATE"] = (int)posinfo_interval;
    pdoc["NEXT"] = posinfoNextSeconds(millis(), (uint32_t)posinfo_timer, (uint32_t)posinfo_interval);
    pdoc["DIST"] = posinfo_distance;
    pdoc["DIRn"] = (int)posinfo_direction;
    pdoc["DIRo"] = (int)posinfo_last_direction;
    pdoc["DATE"] = getDateString() + " " + getTimeString();

    // JSN-01: sendBleJsonRegister() frames and sends in one call; log the
    // JSON text it wrote into the shared msg_buffer (was print_buff).
    sendBleJsonRegister(pdoc);
    Serial.printf("GPS<%s>\n", (char *)msg_buffer + 1);
}



// sends nodesettings to the phone
void sendNodeSetting()
{
    float node_qrg = meshcom_settings.node_freq;

    if (node_qrg < 1.0)
    {
        node_qrg = RF_FREQUENCY;
    }
    if (meshcom_settings.node_sf == 0)
    {
#ifndef ESP32 // SF is 11 both on ESP32 and RAK
        meshcom_settings.node_sf = LORA_SF;
#else
        meshcom_settings.node_sf = LORA_SF;
#endif
    }
    if (meshcom_settings.node_cr == 0)
    {
#ifndef ESP32
        meshcom_settings.node_cr = LORA_CR;
#else
        meshcom_settings.node_cr = LORA_CR;
#endif
    }
    if (meshcom_settings.node_bw == 0)
    {
        meshcom_settings.node_bw = LORA_BANDWIDTH;
    }
    meshcom_settings.node_power = resolve_tx_power(meshcom_settings.node_power, TX_OUTPUT_POWER); // #1132: also normalize the -20 "unset" sentinel, not just 0

    // if we are on nrf52 we need to change frequency reading to MHz
    // RF-06: this was #ifdef BOARD_RAK4630 while node_freq holds Hz on all
    // three SX126x boards, so T114 and T-Echo printed the raw Hz value here.
    // Display only -- it never reached the radio.
    node_qrg = radioFreqStoredToMhz(node_qrg, radioUnitsIndexed());

    JsonDocument nsetdoc;

    nsetdoc["TYP"] = "SN";
    nsetdoc["GW"] = bGATEWAY;
    nsetdoc["WS"] = bWEBSERVER;
    // WSPWD and ASYM are sent in SN1 below: with them SN exceeded
    // BLE_JSON_PAYLOAD_MAX and bleJsonFrameFailSoft() dropped trailing fields (GWS)
    nsetdoc["DISP"] =  bDisplayOff;
    nsetdoc["BTN"] = bButtonCheck;
    nsetdoc["MSH"] = bMESH;
    nsetdoc["GPS"] = bGPSON;
    nsetdoc["TRACK"] = bDisplayTrack;
    nsetdoc["UTCOF"] = meshcom_settings.node_utcoff;
    nsetdoc["TXP"] = meshcom_settings.node_power;
    nsetdoc["MQRG"] = node_qrg;
    nsetdoc["MSF"] = meshcom_settings.node_sf;
    nsetdoc["MCR"] = getCR();
    nsetdoc["MBW"] = getBW();
    nsetdoc["GWNPOS"] = bGATEWAY_NOPOS;
    nsetdoc["NOALL"] = bNoMSGtoALL;
    nsetdoc["NOPMOTHER"] = (bool)(meshcom_settings.node_sset3 & 0x8000);
    // LED-10 (design 6.1): a key is left out of SN when that LED is not fitted (listed in SN1 "LEDNF")
    const LedFitted ledfit = ledFittedNow();
    if(ledfit.board)
        nsetdoc["BLED"] = bUSER_BOARD_LED;
    if(ledfit.charge)
        nsetdoc["CHGLED"] = bCHARGE_LED;   // CHG-04: true = follows charging, false = dark
    nsetdoc["GWS"] = meshcom_settings.node_gwsrv;

    sendBleJsonRegister(nsetdoc); // JSN-01

    // second node settings json
    // {"TYP":"SN1","VIA":true,"VIACALL":"OE1KFR-12","WSPWD":"","ASYM":false,"TZ":"CET-1CEST,M3.5.0,M10.5.0/3"}
    // TZ (TZ-01, up to 39 chars) lives here, not in SN: SN is at 228 of
    // BLE_JSON_PAYLOAD_MAX 244. Worst case SN1: VIACALL 39 + WSPWD 19 + TZ 39 = 167
    // JSON bytes. The keys after TZ are dropped first by bleJsonFrameFailSoft().
    // App settings (MeshCom app), absent = the build does not have the feature:
    //   MHOP  text hop limit (--maxhop)
    //   MTU   Ethernet/WiFi MTU (--mtu)
    //   VOLT  true = display shows the battery voltage, false = percent (--volt / --proz)
    //   MWAKE    true = a message wakes a display that is switched off, false = it stays dark (--msgwake)
    //   BEEP     true = the piezo beeper is on (--beep), only on the Heltec T114
    //   NCON  net console on (--netconsole), only with net console in the build
    //   KISS  KISS/TCP bit mask: 1 on, 2 TX, 4 RxMeta, 8 Auth (--kiss ...), only ESP32 with KISS
    JsonDocument nsetdoc1;

    nsetdoc1["TYP"] = "SN1";
    nsetdoc1["VIA"] = bVIA;
    nsetdoc1["VIACALL"] = meshcom_settings.node_via;
    nsetdoc1["WSPWD"] = meshcom_settings.node_webpwd;
    nsetdoc1["ASYM"] = bGPSAutosymbol;
    nsetdoc1["TZ"] = meshcom_settings.node_tz;
    nsetdoc1["MHOP"] = meshcom_settings.max_hop_text;
    nsetdoc1["MTU"] = meshcom_settings.node_ethmtu;
    nsetdoc1["VOLT"] = bDisplayVolt;
    nsetdoc1["MWAKE"]   = bMsgWake;   // T114-DARK-01: --msgwake (true = a message wakes an off display), for the BLE hub
    #if defined(BOARD_HELTEC_T114)
    nsetdoc1["BEEP"] = meshcom_settings.node_beep;   // --beep, for the BLE hub
    #endif
    #ifndef DISABLE_NET_CONSOLE
    nsetdoc1["NCON"] = bNETCONSOLE;
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    nsetdoc1["KISS"] = (bKISS ? 1 : 0) | (bKISSTX ? 2 : 0) | (bKISSMETA ? 4 : 0) | (bKISSAUTH ? 8 : 0);
    #endif
    // BLE-FB-01: true = steady, false = flash; meaningful only while BLED (SN) is true (--board led steady|flash).
    // Lives in SN1, not SN: SN is at 228 and 252 in the worst case, no room. Before LEDNF, which is dropped first.
    // Worst case SN1 without LEDNF: 167 + 71 (MHOP..KISS) + 14 = 252, i.e. 8 over: only when VIACALL, WSPWD and TZ
    // are all within 8 chars of their maximum (39/19/39) does fail-soft drop BLEDS too; the app treats a missing
    // BLEDS as "mode unknown". Placed after KISS on purpose so no existing key is displaced.
    if(ledfit.board)
        nsetdoc1["BLEDS"] = (meshcom_settings.node_sset4 & BOARD_LED_STEADY_BIT) != 0;
    char ledNf[16];   // "BLED,CHGLED" = 11 chars + NUL
    if(ledNotFittedList(ledfit, ledNf, sizeof(ledNf)) > 0)
        nsetdoc1["LEDNF"] = ledNf;   // LED-10: worst case SN1 167 + 71 (MHOP..KISS) + 14 (BLEDS) + 22 = 274, only with VIACALL 39 + WSPWD 19 + TZ 39 together; LEDNF is dropped first then

    sendBleJsonRegister(nsetdoc1); // JSN-01

    // BLE-SN2 (decision 19): third node settings register, sent right after SN1 from the same call. Keys stay in
    // SN/SN1 too (add first, remove later). Same guards and value expressions as at the old places.
    // Worst case 111 bytes (P4) + BEEP 13 (P6) = 124, pinned by test_command_setters.
    JsonDocument nsetdoc2;

    nsetdoc2["TYP"] = "SN2";
    nsetdoc2["GWS"] = meshcom_settings.node_gwsrv;
    if(ledfit.board)
        nsetdoc2["BLED"] = bUSER_BOARD_LED;
    if(ledfit.charge)
        nsetdoc2["CHGLED"] = bCHARGE_LED;
    if(ledfit.board)
        nsetdoc2["BLEDS"] = (meshcom_settings.node_sset4 & BOARD_LED_STEADY_BIT) != 0;
    if(ledNotFittedList(ledfit, ledNf, sizeof(ledNf)) > 0)
        nsetdoc2["LEDNF"] = ledNf;
    #ifndef DISABLE_NET_CONSOLE
    nsetdoc2["NCON"] = bNETCONSOLE;
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    nsetdoc2["KISS"] = (bKISS ? 1 : 0) | (bKISSTX ? 2 : 0) | (bKISSMETA ? 4 : 0) | (bKISSAUTH ? 8 : 0);
    #endif
    // P6: the master switch on every board with the beeper (not the T-Deck, P4); pins, LED, polarity, emgrp stay off BLE
    #if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
    nsetdoc2["BEEP"] = meshcom_settings.node_beep;
    #endif
    nsetdoc2["POSPRE"] = meshcom_settings.node_pospre;   // WEB-UI-02 D2: enum value, 0 = exact (SN is full, so SN2)

    sendBleJsonRegister(nsetdoc2); // JSN-01
}

void sendAnalogSetting()
{
    #ifndef BOARD_RAK4630
    
    JsonDocument asetdoc;

    asetdoc["TYP"] = "AN";
    asetdoc["APN"] = meshcom_settings.node_analog_pin;
    asetdoc["AFC"] = meshcom_settings.node_analog_faktor;
    asetdoc["AK"] = meshcom_settings.node_analog_alpha;
    asetdoc["AFL"] = bAnalogFilter;
    asetdoc["ACK"] = bAnalogCheck;
    asetdoc["ADC"] = fAnalogValue;
    asetdoc["ADCRAW"] = ADCraw;
    asetdoc["ADCE1"] = ADCexp1;
    asetdoc["ADCE2"] = ADCexp2;
    asetdoc["ADCSL"] = meshcom_settings.node_analog_slope;
    asetdoc["ADCOF"] = meshcom_settings.node_analog_offset;
    asetdoc["ADCAT"] = meshcom_settings.node_analog_atten;

    sendBleJsonRegister(asetdoc); // JSN-01

    #endif

}

// sends APRS settings to the phone
void sendAPRSset()
{
    // {"TYP":"SA","ATXT":"none","SYMID":"/","SYMCD":"#"}
    char symcd [2] = {0};
    char symid [2] = {0};
    snprintf(symcd, sizeof(symcd), "%c", meshcom_settings.node_symcd);
    snprintf(symid, sizeof(symid), "%c", meshcom_settings.node_symid);

    JsonDocument aprsdoc;

    aprsdoc["TYP"] = "SA";
    aprsdoc["ATXT"] = meshcom_settings.node_atxt;
    aprsdoc["SYMID"] = symid;
    aprsdoc["SYMCD"] = symcd;
    aprsdoc["NAME"] = meshcom_settings.node_name;

    sendBleJsonRegister(aprsdoc); // JSN-01

}


// when all Jsons for configuration are sent to the phone, we send a finish message
void sendConfigFinish()
{
    // {"TYP":"CONFFIN"}
    JsonDocument cdoc;

    cdoc["TYP"] = "CONFFIN";

    sendBleJsonRegister(cdoc); // JSN-01
}
