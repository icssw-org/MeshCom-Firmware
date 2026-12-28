// What every file in src/commands/ needs: the firmware headers, the command table and the shared helpers.
#ifndef _CMD_COMMON_H_
#define _CMD_COMMON_H_

#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include "scan_num.h"
#include <stdarg.h>   // CMD-REFUSE-01: cmdRefuse()
#include "command_functions.h"
#include "posinfo_next.h"   // POSINFO-NEXT-01: clamped NEXT countdown
#include "uptime_min.h"   // wrap-safe 16-bit uptime minutes (NBR stamps)
#include "clock_valid.h"   // LIVE-HAZ-01: build-year clock validity
#include "auto_reboot.h"   // announce-once auto-reboot plan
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
#include "help_text.h"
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
#include "cet_restamp.h"   // CET-RESTAMP-01: --cetsrc bench probe (gpsNowUtcMs, GPS_NMEA_LATENCY_MS)
#include "ble_json_frame.h"
#include "ble_wx_json.h"   // fixed keys of the phone register W, jsonFinite()
#include "sens_valid.h"     // APP-SENS-01: VOK / VBAD masks of the register W
#include "ble_sens_json.h" // phone registers SE and S1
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
#include "radio_osc.h"        // EORA-TX-01: --radioosc (empty off BOARD_EORA_S3_400TB)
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
#if !HAS_NRF_ETH
#include <nrf_eth.h>   // NRF52_NO_ETH: every command file must see it. Boards with Ethernet: cmd_net.h
#endif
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

#include "cmd_table.h"

extern unsigned long rebootAuto;
extern char print_buff[350];
extern uint8_t msg_buffer[MAX_MSG_LEN_PHONE];
extern bool bRxFromPhone;

// cmd_toggles.cpp
extern const ToggleRow COMMAND_TOGGLES[];
extern const size_t COMMAND_TOGGLES_N;

// cmd_replies.cpp
void sendNodeSetting();
void sendGpsJson();
void sendAPRSset();
void sendConfigFinish();

// cmd_shared.cpp
#if defined(ESP32)
void rxRestartNow(void);
#endif
void sendBleJsonRegister(JsonDocument &doc);
#if defined(HAS_APPLINK)
bool applinkPasswordSet(void);
#endif
void gwCodesList(char *out, size_t outlen, char sep);
uint8_t gwStatusMode(uint8_t ip[4]);
const char *gwNetInUse(void);
const char *gwModeText(void);
int pinBoardDefaultLegacy(PinFunc f);
void gpioFnWins(PinFunc f);
void tg_post_dbg_gate();
bool pinSetterRefuses(PinFunc f, const char *fn, int pin);
extern bool s_cmdFromPhone;
void cmdRefusePhone(char *text);
void cmdRefuse(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void cmdRefuse(const char *fmt, ...);
void cmdOwnNetNewLine();   // CMD-06: start of a command line, see cmd_network.cpp
bool cmdRefusedOff(const char *msg, const char *name);             // "--<name> off" for a command without off
bool cmdRefusedNoneSpelling(const char *arg, const char *label);   // "None"/"NONE" on a password or WLAN field
void posValsLeftOutKw(char *out, size_t cap);
void cmdArgNotNumber(const char *label, const char *arg);
bool cmdNumber(const CmdCtx &ctx, const char *label, int *out);      // the number behind "--<label> ", or a refusal
bool cmdNumber(const CmdCtx &ctx, const char *label, float *out);
bool cmdNumber(const CmdCtx &ctx, const char *label, double *out);
bool cmdNumberAutoBase(const CmdCtx &ctx, const char *label, int *out);
void armAutoReboot(uint32_t delay_ms, bool announce);

#endif // _CMD_COMMON_H_
