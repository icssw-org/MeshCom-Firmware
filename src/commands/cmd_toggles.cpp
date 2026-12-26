// The on/off switches as a table (command_toggles.h) and what each one does besides storing its flag.
#include "cmd_common.h"

static void tg_post_setlog_off() { memset(LogCallsign, 0x00, sizeof(LogCallsign)); }

static void tg_post_button_on() { gpioFnWins(PIN_FN_BUTTON); init_onebutton(); }

static void tg_post_button_off() { deinit_onebutton(); }   // BTN-OFF-01: detach now, not at the next reboot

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

#if defined(BOARD_T5_EPAPER)
static void tg_post_t5_on() { disp_next_power(true); }

static void tg_post_t5_off() { disp_next_power(false); }
#endif

#if defined(ANALOG_PIN)
static void tg_post_analog_check_on() { gpioFnWins(PIN_FN_ANALOG); initAnalogPin(); }
#endif

#if defined(ENABLE_INA226)
static void tg_post_ina226_on() { setupINA226(); }

static void tg_post_ina226_off() { ina226_found = false; }
#endif

#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
// both rows are TG_POST_FIRST: the CFG marker must be in node_sset2 before save_settings() (CHG-01/02)
static void tg_post_charge_led_on() { meshcom_settings.node_sset2 |= SSET2_CHGLED_CFG; setChargeLedOn(true); }

static void tg_post_charge_led_off() { meshcom_settings.node_sset2 |= SSET2_CHGLED_CFG; setChargeLedOn(false); }
#endif

#if (defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)) && !defined(BOARD_LED_ACTIVE_LOW)
#define BOARD_LED_ACTIVE_LOW 0
#endif

#if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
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

#if defined(ENABLE_GPS) || defined(BOARD_RAK4630) || defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO)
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

#if defined(ENABLE_WIND)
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

#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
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

extern const ToggleRow COMMAND_TOGGLES[] =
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
    { "--debug on",           &bDEBUG,               &meshcom_settings.node_sset,     0xFFFFFFFF,   0x0008,       tg_post_dbg_gate,              TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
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
    { "--bledebug on",        &bBLEDEBUG,            &meshcom_settings.node_sset3,    0xFFFFFFFF,   0x0004,       tg_post_dbg_gate,              TG_DIRTY_NONE,   TG_SAVE | TG_FLAG_TRUE | TG_BLE_ECHO },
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
    // INA226-01: stored as "switched off by the user"; node_sset3 0x0800 (was: on) has no reader any more
    { "--ina226 on",          &bINA226ON,            &meshcom_settings.node_ina226off, 0x00000000,  0x00000000,   tg_post_ina226_on,             TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN | TG_FLAG_TRUE },
    { "--ina226 off",         &bINA226ON,            &meshcom_settings.node_ina226off, 0x00000000,  0x0001,       tg_post_ina226_off,            TG_DIRTY_SENS,   TG_SAVE | TG_BRETURN },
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

extern const size_t COMMAND_TOGGLES_N = sizeof(COMMAND_TOGGLES) / sizeof(COMMAND_TOGGLES[0]);
