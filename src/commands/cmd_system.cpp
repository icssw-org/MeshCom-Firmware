// Console commands: time, restart, power saving, saving, status queries, debug switches. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "ble_policy.h"   // bleRadioRunning()
#if defined(ESP32)
#include <WiFi.h>
#endif

static CmdEnd cmdUtcoff(CmdCtx &ctx)
{
    // LIVE-HAZ-01 W7: parse into a temp; only a finite value in -12..14 (as config_json.h node_utcof) is taken
    float fUtcoff = 0.0f;
    const bool bUtcParsed = (scanNum(ctx.msg+9, &fUtcoff) == 1 && isfinite(fUtcoff) && fUtcoff >= -12.0f && fUtcoff <= 14.0f);
    if(bUtcParsed)
        meshcom_settings.node_utcoff = fUtcoff;
    else
        cmdRefuse("utcoff: value must be -12.0 .. 14.0, setting unchanged\n");
    // TODO: adapt node_time accordingly!

    // TZ-01 D1: a manual offset wins over a TZ rule -- the rule would
    // otherwise overwrite this value again within a minute. Only a value
    // that actually parsed clears the rule.
    if(bUtcParsed && meshcom_settings.node_tz[0] != '\0')
    {
        meshcom_settings.node_tz[0] = '\0';
        printfdeb("utcoff: TZ rule cleared, fixed offset %.1f h\n", meshcom_settings.node_utcoff);
    }

    if(DBG_BLE)
        printfdeb("[COMMAND]utcoff:%f\n", meshcom_settings.node_utcoff);

    if(ctx.ble)
    {
        sendNodeSetting();
        sendGpsJson();
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSettz(CmdCtx &ctx)
{
    // TZ-01: --settz <POSIX rule>  e.g. CET-1CEST,M3.5.0,M10.5.0/3
    //        --settz none (or no argument): back to the fixed --utcoff
    // The rule is validated first; a refused rule changes nothing.
    const char *tzArg = ctx.msg+7;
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

            return CMD_DONE;
        }

        snprintf(meshcom_settings.node_tz, sizeof(meshcom_settings.node_tz), "%s", tzArg);

        tzApplyNow();

        const char *tzAbbr = tzActiveAbbrev();
        printfdeb("TZ %s, now %s UTC%+.1f\n", meshcom_settings.node_tz, tzAbbr ? tzAbbr : "?", meshcom_settings.node_utcoff);
    }

    if(ctx.ble)
    {
        sendNodeSetting();
        sendGpsJson();
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSettime(CmdCtx &ctx)
{
    // 2025.02.27 13:18:24
    String strSetTime = ctx.msg+10;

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
            return CMD_DONE;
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

    return CMD_DONE;
}

static CmdEnd cmdMaxv(CmdCtx &ctx)
{
    float fMaxv = 0.0F;
    if(!cmdArgFloat(ctx.msg+7, &fMaxv) || !isfinite(fMaxv) || fMaxv < 0.0f || fMaxv > 20.0f)   // LIVE-HAZ-01: setting unchanged; range as config_json.h
    {
        cmdRefuse("Wrong MAXV value\n");

        return CMD_DONE;
    }

    meshcom_settings.node_maxv = fMaxv;

    setMaxBatt(meshcom_settings.node_maxv * 1000.0F);

    if(ctx.ble)
    {

        // MAXV lives in the info JSON ("I"): send it, so the app shows the stored value
        ctx.wantInfo = true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdCleanflash(CmdCtx &ctx)
{
    if(cmdRefusedOff(ctx.msg, "cleanflash"))
        return CMD_DONE;

    // console and, for a phone command, the phone
    cmdRefuse("cleanflash: everything is deleted incl. network, passwords, block list, pairings; the node needs setup on site\n");

    meshcom_settings.node_cleanflash = 1;
    
    save_settings();

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--reboot now");
    }

    // No waiting and restart here: the loop has to run on, it sends the warning above to the phone.
    armAutoReboot(5000, true);

    return CMD_DONE;
}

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
static CmdEnd cmdDfu(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        addBLECommandBack((char*)"--dfu now");
    }

    printfdeb("...starte in den UF2-Bootloader, Board meldet sich als USB-Laufwerk\n");

    bEnterDfu = true;
    armAutoReboot(2000, false);   // 2 s, damit BLE/Seriell die Quittung noch senden

    return CMD_DONE;
}

// --dumpsettings: print the contents of the nRF52 keyed settings
// store file to the console (passwords and bt_code masked, SEC-DUMP-01). Bench diagnostic for the boot-2 settings
// loss investigated in docs/w3-settings-verdict.md -- DO_DEBUG 0
// compiles out every DEBUG_MSG on the migration/save/load path, so this
// is currently the only way to see what actually reached flash, as
// opposed to --info, which only ever shows the in-RAM struct.
static CmdEnd cmdDumpsettings(CmdCtx &ctx)
{
    bool ok = settingsStoreDump();

    if(ctx.ble)
    {
        snprintf(print_buff, sizeof(print_buff), "--dumpsettings %s\n", ok ? "ok" : "failed");
        addBLECommandBack(print_buff);
    }

    return CMD_DONE;
}
#endif

static CmdEnd cmdReboot(CmdCtx &ctx)
{
    if(cmdRefusedOff(ctx.msg, "reboot"))
        return CMD_DONE;

    if(ctx.ble)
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
        flushDeferredCounters();
        ESP.restart();
    #endif
    
    #if defined NRF52_SERIES
        flushDeferredCounters();
        NVIC_SystemReset();     // resets the device
    #endif

    return CMD_DONE;
}

static CmdEnd cmdInfo(CmdCtx &ctx)
{
    ctx.wantInfo=true;
    return CMD_TAIL;
}

// F4-1a: board identity marker (web flasher autodetect). Reading
// mc_board_id here also keeps the object alive through --gc-sections.
static CmdEnd cmdId(CmdCtx &ctx)
{
    char idline[128];
    mcBoardIdLine(idline, sizeof(idline), BOARD_HARDWARE, &mc_board_id);
    printlndeb(idline);

    return CMD_DONE;
}

static CmdEnd cmdAll(CmdCtx &ctx)
{
    if(cmdRefusedOff(ctx.msg, "all"))
        return CMD_DONE;

    printlndeb("all on");

    bPosDisplay=true;

    meshcom_settings.node_sset |= 0x0004;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--all on");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdDeepsleep(CmdCtx &ctx)
{
    if(cmdRefusedOff(ctx.msg, "deepsleep"))
        return CMD_DONE;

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
        // Issue 962:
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
        flushDeferredCounters();
        esp_deep_sleep_start();
        #else
        // Issue 962 / Option A: every other ESP32 board -- radio to
        // sleep, display off, PMU LoRa/GPS rails off, button wake
        // armed, then esp_deep_sleep_start(). See esp32_sleep.cpp.
        esp32EnterDeepSleep();
        #endif
    #endif

    ctx.handled = true;
    return CMD_TAIL;
}

#if defined(HEAP_TEST)
static CmdEnd cmdSpiffsReset(CmdCtx &ctx)
{
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    printlndeb("...SPIFFS format start");
    SPIFFS.format();
    printlndeb("...SPIFFS format done");
    #else
    printlndeb("[DISP]...SPIFFS  not supported on this hardware");
    #endif

    ctx.handled = true;
    return CMD_TAIL;
}
#endif

static CmdEnd cmdSave(CmdCtx &ctx)
{
    save_settings();

    return CMD_DONE;
}

// TBEAM1W-UVLO-01: --lowbattsleep on|off, low-battery deep sleep (src/batt_uvlo.h). Persisted (ESP32 NVS key
// node_lbsleep). Boards without BAT_UVLO_SUPPORT in their variant (and nRF52) answer "not supported".
static CmdEnd cmdLowbattsleep(CmdCtx &ctx)
{
#if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
    char ltok[4] = {0};
    char lextra[4] = {0};
    const int ln = sscanf(ctx.msg+15, "%3s %3s", ltok, lextra);
    if(ln == 1 && strcasecmp(ltok, "on") == 0)
        meshcom_settings.node_lowbattsleep = 1;
    else
    if(ln == 1 && strcasecmp(ltok, "off") == 0)
        meshcom_settings.node_lowbattsleep = 0;
    else
    {
        printfdeb("lowbattsleep: use on or off\n");
        return CMD_DONE;
    }
    printfdeb("\nlowbattsleep:%s\n", meshcom_settings.node_lowbattsleep ? "on" : "off");
    ctx.handled = true;
    save_settings();
#else
    printfdeb("lowbattsleep not supported on this board\n");
    return CMD_DONE;
#endif
    return CMD_TAIL;
}

static CmdEnd cmdDebugCsv(CmdCtx &ctx)
{
    bDEBUGCSV=true;

    meshcom_settings.node_sset4 = meshcom_settings.node_sset4 | 0x0001;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--debug csv");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdDebugMan(CmdCtx &ctx)
{
    bDEBUGCSV=false;

    meshcom_settings.node_sset4 &= ~0x0001;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--debug man");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdDebugEn(CmdCtx &ctx)
{
    bDEBUGEN=true;

    meshcom_settings.node_sset4 = meshcom_settings.node_sset4 | 0x0002;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--debug en");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdDebugDe(CmdCtx &ctx)
{
    bDEBUGEN=false;

    meshcom_settings.node_sset4 &= ~0x0002;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--debug de");
    }

    save_settings();

    return CMD_DONE;
}

#if defined(ENABLE_RTC)
static CmdEnd cmdSetrtc(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+9);

    String rtcmsg = _owner_c;

    setRTCNow(rtcmsg);

    printlndeb("");
    printlndeb(getStringRTCNow());

    ctx.wantPos=true;
    return CMD_TAIL;
}
#endif

#if !MC_LP_SUPPORTED
// nRF52: nothing to switch, the setting is not stored
static const char LOWPOWER_NA[] = "[LPR];lowpower;n/a;note;this board already sleeps between tasks, there is nothing to switch\n";
#endif

static CmdEnd cmdLowpowerOn(CmdCtx &ctx)
{
    // --lowpower on|off: stored, takes effect at once (CPU cap on ESP32, light sleep on MC_LP_LIGHT_SLEEP boards)
    #if MC_LP_SUPPORTED
    const bool on = (commandMatches(ctx.msg+2, "lowpower on"));
    meshcom_settings.node_lowpower = on;
    save_settings();
    const char *cpu = lpCpuAnswer(on, MC_LP_CPU_FIXED, MC_LP_TWO_PLLS, lowpowerCpuMhz());
    const char *sleep = !on ? "light sleep off" : !MC_LP_LIGHT_SLEEP ? "no light sleep on this board"
                      : WiFi.getMode() != WIFI_OFF ? "WiFi is on, the node cannot light sleep"
                      : MC_LP_TWO_PLLS && bleRadioRunning() ? "Bluetooth is on, the node cannot light sleep" : "light sleep between packets";
    printfdeb("[LPR];lowpower;%d;note;%s, %s\n", on ? 1 : 0, cpu, sleep);
    #else
    (void)ctx;
    printfdeb(LOWPOWER_NA);
    #endif
    return CMD_DONE;
}

static CmdEnd cmdLowpower(CmdCtx &ctx)
{
    // status form
    #if MC_LP_SUPPORTED
    const char *state = lpStatus(lowpowerActive(), MC_LP_CPU_FIXED, MC_LP_TWO_PLLS, lowpowerCpuMhz());
    printfdeb("[LPR];lowpower;stored;%d;active;%d\n", meshcom_settings.node_lowpower ? 1 : 0, strcmp(state, "on") == 0 ? 1 : 0);
    if(lowpowerKeptReason()[0])
        printfdeb("Low power hint: %s\n", lowpowerKeptReason());   // power hint
    #else
    printfdeb(LOWPOWER_NA);
    #endif
    return CMD_DONE;
}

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
static CmdEnd cmdPersiststat(CmdCtx &ctx)
{
    Serial.printf("[PERSIST];meta;fversion;%d;mversion;%d;cflash;%d;fwversion;%s\n",
                  meshcom_settings.node_fversion,
                  meshcom_settings.node_mversion,
                  meshcom_settings.node_cleanflash,
                  meshcom_settings.node_fwversion);

    Serial.printf("[PERSIST];sens;dht;%d\n", meshcom_settings.node_dht_type);   // SENS-04

    Serial.printf("[PERSIST];fwage;node_fwtday;%u\n", (unsigned)meshcom_settings.node_fwtday);   // IDEE-08 last trusted day, persist-only
    Serial.printf("[PERSIST];lowpower;%d\n", meshcom_settings.node_lowpower ? 1 : 0);   // --lowpower
    Serial.printf("[PERSIST];fwage;node_rtctrust;%d\n", meshcom_settings.node_rtctrust ? 1 : 0);   // IDEE-08 RTC last set from GPS/NTP

    Serial.printf("[PERSIST];sound;beep;%d\n", meshcom_settings.node_beep ? 1 : 0);   // T114 beeper (upstream #1347), member exists on every board
    Serial.printf("[PERSIST];sound;beepalarm;%d;beeptime;%d;beepemg;%d\n", meshcom_settings.node_beep_alarm, meshcom_settings.node_beep_time, meshcom_settings.node_beep_emgrp);   // NOTIFY-01
    Serial.printf("[PERSIST];sound;beepdmoff;%u;beepgrpoff;%u;beepmeldm;%u;beepmelgrp;%u;beepmelalm;%u\n", meshcom_settings.node_beep_dm_off,
                  meshcom_settings.node_beep_grp_off, meshcom_settings.node_beep_mel_dm, meshcom_settings.node_beep_mel_grp, meshcom_settings.node_beep_mel_alm);
    #ifdef ESP32
    Serial.printf("[PERSIST];sound;beeppin;%d;beepled;%d;beeppol;%d\n", meshcom_settings.node_beep_pin, meshcom_settings.node_beep_led, meshcom_settings.node_beep_pol);   // NOTIFY-01
    #endif

    Serial.printf("[PERSIST];gw;gwrf;%d;gwrc;%s;gwlab;%s\n", meshcom_settings.node_gwrf, meshcom_settings.node_gwrc, meshcom_settings.node_gwlab);

    Serial.printf("[PERSIST];radio;rxamp;%d;gpssleep;%d\n", meshcom_settings.node_rxamp ? 1 : 0, meshcom_settings.node_gpssleep ? 1 : 0);

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_T_DECK_PRO)
    Serial.printf("[PERSIST];ble;bleon;%d\n", meshcom_settings.node_bleon ? 1 : 0);   // the T-Deck prints it in the ui line below
    #endif

    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_T_DECK_PRO)
    Serial.printf("[PERSIST];wifi;wifion;%d\n", meshcom_settings.node_wifion ? 1 : 0);   // WIFI-OFF-01; the T-Deck prints it in the ui line below
    #endif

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

    return CMD_DONE;
}

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
static CmdEnd cmdPersistflashOn(CmdCtx &ctx)
{
    // HL-04: bis 2026-08-30 nur ueber den T-Deck-Schalter erreichbar
    meshcom_settings.node_persist_to_flash = (commandMatches(ctx.msg+2, "persistflash on"));
    save_settings();
    Serial.printf("[PERSIST];flash;%d\n", meshcom_settings.node_persist_to_flash ? 1 : 0);
    return CMD_DONE;
}

static CmdEnd cmdPersistsdOn(CmdCtx &ctx)
{
    // HL-04. Der GUI-Schalter laedt nach dem Umschalten die Persistenz neu;
    // das muss der serielle Weg genauso tun, sonst arbeitet der Knoten bis
    // zum naechsten Reset mit dem alten Bestand weiter.
    meshcom_settings.node_persist_to_sd = (commandMatches(ctx.msg+2, "persistsd on"));
    save_settings();
    loadPosPersistence();
    Serial.printf("[PERSIST];sd;%d\n", meshcom_settings.node_persist_to_sd ? 1 : 0);
    return CMD_DONE;
}

static CmdEnd cmdImmediatesaveOn(CmdCtx &ctx)
{
    // HL-04
    meshcom_settings.node_immediate_save = (commandMatches(ctx.msg+2, "immediatesave on"));
    save_settings();
    Serial.printf("[PERSIST];immediate;%d\n", meshcom_settings.node_immediate_save ? 1 : 0);
    return CMD_DONE;
}
#endif

static CmdEnd cmdSeset(CmdCtx &ctx)
{
    ctx.wantSens=true;
    return CMD_TAIL;
}

static CmdEnd cmdWifiset(CmdCtx &ctx)
{
    ctx.wantWifi=true;
    return CMD_TAIL;
}

static CmdEnd cmdNodeset(CmdCtx &ctx)
{
    ctx.wantNode=true;
    return CMD_TAIL;
}

static CmdEnd cmdAnalogset(CmdCtx &ctx)
{
    ctx.wantAnalog=true;
    return CMD_TAIL;
}

static CmdEnd cmdConffin(CmdCtx &ctx)
{
    sendConfigFinish();
    return CMD_DONE;
}

extern const CmdRow CMD_ROWS_SYSTEM[] = {
    {"utcoff", cmdUtcoff},
    {"settz", cmdSettz},
    {"settime", cmdSettime},
    {"maxv", cmdMaxv},
    {"cleanflash", cmdCleanflash},
#if defined(NRF52_SERIES)
    {"dfu", cmdDfu},
    {"dumpsettings", cmdDumpsettings},
#endif
    {"reboot", cmdReboot},
    {"info", cmdInfo},
    {"id", cmdId},
    {"all", cmdAll},
    {"deepsleep", cmdDeepsleep},
#if defined(HEAP_TEST)
    {"spiffs reset", cmdSpiffsReset},
#endif
    {"save", cmdSave},
    {"lowbattsleep ", cmdLowbattsleep},
    {"debug csv", cmdDebugCsv},
    {"debug man", cmdDebugMan},
    {"debug en", cmdDebugEn},
    {"debug de", cmdDebugDe},
#if defined(ENABLE_RTC)
    {"setrtc ", cmdSetrtc},
#endif
    {"lowpower on", cmdLowpowerOn},
    {"lowpower off", cmdLowpowerOn},
    {"lowpower", cmdLowpower},
    {"persiststat", cmdPersiststat},
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    {"persistflash on", cmdPersistflashOn},
    {"persistflash off", cmdPersistflashOn},
    {"persistsd on", cmdPersistsdOn},
    {"persistsd off", cmdPersistsdOn},
    {"immediatesave on", cmdImmediatesaveOn},
    {"immediatesave off", cmdImmediatesaveOn},
#endif
    {"seset", cmdSeset},
    {"wifiset", cmdWifiset},
    {"nodeset", cmdNodeset},
    {"analogset", cmdAnalogset},
    {"conffin", cmdConffin},
    {nullptr, nullptr}
};
