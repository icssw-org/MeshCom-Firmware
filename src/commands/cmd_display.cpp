// Console commands: display, beeper, T-Deck backlight, theme and font. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "display_sleep.h"
#include "beep_core.h"   // BEEP_MELODIES

#if defined(WP_DISP) || defined(BOARD_E290) || defined(BOARD_TBEAM_V3)
static CmdEnd cmdRotate(CmdCtx &ctx)
{
    // --rotate 0/90/180/270 : persistenter Display-Dreh-Offset (Grad), board-uebergreifend
    // ADDITIV auf die Werks-Basisrotation. "--rotate " = 9 Zeichen -> Wert ab msg_text+9.
    // Nur Wireless Paper + Vision Master E213. Hinweis: 0/180 = Querformat, 90/270 = Hochformat.
    int iRot = -1;
    if(!cmdArgInt(ctx.msg+9, &iRot))
        iRot = -1;   // LIVE-HAZ-01: not a number -> the usage branch below

    if(iRot == 0 || iRot == 90 || iRot == 180 || iRot == 270)
    {
        meshcom_settings.node_disp_rot = iRot;   // -> NVS via save_settings()
        g_dispRotOffset = iRot;                  // sofort im laufenden Betrieb wirksam

        save_settings();

        if(DBG_BLE)
            printfdeb("[COMMAND]rotate: display offset -> %i deg\n", iRot);

        // Neue Rotation SOFORT anwenden (gleiche Quelle wie beim Boot), DANN Voll-Refresh:
        // sendDisplayHead(true) ruft fastmodeOff() -> voller Panel-Refresh (V1.1 LCMEN kann
        // kein Partial-Update). Reihenfolge zwingend: erst drehen, dann zeichnen.
        applyDisplayRotation();
        sendDisplayHead(true);
    }
    else
    {
        if(DBG_BLE)
            printfdeb("[COMMAND]rotate: ungueltiger Wert %i (erlaubt: 0/90/180/270)\n", iRot);
    }

    return CMD_DONE;
}
#endif

static CmdEnd cmdPosshot(CmdCtx &ctx)
{
    posinfo_shot = true;

    ctx.handled=true;
    return CMD_TAIL;
}

static CmdEnd cmdVoltOn(CmdCtx &ctx)
{
    bDisplayVolt = true;

    meshcom_settings.node_sset |= 0x0001;

    if(ctx.ble)
    {
        addBLECommandBack((char*)ctx.msg);
    }

    save_settings();
    if(ctx.ble)
        sendNodeSetting();

    return CMD_DONE;
}

static CmdEnd cmdProzOn(CmdCtx &ctx)
{
    bDisplayVolt = false;

    meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFFFE;

    if(ctx.ble)
    {
        addBLECommandBack((char*)ctx.msg);
    }

    save_settings();
    if(ctx.ble)
        sendNodeSetting();

    return CMD_DONE;
}

static CmdEnd cmdDisplayOn(CmdCtx &ctx)
{
    bDisplayOff=false;
    bDisplayIsOff=false;
    bPosDisplay=true;

    meshcom_settings.node_sset = (meshcom_settings.node_sset & 0xFFFD) | 0x0004;   // both off + set bDisplyOff

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();

    pageHold = 0;   // wakes even when a page is held
    displayWake();

    sendDisplayHead(false);

    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    // TM-33 (b) / upstream #690: sendDisplayHead() is the U8g2 path and a
    // no-op on the T-Deck -- the command never touched the TFT. Now it
    // wakes the panel; keys and touch keep waking it as before.
    tft_on();
    #endif
    return CMD_TAIL;
}

static CmdEnd cmdDisplayOff(CmdCtx &ctx)
{
    bDisplayOff=true;
    bDisplayIsOff=true;
    
    meshcom_settings.node_sset |= 0x0002;   // both off + set bDisplyOff

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();

    pageHold = 0;   // a browse click holds the page for 5 s; --display off must not wait for it

    sendDisplayHead(false);
    displayBlankAndSleep();   // T5 returns early from sendDisplayHead, and a draw in progress does too

    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    tft_off();      // TM-33 (b): backlight off + panel sleep, like the 30 s timeout
    #endif

    #if defined(HAS_TFT)
    // #1182: sendDisplayHead() returns early while pageHold > 0 or bSetDisplay is set
    // and never reaches the "#C" path -- darken the backlight here as well.
    tftBacklight();
    #endif
    return CMD_TAIL;
}

static CmdEnd cmdContrast(CmdCtx &ctx)
{
    #if !defined(BOARD_E290) && !defined(BOARD_WIRELESS_PAPER) && !defined(BOARD_E213) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS) && !defined(BOARD_HELTEC_T114) && !defined(BOARD_T_ECHO) && !defined(BOARD_T5_EPAPER) && !defined(BOARD_T_DECK_PRO) && !defined(BOARD_T_CONNECT_PRO)
    int contrast_value = atoi(ctx.msg + 11);  // "--" + "contrast " = 2 + 9 = 11
    if(contrast_value <= 0) contrast_value = 1;
    if(contrast_value > 255) contrast_value = 255;

    meshcom_settings.node_contrast = contrast_value;

    save_settings();
    
    #endif

    #if defined(BOARD_TRACKER)
    printfdeb("[DISP]...Contrast set to %d\n", contrast_value);

    if(ctx.ble)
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

        if(ctx.ble)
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

    ctx.handled = true;
    return CMD_TAIL;
}

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
// TD-19: the keyboard lock (SYM+K on the T-Deck keyboard) gates touch and
// keyboard delivery to LVGL and stops both from waking the panel, while
// the trackball keeps working -- from the outside that looks like dead
// touch plus a "crashed" dark screen. The flag persists in flash and was
// only clearable on the keyboard itself; this gives a serial/BLE/2323
// recovery path. tft_on()/tft_off() mirror the keyboard toggle
// (tdeck_main.cpp keypad_read, SYM+K).
static CmdEnd cmdKeylockOn(CmdCtx &ctx)
{
    meshcom_settings.node_keyboardlock = true;
    tft_off();
    save_settings();
    printlndeb("...KEYLOCK on");
    return CMD_DONE;
}

static CmdEnd cmdKeylockOff(CmdCtx &ctx)
{
    meshcom_settings.node_keyboardlock = false;
    tft_on();
    save_settings();
    printlndeb("...KEYLOCK off");
    return CMD_DONE;
}
#endif

#if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
// NOTIFY-01 (decision 12 V1-V12): --beep on|off|pin|pol|led|alarm|time|emgrp|test|clear. A change of on/off, pin,
// polarity or LED re-applies the output at once (beepOutputApply(): a running alarm stops, the idle level is set).
static CmdEnd cmdBeepOn(CmdCtx &ctx)
{
    meshcom_settings.node_beep = true;
    save_settings();
    beepOutputApply();
    printdeb("--beep on\n");
#if defined(ESP32)
    if(meshcom_settings.node_beep_pin <= 0)
        printdeb("--beep on, but no pin set: use --beep pin <gpio>\n");
#endif
    if(ctx.ble)
        sendNodeSetting();
    return CMD_DONE;
}

static CmdEnd cmdBeepOff(CmdCtx &ctx)
{
    meshcom_settings.node_beep = false;
    save_settings();
    beepOutputApply();
    printdeb("--beep off\n");
    if(ctx.ble)
        sendNodeSetting();
    return CMD_DONE;
}
#endif

#if (defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))) && defined(ESP32)
static CmdEnd cmdBeepPin(CmdCtx &ctx)
{
    int iVar = 0;

    int newPin = meshcom_settings.node_beep_pin;
    CmdSetResult setres = cmdStoreInt(ctx.msg+11, &newPin, 0.0, 48.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep pin", ctx.msg+11); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("beep pin %i out of range (0..48), ignored\n", iVar);
        return CMD_DONE;
    }

    if(pinSetterRefuses(PIN_FN_BUZZER, "beep pin", newPin))
        return CMD_DONE;

    gpioFnWins(PIN_FN_BUZZER);

    meshcom_settings.node_beep_pin = newPin;
    save_settings();
    beepOutputApply();
    printfdeb("beep pin:%i\n", meshcom_settings.node_beep_pin);
    return CMD_DONE;
}

static CmdEnd cmdBeepLed(CmdCtx &ctx)
{
    int iVar = 0;

    int newPin = meshcom_settings.node_beep_led;
    CmdSetResult setres = cmdStoreInt(ctx.msg+11, &newPin, 0.0, 48.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep led", ctx.msg+11); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("beep led %i out of range (0..48), ignored\n", iVar);
        return CMD_DONE;
    }

    if(pinSetterRefuses(PIN_FN_BEEPLED, "beep led", newPin))
        return CMD_DONE;

    gpioFnWins(PIN_FN_BEEPLED);

    meshcom_settings.node_beep_led = newPin;
    save_settings();
    beepOutputApply();
    printfdeb("beep led:%i\n", meshcom_settings.node_beep_led);
    return CMD_DONE;
}

static CmdEnd cmdBeepPol(CmdCtx &ctx)
{
    String sVar = ctx.msg;

    sVar = ctx.msg+11;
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
        return CMD_DONE;
    }

    save_settings();
    beepOutputApply();
    printfdeb("beep pol:%s\n", meshcom_settings.node_beep_pol ? "low" : "high");
    return CMD_DONE;
}
#endif

#if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
static CmdEnd cmdBeepAlarmOn(CmdCtx &ctx)
{
    meshcom_settings.node_beep_alarm = 1;
    save_settings();
    printdeb("--beep alarm on\n");
    return CMD_DONE;
}

static CmdEnd cmdBeepAlarmOff(CmdCtx &ctx)
{
    meshcom_settings.node_beep_alarm = 0;
    save_settings();
    beepAlarmClear();   // a running alarm ends with the switch
    printdeb("--beep alarm off\n");
    return CMD_DONE;
}

static CmdEnd cmdBeepTime(CmdCtx &ctx)
{
    int iVar = 0;

    int newTime = meshcom_settings.node_beep_time;
    CmdSetResult setres = cmdStoreInt(ctx.msg+12, &newTime, 10.0, 3600.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep time", ctx.msg+12); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("beep time %i out of range (10..3600 s), ignored\n", iVar);
        return CMD_DONE;
    }

    meshcom_settings.node_beep_time = newTime;
    save_settings();
    printfdeb("beep time:%i s\n", meshcom_settings.node_beep_time);
    return CMD_DONE;
}

static CmdEnd cmdBeepEmgrp(CmdCtx &ctx)
{
    int iVar = 0;

    int newGrp = meshcom_settings.node_beep_emgrp;
    CmdSetResult setres = cmdStoreInt(ctx.msg+13, &newGrp, 0.0, 99999.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep emgrp", ctx.msg+13); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("beep emgrp %i out of range (0..99999), ignored\n", iVar);
        return CMD_DONE;
    }

    meshcom_settings.node_beep_emgrp = newGrp;
    save_settings();
    printfdeb("beep emgrp:%i\n", meshcom_settings.node_beep_emgrp);
    if(newGrp != 0)
        printdeb("beep emgrp: group messages of that group raise the emergency alarm, also when --setgrp does not list it\n");
    return CMD_DONE;
}

// "on" / "off" into a stored "off" flag (0 = on, the default); anything else is refused
static bool beepStoreSwitch(const char *arg, uint8_t &off_flag, const char *name)
{
    const bool on = strcmp(arg, "on") == 0;
    if(!on && strcmp(arg, "off") != 0)
    {
        cmdRefuse("--beep %s on|off, ignored\n", name);
        return false;
    }
    off_flag = on ? 0 : 1;
    save_settings();
    printfdeb("--beep %s %s\n", name, on ? "on" : "off");
    return true;
}

static CmdEnd cmdBeepDm(CmdCtx &ctx)
{
    if(beepStoreSwitch(ctx.msg+10, meshcom_settings.node_beep_dm_off, "dm") && meshcom_settings.node_beep_dm_off == 1)
        beepDmAlarmEnd();
    return CMD_DONE;
}

static CmdEnd cmdBeepGroup(CmdCtx &ctx)
{
    beepStoreSwitch(ctx.msg+13, meshcom_settings.node_beep_grp_off, "group");
    return CMD_DONE;
}

static CmdEnd cmdBeepMelody(CmdCtx &ctx)
{
    const char *arg = ctx.msg+14;
    uint8_t *dst = nullptr;
    const char *kind = nullptr;

    if(strncmp(arg, "dm ", 3) == 0)         { dst = &meshcom_settings.node_beep_mel_dm;  kind = "dm";    arg += 3; }
    else if(strncmp(arg, "group ", 6) == 0) { dst = &meshcom_settings.node_beep_mel_grp; kind = "group"; arg += 6; }
    else if(strncmp(arg, "alarm ", 6) == 0) { dst = &meshcom_settings.node_beep_mel_alm; kind = "alarm"; arg += 6; }
    else
    {
        cmdRefuse("--beep melody dm|group|alarm <0..%i>, ignored\n", BEEP_MELODIES);
        return CMD_DONE;
    }

    int iVar = 0;
    int melody = *dst;
    CmdSetResult setres = cmdStoreInt(arg, &melody, 0.0, (double)BEEP_MELODIES, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep melody", arg); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("beep melody %i out of range (0..%i), ignored\n", iVar, BEEP_MELODIES);
        return CMD_DONE;
    }

    *dst = (uint8_t)melody;
    save_settings();
    printfdeb("beep melody %s:%i\n", kind, melody);
    return CMD_DONE;
}

static CmdEnd cmdBeepTest(CmdCtx &ctx)
{
    int melody = -1;   // as configured
    if(ctx.msg[11] != 0)
    {
        const char *arg = ctx.msg+12;
        int iVar = 0;
        CmdSetResult setres = cmdStoreInt(arg, &melody, 0.0, (double)BEEP_MELODIES, &iVar);

        if(setres == CMD_SET_NAN) { cmdArgNotNumber("beep test", arg); return CMD_DONE; }

        if(setres == CMD_SET_RANGE)
        {
            cmdRefuse("beep test %i out of range (0..%i), ignored\n", iVar, BEEP_MELODIES);
            return CMD_DONE;
        }
    }
    if(melody < 0)           // both work with every switch off
        beepAlarmTest();
    else
        beepAlarmTest(melody);
    printdeb("--beep test\n");
    return CMD_DONE;
}

static CmdEnd cmdBeepClear(CmdCtx &ctx)
{
    printdeb(beepAlarmClear() ? "--beep clear: alarm ended\n" : "--beep clear: no alarm running\n");
    return CMD_DONE;
}

// --beeptest <Hz> [ms]: one test tone on the beeper, to find out which pitches it plays well
static CmdEnd cmdBeeptest(CmdCtx &ctx)
{
    int bf = 0, bd = 200;
    if(sscanf(ctx.msg+11, "%d %d", &bf, &bd) < 1 || bf < 100 || bf > 8000 || bd < 1 || bd > 2000)
    {
        printdeb("--beeptest <100..8000 Hz> [1..2000 ms]\n");
        return CMD_DONE;
    }
    beepTone((uint16_t)bf, (uint16_t)bd);
    return CMD_DONE;
}

static CmdEnd cmdBeep(CmdCtx &ctx)
{
    printfdeb("...BEEP %s / alarm %s / time %i s / emgrp %i / dm %s / group %s / melody dm %i group %i alarm %i\n", meshcom_settings.node_beep ? "on" : "off", meshcom_settings.node_beep_alarm ? "on" : "off", meshcom_settings.node_beep_time, meshcom_settings.node_beep_emgrp,
              meshcom_settings.node_beep_dm_off == 1 ? "off" : "on", meshcom_settings.node_beep_grp_off == 1 ? "off" : "on",
              meshcom_settings.node_beep_mel_dm, meshcom_settings.node_beep_mel_grp, meshcom_settings.node_beep_mel_alm);
    return CMD_DONE;
}
#endif

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
// NOTIFY-01 P4: the T-Deck plays its sound file, --mute is its switch; the --beep family is not offered
// (after the beeper block: both blocks never compile into one build, command_ladder_lint BOARD_EXCLUSIVE_GUARDS)
static CmdEnd cmdBeep(CmdCtx &ctx)
{
    printdeb("--beep: the T-Deck plays its sound file, use --mute\n");
    return CMD_DONE;
}
#endif

#if defined(HAS_TFT_114)
// T114-DARK-01 (D1): --theme auto|dark|light on the T114. Same parser as the T-Deck (tdeck_theme_parse,
// exact lower case); auto = light (no light sensor). Stored as node_sset2 0x2000 (set = dark), applied
// live: an open button page is redrawn, a clock/status page on the next draw.
static CmdEnd cmdTheme(CmdCtx &ctx)
{
    char arg[16];
    size_t n = 0;
    const char *a = ctx.msg + 2 + 6;
    while(*a == ' ')
        a++;
    while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
        arg[n++] = *a++;
    arg[n] = 0;
    const int t = tdeck_theme_parse(arg);
    if(t < 0)
    {
        printfdeb("[TFT];theme;error;arg;%s;allowed;auto|dark|light\n", arg);
        return CMD_DONE;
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
    return CMD_DONE;
}

static CmdEnd cmdThemeShow(CmdCtx &ctx)
{
    printfdeb("[TFT];theme;%s;dark;%d\n", bDisplayDark ? "dark" : "light", bDisplayDark ? 1 : 0);
    return CMD_DONE;
}
#endif

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
// T-Deck field switches: mute (all T-Decks) and the three position-persistence flags.
// Until 2026-09-13 they sat in the INSTRUMENT_ENABLED block below and were
// therefore compiled out of every shipped image -- the GUI "Sound on"
// switch (btn_soundon -> "--mute on/off") found no handler while --help
// still advertised the commands. The bench-only UI hooks (--tft,
// --screencrc, --playtone, ...) stay in the block below.
static void muteApply(bool mute)
{
#if defined(BOARD_T_DECK_PRO)
    (void)mute;     // no speaker: the vibration motor reads node_mute itself
#else
    audio_set_mute(mute);
#endif
}

static CmdEnd cmdMuteOn(CmdCtx &ctx)
{
    // HL-03: node_mute wurde gesetzt, aber nie gespeichert -- nach dem
    // naechsten Reset stand der Ton wieder wie vorher. save_settings() hier,
    // damit der serielle Weg und der GUI-Schalter (der jetzt hierher zeigt)
    // dieselbe Wirkung haben.
    meshcom_settings.node_mute = true;
    muteApply(true);
    save_settings();
    Serial.println("[AUDIO];mute;1");
    return CMD_DONE;
}

static CmdEnd cmdMuteOff(CmdCtx &ctx)
{
    meshcom_settings.node_mute = false;
    muteApply(false);
    save_settings();
    Serial.println("[AUDIO];mute;0");
    return CMD_DONE;
}

#endif

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
// TD-23: saved backlight levels and the auto day/night switch. Every form
// answers with the [TFT];bl state line; a change is saved and applied at once.
// The bare "bl" comes last: an exact token also matches "bl <argument>".
static CmdEnd cmdBlAutoOn(CmdCtx &ctx)
{
    // on = mode auto, off = mode day (fixed day level)
    brightness_mode_flags(commandMatches(ctx.msg+2, "bl auto on") ? BL_MODE_AUTO : BL_MODE_DAY,
                          &meshcom_settings.node_bl_auto, &meshcom_settings.node_bl_fnight);
    save_settings();
    brightnessTick(true);
    tdeck_refresh_SET_view();
    return CMD_DONE;
}

// --bl mode auto|day|night (exact lower case): auto = day/night switching, day = fixed day level, night = fixed night level
static CmdEnd cmdBlMode(CmdCtx &ctx)
{
    char arg[16];
    size_t n = 0;
    const char *a = ctx.msg + 2 + 8;
    while(*a == ' ')
        a++;
    while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
        arg[n++] = *a++;
    arg[n] = 0;
    const int m = brightness_mode_parse(arg);
    if(m < 0)
    {
        Serial.printf("[TFT];bl;error;mode;%s;allowed;auto|day|night\n", arg);
        return CMD_DONE;
    }
    brightness_mode_flags(m, &meshcom_settings.node_bl_auto, &meshcom_settings.node_bl_fnight);
    save_settings();
    brightnessTick(true);
    tdeck_refresh_SET_view();
    return CMD_DONE;
}

static CmdEnd cmdBlDay(CmdCtx &ctx)
{
    const bool night = (commandMatches(ctx.msg+2, "bl night "));
    int seen = 0;
    int *dest = night ? &meshcom_settings.node_bl_night : &meshcom_settings.node_bl_day;
    if(cmdStoreInt(ctx.msg + (night ? 11 : 9), dest, 1, 16, &seen) != CMD_SET_OK)
    {
        Serial.printf("[TFT];bl;error;level;%d;range;1-16\n", seen);
        return CMD_DONE;
    }
    save_settings();
    brightnessTick(true);
    tdeck_refresh_SET_view();
    return CMD_DONE;
}

static CmdEnd cmdBl(CmdCtx &ctx)
{
    brightnessLogState("show");
    return CMD_DONE;
}

// TD-THEME-01: --theme auto|dark|light. Stored, saved and applied live; bare --theme shows it.
// The argument is matched exactly in lower case (tdeck_theme_parse); anything else is an error.
static CmdEnd cmdTheme(CmdCtx &ctx)
{
    char arg[16];
    size_t n = 0;
    const char *a = ctx.msg + 2 + 6;
    while(*a == ' ')
        a++;
    while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
        arg[n++] = *a++;
    arg[n] = 0;
    int t = tdeck_theme_parse(arg);
    if(t < 0)
    {
        Serial.printf("[TFT];theme;error;arg;%s;allowed;auto|dark|light\n", arg);
        return CMD_DONE;
    }
    meshcom_settings.node_tdeck_theme = (uint8_t)t;
    save_settings();
    tdeck_theme_reapply();
    tdeck_refresh_SET_view();
    Serial.printf("[TFT];theme;%s;dark;%d\n", tdeck_theme_name(meshcom_settings.node_tdeck_theme), tdeck_theme_is_dark() ? 1 : 0);
    return CMD_DONE;
}

static CmdEnd cmdThemeShow(CmdCtx &ctx)
{
    Serial.printf("[TFT];theme;%s;dark;%d\n", tdeck_theme_name(meshcom_settings.node_tdeck_theme), tdeck_theme_is_dark() ? 1 : 0);
    return CMD_DONE;
}

// --chatfont s|m|l: chat bubble body text 12/14/16 px. Exact lower-case (tdeck_chatfont_parse); bare shows it.
static CmdEnd cmdChatfont(CmdCtx &ctx)
{
    char arg[16];
    size_t n = 0;
    const char *a = ctx.msg + 2 + 9;
    while(*a == ' ')
        a++;
    while(*a && *a != ' ' && *a != '\r' && *a != '\n' && n < sizeof(arg) - 1)
        arg[n++] = *a++;
    arg[n] = 0;
    int t = tdeck_chatfont_parse(arg);
    if(t < 0)
    {
        Serial.printf("[TFT];chatfont;error;arg;%s;allowed;s|m|l\n", arg);
        return CMD_DONE;
    }
    meshcom_settings.node_tdeck_chatfont = (uint8_t)t;
    save_settings();
    tdeck_chatfont_apply();
    tdeck_refresh_SET_view();
    Serial.printf("[TFT];chatfont;%s\n", tdeck_chatfont_name(meshcom_settings.node_tdeck_chatfont));
    return CMD_DONE;
}

static CmdEnd cmdChatfontShow(CmdCtx &ctx)
{
    Serial.printf("[TFT];chatfont;%s\n", tdeck_chatfont_name(meshcom_settings.node_tdeck_chatfont));
    return CMD_DONE;
}
#endif

extern const CmdRow CMD_ROWS_DISPLAY[] = {
#if defined(WP_DISP) || defined(BOARD_E290) || defined(BOARD_TBEAM_V3)
    {"rotate ", cmdRotate},
#endif
    {"posshot", cmdPosshot},
    {"volt on", cmdVoltOn},
    {"proz off", cmdVoltOn},
    {"proz on", cmdProzOn},
    {"volt off", cmdProzOn},
    {"display on", cmdDisplayOn},
    {"display off", cmdDisplayOff},
    {"contrast ", cmdContrast},
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    {"keylock on", cmdKeylockOn},
    {"keylock off", cmdKeylockOff},
#endif
#if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
    {"beep on", cmdBeepOn},
    {"beep off", cmdBeepOff},
#endif
#if (defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))) && defined(ESP32)
    {"beep pin ", cmdBeepPin},
    {"beep led ", cmdBeepLed},
    {"beep pol ", cmdBeepPol},
#endif
#if defined(BOARD_HELTEC_T114) || (defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS))
    {"beep alarm on", cmdBeepAlarmOn},
    {"beep alarm off", cmdBeepAlarmOff},
    {"beep time ", cmdBeepTime},
    {"beep emgrp ", cmdBeepEmgrp},
    {"beep dm ", cmdBeepDm},
    {"beep group ", cmdBeepGroup},
    {"beep melody ", cmdBeepMelody},
    {"beep test", cmdBeepTest},
    {"beep clear", cmdBeepClear},
    {"beeptest ", cmdBeeptest},
    {"beep", cmdBeep},
#endif
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    {"beep", cmdBeep},
#endif
#if defined(HAS_TFT_114)
    {"theme ", cmdTheme},
    {"theme", cmdThemeShow},
#endif
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
    {"mute on", cmdMuteOn},
    {"mute off", cmdMuteOff},
#endif
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    {"bl auto on", cmdBlAutoOn},
    {"bl auto off", cmdBlAutoOn},
    {"bl mode ", cmdBlMode},
    {"bl day ", cmdBlDay},
    {"bl night ", cmdBlDay},
    {"bl", cmdBl},
    {"theme ", cmdTheme},
    {"theme", cmdThemeShow},
    {"chatfont ", cmdChatfont},
    {"chatfont", cmdChatfontShow},
#endif
    {nullptr, nullptr}
};
