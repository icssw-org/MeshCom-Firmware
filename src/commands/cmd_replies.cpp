// What a command answers after its handler: the status blocks for the console and the JSON registers for the phone.
#include "cmd_common.h"
#include "ble_policy.h"

// Not merged into cmdReply(): its stack frame would then hold the locals of all replies, on top of replyInfo().
static void replyTelemetry(CmdCtx &ctx) __attribute__((noinline));
static void replyWeather(CmdCtx &ctx) __attribute__((noinline));
static void replyIo(CmdCtx &ctx) __attribute__((noinline));
static void replyInfo(CmdCtx &ctx) __attribute__((noinline));
static void replyPos(CmdCtx &ctx) __attribute__((noinline));
static void replySens(CmdCtx &ctx) __attribute__((noinline));
static void replyWifi(CmdCtx &ctx) __attribute__((noinline));
static void replyNode(CmdCtx &ctx) __attribute__((noinline));
static void replyAnalog(CmdCtx &ctx) __attribute__((noinline));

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

static void replyTelemetry(CmdCtx &ctx)
{
    if(ctx.ble)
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
}

static void replyWeather(CmdCtx &ctx)
{
    if(ctx.ble)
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
        // never reset here). A key is absent when the sensor is off, has no sample yet or the value is not finite
        // (bleWxOptionalKeys): UVI UV index mean (--uv on, LTR390), WSPD wind speed mean in km/h and WGST wind gust
        // in km/h (--wind on). W is ~139 JSON bytes typical; it must stay <= BLE_JSON_PAYLOAD_MAX 244 in the worst case.
        {
            float wxv_uv = 0.0f, wxv_ws = 0.0f, wxv_wg = 0.0f;
            bool wxok_uv = false, wxok_ws = false, wxok_wg = false;
            #if defined(ENABLE_LTR390)
            wxok_uv = bUVON && wxMeanGet(&wx_uv_mean, &wxv_uv);
            #endif
            #if defined(ENABLE_WIND)
            wxok_ws = bWINDON && wxMeanGet(&wx_wind_mean, &wxv_ws);
            wxok_wg = bWINDON && wxGustGet(&wx_wind_gust, &wxv_wg);
            #endif
            bleWxOptionalKeys(wdoc, wxok_uv, wxv_uv, wxok_ws, wxv_ws, wxok_wg, wxv_wg);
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
}

static void replyIo(CmdCtx &ctx)
{
    if(ctx.ble)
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
}

static void replyInfo(CmdCtx &ctx)
{
    if(ctx.ble)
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

        #if defined(BOARD_EORA_S3_400TB)
        {
            // EORA-TX-01: the start-up lines are easily lost over native USB
            char osc[64];
            radioOscText(osc, sizeof(osc));
            printfdeb("...LoRa osc: %s\n", osc);
        }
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

        printfdeb("...APRSMC: %s\n...ATXT: %s\n...NAME: %s\n...BLE : %s, %s %s\n...DISPLAY %s\n...CTRY %s\n...FREQ %.4f MHz TXPWR %i dBm RXBOOST %s\n",
                meshcom_settings.node_aprsmc, meshcom_settings.node_atxt, meshcom_settings.node_name, bleStateText(meshcom_settings.node_bleon, bleRadioRunning()), (bBLElong?"long":"short"), bleTxStats, (bDisplayOff?"off":"on"),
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
        printfdeb("Low power: %s\n", lpStatus(lowpowerActive(), MC_LP_CPU_FIXED, MC_LP_TWO_PLLS, lowpowerCpuMhz()));
        if(lowpowerKeptReason()[0])
            printfdeb("Low power hint: %s\n", lowpowerKeptReason());   // what holds the light sleep off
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
        printfdeb("...STORE mode=%s used=%d/%u time=%uh notice=%s\n",
            msgstoreModeName(msgstoreMode()), msgstoreUsed(), (unsigned)msgstoreSlots(), (unsigned)msgstoreHoldHours(),
            (msgstoreNotice()?"on":"off"));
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
            printfdeb("...WIFI       %s\n", (meshcom_settings.node_wifion?"on":"off (switched off, --wifi on)"));   // WIFI-OFF-01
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
}

static void replyPos(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        sendGpsJson();
    }

    if(!bRxFromPhone)
    {
        if(ctx.wantPosText)
        {
            printfdeb("\n\nMeshCom %-4.4s%-1.1s\n...LAT: %.4lf %c\n...LON: %.4lf %c\n...ALT: %s\n...SAT: %i - %s - HDOP %.1f\n...RATE: %i postime..%i\n...NEXT: %i sec\n...DIST: %.0lfm\n...DIRn:  %i°\n...DIRo:  %i°\n...DATE: %04i.%02i.%02i %02i:%02i:%02i %s [%s]\n", SOURCE_VERSION, SOURCE_VERSION_SUB,
            meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, (altKnown(nodeAltNow()) ? String(nodeAltNow()).c_str() : "not set"),
            (int)posinfo_satcount, (posinfo_fix?"fix":"nofix"), fposinfo_hdop, (int)posinfo_interval, meshcom_settings.node_postime, posinfoNextSeconds(millis(), (uint32_t)posinfo_timer, (uint32_t)posinfo_interval), posinfo_distance, (int)posinfo_direction, (int)posinfo_last_direction,
            meshcom_settings.node_date_year, meshcom_settings.node_date_month, meshcom_settings.node_date_day,meshcom_settings.node_date_hour, meshcom_settings.node_date_minute, meshcom_settings.node_date_second, getTimeZone().c_str(), cTimeSource);

            printfdeb("...SYMB: %c %c ..Auto %s\n...GPS: %s\n...Track: %s\n...SOFTSER: %s APP:%i\n...SOFTSERREAD: %s\n", meshcom_settings.node_symid, meshcom_settings.node_symcd, (bGPSAutosymbol?"on":"off"), (bGPSON?"on":"off"), (bDisplayTrack?"on":"off"), (bSOFTSERON?"on":"off"), SOFTSER_APP_ID, (bSOFTSERREAD?"on":"off"));
        }
    }
}

static void replySens(CmdCtx &ctx)
{
    int ibt = meshcom_settings.node_button_pin;

    #if not defined(BOARD_T_DECK_PRO) && not defined(BOARD_T_CONNECT_PRO)
    if(ibt == 0)
        ibt = BUTTON_PIN;
    #endif

    JsonDocument sensdoc;

    BleSensSE sef;   // src/ble_sens_json.h: the keys and their order live there
    sef.bme = bBMEON;
    sef.bmp = bBMPON;
    sef.bmp3 = bBMP3ON;
    sef.bmp3f = bmp3_found;
    sef.aht = bAHT20ON;
    sef.ahtf = aht20_found;
    sef.bmxf = bmx_found;
    sef.b680 = bBME680ON;
    sef.f680 = bme680_found;
    sef.b811 = bMCU811ON;
    sef.f811 = mcu811_found;
    sef.ss = bSOFTSERON;
    sef.lps33 = bLPS33;
    sef.ow = bONEWIRE;
    sef.owpin = meshcom_settings.node_owgpio;
    sef.owf = one_found;
    sef.userpin = ibt;
    bleSensSE(sensdoc, sef);
    sendBleJsonRegister(sensdoc); // JSN-01

    JsonDocument sensdoc1;

    BleSensS1 s1f;
    // INA226 keys only when the build has the INA226 (the --ina226/--shunt/--imax/--isamp commands exist then)
    #if defined(ENABLE_INA226)
    s1f.has_ina226 = true;
    s1f.ina226_found = ina226_found;
    s1f.shunt = meshcom_settings.node_shunt;
    s1f.imax = meshcom_settings.node_imax;
    s1f.samp = meshcom_settings.node_isamp;
    s1f.b226 = bINA226ON;
    s1f.inatx = meshcom_settings.node_inatx;
    #endif
    s1f.sht = bSHT21ON;
    s1f.shtf = sht21_found;
    // WX-01: UV and wind keys sit in S1, not SE (budget: see src/ble_sens_json.h), ESP32 only
    #if defined(ESP32)
    s1f.has_uvwind = true;
    s1f.uv = bUVON;
    #if defined(ENABLE_LTR390)
    s1f.uvf = ltr390_found;
    #else
    s1f.uvf = false;
    #endif
    s1f.wind = bWINDON;
    s1f.wind_pin = meshcom_settings.node_wind_pin;
    s1f.wind_cal = meshcom_settings.node_wind_cal;
    #endif
    bleSensS1(sensdoc1, s1f);

    sendBleJsonRegister(sensdoc1); // JSN-01
}

static void replyWifi(CmdCtx &ctx)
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
}

static void replyNode(CmdCtx &ctx)
{
    sendNodeSetting();
}

static void replyAnalog(CmdCtx &ctx)
{
    sendAnalogSetting();
}

// One reply per command line, the first flag that is set wins. No flag and not handled: the command is unknown.
void cmdReply(CmdCtx &ctx)
{
    if(ctx.wantTelemetry)
        replyTelemetry(ctx);
    else if(ctx.wantWeather)
        replyWeather(ctx);
    else if(ctx.wantIo)
        replyIo(ctx);
    else if(ctx.wantInfo)
        replyInfo(ctx);
    else if(ctx.wantPos)
        replyPos(ctx);
    else if(ctx.wantSens)
        replySens(ctx);
    else if(ctx.wantWifi)
        replyWifi(ctx);
    else if(ctx.wantNode)
        replyNode(ctx);
    else if(ctx.wantAnalog)
        replyAnalog(ctx);
    else if(!ctx.handled)
    {
        if(ctx.ble)
        {
            snprintf(print_buff, sizeof(print_buff), "--wrong command %s\n", ctx.msg);
            addBLECommandBack(print_buff);
        }

        printfdeb("\n...wrong command %s\n", ctx.msg);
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
