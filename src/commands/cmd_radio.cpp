// Console commands: radio parameters, country, hop limit, spectrum, --lora. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "esp32/pa_control.h"

// Radio commands: write the chip now. Not during a send, the end of every send applies the settings.
static void applyRadioSettings(void)
{
    lora_setchip_meshcom();
#ifdef ESP32
    rxRestartNow();     // nRF52: lora_setchip_meshcom() ends in receive
#endif
}

static CmdEnd cmdSpectrum(CmdCtx &ctx)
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

    return CMD_DONE;
}

static CmdEnd cmdLoradebugOn(CmdCtx &ctx)
{
    bLORADEBUG=true;
    bDisplayInfo=true;
    bDisplayRetx=true;

    meshcom_settings.node_sset = meshcom_settings.node_sset | 0x0200;   //

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--loradebug on");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdLoradebugOff(CmdCtx &ctx)
{
    bLORADEBUG=false;
    bDisplayInfo=false;
    bDisplayRetx=false;

    meshcom_settings.node_sset &= ~0x0200;   //

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--loradebug off");
    }

    save_settings();

    
    return CMD_DONE;
}

#if defined(SX126X_V3) || defined(SX1262_E290) || defined(SX1262X) || defined(SX126X) || defined(SX1262_V3) || defined(USING_SX1262) || defined(BOARD_RAK4630)
static CmdEnd cmdSetboostedgainOn(CmdCtx &ctx)
{
    bBOOSTEDGAIN = true;

    meshcom_settings.node_sset2 |=  0x0800;

    if(ctx.ble)
    {
         ctx.wantInfo=true;
    }
 
    ctx.handled = true;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, true); // 5 Sekunden
    #endif
    return CMD_TAIL;
}

static CmdEnd cmdSetboostedgainOff(CmdCtx &ctx)
{
    bBOOSTEDGAIN = false;

     meshcom_settings.node_sset2 &= ~0x0800;

    if(ctx.ble)
    {
         ctx.wantInfo=true;
    }
 
    ctx.handled = true;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, true); // 5 Sekunden
    #endif
    return CMD_TAIL;
}
#endif

// --rxamp on|off: receive amplifier of the Heltec V4.3 (src/esp32/pa_control.h).
static void rxAmpAnswer(const CmdCtx &ctx)
{
    snprintf(print_buff, sizeof(print_buff), "--rxamp %s\n",
             !paHasRxBypass() ? "n/a" : meshcom_settings.node_rxamp ? "on" : "off");
    if(ctx.ble)
        addBLECommandBack(print_buff);
    else
        printdeb(print_buff);
}

static CmdEnd cmdRxamp(CmdCtx &ctx)
{
    rxAmpAnswer(ctx);
    return CMD_DONE;
}

static void rxAmpSet(const CmdCtx &ctx, bool on)
{
    if(paHasRxBypass())
    {
        meshcom_settings.node_rxamp = on;
        save_settings();
        paApplyRxAmp();
    }
    rxAmpAnswer(ctx);
}

static CmdEnd cmdRxampOn(CmdCtx &ctx)
{
    rxAmpSet(ctx, true);
    return CMD_DONE;
}

static CmdEnd cmdRxampOff(CmdCtx &ctx)
{
    rxAmpSet(ctx, false);
    return CMD_DONE;
}

// RELAY-NOISE-HOLD-01 (decision 20 P8): --relaynoise on|off, default on; the state is in --info (RELAYNOISE).
static CmdEnd cmdRelaynoiseOn(CmdCtx &ctx)
{
    meshcom_settings.node_relaynoise = true;
    save_settings();
    printdeb("--relaynoise on\n");
    return CMD_DONE;
}

static CmdEnd cmdRelaynoiseOff(CmdCtx &ctx)
{
    meshcom_settings.node_relaynoise = false;
    save_settings();
    printdeb("--relaynoise off\n");
    return CMD_DONE;
}

static CmdEnd cmdSetctry(CmdCtx &ctx)
{
    char _owner_c[300];
    int iVar = 0;

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+10);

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
        cmdRefuse("Country not allowed <%i>\n", iVar);
    }
    else
    {
        meshcom_settings.node_country=iVar;

        printfdeb("set country to %i <%s>\n", meshcom_settings.node_country, getCountry(iVar).c_str());

        if(ctx.ble)
        {
            ctx.wantInfo = true;
        }

        ctx.handled=true;

        lora_setcountry(iVar);
        
        save_settings();

        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, true); // 15 Sekunden
        #endif
    }
    
    return CMD_DONE;
}

// CS-01: Hop-Limit fuer Textnachrichten, persistent. "--maxhop <1..6>" setzt,
// "--maxhop" allein zeigt nur an. max_hop_pos ist bewusst nicht setzbar und
// bleibt beim Compile-Default (Operator, 2026-08-30).
static CmdEnd cmdMaxhop(CmdCtx &ctx)
{
    char _owner_c[300];
    int iVar = 0;

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+9);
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

        if(ctx.ble)
        {
            sendNodeSetting();
        }

        save_settings();
    }

    // Rohes Serial.printf: printfdeb() entfernt ausserhalb des CSV-Modus die
    // Semikolons, die der Bench-Harness zum Auslesen braucht.
    Serial.printf("[MAXHOP];text;%d;pos;%d\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);

    return CMD_DONE;
}

static CmdEnd cmdMaxhopShow(CmdCtx &ctx)
{
    printfdeb("maxhop %i (pos %i)\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);

    Serial.printf("[MAXHOP];text;%d;pos;%d\n", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);

    return CMD_DONE;
}

static CmdEnd cmdTxpower(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "txpower", &iVar))
        return CMD_DONE;

    if(iVar < TX_POWER_MIN || iVar > TX_POWER_MAX)
    {
        cmdRefuse("txpower %i dBm not between %i and max %i dBm\n", iVar, TX_POWER_MIN, TX_POWER_MAX);
    }
    #if TX_POWER_MAX == TX_POWER_SX127X_MAX
    else
    if(!txPowerAllowed(iVar, TX_POWER_MIN, TX_POWER_MAX))
    {
        cmdRefuse("txpower %i dBm not possible, use %i to %i or %i dBm\n", iVar, TX_POWER_MIN, TX_POWER_SX127X_NORMAL_MAX, TX_POWER_MAX);
    }
    #endif
    else
    {
        meshcom_settings.node_power=iVar;

        printfdeb("set txpower to %i dBm\n", meshcom_settings.node_power);

        if(ctx.ble)
        {
            sendNodeSetting();
        }

        save_settings();

        applyRadioSettings();
    }

    return CMD_DONE;
}

static CmdEnd cmdTxfreq(CmdCtx &ctx)
{
    float fVar = 0.0;

    if(!cmdNumber(ctx, "txfreq", &fVar))
        return CMD_DONE;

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

        if(ctx.ble)
        {
            addBLECommandBack((char*)ctx.msg);
        }

        save_settings();

        applyRadioSettings();
    }

    return CMD_DONE;
}

static CmdEnd cmdTxbw(CmdCtx &ctx)
{
    float fVar = 0.0;

    if(!cmdNumber(ctx, "txbw", &fVar))
        return CMD_DONE;

    if((fVar != 125 && fVar != 250))
    {
        cmdRefuse("txbw %.0f kHz not 125 or 250 kHz\n", fVar);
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

        if(ctx.ble)
        {
            addBLECommandBack((char*)ctx.msg);
        }

        save_settings();

        applyRadioSettings();
    }

    return CMD_DONE;
}

static CmdEnd cmdTxsf(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "txsf", &iVar))
        return CMD_DONE;

    if(iVar < 6 || iVar > 12)
    {
        cmdRefuse("txsf %i only 6 to 12\n", iVar);
    }
    else
    {
        meshcom_settings.node_sf=iVar;

        printfdeb("set txsf to %i\n", meshcom_settings.node_sf);

        if(ctx.ble)
        {
            addBLECommandBack((char*)ctx.msg);
        }

        save_settings();

        applyRadioSettings();
    }

    return CMD_DONE;
}

static CmdEnd cmdTxcr(CmdCtx &ctx)
{
    int iVar = 0;

    // 4/txcr --> 4/5 ... 4/8
    if(!cmdNumber(ctx, "txcr", &iVar))
        return CMD_DONE;

    if(iVar < 5 || iVar > 8)
    {
        cmdRefuse("txcr %i only 5 to 8 (4/5 to 4/8)\n", iVar);
    }
    else
    {
        printfdeb("set txcr to %i\n", iVar);

        if(ctx.ble)
        {
            addBLECommandBack((char*)ctx.msg);
        }

        // RF-02: this conversion was #ifdef BOARD_RAK4630, but the
        // index-unit radio path is BOARD_RAK4630 || USE_HELTEC_T114 ||
        // BOARD_T_ECHO -- so T114 and T-Echo stored 5..8 where the driver
        // reads a 1..4 coding-rate index.
        meshcom_settings.node_cr = radioCrDenomToStored(iVar, radioUnitsIndexed());

        save_settings();

        applyRadioSettings();
    }

    return CMD_DONE;
}

#if MC_DIAG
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
static CmdEnd cmdSpecstart(CmdCtx &ctx)
{
    float fVar = 0.0;

    if(!cmdNumber(ctx, "specstart", &fVar))
        return CMD_DONE;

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

    return CMD_DONE;
}

static CmdEnd cmdSpecend(CmdCtx &ctx)
{
    float fVar = 0.0;

    if(!cmdNumber(ctx, "specend", &fVar))
        return CMD_DONE;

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

    return CMD_DONE;
}

static CmdEnd cmdSpecstep(CmdCtx &ctx)
{
    float fVar = 0.0;

    if(!cmdNumber(ctx, "specstep", &fVar))
        return CMD_DONE;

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

    return CMD_DONE;
}

static CmdEnd cmdSpecsamples(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumberAutoBase(ctx, "specsamples", &iVar))
        return CMD_DONE;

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

    return CMD_DONE;
}
#endif

///////////////////////////////////////////////////////////////////////////
static CmdEnd cmdLora(CmdCtx &ctx)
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

    if(ctx.ble)
    {
        addBLECommandBack(print_buff);
    }
    else
    {
        printfdeb("\n%s", print_buff+2);
    }

    return CMD_DONE;
}

#if defined(BOARD_EORA_S3_400TB)
// EORA-TX-01: --radioosc prints the detection report, --radioosc <mode> switches until the next restart.
static CmdEnd cmdRadioOsc(CmdCtx &ctx)
{
    static const struct { const char *word; RadioOscReq req; } modes[] = {
        {"xtal", ROSC_REQ_XTAL}, {"tcxo", ROSC_REQ_TCXO}, {"tcxo22", ROSC_REQ_TCXO22}, {"auto", ROSC_REQ_AUTO}};

    const char *arg = ctx.msg + 2 + strlen("radioosc");
    while(*arg == ' ')
        arg++;

    char osc[64];

    if(*arg == '\0')
    {
        radioOscReport();
        radioOscText(osc, sizeof(osc));
        snprintf(print_buff, sizeof(print_buff), "--radioosc %s", osc);
    }
    else
    {
        size_t i = 0;
        const size_t n = sizeof(modes) / sizeof(modes[0]);
        while(i < n && casecmp(arg, modes[i].word) != 0)
            i++;
        if(i == n)
        {
            cmdRefuse("radioosc <%.20s> unknown, use xtal, tcxo, tcxo22 or auto\n", arg);
            return CMD_DONE;
        }

        const RadioOscRes res = radioOscSet(modes[i].req);
        if(res == ROSC_SET_BUSY)
        {
            cmdRefuse("radio busy, try again\n");
            return CMD_DONE;
        }
        if(res == ROSC_SET_DOWN)
        {
            cmdRefuse("radio did not come back completely, restart the node\n");
            return CMD_DONE;
        }
        radioOscText(osc, sizeof(osc));
        if(res == ROSC_SET_FAILED)
        {
            cmdRefuse("mode did not start, radio is back in: %s\n", osc);
            return CMD_DONE;
        }
        snprintf(print_buff, sizeof(print_buff), "--radioosc %s, until the next restart", osc);
    }

    if(ctx.ble)
    {
        addBLECommandBack(print_buff);
    }
    else
    {
        printfdeb("\n%s\n", print_buff+2);
    }

    return CMD_DONE;
}
#endif

extern const CmdRow CMD_ROWS_RADIO[] = {
    {"spectrum", cmdSpectrum},
    {"loradebug on", cmdLoradebugOn},
    {"loradebug off", cmdLoradebugOff},
#if defined(SX126X_V3) || defined(SX1262_E290) || defined(SX1262X) || defined(SX126X) || defined(SX1262_V3) || defined(USING_SX1262) || defined(BOARD_RAK4630)
    {"setboostedgain on", cmdSetboostedgainOn},
    {"setboostedgain off", cmdSetboostedgainOff},
#endif
    {"rxamp on", cmdRxampOn},
    {"rxamp off", cmdRxampOff},
    {"rxamp", cmdRxamp},
    {"relaynoise on", cmdRelaynoiseOn},
    {"relaynoise off", cmdRelaynoiseOff},
    {"setctry ", cmdSetctry},
    {"maxhop ", cmdMaxhop},
    {"maxhop", cmdMaxhopShow},
    {"txpower ", cmdTxpower},
    {"txfreq ", cmdTxfreq},
    {"txbw ", cmdTxbw},
    {"txsf ", cmdTxsf},
    {"txcr ", cmdTxcr},
#if MC_DIAG
    {"specstart ", cmdSpecstart},
    {"specend ", cmdSpecend},
    {"specstep ", cmdSpecstep},
    {"specsamples ", cmdSpecsamples},
#endif
    {"lora", cmdLora},
#if defined(BOARD_EORA_S3_400TB)
    {"radioosc", cmdRadioOsc},
#endif
    {nullptr, nullptr}
};
