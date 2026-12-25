// Console commands: button, analog input, battery divider, GPIO control, relay, MCP23017. Table and calling rules: cmd_table.h.
#include "cmd_common.h"

#if !defined(BOARD_T_DECK_PRO)
// Only an RTC GPIO can wake an ESP32 from deep sleep (ext1); any other button still works while the node is awake.
static bool buttonCannotWake(int pin)
{
    const PinChip chip = pinBoardContext(PIN_FN_BUTTON).chip;

    if(pin == 99)   // no button
        return false;

    if(chip == PIN_CHIP_ESP32)
        return !(pin == 0 || pin == 2 || pin == 4 || (pin >= 12 && pin <= 15) || (pin >= 25 && pin <= 27) || (pin >= 32 && pin <= 39));

    return chip == PIN_CHIP_ESP32S3 && pin > 21;
}

static CmdEnd cmdButtonGpio(CmdCtx &ctx)
{
    int ibt = meshcom_settings.node_button_pin;

    if(!cmdArgInt(ctx.msg+14, &meshcom_settings.node_button_pin))
        meshcom_settings.node_button_pin = -1;   // LIVE-HAZ-01: not a number -> the range check below refuses and restores

    if(meshcom_settings.node_button_pin < 0 || meshcom_settings.node_button_pin > 99)
    {
        cmdRefuse("Wrong BUTTON GPIO PIN only >= 0 and <= 99\n");
        
        meshcom_settings.node_button_pin = ibt;

        return CMD_DONE;
    }

    #if defined(NRF52_SERIES)
    if(meshcom_settings.node_button_pin != 0 && mcPinReservedNrf52840(meshcom_settings.node_button_pin))
    {
        printlndeb("BUTTON GPIO refused: reserved on nRF52 (32 kHz crystal or reset)");

        meshcom_settings.node_button_pin = ibt;

        return CMD_DONE;
    }
    #endif

    if(pinSetterRefuses(PIN_FN_BUTTON, "button", meshcom_settings.node_button_pin))
    {
        meshcom_settings.node_button_pin = ibt;

        return CMD_DONE;
    }

    gpioFnWins(PIN_FN_BUTTON);

    save_settings();

    if(ctx.ble)
    {
        ctx.wantSens=true;
    }

    ctx.handled = true;

    // GPIO-02: OneButton reads iButtonPin once at boot; the running button stays on its pin,
    // the new pin applies after a restart (/pinassign shows restart=1).
    printlndeb("BUTTON GPIO stored, restart needed to apply");

    if(buttonCannotWake(meshcom_settings.node_button_pin))
    {
        char note[64];
        snprintf(note, sizeof(note), "BUTTON GPIO %i cannot wake from deep sleep", meshcom_settings.node_button_pin);
        printlndeb(note);

        if(ctx.ble)
            addBLECommandBack(note);
    }
    return CMD_TAIL;
}
#endif

#if defined(ANALOG_PIN)
static CmdEnd cmdAnalogGpio(CmdCtx &ctx)
{
    int iap = meshcom_settings.node_analog_pin;

    if(!cmdArgInt(ctx.msg+14, &meshcom_settings.node_analog_pin))
        meshcom_settings.node_analog_pin = -1;   // LIVE-HAZ-01: not a number -> the range check below refuses and restores

    if(meshcom_settings.node_analog_pin <= 0 || meshcom_settings.node_analog_pin >= 99)
    {
        cmdRefuse("Wrong ANALOG GPIO PIN only > 0 and < 99");
        
        meshcom_settings.node_analog_pin = iap;

        return CMD_DONE;
    }

    #if defined(NRF52_SERIES)
    if(mcPinReservedNrf52840(meshcom_settings.node_analog_pin))
    {
        printfdeb("ANALOG GPIO refused: reserved on nRF52 (32 kHz crystal or reset)");

        meshcom_settings.node_analog_pin = iap;

        return CMD_DONE;
    }
    #endif

    if(pinSetterRefuses(PIN_FN_ANALOG, "analog", meshcom_settings.node_analog_pin))
    {
        meshcom_settings.node_analog_pin = iap;

        return CMD_DONE;
    }

    gpioFnWins(PIN_FN_ANALOG);

    save_settings();

    if(ctx.ble)
    {
        ctx.wantAnalog=true;
    }

    ctx.handled = true;

    initAnalogPin();
    return CMD_TAIL;
}

static CmdEnd cmdAnalogFactor(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "analog factor", &dVar))
        return CMD_DONE;


    //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

    meshcom_settings.node_analog_faktor=dVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantAnalog=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdAnalogAlpha(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "analog alpha", &dVar))
        return CMD_DONE;


    //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

    meshcom_settings.node_analog_alpha=dVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantAnalog=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdAnalogSlope(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "analog slope", &dVar))
        return CMD_DONE;

    if(dVar < 0 || dVar >= 10.)
    {
        cmdRefuse("ADCSlope only between 0 and 9.999");
        return CMD_DONE;
    }

    meshcom_settings.node_analog_slope=dVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantAnalog=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdAnalogOffset(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "analog offset", &dVar))
        return CMD_DONE;

    if(dVar < 0 || dVar >= 1000.0)
    {
        cmdRefuse("ADCOffset only between 0 and 999 [mV]");
        return CMD_DONE;
    }

    meshcom_settings.node_analog_offset=dVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantAnalog=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdAnalogAtten(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "analog atten", &dVar))
        return CMD_DONE;

    if(dVar < 0 || dVar > 3)
    {
        cmdRefuse("ADCAttenuator only between 0 and 3");
        return CMD_DONE;
    }

    analogSetAttenuation(adc_attenuation_t(dVar));  // [OE3WAS] setzen
    meshcom_settings.node_analog_atten=dVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantAnalog=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}
#endif

static CmdEnd cmdBattFactor(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "batt factor", &dVar))
        return CMD_DONE;


    //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

    meshcom_settings.node_analog_batt_faktor=dVar;

    fBattFaktor = dVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

// GPIO-01 Part B: --gpiocontrol / --gpio. Every board answers; only ESP32 has the code (nRF52: "not on this board").
static CmdEnd cmdGpiocontrol(CmdCtx &ctx)
{
#if defined(ESP32)
    const char *ga = ctx.msg+14;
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
        return CMD_DONE;
    }
    printfdeb("\ngpiocontrol:%s\n", meshcom_settings.node_gpioctl ? "on" : "off");
    ctx.handled = true;
    save_settings();
#else
    printfdeb("gpio control: not on this board\n");
    return CMD_DONE;
#endif
    return CMD_TAIL;
}

static CmdEnd cmdGpio(CmdCtx &ctx)
{
#if defined(ESP32)
    const char *ga = ctx.msg+7;
    ctx.handled = true;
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
        return CMD_DONE;
    }
    bool gdigits = gtok[0] != 0 && strlen(gtok) <= 3;
    for(const char *d = gtok; *d && gdigits; d++)
        if(*d < '0' || *d > '9') gdigits = false;
    if(gn != 2 || !gdigits)
    {
        printfdeb("gpio: use list, <n> on/off/in/release\n");
        return CMD_DONE;
    }
    const int gpin = atoi(gtok);
    GpioOp op;
    if(strcasecmp(gop, "on") == 0) op = GPIO_OP_ON;
    else if(strcasecmp(gop, "off") == 0) op = GPIO_OP_OFF;
    else if(strcasecmp(gop, "in") == 0) op = GPIO_OP_IN;
    else if(strcasecmp(gop, "release") == 0) op = GPIO_OP_RELEASE;
    else { printfdeb("gpio: use list, <n> on/off/in/release\n"); return CMD_DONE; }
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
    return CMD_TAIL;
}

#if !defined(BOARD_RAK4630) && defined(RELAY_SWITCH)
// --- network or wifi mode ---
static CmdEnd cmdRelayOn(CmdCtx &ctx)
{
        meshcom_settings.node_relay = meshcom_settings.node_relay | 0x0001;

        pinMode(RELAY_SWITCH, OUTPUT);
        digitalWrite(RELAY_SWITCH, LOW);

        printfdeb("[CMD] relay on");

        save_settings();

        ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdRelayOff(CmdCtx &ctx)
{
        meshcom_settings.node_relay &= ~0x0001;   // mask 0x0001;

        pinMode(RELAY_SWITCH, OUTPUT);
        digitalWrite(RELAY_SWITCH, HIGH);

        printfdeb("[CMD] relay off");

        save_settings();

        ctx.handled = true;
    return CMD_TAIL;
}
#endif

static CmdEnd cmdIo(CmdCtx &ctx)
{
    ctx.wantIo=true;
    return CMD_TAIL;
}

static CmdEnd cmdSetioClear(CmdCtx &ctx)
{
    meshcom_settings.node_mcp17io=0;
    meshcom_settings.node_mcp17out=0;
    meshcom_settings.node_mcp17in=0;

    for(int io=0;io<16;io++)
        memset(meshcom_settings.node_mcp17t[io], 0, 16);

    save_settings();

    setupMCP23017();   // the pins become inputs now, not at the next restart

    char note[64];
    snprintf(note, sizeof(note), "setio cleared%s", bMCP23017 ? ": all pins input, outputs off" : ", no MCP23017 found");
    printlndeb(note);

    if(ctx.ble)
        addBLECommandBack(note);

    return CMD_DONE;
}

static CmdEnd cmdSetout(CmdCtx &ctx)
{
    char _owner_c[300];
    int iVar = 0;

    iVar = 99;

    if(ctx.msg[9] == 'a' || ctx.msg[9] == 'b' || ctx.msg[9] == 'A' || ctx.msg[9] == 'B')
    {
        snprintf(_owner_c, sizeof(_owner_c), "%-1.1s", ctx.msg+10);
        if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01
            iVar = 99;
    }

    if(iVar >= 0 && iVar <= 7)
    {
        if(ctx.msg[9] == 'b' || ctx.msg[9] == 'B')
            iVar = iVar + 8;

        bool bSet = false;

        int mask = 0x0001 << iVar;

        //printfdeb("mask:%02X %02X meshcom_settings.node_mcp17io:%02X meshcom_settings.node_mcp17out:%04X\n", mask, (mask ^ 0xFFFF), meshcom_settings.node_mcp17io, meshcom_settings.node_mcp17out);

        if((meshcom_settings.node_mcp17io & mask) > 0)   // check PIN set to OUTPUT
        {
            snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+12);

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
                if(ctx.ble)
                {
                    addBLECommandBack((char*)ctx.msg);
                }

                save_settings();

                setupMCP23017();

                delay(50);

                loopMCP23017();
            }
    
            return CMD_DONE;
        }
    }
    return CMD_TAIL;
}

static CmdEnd cmdSetio(CmdCtx &ctx)
{
    char _owner_c[300];
    int iVar = 0;

    iVar = 99;

    if(ctx.msg[8] == 'a' || ctx.msg[8] == 'b' || ctx.msg[8] == 'A' || ctx.msg[8] == 'B')
    {
        snprintf(_owner_c, sizeof(_owner_c), "%-1.1s", ctx.msg+9);
        if(!cmdArgInt(_owner_c, &iVar))   // LIVE-HAZ-01
            iVar = 99;
    }

    if(iVar >= 0 && iVar <= 7)
    {
        if(ctx.msg[8] == 'b' || ctx.msg[8] == 'B')
            iVar = iVar + 8;

        bool bSet = false;

        int mask = 0x0001 << iVar;

        snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+11);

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

            if(ctx.ble)
            {
                addBLECommandBack((char*)ctx.msg);
            }

            save_settings();

            setupMCP23017();
        }

        return CMD_DONE;
    }
    return CMD_TAIL;
}

extern const CmdRow CMD_ROWS_IO[] = {
#if !defined(BOARD_T_DECK_PRO)
    {"button gpio ", cmdButtonGpio},
#endif
#if defined(ANALOG_PIN)
    {"analog gpio ", cmdAnalogGpio},
    {"analog factor ", cmdAnalogFactor},
    {"analog alpha ", cmdAnalogAlpha},
    {"analog slope ", cmdAnalogSlope},
    {"analog offset ", cmdAnalogOffset},
    {"analog atten ", cmdAnalogAtten},
#endif
    {"batt factor ", cmdBattFactor},
    {"gpiocontrol ", cmdGpiocontrol},
    {"gpio ", cmdGpio},
#if !defined(BOARD_RAK4630) && defined(RELAY_SWITCH)
    {"relay on", cmdRelayOn},
    {"relay off", cmdRelayOff},
#endif
    {"io", cmdIo},
    {"setio clear", cmdSetioClear},
    {"setout ", cmdSetout},
    {"setio ", cmdSetio},
    {nullptr, nullptr}
};
