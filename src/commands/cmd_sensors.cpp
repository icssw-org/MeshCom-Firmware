// Console commands: temperature, pressure, humidity, wind, UV, current, 1-Wire, SOFTSER. Table and calling rules: cmd_table.h.
#include "cmd_common.h"

#if defined(ENABLE_WIND)
// WX-01 / GPIO-01: may the anemometer take this pin? Thin wrapper over the pin policy (src/pin_policy.h) with the
// board's real context (src/pin_board.h: reserved variant macros, other functions' pins, chip, octal PSRAM).
// Refused: radio/ETH/SD/I2C/GPS/button/display/power pins of the board, flash, console, USB, octal PSRAM, pins
// the chip does not have, strapping, claimed and (no pull-up) input-only pins. Pin 0 = off is always accepted.
bool wxWindPinOk(int pin)
{
    return pinCanAssign(pinBoardContext(PIN_FN_WIND), PIN_FN_WIND, pin, pinBoardDefaultLegacy(PIN_FN_WIND));
}
#endif

#if defined(ENABLE_INA226)
static CmdEnd cmdShunt(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "shunt", &dVar))
        return CMD_DONE;

    //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

    if(!ina226cal::shuntInRange((float)dVar))
    {
        cmdRefuse("INA226 Rs (shunt) %.3f .. %.3f Ω\n", ina226cal::kMinShuntOhm, ina226cal::kMaxShuntOhm);
        return CMD_DONE;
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

    if(ctx.ble)
    {
        ctx.wantSens=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdImax(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "imax", &dVar))
        return CMD_DONE;

    //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

    // INA226-CAL-01: imax * shunt must stay <= 81.9 mV for the configured shunt
    float imaxLim = ina226cal::imaxLimit(meshcom_settings.node_shunt);
    if(!ina226cal::pairOk((float)dVar, meshcom_settings.node_shunt))
    {
        cmdRefuse("INA226 maxCurrent %.2f .. %.2f A for R(shunt) %.3f Ω\n", ina226cal::kMinImaxA, imaxLim, meshcom_settings.node_shunt);
        return CMD_DONE;
    }

    meshcom_settings.node_imax=dVar;

    save_settings();

    if(bINA226ON)
        setupINA226();

    if(ctx.ble)
    {
        ctx.wantSens=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdIsamp(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumberAutoBase(ctx, "isamp", &iVar))
        return CMD_DONE;

    //printf("_owner_c:%s fVar:%f\n", _owner_c, dVar);

    if(iVar < 0 || iVar > 7)
    {
        cmdRefuse("INA226 Samples 0...7\n");
        return CMD_DONE;
    }

    meshcom_settings.node_isamp=iVar;

    save_settings();

    if(ctx.ble)
    {
        ctx.wantSens=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}
#endif

#if defined(ENABLE_BMX280)
static CmdEnd cmdBmpOn(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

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
    return CMD_TAIL;
}

static CmdEnd cmdBmeOn(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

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
    return CMD_TAIL;
}

static CmdEnd cmd680On(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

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
    return CMD_TAIL;
}

static CmdEnd cmd811On(CmdCtx &ctx)
{
    bMCU811ON=true;
    mcu811_found=false;
    
    meshcom_settings.node_sset2 |= 0x0008;

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

    save_settings();

    #if defined(ENABLE_MC811)
        setupMCU811();
    #endif
    return CMD_TAIL;
}
#endif

#if defined(ENABLE_BMP390)
static CmdEnd cmd390On(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

    bBMP3ON = true;
    bmp3_found = false;
    
    meshcom_settings.node_sset3 |= 0x0010;

    save_settings();

    #if defined(ENABLE_BMP390)
        setupBMP390(false);
    #endif
    return CMD_TAIL;
}
#endif

static CmdEnd cmdBmxOff(CmdCtx &ctx)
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
    // Nur das Sammelkommando schaltet auch ihn ab; "--bme off" und "--bmp off"
    // schalten BMx280 und BMP390 ab, wie es die Hilfe sagt. Kollateralschaden gibt es keinen:
    // BME680 und BMx280 teilen sich die Adressen und koennen ohnehin nie
    // gleichzeitig aktiv sein.
    if(commandMatches(ctx.msg+2, "bmx off"))
    {
        bBME680ON = false;
        bme680_found = false;
        meshcom_settings.node_sset2 &= ~0x0004;   // BME680 off
    }

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

// WX-01 (upstream #999): outside the OneWire block, so every board answers
static CmdEnd cmdWindpin(CmdCtx &ctx)
{
#if defined(ENABLE_WIND)
    int iVar = 0;
    int newPin = meshcom_settings.node_wind_pin;
    CmdSetResult setres = cmdStoreInt(ctx.msg+10, &newPin, 0.0, 48.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("windpin", ctx.msg+10); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("windpin %i out of range (0..48), ignored\n", iVar);
        return CMD_DONE;
    }

    if(pinSetterRefuses(PIN_FN_WIND, "windpin", newPin))
        return CMD_DONE;

    meshcom_settings.node_wind_pin = newPin;

    gpioFnWins(PIN_FN_WIND);

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    printfdeb("\nwindpin:%i\n", meshcom_settings.node_wind_pin);

    ctx.handled = true;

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
    return CMD_DONE;
#endif
    return CMD_TAIL;
}

static CmdEnd cmdWindcal(CmdCtx &ctx)
{
#if defined(ENABLE_WIND)
    float fVar = 0.0;
    CmdSetResult setres = cmdStoreFloat(ctx.msg+10, &meshcom_settings.node_wind_cal, 0.1, 100.0, &fVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("windcal", ctx.msg+10); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("windcal %.2f out of range (0.1..100 km/h per Hz), ignored\n", fVar);
        return CMD_DONE;
    }

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    printfdeb("\nwindcal:%.2f km/h per Hz\n", meshcom_settings.node_wind_cal);

    ctx.handled = true;

    save_settings();
#else
    // WX-01: wind and UV exist on ESP32 boards with the sensor code only
    printfdeb("windcal not supported on this board\n");
    return CMD_DONE;
#endif
    return CMD_TAIL;
}

#if !defined(ENABLE_WIND)
// Not a commandMatches() rung on purpose: toggle_table_lint.py ignores #if guards, and the
// COMMAND_TOGGLES rows for this command exist only when the sensor code is built, so the
// rows and this answer never compile into the same image.
static CmdEnd cmdWindNotInBuild(CmdCtx &ctx)
{
    printfdeb("wind not supported on this board\n");
    return CMD_DONE;
}
#endif

#if !defined(ENABLE_LTR390)
// Not a commandMatches() rung on purpose: toggle_table_lint.py ignores #if guards, and the
// COMMAND_TOGGLES rows for this command exist only when the sensor code is built, so the
// rows and this answer never compile into the same image.
static CmdEnd cmdUvNotInBuild(CmdCtx &ctx)
{
    printfdeb("uv not supported on this board\n");
    return CMD_DONE;
}
#endif

static CmdEnd cmdTempswapOn(CmdCtx &ctx)
{
    // TEMP-SWAP-01: main sensor temperature as outdoor /O=, DS18B20 as indoor /T= (every board)
    meshcom_settings.node_temp_swap = (commandMatches(ctx.msg+2, "tempswap on")) ? 1 : 0;

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    printfdeb("\ntempswap: %s\n", meshcom_settings.node_temp_swap ? "on" : "off");

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

#if defined(OneWire_GPIO)
static CmdEnd cmdOnewireOn(CmdCtx &ctx)
{
    bONEWIRE=true;
    one_found=false;
    dht_found=false;

    gpioFnWins(PIN_FN_ONEWIRE);

    meshcom_settings.node_sset2 |= 0x0001;

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

    save_settings();

    if(bONEWIRE)
    {
        init_onewire_ds18();
        init_onewire_dht();
    }
    return CMD_TAIL;
}

static CmdEnd cmdOnewireOff(CmdCtx &ctx)
{
    bONEWIRE=false;
    one_found=false;
    dht_found=false;
    dht_probe_left = 0;   // DHT-PROBE-01: no probe while one-wire is off
    
    meshcom_settings.node_sset2 &= ~0x0001;

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdOnewireGpio(CmdCtx &ctx)
{
    int iVar = 0;

    const int iowold = meshcom_settings.node_owgpio;
    CmdSetResult setres = cmdStoreInt(ctx.msg+15, &meshcom_settings.node_owgpio, 0.0, 99.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("onewire gpio", ctx.msg+15); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("onewire gpio %i out of range (0..99), ignored\n", iVar);
        return CMD_DONE;
    }

    // Pin 2 is used for powering peripherals on RAK4630
    #ifdef BOARD_RAK4630
    if(meshcom_settings.node_owgpio <= 2)
    {
        printfdeb("GPIO 0-2 not supported on RAK4630 (reserved)");
        meshcom_settings.node_owgpio = iowold;
        return CMD_DONE;
    }
    #endif

    if(pinSetterRefuses(PIN_FN_ONEWIRE, "onewire", meshcom_settings.node_owgpio))
    {
        meshcom_settings.node_owgpio = iowold;
        return CMD_DONE;
    }

    gpioFnWins(PIN_FN_ONEWIRE);

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    printfdeb("\nonewire gpio:%i\n", meshcom_settings.node_owgpio);

    ctx.handled = true;

    save_settings();

    if(bONEWIRE)
    {
        init_onewire_ds18();
        init_onewire_dht();
    }
    return CMD_TAIL;
}

static CmdEnd cmdDht(CmdCtx &ctx)
{
    int iVar = 0;

    // SENS-04: DHT type, 11 or 22; anything else is refused and the stored value stays.
    int idht = 0;
    CmdSetResult setres = cmdStoreInt(ctx.msg+6, &idht, 0.0, 99.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("dht", ctx.msg+6); return CMD_DONE; }

    if(setres == CMD_SET_RANGE || !dht_type_valid(idht))
    {
        cmdRefuse("dht type must be 11 or 22, ignored\n");
        return CMD_DONE;
    }

    meshcom_settings.node_dht_type = idht;

    if(ctx.ble)
    {
        ctx.wantSens = true;
    }

    printfdeb("\ndht type:%i\n", meshcom_settings.node_dht_type);

    ctx.handled = true;

    save_settings();

    if(bONEWIRE)
    {
        init_onewire_dht();
    }
    return CMD_TAIL;
}
#endif

static CmdEnd cmdWxdebugOn(CmdCtx &ctx)
{
    bWXDEBUG=true;

    meshcom_settings.node_sset3 = meshcom_settings.node_sset3 | 0x0200;

    printfdeb("[CMD] wxdebug on\n");

    tg_post_dbg_gate();

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--wxdebug on");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdWxdebugOff(CmdCtx &ctx)
{
    bWXDEBUG=false;

    meshcom_settings.node_sset3 &= ~0x0200;

    printfdeb("[CMD] wxdebug off\n");

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--wxdebug off");
    }

    save_settings();

    return CMD_DONE;
}

#if defined(ENABLE_SOFTSER)
static CmdEnd cmdSoftserdebugOff(CmdCtx &ctx)
{
    bSOFTSERDEBUG=false;

    meshcom_settings.node_sset3 &= ~0x0100;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"-softserdebug off");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSoftserreadOff(CmdCtx &ctx)
{
    bSOFTSERREAD=false;

    meshcom_settings.node_sset2 &= ~0x0200;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"-softserread off");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSoftserSend(CmdCtx &ctx)
{
    char _owner_c[300];

    // "--softser send" without argument: msg_text+15 would lie past the terminator
    cmdArgCopyTrim(_owner_c, sizeof(_owner_c), strlen(ctx.msg) > 15 ? ctx.msg+15 : "");

    sendSOFTSER(_owner_c);

    return CMD_DONE;
}

// Order here is no longer load-bearing (OPT-D3, closed by D2-10). It used to
// be: commandMatches() was a prefix match, so "softser app" swallowed every
// "softser app0" and iNextTelemetry=0 below never ran. Matching is exact-token
// now -- the character after the name must end the token -- so "softser app"
// does not match "softser app0" whatever the order. Left adjacent for reading.
static CmdEnd cmdSoftserApp0(CmdCtx &ctx)
{
    iNextTelemetry = 0;

    strSOFTSER_BUF="";

    bSOFTSER_APP = true;

    return CMD_DONE;
}

static CmdEnd cmdSoftserApp(CmdCtx &ctx)
{
    strSOFTSER_BUF="";

    bSOFTSER_APP = true;

    return CMD_DONE;
}

static CmdEnd cmdSoftserBaud(CmdCtx &ctx)
{
    int iSsNew = 0;
    if(!cmdArgInt(ctx.msg+15, &iSsNew) || iSsNew < 0 || iSsNew > 1000000)   // LIVE-HAZ-01: range of config_json node_ss_bd
    {
        cmdRefuse("Wrong SOFTSER baud only >= 0 and <= 1000000\n");

        return CMD_DONE;
    }

    meshcom_settings.node_ss_baud = iSsNew;

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSoftserRxpin(CmdCtx &ctx)
{
    int iSsNew = 0;
    if(!cmdArgInt(ctx.msg+16, &iSsNew) || iSsNew < 0 || iSsNew > 99)   // LIVE-HAZ-01: range of config_json node_ss_rx
    {
        cmdRefuse("Wrong SOFTSER rxpin only >= 0 and <= 99\n");

        return CMD_DONE;
    }

    meshcom_settings.node_ss_rx_pin = iSsNew;

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSoftserTxpin(CmdCtx &ctx)
{
    int iSsNew = 0;
    if(!cmdArgInt(ctx.msg+16, &iSsNew) || iSsNew < 0 || iSsNew > 99)   // LIVE-HAZ-01: range of config_json node_ss_tx
    {
        cmdRefuse("Wrong SOFTSER txpin only >= 0 and <= 99\n");

        return CMD_DONE;
    }

    meshcom_settings.node_ss_tx_pin = iSsNew;

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSoftserFixpegel(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    strSOFTSERAPP_FIXPEGEL=ctx.msg+19;

    return CMD_DONE;
}

static CmdEnd cmdSoftserFixpegel2(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    strSOFTSERAPP_FIXPEGEL2=ctx.msg+20;

    return CMD_DONE;
}

static CmdEnd cmdSoftserFixtemp(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[22]=0x00;

    strSOFTSERAPP_FIXTEMP=ctx.msg+18;

    return CMD_DONE;
}
#endif

static CmdEnd cmdTempoffIn(CmdCtx &ctx)
{
    float fVar = 0.0;

    CmdSetResult setres = cmdStoreFloat(ctx.msg+13, &meshcom_settings.node_tempi_off, -50.0, 50.0, &fVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("tempoff in", ctx.msg+13); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("tempoff in %.1f out of range (-50..50 °C), ignored\n", fVar);
        return CMD_DONE;
    }

    save_settings();

    if(ctx.ble)
    {
        ctx.wantWeather=true;
    }
    else
        return CMD_DONE;
    return CMD_TAIL;
}

static CmdEnd cmdTempoffOut(CmdCtx &ctx)
{
    float fVar = 0.0;

    CmdSetResult setres = cmdStoreFloat(ctx.msg+14, &meshcom_settings.node_tempo_off, -50.0, 50.0, &fVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("tempoff out", ctx.msg+14); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("tempoff out %.1f out of range (-50..50 °C), ignored\n", fVar);
        return CMD_DONE;
    }

    save_settings();

    if(ctx.ble)
    {
        ctx.wantWeather=true;
    }
    else
        return CMD_DONE;
    return CMD_TAIL;
}

static CmdEnd cmdWeather(CmdCtx &ctx)
{
    sensorRefreshNow(millis());   // SENS-07: fresh read before the report (rate-limited)
    ctx.wantWeather=true;
    return CMD_TAIL;
}

static CmdEnd cmdShowi2c(CmdCtx &ctx)
{
    String stri2c = "not available";

    stri2c = scanI2C();

    snprintf(print_buff, sizeof(print_buff), "%s", stri2c.c_str());

    if(ctx.ble)
    {
        addBLECommandBack(print_buff);
    }
    else
    {
        printfdeb("\n\n%s", print_buff);
    }

    return CMD_DONE;
}

extern const CmdRow CMD_ROWS_SENSORS[] = {
#if defined(ENABLE_INA226)
    {"shunt ", cmdShunt},
    {"imax ", cmdImax},
    {"isamp ", cmdIsamp},
#endif
#if defined(ENABLE_BMX280)
    {"bmp on", cmdBmpOn},
    {"bme on", cmdBmeOn},
    {"680 on", cmd680On},
    {"811 on", cmd811On},
#endif
#if defined(ENABLE_BMP390)
    {"390 on", cmd390On},
#endif
    {"bmx off", cmdBmxOff},
    {"bme off", cmdBmxOff},
    {"bmp off", cmdBmxOff},
    {"windpin ", cmdWindpin},
    {"windcal ", cmdWindcal},
#if !defined(ENABLE_WIND)
    {"wind on", cmdWindNotInBuild},
    {"wind off", cmdWindNotInBuild},
#endif
#if !defined(ENABLE_LTR390)
    {"uv on", cmdUvNotInBuild},
    {"uv off", cmdUvNotInBuild},
#endif
    {"tempswap on", cmdTempswapOn},
    {"tempswap off", cmdTempswapOn},
#if defined(OneWire_GPIO)
    {"onewire on", cmdOnewireOn},
    {"onewire off", cmdOnewireOff},
    {"onewire gpio ", cmdOnewireGpio},
    {"dht ", cmdDht},
#endif
    {"wxdebug on", cmdWxdebugOn},
    {"wxdebug off", cmdWxdebugOff},
#if defined(ENABLE_SOFTSER)
    {"softserdebug off", cmdSoftserdebugOff},
    {"softserread off", cmdSoftserreadOff},
    {"softser send", cmdSoftserSend},
    {"softser app0", cmdSoftserApp0},
    {"softser app", cmdSoftserApp},
    {"softser baud ", cmdSoftserBaud},
    {"softser rxpin ", cmdSoftserRxpin},
    {"softser txpin ", cmdSoftserTxpin},
    {"softser fixpegel ", cmdSoftserFixpegel},
    {"softser fixpegel2 ", cmdSoftserFixpegel2},
    {"softser fixtemp ", cmdSoftserFixtemp},
#endif
    {"tempoff in ", cmdTempoffIn},
    {"tempoff out ", cmdTempoffOut},
    {"weather", cmdWeather},
    {"wx", cmdWeather},
    {"showi2c", cmdShowi2c},
    {nullptr, nullptr}
};
