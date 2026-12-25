// Console commands: own position, GPS, track mode, position frame content, map symbol. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "beacon_rate.h"   // TRACK_MESH_MS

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

// sec
static CmdEnd cmdPostime(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "postime", &iVar))
        return CMD_DONE;

    // 0 = default interval (POSINFO_INTERVAL), 1..299 -> 300 (5 minutes), > 86400 -> one day:
    // the settings schema row (config_json.h) ends there, a larger value would be clamped
    // to it silently on the next boot. One source for the bounds: prod_lock.h.
    meshcom_settings.node_postime = prodClampPostime(iVar);

    if(meshcom_settings.node_postime > 0)
        posinfo_interval = meshcom_settings.node_postime;
    else
        posinfo_interval = POSINFO_INTERVAL;

    if(ctx.ble)
    {
        addBLECommandBack((char*)ctx.msg);
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdTrackOn(CmdCtx &ctx)
{
    bDisplayTrack=true;

    // TRK-01: Warnhinweis bei jeder Bedienung ausgeben, auch wenn Track schon an war
    printfdeb(TRACK_WARNING_SERIAL "\n");

    if(meshcom_settings.node_pingcall[0] != 0x00)
    {
        printfdeb("[PING]...warning: ping is now suppressed while TRACK mode is active\n");
    }

    posfixinterall = millis() - TRACK_MESH_MS;   // the next position goes to the mesh too, then every 5 minutes

    meshcom_settings.node_sset |= 0x0020;

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdTrackOff(CmdCtx &ctx)
{
    bDisplayTrack=false;

    meshcom_settings.node_sset &= ~0x0020;

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    posinfo_interval = POSINFO_INTERVAL;

    save_settings();

    sendDisplayHead(true);
    return CMD_TAIL;
}

#if defined(ENABLE_GPS) || defined(BOARD_RAK4630) || defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO)
static CmdEnd cmdGpsOff(CmdCtx &ctx)
{
    gpsDetected = false;
    
    bGPSON=false;
    
    init_loop_function();

    WZ_GPS_Deactivate();    // GPS off, as the variant's configuration.h describes
    const char *state = gpsOffText(WZ_GPS_OffState());
    printfdeb("%s\n", state);
    meshcom_settings.node_gpssleep = WZ_GPS_OffState() == GPS_OFF_ASLEEP;   // again after a restart, gpsBootApplyPower()
    
    meshcom_settings.node_sset &= ~0x0040;

    bDisplayTrack=false;
    
    meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFFDF;

    if(ctx.ble)
    {
        addBLECommandBack((char*)state);
        ctx.wantNode=true;
    }

    ctx.handled = true;

    posinfo_interval = POSINFO_INTERVAL;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdGpsAutosymbol(CmdCtx &ctx)
{
    bGPSAutosymbol = true;
    
    meshcom_settings.node_sset3 |= 0x1000;

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdGpsFixsymbol(CmdCtx &ctx)
{
    bGPSAutosymbol = false;

    meshcom_settings.node_sset3 &= ~0x1000;

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}
#endif

#if (defined(ENABLE_GPS) || defined(BOARD_RAK4630) || defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO)) && !defined(BOARD_T_DECK_PRO)
static CmdEnd cmdGpsReset(CmdCtx &ctx)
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
    return CMD_DONE;
}
#endif

#if defined(ENABLE_BMX280)
static CmdEnd cmdSetpress(CmdCtx &ctx)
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

    if(ctx.ble)
    {
        addBLECommandBack((char*)ctx.msg);
    }

    return CMD_DONE;
}
#endif

// GPS-11: --gpsfilter on|off, runtime only (not saved); a change resets the filter
static CmdEnd cmdGpsfilterOn(CmdCtx &ctx)
{
    bool bOn = (commandMatches(ctx.msg+2, "gpsfilter on"));

    gpsPosFilterSetEnabled(bOn);

    #ifdef ENABLE_GPS
    printfdeb("--gpsfilter %s (not saved)\n", bOn ? "on" : "off");
    #else
    // RAK4631 (ENABLE_RAK_GPS) and T-Deck Pro read GPS outside WZ_GPS_Loop(): no position filter yet
    printfdeb("--gpsfilter: no position filter on this board\n");
    #endif

    if(ctx.ble)
    {
        addBLECommandBack(bOn ? (char*)"--gpsfilter on" : (char*)"--gpsfilter off");
    }

    return CMD_DONE;
}

static CmdEnd cmdGpsdebug2(CmdCtx &ctx)
{
    iGPSDEBUG=2;
    meshcom_settings.node_gpsdebug = 2;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--gpsdebug on");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdGpsdebug0(CmdCtx &ctx)
{
    iGPSDEBUG=0;
    meshcom_settings.node_gpsdebug = 0;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--gpsdebug off");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdGpsdebug(CmdCtx &ctx)
{
    int iGpsDbgNew = 0;
    if(!cmdArgInt(ctx.msg+11, &iGpsDbgNew))   // LIVE-HAZ-01: not a number -> unchanged
    {
        cmdRefuse("Wrong GPSDEBUG value\n");

        return CMD_DONE;
    }

    iGPSDEBUG = iGpsDbgNew;
    meshcom_settings.node_gpsdebug = iGPSDEBUG;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--gpsdebug on");
    }

    save_settings();

    return CMD_DONE;
}

// Skip the GPS detection and set the module up as u-blox or L76K. Takes "on" or "off" in any case, everything else is refused.
static CmdEnd cmdGpsModule(const char *name, const char *arg, bool &flag, int bit)
{
    const bool on = strcasecmp(arg, "on") == 0;
    if(!on && strcasecmp(arg, "off") != 0)
    {
        cmdRefuse("--%s takes on or off, setting unchanged\n", name);
        return CMD_DONE;
    }

    flag = on;
    if(on)
        meshcom_settings.node_sset3 |= bit;
    else
        meshcom_settings.node_sset3 &= ~bit;

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSetublox(CmdCtx &ctx)
{
    return cmdGpsModule("setublox", ctx.msg+11, bGPSUBLOX, 0x2000);
}

static CmdEnd cmdSetl76k(CmdCtx &ctx)
{
    return cmdGpsModule("setl76k", ctx.msg+10, bGPSL76K, 0x4000);
}

static CmdEnd cmdPos(CmdCtx &ctx)
{
    ctx.wantPos=true;
    ctx.wantPosText=true;
    return CMD_TAIL;
}

static CmdEnd cmdSymid(CmdCtx &ctx)
{
    char _owner_c[300];

    _owner_c[0] = meshcom_settings.node_symid;

    meshcom_settings.node_symid=ctx.msg[8];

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

    if(ctx.ble)
        sendAPRSset();

    return CMD_DONE;
}

static CmdEnd cmdSymcd(CmdCtx &ctx)
{
    char _owner_c[300];

    _owner_c[0] = meshcom_settings.node_symcd;

    meshcom_settings.node_symcd=ctx.msg[8];

    bool bSymbolCode = false;
    if(meshcom_settings.node_symcd >= '!' && meshcom_settings.node_symcd <= '}')
        bSymbolCode = true;

    if(!bSymbolCode)
    {
        printfdeb("Symbol Code nur >= ! && <= }");
        meshcom_settings.node_symcd = _owner_c[0];
    }

    save_settings();

    if(ctx.ble)
        sendAPRSset();

    return CMD_DONE;
}

// POS-CFG-01 wave 3: --uvtag on|off = the UV index goes into the position frame as /S= (node_uvtag).
static CmdEnd cmdUvtagOn(CmdCtx &ctx)
{
    if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("S", true))
        return CMD_DONE;
    meshcom_settings.node_uvtag = true;
    save_settings();
    printdeb("--uvtag on\n");
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}

static CmdEnd cmdUvtagOff(CmdCtx &ctx)
{
    if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("S", false))
        return CMD_DONE;
    meshcom_settings.node_uvtag = false;
    save_settings();
    printdeb("--uvtag off\n");
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}

// POS-PARM-01: --posparmkeep on|off = with --parm set the position frame keeps /B= /A= /N (node_posparmk).
static CmdEnd cmdPosparmkeepOn(CmdCtx &ctx)
{
    meshcom_settings.node_posparmk = true;
    save_settings();
    printdeb("--posparmkeep on\n");
    if(posValsInUse(meshcom_settings.node_posvals))
        printdeb("posparmkeep: no effect on the builder frame, mandatory parts are always sent\n");
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}

static CmdEnd cmdPosparmkeepOff(CmdCtx &ctx)
{
    meshcom_settings.node_posparmk = false;
    save_settings();
    printdeb("--posparmkeep off\n");
    if(posValsInUse(meshcom_settings.node_posvals))
        printdeb("posparmkeep: no effect on the builder frame, mandatory parts are always sent\n");
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}

#if defined(ENABLE_INA226)
// EXTUDP-STATUS-01 (decision 17 D2): --ina226 tx on|off = the INA226 values go into the position frame (node_inatx).
// A plain bool setting, not a bit of the toggle table's flag words, so it is a rung of its own.
static CmdEnd cmdIna226TxOn(CmdCtx &ctx)
{
    if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("UI", true))
        return CMD_DONE;
    meshcom_settings.node_inatx = true;
    save_settings();
    printdeb("--ina226 tx on\n");
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}

static CmdEnd cmdIna226TxOff(CmdCtx &ctx)
{
    if(posValsInUse(meshcom_settings.node_posvals) && !posValsAlias("UI", false))
        return CMD_DONE;
    meshcom_settings.node_inatx = false;
    save_settings();
    printdeb("--ina226 tx off\n");
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}
#endif

// POSFRAME-BUILDER: --posvalues <list>|none|off = the values of the position frame, in send order; alone it shows them.
static CmdEnd cmdPosvalues(CmdCtx &ctx)
{
    const char *_pva = ctx.msg + 11;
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
        return CMD_DONE;
    }

    char letters[16];
    char perr[48];
    if(!posValsParse(_pva, letters, sizeof(letters), perr, sizeof(perr)))
    {
        cmdRefuse("posvalues: %s, ignored\n", perr);
        return CMD_DONE;
    }

    if(letters[0] == 0)
    {
        meshcom_settings.node_posvals[0] = 0;
        save_settings();
        printdeb("posvalues: off (classic frame)\n");
        if(ctx.ble)
            ctx.wantSens = true;
        return CMD_DONE;
    }

    const PosBudget b = posBudgetCheck(letters, a, nl, g, t, NULL);
    if(b.over > 0)
    {
        char why[120];
        posBudgetReason(why, sizeof(why), b);
        cmdRefuse("posvalues: %s, ignored\n", why);
        return CMD_DONE;
    }

    memcpy(meshcom_settings.node_posvals, letters, strlen(letters) + 1);
    save_settings();
    posValsToKw(letters, kw, sizeof(kw));
    printfdeb("posvalues: %s (letters %s, up to %d of %d bytes)\n", kw[0] ? kw : "none", letters, b.maxTotal, POS_TEXT_BUDGET);
    if(ctx.ble)
        ctx.wantSens = true;
    return CMD_DONE;
}

// WEB-UI-02 D2: --posprec exact|0.01|0.1|1|10 rounds the own position (pos_precision.h); alone it prints the current step.
static CmdEnd cmdPosprec(CmdCtx &ctx)
{
    const char *_ppa = ctx.msg + 9;
    while(*_ppa == ' ')
        _ppa++;

    if(*_ppa == 0)
    {
        const int cur = (meshcom_settings.node_pospre >= 0 && meshcom_settings.node_pospre < POSPRE_COUNT) ? meshcom_settings.node_pospre : 0;
        printfdeb("--posprec %s\n", POSPRE_NAMES[cur]);
        return CMD_DONE;
    }

    int ppv = 0;
    if(!posPrecisionParse(_ppa, &ppv))
    {
        cmdRefuse("posprec <%s>: use exact|0.01|0.1|1|10\n", _ppa);
        return CMD_DONE;
    }

    meshcom_settings.node_pospre = ppv;
    save_settings();
    printfdeb("--posprec %s\n", POSPRE_NAMES[ppv]);
    return CMD_DONE;
}

static CmdEnd cmdSetlat(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "setlat", &dVar))
        return CMD_DONE;

    if(!nodeSetLat(dVar)) { cmdPosRange("setlat", "-90..90", ctx.msg, ctx.ble); return CMD_DONE; }

    save_settings();
    
    ctx.wantPos=true;
    return CMD_TAIL;
}

static CmdEnd cmdSetlon(CmdCtx &ctx)
{
    double dVar = 0.0;

    if(!cmdNumber(ctx, "setlon", &dVar))
        return CMD_DONE;

    if(!nodeSetLon(dVar)) { cmdPosRange("setlon", "-180..180", ctx.msg, ctx.ble); return CMD_DONE; }

    save_settings();
    
    ctx.wantPos=true;
    return CMD_TAIL;
}

static CmdEnd cmdSetalt(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "setalt", &iVar))
        return CMD_DONE;

    // GPS-03/F7: Ein Tippfehler darf die Hoehe nicht auf 0 klemmen -- das
    // hat frueher den Schaetzer auf 0 m geseedet UND die barometrische
    // Referenz auf 0 m nachgezogen. Unbrauchbare Eingabe wird verworfen.
    // ALT-QNH: negative altitudes are real (Dead Sea, below sea level); -1 clears ("not set", ALT_UNSET).
    if(iVar < -1000 || iVar > 40000)
    {
        printfdeb("alt out of range (-1000..40000 m, -1 = not set), ignored\n");

        if(ctx.ble)
        {
            addBLECommandBack((char*)ctx.msg);
        }

        return CMD_DONE;
    }

    nodeSetAlt(iVar);

    if(altKnown(meshcom_settings.node_alt))
        printfdeb("set alt to %i m\n", meshcom_settings.node_alt);
    else
        printfdeb("alt cleared (not set)\n");

    save_settings();
    
    ctx.wantPos=true;
    return CMD_TAIL;
}

extern const CmdRow CMD_ROWS_POSITION[] = {
    {"postime ", cmdPostime},
    {"track on", cmdTrackOn},
    {"track off", cmdTrackOff},
#if defined(ENABLE_GPS) || defined(BOARD_RAK4630) || defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO)
    {"gps off", cmdGpsOff},
    {"gps autosymbol", cmdGpsAutosymbol},
    {"gps fixsymbol", cmdGpsFixsymbol},
#endif
#if (defined(ENABLE_GPS) || defined(BOARD_RAK4630) || defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO)) && !defined(BOARD_T_DECK_PRO)
    {"gps reset", cmdGpsReset},
#endif
#if defined(ENABLE_BMX280)
    {"setpress", cmdSetpress},
#endif
    {"gpsfilter on", cmdGpsfilterOn},
    {"gpsfilter off", cmdGpsfilterOn},
    {"gpsdebug 2", cmdGpsdebug2},
    {"gpsdebug on", cmdGpsdebug2},
    {"gpsdebug 0", cmdGpsdebug0},
    {"gpsdebug off", cmdGpsdebug0},
    {"gpsdebug ", cmdGpsdebug},
    {"setublox ", cmdSetublox},
    {"setl76k ", cmdSetl76k},
    {"pos", cmdPos},
    {"symid ", cmdSymid},
    {"symcd ", cmdSymcd},
    {"uvtag on", cmdUvtagOn},
    {"uvtag off", cmdUvtagOff},
    {"posparmkeep on", cmdPosparmkeepOn},
    {"posparmkeep off", cmdPosparmkeepOff},
#if defined(ENABLE_INA226)
    {"ina226 tx on", cmdIna226TxOn},
    {"ina226 tx off", cmdIna226TxOff},
#endif
    {"posvalues", cmdPosvalues},
    {"posprec", cmdPosprec},
    {"setlat ", cmdSetlat},
    {"setlon ", cmdSetlon},
    {"setalt ", cmdSetalt},
    {nullptr, nullptr}
};
