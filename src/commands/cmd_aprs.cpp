// Console commands: call signs, name and comment, APRS weather and APRS-IS, telemetry definitions. Table and calling rules: cmd_table.h.
#include "cmd_common.h"

#if defined(ESP32)
// MCFW-WX1: APRS-IS weather over Wi-Fi (ESP32 only). The passcode is stored but never echoed.
// bare status only: "aprswx on/off" are TG_BRETURN toggle rows (#1288)
static CmdEnd cmdAprswx(CmdCtx &ctx)
{
    if(!commandMatchesBare(ctx.msg+2, "aprswx"))
        return CMD_TAIL;   // "aprswx <anything else>" stays a wrong command

    char wxc[16];
    bool callok = aprsIsWxCall(wxc, sizeof(wxc), meshcom_settings.node_aprswxcall, meshcom_settings.node_call);
    printfdeb("\naprswx:%s int:%i min call:%s server:%s:%i pass:%s\n", bAPRSWX ? "on" : "off", meshcom_settings.node_aprswxint,
              callok ? wxc : "(not set: --aprswxcall CALL-SSID)", meshcom_settings.node_aprsisserver, meshcom_settings.node_aprsisport,
              meshcom_settings.node_aprsispass[0] ? "***" : "(none: server drops reports)");
    return CMD_DONE;
}

static CmdEnd cmdAprswxfields(CmdCtx &ctx)
{
    // WEBUI-EXT-APRSWX B.5: which values go into the report; no argument shows the state
    const char *arg = ctx.msg+14;
    while(*arg == ' ') arg++;
    if(arg[0] == 0x00)
    {
        char cur[APRSWX_FIELDS_BUF];
        aprsWxFieldsToString(aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld), cur, sizeof(cur));
        printfdeb("\naprswxfields:%s\n", cur);
        return CMD_DONE;
    }
    size_t n = strlen(arg);
    while(n > 0 && arg[n-1] == ' ') n--;
    char list[64];
    if(n >= sizeof(list))
    {
        cmdRefuse("aprswxfields refused: %s\n", APRSWX_WHY_LONG);
        return CMD_DONE;
    }
    memcpy(list, arg, n);
    list[n] = 0x00;

    uint8_t fmask = 0;
    char canon[APRSWX_FIELDS_BUF];
    const char *fwhy = NULL;
    if(!aprsWxFieldsParse(list, &fmask, canon, sizeof(canon), &fwhy))
    {
        cmdRefuse("aprswxfields refused: %s\n", fwhy);
        return CMD_DONE;
    }
    snprintf(meshcom_settings.node_aprswxfld, sizeof(meshcom_settings.node_aprswxfld), "%s", canon);
    printfdeb("\naprswxfields:%s\n", canon);
    ctx.handled = true;
    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdAprswxint(CmdCtx &ctx)
{
    int iVar = 0;

    int newInt = meshcom_settings.node_aprswxint;
    CmdSetResult setres = cmdStoreInt(ctx.msg+12, &newInt, 5.0, 1440.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("aprswxint", ctx.msg+12); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("aprswxint %i out of range (5..1440 min), ignored\n", iVar);
        return CMD_DONE;
    }

    meshcom_settings.node_aprswxint = newInt;
    printfdeb("\naprswxint:%i min\n", newInt);
    ctx.handled = true;
    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdAprswxcall(CmdCtx &ctx)
{
    // "-" (or nothing) clears it; aprswx then refuses to start a cycle (skip:nocall)
    const char *arg = ctx.msg+13;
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
            return CMD_DONE;
        }
        for(size_t i = 0; i < n; i++)
            wxc[i] = (char)toupper((unsigned char)arg[i]);
        wxc[n] = 0x00;

        if(!aprsIsCallValid(wxc))
        {
            printfdeb("aprswxcall: letters/digits only, 1..6 plus optional -SSID (1..2), ignored\n");
            return CMD_DONE;
        }
        if(strcmp(wxc, meshcom_settings.node_call) == 0)
        {
            printfdeb("aprswxcall: must differ from the node call %s (the MeshCom server already reports that call), ignored\n", meshcom_settings.node_call);
            return CMD_DONE;
        }
        memcpy(meshcom_settings.node_aprswxcall, wxc, n + 1);
    }

    printfdeb("\naprswxcall:%s\n", meshcom_settings.node_aprswxcall[0] ? meshcom_settings.node_aprswxcall : "(not set)");
    ctx.handled = true;
    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdAprsisServer(CmdCtx &ctx)
{
    const char *arg = ctx.msg+16;
    while(*arg == ' ') arg++;
    size_t n = strlen(arg);
    while(n > 0 && arg[n-1] == ' ') n--;

    if(n == 0 || n >= sizeof(meshcom_settings.node_aprsisserver) || memchr(arg, ' ', n) != NULL)
    {
        printfdeb("aprsis server: 1..39 characters, no spaces\n");
        return CMD_DONE;
    }
    memcpy(meshcom_settings.node_aprsisserver, arg, n);
    meshcom_settings.node_aprsisserver[n] = 0x00;

    printfdeb("\naprsis server:%s\n", meshcom_settings.node_aprsisserver);
    ctx.handled = true;
    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdAprsisPort(CmdCtx &ctx)
{
    int iVar = 0;

    int newPort = meshcom_settings.node_aprsisport;
    CmdSetResult setres = cmdStoreInt(ctx.msg+14, &newPort, 1.0, 65535.0, &iVar);

    if(setres == CMD_SET_NAN) { cmdArgNotNumber("aprsis port", ctx.msg+14); return CMD_DONE; }

    if(setres == CMD_SET_RANGE)
    {
        cmdRefuse("aprsis port %i out of range (1..65535), ignored\n", iVar);
        return CMD_DONE;
    }

    meshcom_settings.node_aprsisport = newPort;
    printfdeb("\naprsis port:%i\n", newPort);
    ctx.handled = true;
    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdAprsisPass(CmdCtx &ctx)
{
    // digits, optionally a leading '-' ("-1" = receive only); never echoed or logged
    const char *arg = ctx.msg+14;
    while(*arg == ' ') arg++;
    size_t n = strlen(arg);
    while(n > 0 && arg[n-1] == ' ') n--;

    bool ok = n > 0 && n < sizeof(meshcom_settings.node_aprsispass);
    for(size_t i = 0; ok && i < n; i++)
        ok = isdigit((unsigned char)arg[i]) || (i == 0 && arg[i] == '-' && n > 1);

    if(!ok)
    {
        printfdeb("aprsis pass: expected the numeric APRS-IS passcode (max 15 characters)\n");
        return CMD_DONE;
    }
    memcpy(meshcom_settings.node_aprsispass, arg, n);
    meshcom_settings.node_aprsispass[n] = 0x00;

    printfdeb("\naprsis pass:***\n");
    ctx.handled = true;
    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdSendaprswx(CmdCtx &ctx)
{
    const char *awWhy = aprsWxRefuseNow();
    if(awWhy != NULL)
    {
        printfdeb("--sendaprswx refused: %s\n", awWhy);
        return CMD_DONE;
    }
    if(aprsWxSendNow())
        printfdeb("aprswx: sending\n");
    return CMD_DONE;
}
#endif

#if !defined(ESP32)
// Not a commandMatches() rung on purpose (toggle_table_lint.py ignores #if guards)
static CmdEnd cmdAprswxNotSupported(CmdCtx &ctx)
{
    printfdeb("aprswx not supported on this board\n");
    return CMD_DONE;
}
#endif

static CmdEnd cmdSetname(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    if(commandMatches(ctx.msg+2, "operatorname "))
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+15);
    else
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+10);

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

    if(ctx.ble)
    {
        sendAPRSset();
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdAtxt(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    if(commandMatches(ctx.msg+2, "aprscomment "))
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+14);
    else
        cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+7);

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

    if(ctx.ble)
    {
        sendAPRSset();
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdSetcall(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+10);
    
    sVar = _owner_c;
    sVar.trim();
    sVar.toUpperCase();

    if(!checkRegexCall(sVar))
    {
        // the validator already rejects a call that is too long: the phone learns that one too
        if(sVar.length() > 9)
            cmdRefuse("Callsign too long, not set (max 9)\n");
        else
            printfdeb("\n[ERR]..Callsign <%s> not valid%s\n", sVar.c_str(), callRejectHint(sVar).c_str());
        return CMD_DONE;
    }

    // "-01" ist dieselbe Station wie "-1", und "-0" dasselbe wie keine SSID.
    // Hier einmal geradeziehen, bevor es gespeichert wird und auf die Luft
    // geht. Ein Rufzeichen ohne SSID bleibt zulaessig.
    if(!normalizeOwnCall(sVar))
    {
        cmdRefuse("Callsign too long, not set (max 9)\n");
        return CMD_DONE;
    }

    // Same callsign and shortname as already set: confirm it, but no flash write and no reboot.
    bool bSameCall = (strcmp(meshcom_settings.node_call, sVar.c_str()) == 0);

    snprintf(meshcom_settings.node_call, sizeof(meshcom_settings.node_call), "%s", sVar.c_str());


    String sShort = convertCallToShort(meshcom_settings.node_call);
    bSameCall = bSameCall && sShort.equals(meshcom_settings.node_short);
    snprintf(meshcom_settings.node_short, sizeof(meshcom_settings.node_short), "%.5s", sShort.c_str());

    printfdeb("Call:%s Short:%s set\n", meshcom_settings.node_call, meshcom_settings.node_short);

    if(bSameCall)
        return CMD_DONE;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(15000, false); // 15 Sekunden
    #endif
    
    return CMD_DONE;
}

static CmdEnd cmdSetudpcall(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+13);
    
    sVar = _owner_c;
    sVar.trim();
    sVar.toUpperCase();

    if(!checkRegexCall(sVar))
    {
        printfdeb("\n[ERR]..UDP-Callsign <%s> not valid%s\n", sVar.c_str(), callRejectHint(sVar).c_str());
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_lora_call, sizeof(meshcom_settings.node_lora_call), "%s", sVar.c_str());


    printfdeb("UDP-Call:%s set\n", meshcom_settings.node_lora_call);

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdAprsmc(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+9);

    String strCallSign = _owner_c;
    
    strCallSign.toUpperCase();

    snprintf(meshcom_settings.node_aprsmc, sizeof(meshcom_settings.node_aprsmc), "%s", strCallSign.c_str());

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdAprsset(CmdCtx &ctx)
{
    sendAPRSset();
    return CMD_DONE;
}

//////////////////////////////////////////////////////////////////////////////
// telemetry settings
static CmdEnd cmdParm(CmdCtx &ctx)
{
    // TELE-WEB-01: validate the raw argument before anything is cut; a refusal keeps the old value
    const char *why = NULL;

    if(!telLabelListOk(ctx.msg+7, &why))
    {
        cmdRefuse("parm: %s\n", why);
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_parm, sizeof(meshcom_settings.node_parm), "%s", ctx.msg+7);

    save_settings();

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdUnit(CmdCtx &ctx)
{
    // TELE-WEB-01: validate the raw argument before anything is cut; a refusal keeps the old value
    const char *why = NULL;

    if(!telLabelListOk(ctx.msg+7, &why))
    {
        cmdRefuse("unit: %s\n", why);
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_unit, sizeof(meshcom_settings.node_unit), "%s", ctx.msg+7);

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdFormat(CmdCtx &ctx)
{
    // max. 50 char
    ctx.msg[59]=0x00;

    snprintf(meshcom_settings.node_format, sizeof(meshcom_settings.node_format), "%s", ctx.msg+9);

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdEqns(CmdCtx &ctx)
{
    // max. 50 char
    ctx.msg[57]=0x00;

    snprintf(meshcom_settings.node_eqns, sizeof(meshcom_settings.node_eqns), "%s", ctx.msg+7);

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdValues(CmdCtx &ctx)
{
    // TELE-WEB-01: validate the raw argument before anything is cut; a refusal keeps the old value
#if defined(ENABLE_LTR390) || defined(ENABLE_WIND)
    const bool bWxBuilt = true;
#else
    const bool bWxBuilt = false;
#endif
    const char *why = NULL;

    if(!telValuesListOk(ctx.msg+9, bWxBuilt, &why))
    {
        cmdRefuse("values: %s\n", why);
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_values, sizeof(meshcom_settings.node_values), "%s", ctx.msg+9);

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdPtime(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "ptime", &iVar))
        return CMD_DONE;

    // nearest bound of 5..120 minutes; the old fallback TELEMETRY_INTERVAL is 30*60 and landed
    // at 1800 minutes (30 hours)
    meshcom_settings.node_parm_time = prodClampPtime(iVar);

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdTel(CmdCtx &ctx)
{
    ctx.wantTelemetry=true;
    return CMD_TAIL;
}

extern const CmdRow CMD_ROWS_APRS[] = {
#if defined(ESP32)
    {"aprswx", cmdAprswx},
    {"aprswxfields", cmdAprswxfields},
    {"aprswxint ", cmdAprswxint},
    {"aprswxcall ", cmdAprswxcall},
    {"aprsis server ", cmdAprsisServer},
    {"aprsis port ", cmdAprsisPort},
    {"aprsis pass ", cmdAprsisPass},
    {"sendaprswx", cmdSendaprswx},
#endif
#if !defined(ESP32)
    {"aprswx on", cmdAprswxNotSupported},
    {"aprswx off", cmdAprswxNotSupported},
    {"aprswx", cmdAprswxNotSupported},
    {"sendaprswx", cmdAprswxNotSupported},
    {"aprsis server ", cmdAprswxNotSupported},
    {"aprsis port ", cmdAprswxNotSupported},
    {"aprsis pass ", cmdAprswxNotSupported},
    {"aprswxint ", cmdAprswxNotSupported},
    {"aprswxcall ", cmdAprswxNotSupported},
    {"aprswxfields", cmdAprswxNotSupported},
#endif
    {"setname ", cmdSetname},
    {"operatorname ", cmdSetname},
    {"atxt ", cmdAtxt},
    {"aprscomment ", cmdAtxt},
    {"setcall ", cmdSetcall},
    {"setudpcall ", cmdSetudpcall},
    {"aprsmc ", cmdAprsmc},
    {"aprsset", cmdAprsset},
    {"parm ", cmdParm},
    {"unit ", cmdUnit},
    {"format ", cmdFormat},
    {"eqns ", cmdEqns},
    {"values ", cmdValues},
    {"ptime ", cmdPtime},
    {"tel", cmdTel},
    {nullptr, nullptr}
};
