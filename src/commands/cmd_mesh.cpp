// Console commands: heard stations, paths, neighbours, ping, own transmissions, call sign filters and groups. Table and calling rules: cmd_table.h.
#include "cmd_common.h"

static CmdEnd cmdSetlog(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+9);
    
    sVar = _owner_c;
    sVar.trim();
    sVar.toUpperCase();

    if(!checkRegexCall(sVar))
    {
        printfdeb("\n[ERR]..Callsign <%s> not valid%s\n", sVar.c_str(), callRejectHint(sVar).c_str());
        return CMD_DONE;
    }

    snprintf(LogCallsign, sizeof(LogCallsign), "%s", sVar.c_str());

    bDisplayLog=true;

    meshcom_settings.node_sset4 |= 0x0004;

    save_settings();

    return CMD_DONE;
}

// Read-only probe for the W3 counter migration (counters_store.h). node_msgid
// is deliberately neither a settings_schema row nor a config_json export
// (src/settings_schema.h, src/config_json.h both say why), so until this
// command existed the only way to observe the counter was to originate a
// frame and read the id back off the air -- which means transmitting just to
// run a bench check. Field diagnostic, NOT part of the INSTRUMENT_ENABLED
// surface below: the upgrade it exists to verify happens on shipped images.
//
// MUST stay ahead of the "msg" case directly below: commandMatches() truncates
// the input to the length of the command word (it is a prefix match), so
// "--msgid" reaches "msg" first and would silently be executed as "--msg on".
//
// Raw Serial.printf, not DEBUG_MSG: DO_DEBUG 0 compiles every DEBUG_MSG away,
// and this has to answer on a normal build.
static CmdEnd cmdMsgid(CmdCtx &ctx)
{
    Serial.printf("[SETST];counters;msgid;%d\n", meshcom_settings.node_msgid);

    if(ctx.ble)
    {
        snprintf(print_buff, sizeof(print_buff), "--msgid %d\n", meshcom_settings.node_msgid);
        addBLECommandBack(print_buff);
    }

    return CMD_DONE;
}

static CmdEnd cmdMsg(CmdCtx &ctx)
{
    if(cmdRefusedOff(ctx.msg, "msg"))
        return CMD_DONE;

    printlndeb("msg on");

    bPosDisplay=false;
    
    meshcom_settings.node_sset = meshcom_settings.node_sset & 0xFFFB;

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--msg on");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdVia(CmdCtx &ctx)
{
    String sVar = ctx.msg;

    sVar = viaCanonical(String(ctx.msg+6));

    // max 39 chars
    // OE1KBC-24,OE1KFR-12

    // leer (auch "NONE") loescht (Web-GUI "setvia" mit geleertem Feld)
    if(sVar.length() == 0)
    {
        memset(meshcom_settings.node_via, 0x00, sizeof(meshcom_settings.node_via));
    }
    else
    {
        if(!checkViaList(sVar))
        {
            printfdeb("\n[ERR]..Via <%s> not valid\n", sVar.c_str());
            return CMD_DONE;
        }

        snprintf(meshcom_settings.node_via, sizeof(meshcom_settings.node_via), "%s", sVar.c_str());
        meshcom_settings.node_via[39] = 0x00;
    }

    save_settings();

    if(ctx.ble)
        sendNodeSetting();

    return CMD_DONE;
}

static CmdEnd cmdSendhey(CmdCtx &ctx)
{
    // sendHey() sends nothing while ping mode is on, although sendHeyShot() then returns true
    if(meshcom_settings.node_call[0] != 0x00 && meshcom_settings.node_pingtime > 0)
    {
        cmdRefuse("sendhey: nothing sent, HEY is off in ping mode\n");
        return CMD_DONE;
    }

    // FL-02: 30 s floor on the command path, trickle keeps sendHey()
    if(!sendHeyShot())
    {
        cmdRefuse("sendhey: nothing sent, less than 30 s since the last one\n");
        return CMD_DONE;
    }

    if(ctx.ble)
    {
        addBLECommandBack((char*)"--posted");
    }

    return CMD_DONE;
}

// CMD-02: sendPosition() queued and uploaded nothing
static void cmdSendRefused(const char *name)
{
    cmdRefuse("%s: nothing sent (no position, 30 s spacing or TX queue full)\n", name);
}

static CmdEnd cmdSendpos(CmdCtx &ctx)
{
    sendPosition(0x9999, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl);

    if(!posSendDone())
        cmdSendRefused("sendpos");
    else if(ctx.ble)
    {
        addBLECommandBack((char*)"--posted");
    }

    return CMD_DONE;
}

static CmdEnd cmdSendtele(CmdCtx &ctx)
{
    sendPosition(POS_SEND_TELE, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl);

    if(!posSendDone())
        cmdSendRefused("sendtele");
    else if(ctx.ble)
    {
        addBLECommandBack((char*)"--posted");
    }

    return CMD_DONE;
}

static CmdEnd cmdSendtrack(CmdCtx &ctx)
{
    sendPosition(POS_SEND_TRACK, meshcom_settings.node_lat, meshcom_settings.node_lat_c, meshcom_settings.node_lon, meshcom_settings.node_lon_c, nodeAltNow(), meshcom_settings.node_press, meshcom_settings.node_hum, meshcom_settings.node_temp, meshcom_settings.node_temp2, meshcom_settings.node_gas_res, meshcom_settings.node_co2, meshcom_settings.node_press_alt, meshcom_settings.node_press_asl);

    if(posSendDone())
    {
        if(ctx.ble)
            addBLECommandBack((char*)"--posted");
    }
    else if(!bDisplayTrack)
        cmdRefuse("sendtrack: nothing sent, TRACK is off\n");
    else if(!countryHasTrackFreq(meshcom_settings.node_track_freq))
        cmdRefuse("sendtrack: nothing sent, no LoRa-APRS on this board or in this country\n");
    else
        cmdSendRefused("sendtrack");

    return CMD_DONE;
}

static CmdEnd cmdPingcall(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+11);
    
    sVar = _owner_c;
    sVar.trim();
    sVar.toUpperCase();

    if(sVar.compareTo("NONE") == 0)
    {
        sVar = "";

        printfdeb("Ping-Call cleared\n");
    }
    else
    {
        const PingTargetReason pingReason = pingTargetCheck(sVar.c_str(), meshcom_settings.node_call);
        if(pingReason != PING_TARGET_OK)
        {
            printfdeb("\n[ERR]..Ping-Callsign <%s> not valid (%s)\n", sVar.c_str(), pingTargetReasonText(pingReason));
            return CMD_DONE;
        }
    }

    snprintf(meshcom_settings.node_pingcall, sizeof(meshcom_settings.node_pingcall), "%s", sVar.c_str());

     if(meshcom_settings.node_pingcall[0] == 0x00)
        meshcom_settings.node_pingtime = 0;
    else
    {
        if(meshcom_settings.node_pingtime == 0)
            meshcom_settings.node_pingtime = PING_INTERVAL;
    }

    if(bDisplayTrack && meshcom_settings.node_pingcall[0] != 0x00)
    {
        printfdeb("[PING]...warning: TRACK mode active, ping will not be sent (--track off to enable ping)\n");
    }

    save_settings();

    return CMD_DONE;
}

static CmdEnd cmdPingtime(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "pingtime", &iVar))
        return CMD_DONE;

    // The main loop pings only at node_pingtime > 29, so 15..29 would be stored but never sent.
    meshcom_settings.node_pingtime = prodLockPingtimeValid(iVar) ? iVar : PING_INTERVAL;

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdPingStart(CmdCtx &ctx)
{
    if(meshcom_settings.node_pingmax < 1)
    {
        meshcom_settings.node_pingmax = PING_MAX;
    }

    ctx.handled = true;

    meshcom_settings.node_pingcount = meshcom_settings.node_pingmax;
    bPingSend = false;   // PING-STOP-01: no stale in-flight ping -> no spurious PONG FAILED on the first tick

    if(bDisplayTrack)
    {
        printfdeb("[PING]...warning: TRACK mode active, ping will not be sent (--track off to enable ping)\n");
    }

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdPingStop(CmdCtx &ctx)
{
    meshcom_settings.node_pingcount = 0;
    bPingSend = false;   // PING-STOP-01

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdPingmaxMax(CmdCtx &ctx)
{
    meshcom_settings.node_pingmax = PING_MAX;   // was 100, above the PING_MAX upper bound of the setter

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdPingmax(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "pingmax", &iVar))
        return CMD_DONE;

    meshcom_settings.node_pingmax = (iVar < 1 || iVar > PING_MAX) ? PING_MAX : iVar;

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

// BLK-01: call blocklist. Full write; "none" clears; no argument shows.
// Not inside ENABLE_MSGSTORE. "blockcall" (exact) and "blockcall " (argument form) cannot shadow each other.
static CmdEnd cmdBlockcall(CmdCtx &ctx)
{
    char blk[BLOCKLIST_CSV_MAX] = {0};
    char bad[BLOCKLIST_CSV_MAX] = {0};
    bool blkArg = (commandMatches(ctx.msg+2, "blockcall "));
    const char *blkIn = blkArg ? ctx.msg+12 : "";
    while(*blkIn == ' ')
        blkIn++;

    if(*blkIn != 0)
    {
        if(!blockListSet(blkIn, bad, sizeof(bad)))
        {
            Serial.printf("[ERR];blockcall;%s\n", bad);
            printfdeb("Blocked calls not changed, invalid entry %s (max %d)\n", bad, BLOCKLIST_MAX);
            return CMD_DONE;
        }
        if(!blockListSave())
        {
            Serial.printf("[ERR];blockcall;save\n");
            printfdeb("Blocked calls set, but NOT saved to flash (lost at reboot)\n");
        }
    }

    blockListGet(blk, sizeof(blk));
    Serial.printf("[BLOCK];list;%s\n", blk);
    printfdeb("Blocked calls: %s\n", blk[0] ? blk : "none");

    return CMD_DONE;
}

static CmdEnd cmdMheard(CmdCtx &ctx)
{
    // W4b (docs/meshcom5-campaign.md Welle 4, Konzept 4.6/4.9): showMHeard()
    // ist mit mheard_functions.* weg -- Quelle ist nur noch die Topologie
    // (src/nbr_views.h), 12h-Fenster, neueste zuerst, dieselben Felder wie
    // die Web-MHeard-Seite (web_functions.cpp: sub_page_mheard()).
    uint16_t now_min = uptimeMin16();
    bool bClockValid = (mcClockYearValid(meshcom_settings.node_date_year, mcBuildYear(__DATE__)));
    unsigned long nowEpoch = bClockValid ? getUnixClock() : 0;

    uint8_t *mh_idx = (uint8_t *)malloc((size_t)NBR_MAX_ROWS);
    if(mh_idx == NULL)
    {
        printfdeb("[MH] not enough memory\n");
        return CMD_DONE;
    }

    int mh_total = nbrMhRows(nbrMatrix, now_min, 12 * 60, mh_idx, NBR_MAX_ROWS);
    printfdeb("[MH] window=720min rows=%d\n", mh_total);

    int mh_shown = (mh_total < NBR_MAX_ROWS) ? mh_total : NBR_MAX_ROWS;
    for(int k = 0; k < mh_shown; k++)
    {
        NbrMhView v;
        if(!nbrMhGet(nbrMatrix, mh_idx[k], now_min, &v))
            continue;

        char ts[24];
        if(bClockValid)
        {
            // Sekunde aus dem Slot statt der Zeilenminute (Konzept 4.6).
            unsigned long base = nowEpoch - (nowEpoch % 60UL) - (unsigned long)v.age_min * 60UL;
            if(v.sec < 60)
                base += v.sec;
            base += (unsigned long)(long)(meshcom_settings.node_utcoff * 3600.0);
            snprintf(ts, sizeof(ts), "%s", convertUNIXtoString(base).c_str());
        }
        else
        {
            snprintf(ts, sizeof(ts), "age %umin", (unsigned)v.age_min);
        }

        char rssiTxt[8];
        if(v.rssi == NBR_MH_RSSI_UNKNOWN)
            snprintf(rssiTxt, sizeof(rssiTxt), "NA");
        else
            snprintf(rssiTxt, sizeof(rssiTxt), "%d", (int)v.rssi);

        char snrTxt[8];
        if(v.snr == NBR_SNR_UNKNOWN)
            snprintf(snrTxt, sizeof(snrTxt), "NA");
        else
            snprintf(snrTxt, sizeof(snrTxt), "%d", (int)v.snr);

        char hmTxt[8];
        if(v.hm_snr == NBR_SNR_UNKNOWN)
            snprintf(hmTxt, sizeof(hmTxt), "NA");
        else
            snprintf(hmTxt, sizeof(hmTxt), "%d", (int)v.hm_snr);

        // DIST wie auf der Web-Seite aus der eigenen Position gerechnet,
        // 0/0 = unbekannt (dieselbe Regel wie src/mh_phone.h).
        char distTxt[12];
        bool haveOwnPos = !(meshcom_settings.node_lat == 0.0 && meshcom_settings.node_lon == 0.0);
        if(nbrPosKnown(v.lat, v.lon) && haveOwnPos)
            snprintf(distTxt, sizeof(distTxt), "%.1f", gps.distanceBetween(v.lat, v.lon, nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c), nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c)) / 1000.0);
        else
            snprintf(distTxt, sizeof(distTxt), "NA");

        char latTxt[12], lonTxt[12];
        if(nbrPosKnown(v.lat, v.lon))
        {
            double a = v.lat, o = v.lon;
            snprintf(latTxt, sizeof(latTxt), "%c%06.3f", (a < 0) ? 'S' : 'N', fabs(a));
            snprintf(lonTxt, sizeof(lonTxt), "%c%07.3f", (o < 0) ? 'W' : 'E', fabs(o));
        }
        else
        {
            snprintf(latTxt, sizeof(latTxt), "NA");
            snprintf(lonTxt, sizeof(lonTxt), "NA");
        }

        char altTxt[8];
        if(v.alt == NBR_MH_ALT_UNKNOWN)
            snprintf(altTxt, sizeof(altTxt), "NA");
        else
            snprintf(altTxt, sizeof(altTxt), "%d", (int)v.alt);

        printfdeb("[MH] call=%s %s typ=%s hw=%s mod=%01X/%01X rssi=%sdBm snr=%sdB dist=%skm ncnt=%u age=%umin hm=%sdB role=%c ex=%u nb=%u gw=%c lat=%s lon=%s alt=%sm\n",
                   v.call, ts, nbrPayloadTypeName(v.plt), nbrHardwareName(v.hw),
                   (v.mod >> 4), (v.mod & 0x0f), rssiTxt, snrTxt, distTxt, (unsigned)v.ncnt,
                   (unsigned)v.age_min, hmTxt, v.role ? v.role : '-', (unsigned)v.ex, (unsigned)v.nb,
                   v.gw ? 'Y' : 'N', latTxt, lonTxt, altTxt);
    }
    free(mh_idx);

    return CMD_DONE;
}

static CmdEnd cmdPath(CmdCtx &ctx)
{
    // W4b (Konzept 4.7, Abb. 11): eine Zeile je Absender aus
    // nbrRouteCount()/nbrRouteGet() -- kein Index-Array noetig, der
    // laufende Index geht direkt hinein. "via": bei einer 2-Hop-Zeile die
    // direkten Nachbarn B (schon in entry), bei einem Horizont-Eintrag die
    // Eintrittszeilen A, ergaenzt -- wo billig -- um die B's, ueber die
    // jedes A hereinkommt (dieselbe Logik wie sub_page_path() in
    // web_functions.cpp).
    uint16_t now_min = uptimeMin16();

    int path_total = nbrRouteCount(nbrMatrix, now_min);
    printfdeb("[PATH] rows=%d\n", path_total);

    for(int i = 0; i < path_total; i++)
    {
        NbrRouteView r;
        if(!nbrRouteGet(nbrMatrix, i, now_min, &r))
            continue;

        char via_buf[200] = {0}; // Weg-Text dieser Zeile, kein Zeilen-Array; Stack ist fuer 200 B gut
        int vpos = 0;
        for(int a = nbrMaskNext(r.entry, -1); a >= 0 && vpos >= 0 && vpos < (int)sizeof(via_buf); a = nbrMaskNext(r.entry, a))
        {
            NbrRowView av;
            const char *acall = nbrRowGet(nbrMatrix, a, &av) ? av.call : "?";

            if(r.is_row)
            { // 2-Hop-Zeile: entry IST schon die B-Menge (die direkten Nachbarn)
                vpos += snprintf(via_buf + vpos, sizeof(via_buf) - vpos, "%s%s", (vpos > 0) ? "," : "", acall);
                continue;
            }

            NbrMask viaB = nbrMaskAnd(nbrHearersMask(nbrMatrix, a, now_min), nbrDirectMask(nbrMatrix, now_min));
            if(nbrMaskEmpty(viaB))
            {
                vpos += snprintf(via_buf + vpos, sizeof(via_buf) - vpos, "%s%s", (vpos > 0) ? "," : "", acall);
                continue;
            }
            for(int b = nbrMaskNext(viaB, -1); b >= 0 && vpos >= 0 && vpos < (int)sizeof(via_buf); b = nbrMaskNext(viaB, b))
            {
                NbrRowView bv;
                const char *bcall = nbrRowGet(nbrMatrix, b, &bv) ? bv.call : "?";
                vpos += snprintf(via_buf + vpos, sizeof(via_buf) - vpos, "%s%s>%s", (vpos > 0) ? "," : "", acall, bcall);
            }
        }

        printfdeb("[PATH] call=%s hops=%u g=%c age=%umin via=%s\n", r.call, (unsigned)r.hops, r.gw ? 'Y' : 'N', (unsigned)r.age_min, via_buf);
    }

    return CMD_DONE;
}

static CmdEnd cmdNeighbours(CmdCtx &ctx)
{
    uint16_t now_min = uptimeMin16();

    // Konzept 4.2/4.5: "leer" heisst wirklich noch nichts gehoert, nicht
    // nur ausserhalb des 720-min-Fensters -- Zeile 0 traegt vor der
    // ersten OnRxDone-Ausfuehrung (Lazy Init dort) noch kein Rufzeichen.
    // W2c CONTRACT: Zeile 0 nur noch ueber nbrRowGet() lesen -- das rows-
    // Feld der Matrix ist seit dem Kantenpool-Umbau nicht mehr oeffentlich.
    NbrRowView r0v;
    if(!nbrRowGet(nbrMatrix, 0, &r0v) || r0v.call[0] == 0x00)
    {
        printfdeb("[NBR] empty\n");
        return CMD_DONE;
    }

    // N-22: eigener Static statt Stack -- der Loop-Task hat auf nRF52 nur
    // 4 KB, das Kommando laeuft ausschliesslich dort (Fix 9ce62aa0, frueher
    // an showMHeard() aus mheard_functions.cpp festgemacht, das mit W4b weg ist).
    // 300 statt 200: Zeile 0 mit 20 Hoerern plus Reichweite und Alter
    // liegt ueber 200 Zeichen, snprintf kappte dann stumm (Advisor L1).
    // nbr_buf bleibt static (fest 300 B, skaliert nicht mit NBR_MAX_ROWS).
    // W2c (Orchestrator-Review 2026-09-25, zweite Runde): nbr_rows[]/
    // ex_idx[] sind jetzt bis zu NBR_MAX_ROWS==128 (S3/nRF52) statt
    // vormals <= 21 -- zusammen 256 B, die NICHT permanent im BSS liegen
    // sollen (selten benutztes Kommando). Ein malloc()-Block statt zweier
    // static-Arrays, free() vor jedem Rueckkehrpunkt danach.
    static char nbr_buf[300];
    uint8_t *nbr_scratch = (uint8_t *)malloc(2 * (size_t)NBR_MAX_ROWS);
    if(nbr_scratch == NULL)
    {
        printfdeb("[NBR] not enough memory\n");
        return CMD_DONE;
    }
    uint8_t *nbr_rows = nbr_scratch + 0 * NBR_MAX_ROWS;
    uint8_t *ex_idx = nbr_scratch + 1 * NBR_MAX_ROWS;

    uint8_t nbr_n = 0;
    nbr_rows[nbr_n++] = 0;

    for(int i = 1; i < NBR_MAX_ROWS; i++)
    {
        NbrRowView v;
        if(nbrRowGet(nbrMatrix, i, &v) && nbrFresh(v.last_min, now_min))
            nbr_rows[nbr_n++] = (uint8_t)i;
    }

    int ex_n = nbrExclusive(nbrMatrix, now_min, ex_idx, NBR_MAX_ROWS);

    if(ex_n == -1)
    {
        printfdeb("[NBR] window=%dmin rows=%d now=%d verdict=nothing-heard\n", NBR_WINDOW_MIN, nbr_n, now_min);
    }
    else if(ex_n > 0)
    {
        int vpos = snprintf(nbr_buf, sizeof(nbr_buf), "[NBR] window=%dmin rows=%d now=%d verdict=exclusive:",
                             NBR_WINDOW_MIN, nbr_n, now_min);

        for(int i = 0; i < ex_n && i < NBR_MAX_ROWS && vpos > 0 && vpos < (int)sizeof(nbr_buf); i++)
        {
            NbrRowView ev;
            const char *ecall = nbrRowGet(nbrMatrix, ex_idx[i], &ev) ? ev.call : "?";
            vpos += snprintf(nbr_buf+vpos, sizeof(nbr_buf)-vpos, "%s%s", (i > 0) ? "," : "", ecall);
        }

        printfdeb("%s\n", nbr_buf);
    }
    else
    {
        printfdeb("[NBR] window=%dmin rows=%d now=%d verdict=redundant\n", NBR_WINDOW_MIN, nbr_n, now_min);
    }

    for(int k = 0; k < nbr_n; k++)
    {
        int flen = nbrFormatRow(nbrMatrix, nbr_rows[k], now_min, nbr_buf, sizeof(nbr_buf));
        if(flen > 0)
            printfdeb("[NBR] %s%s\n", nbr_buf, (flen >= (int)sizeof(nbr_buf)) ? " ..." : "");
    }

    free(nbr_scratch);
    return CMD_DONE;
}

// --nbrcheck: Konsistenz Masken <-> Kantenpool (nbrCheck(), nbr_matrix.h),
// unabhaengig von --nbrdebug. 0/0/0/0 heisst konsistent.
static CmdEnd cmdNbrcheck(CmdCtx &ctx)
{
    NbrCheck c;
    nbrCheck(nbrMatrix, &c);
    printfdeb("[NBR] check rows=%u edges=%u mask_extra=%u mask_missing=%u edge_bad=%u edge_dup=%u -> %s\n",
              (unsigned)c.rows, (unsigned)c.edges, (unsigned)c.mask_extra, (unsigned)c.mask_missing,
              (unsigned)c.edge_bad, (unsigned)c.edge_dup,
              (c.mask_extra || c.mask_missing || c.edge_bad || c.edge_dup) ? "INCONSISTENT" : "ok");
    return CMD_DONE;
}

static CmdEnd cmdNbrreset(CmdCtx &ctx)
{
    uint16_t now_min = uptimeMin16();

    nbrReset(nbrMatrix, now_min);

    printfdeb("[NBR] reset\n");

    return CMD_DONE;
}

static CmdEnd cmdSetgrc(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s;", ctx.msg+9);

    int igrc=1;
    String strdec = "";
    
    for(int iset=0;iset<6;iset++)
        meshcom_settings.node_gcb[iset]=0;

    for(int iset=0; iset<(int)strlen(_owner_c); iset++)
    {
        if(_owner_c[iset] == ';')
        {
            meshcom_settings.node_gcb[igrc-1] = strdec.toInt();
            
            // GRP 0...99999
            if(meshcom_settings.node_gcb[igrc-1] < 0 || meshcom_settings.node_gcb[igrc-1] > 99999)
                meshcom_settings.node_gcb[igrc-1] = 0;

            strdec="";

            igrc++;
            if(igrc > 6)
                break;
        }
        else
        {
            strdec.concat(_owner_c[iset]);
        }
    }

    if(ctx.ble)
    {
        ctx.wantInfo = true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdRegex(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+8);

    String strCallSign = _owner_c;
    
    strCallSign.toUpperCase();

    if(checkRegexCall(strCallSign))
    {
        printfdeb("\n%s match\n", strCallSign.c_str());
    }
    else
    {
        printfdeb("\n%s no match\n", strCallSign.c_str());
    }

    return CMD_DONE;
}

extern const CmdRow CMD_ROWS_MESH[] = {
    {"setlog ", cmdSetlog},
    {"msgid", cmdMsgid},
    {"msg", cmdMsg},
    {"via ", cmdVia},
    {"sendhey", cmdSendhey},
    {"sendpos", cmdSendpos},
    {"sendtele", cmdSendtele},
    {"sendtrack", cmdSendtrack},
    {"pingcall ", cmdPingcall},
    {"pingtime ", cmdPingtime},
    {"ping start", cmdPingStart},
    {"ping stop", cmdPingStop},
    {"pingmax max", cmdPingmaxMax},
    {"pingmax ", cmdPingmax},
    {"blockcall ", cmdBlockcall},
    {"blockcall", cmdBlockcall},
    {"mheard", cmdMheard},
    {"mh", cmdMheard},
    {"path", cmdPath},
    {"hey", cmdPath},
    {"neighbours", cmdNeighbours},
    {"nbr", cmdNeighbours},
    {"nbrcheck", cmdNbrcheck},
    {"nbrreset", cmdNbrreset},
    {"setgrc", cmdSetgrc},
    {"regex", cmdRegex},
    {nullptr, nullptr}
};
