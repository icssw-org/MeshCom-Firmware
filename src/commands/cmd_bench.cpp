// Console commands: heap and power probes, test injection; most of it only in INSTRUMENT builds. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "cmd_net.h"
#if defined(ESP32)
#include <WiFi.h>
#endif


#if INSTRUMENT_ENABLED && defined(ESP32)
//
///////////////////////////////////////////////////////////////////////////
///////////////////////////////////////////////////////////////////////////
// TEMPORARY measurement commands -- see src/instrument.h. Removed together
// with the rest of the scaffolding before the upstream PR.
//
// Order matters: commandMatches() takes a word and what follows a space, so "heap " (tagged form)
// must be tested before the bare "heap".
// --autest [status|jump <+Nd|+Nh|+Nm|0>|release YYYY-MM-DD HH:MM|off]: install schedule bench hook (fw_update_net.cpp).
// RAM only, cleared by a reboot. Moves the clock of the schedule evaluation only and injects a candidate release;
// no install, no download, no reboot. "autest " before the bare "autest" (prefix match).
static CmdEnd cmdAutest(CmdCtx &ctx)
{
    fwNetAutest(ctx.msg + 9);
    return CMD_DONE;
}

static CmdEnd cmdAutestShow(CmdCtx &ctx)
{
    fwNetAutest("");
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED
// --heapmarks: replay every [HMARK] boot/task heap mark kept since boot, then a fresh "now" mark. Before "heap".
static CmdEnd cmdHeapmarks(CmdCtx &ctx)
{
    instrument_heapmark_dump();
    instrument_heapmark("now");
    return CMD_DONE;
}

// --heaplog <s>: [INSTR-HEAP] every s seconds (0 = off). Before "heap" on purpose.
static CmdEnd cmdHeaplog(CmdCtx &ctx)
{
    instrument_heaplog_set((uint32_t)atoi(ctx.msg + 10));
    printfdeb("[INSTR-HEAP];heaplog;set;%u\n", (unsigned)atoi(ctx.msg + 10));
    return CMD_DONE;
}

// --heapeat <kb>: hold <kb> KB of internal heap in 256 B chunks (0 = free). Before "heap" (prefix match).
static CmdEnd cmdHeapeat(CmdCtx &ctx)
{
    instrument_heapeat((uint32_t)atoi(ctx.msg + 10));
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && defined(ESP32)
// --heaptrace mark <name>: marker line in the serial allocation trace (needs INSTR_HEAPTRACE build). Before "heap".
static CmdEnd cmdHeaptrace(CmdCtx &ctx)
{
    const char *a = ctx.msg + 11;
    while (*a == ' ')
        a++;
    if (!instrument_heaptrace_enabled())
        Serial.printf("[HT];unavailable\n"); // INSTRUMENT build without INSTR_HEAPTRACE
    else if (strncmp(a, "mark", 4) == 0 && (a[4] == '\0' || a[4] == ' '))
    {
        a += 4;
        while (*a == ' ')
            a++;
        instrument_heaptrace_mark(*a ? a : "mark");
        Serial.printf("[HT];mark;ok\n");
    }
    else
        Serial.printf("[HT];usage;--heaptrace mark <name>\n");
    return CMD_DONE;
}

// --heapwatch on|off|dump|clear: live internal-RAM allocation table (needs INSTR_HEAPWATCH build). Before "heap" (prefix match).
static CmdEnd cmdHeapwatch(CmdCtx &ctx)
{
    instrument_heapwatch(ctx.msg + 11);
    return CMD_DONE;
}

// --heapgap: map of free internal blocks and the bytes between them. Before "heap" (prefix match).
static CmdEnd cmdHeapgap(CmdCtx &ctx)
{
    instrument_heapgap();
    return CMD_DONE;
}

// --heapstep on [bytes]|off: [INSTR-STEP] each time internal free crosses a step (default 5120 B).
static CmdEnd cmdHeapstep(CmdCtx &ctx)
{
    instrument_heapstep(ctx.msg + 10);
    return CMD_DONE;
}

// --heapsites live|all: [INSTR-SITE] per allocation call site (needs INSTR_HEAPWATCH build).
static CmdEnd cmdHeapsites(CmdCtx &ctx)
{
    instrument_heapsites(ctx.msg + 11);
    return CMD_DONE;
}

// --heapowners [reset]: [INSTR-OWN] per owner (BLE, wifi, tcpip, loop, AU, TLS, ...): live, peak, range.
static CmdEnd cmdHeapowners(CmdCtx &ctx)
{
    instrument_heapowners(ctx.msg + 12);
    return CMD_DONE;
}

// --heapmap: [INSTR-MAP] every tracked internal block and the holes between them, by address.
static CmdEnd cmdHeapmap(CmdCtx &ctx)
{
    instrument_heapmap();
    return CMD_DONE;
}

// --heapprobe list|<id>|all: run one function and print its internal-RAM use ([INSTR-PROBE]).
static CmdEnd cmdHeapprobe(CmdCtx &ctx)
{
    instrument_heapprobe(ctx.msg + 11);
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED
// --wifips none|min|max: esp_wifi_set_ps(), prints [INSTR-WIFIPS]
static CmdEnd cmdWifips(CmdCtx &ctx)
{
    instrument_wifips(ctx.msg + 9);
    return CMD_DONE;
}

static CmdEnd cmdHeap(CmdCtx &ctx)
{
    instrument_report_heap(ctx.msg + 7);
    return CMD_DONE;
}

static CmdEnd cmdHeapShow(CmdCtx &ctx)
{
    instrument_report_heap("-");
    return CMD_DONE;
}

// --battprobe [n]: raw ADC capture of the switched Heltec battery divider (n cycles, 1..10),
// see battProbeRun() in batt_function_old.cpp. Runs synchronously (~7.5 s per cycle).
static CmdEnd cmdBattprobe(CmdCtx &ctx)
{
    #if defined(USE_NEW_BATT)
    printfdeb("[BATTPROBE]|unsupported\n");
    #else
    int bpCycles = atoi(ctx.msg + 11);   // "--battprobe" is 11 chars; atoi skips the blank, 0/garbage -> clamped to 1
    battProbeRun(bpCycles);
    #endif
    return CMD_DONE;
}

// --airgap on|off: RAM-only bench instrument (plan 0.5). While set,
// OnRxDone() drops every frame at the radio boundary and doTX() refuses
// to transmit -- see src/instrument.h. Never persisted, so a reboot
// always clears it. Order matters: "airgap on"/"airgap off" must be
// tested before the bare "airgap" (commandMatches() takes a word and what follows a space).
// --cetsrc: INSTRUMENT bench probe for CET-RESTAMP-01 (#1340). Prints the restamp time sources side by
// side; on a node with NTP and a GPS fix, ntp_ms - gps_ms is the uncorrected NMEA latency (bench
// calibration of GPS_NMEA_LATENCY_MS). Read-only.
static CmdEnd cmdCetsrc(CmdCtx &ctx)
{
    uint64_t nMs = 0, gMs = 0;
    bool nOk = false, gOk = false;
    #if !(defined(NRF52_SERIES) && !(defined(HAS_NRF_ETH) && HAS_NRF_ETH))
    extern NtpAsync timeClient;
    nOk = timeClient.nowUtcMs(&nMs);
    #endif
    #if defined(ENABLE_GPS) || defined(ENABLE_RAK_GPS)
    gOk = gpsNowUtcMs(&gMs);
    #endif
    // seconds and ms separately: newlib-nano on nRF52 cannot format 64-bit values
    Serial.printf("[CET];src;ntp_ok;%d;ntp;%lu.%03lu;gps_ok;%d;gps;%lu.%03lu;diff_ms;%ld;lat_ms;%lu\n",
                  (int)nOk, (unsigned long)(nMs / 1000u), (unsigned long)(nMs % 1000u),
                  (int)gOk, (unsigned long)(gMs / 1000u), (unsigned long)(gMs % 1000u),
                  (nOk && gOk) ? (long)((int64_t)(nMs - gMs)) : 0L, (unsigned long)GPS_NMEA_LATENCY_MS);
    return CMD_DONE;
}

static CmdEnd cmdAirgapOn(CmdCtx &ctx)
{
    bAirgap = true;
    Serial.printf("[AIRGAP];on\n");
    return CMD_DONE;
}

static CmdEnd cmdAirgapOff(CmdCtx &ctx)
{
    bAirgap = false;
    Serial.printf("[AIRGAP];off\n");
    return CMD_DONE;
}

static CmdEnd cmdAirgap(CmdCtx &ctx)
{
    Serial.printf("[AIRGAP];%s\n", bAirgap ? "on" : "off");
    return CMD_DONE;
}

// --- UI test hooks (T-Deck) and message injection -----------------------
// --injectmsg <dst> <text>: enqueue a text message as if received via LoRa
// --injectpos <call> <lat> <lon>   (decimal degrees, negative = S / W)
// T-Deck: station onto the map; every other display board: position page
// on the OLED via the same deferred-display path a LoRa frame takes.
static CmdEnd cmdInjectpos(CmdCtx &ctx)
{
    char call[16] = {0};
    double lat = 0.0, lon = 0.0;
    char latText[24] = {0}, lonText[24] = {0};
    if(sscanf(ctx.msg+12, "%15s %23s %23s", call, latText, lonText) == 3 && scanNum(latText, &lat) == 1 && scanNum(lonText, &lon) == 1)
    {
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        // same two calls as a received POSITION frame (lora_functions.cpp),
        // so the injected station also reaches the POS table and, with
        // --persistsd on, /pos.dat -- the TD-15 bench seeds it this way.
        tdeck_add_pos_point(String(call), fabs(lat), lat < 0 ? 'S' : 'N', fabs(lon), lon < 0 ? 'W' : 'E');
        tdeck_add_to_pos_view(String(call), fabs(lat), lat < 0 ? 'S' : 'N', fabs(lon), lon < 0 ? 'W' : 'E', 0);
        Serial.printf("[INJECTPOS];ok;%s;%.5f;%.5f\n", call, lat, lon);
        #else
        inject_position(call, lat, lon, -60, 6);
        #endif
    }
    else
        Serial.println("[INJECTPOS];err;usage");
    return CMD_DONE;
}

// --btn click|double|triple|long : drive the OneButton handlers (OLED pages)
static CmdEnd cmdBtn(CmdCtx &ctx)
{
    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    const char *what = ctx.msg + 6;
    if(strncmp(what, "click", 5) == 0)       { singleClick(); Serial.println("[BTN];click"); }
    else if(strncmp(what, "double", 6) == 0) { doubleClick(); Serial.println("[BTN];double"); }
    else if(strncmp(what, "triple", 6) == 0) { tripleClick(); Serial.println("[BTN];triple"); }
    else Serial.println("[BTN];err;usage (click|double|triple)");   // long = deepsleep, not for the bench
    #else
    Serial.println("[BTN];err;no button on this board");
    #endif
    return CMD_DONE;
}

static CmdEnd cmdOledstat(CmdCtx &ctx)
{
    oledStat();
    return CMD_DONE;
}

// --udphold [status | outage on|off]: server outage hold ring (bench, RAM only)
static CmdEnd cmdUdphold(CmdCtx &ctx)
{
    udpHoldBenchCommand(ctx.msg+2+7);
    return CMD_DONE;
}

// CLK-01 W0: display-clock lag instrumentation, RAM only.
// --clockstat prints one [CLOCK];stat line; --timesrc all|cet|none gates the clock sources;
// --oledshot / --tdshot print the screen as base64 on the serial line. Nothing is transmitted.
static CmdEnd cmdClockstat(CmdCtx &ctx)
{
    clockInstrCmdClockstat();
    return CMD_DONE;
}

static CmdEnd cmdTimesrc(CmdCtx &ctx)
{
    clockInstrCmdTimesrc(ctx.msg+2+7);
    return CMD_DONE;
}

static CmdEnd cmdOledshot(CmdCtx &ctx)
{
    clockInstrCmdOledshot();
    return CMD_DONE;
}

static CmdEnd cmdTdshot(CmdCtx &ctx)
{
    clockInstrCmdTdshot();
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
// DISP-PAT-01: --tdpattern <0..4> [bl <1..16>] | off  full-screen contrast test pattern, nothing is transmitted.
static CmdEnd cmdTdpattern(CmdCtx &ctx)
{
    tdeck_pattern_cmd(ctx.msg+2+9);    // "tdpattern" is 9 chars
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && MC_HAS_U8G2
// --oledtext [-10] [-t<s>] <utf8 text>: show test text on the OLED, nothing is transmitted.
// Same fold (Latin-1) and fonts as the message display; 6x10 by default, -10 = 10x20, wrapped.
// Held <s> seconds (default 60, max 600), then the normal pages resume. A leading "-10"/"-t.."
// is an option, never text. Shoot it with tools/bench/oled_screenshot.py.
static CmdEnd cmdOledtext(CmdCtx &ctx)
{
    const char *p = ctx.msg + 10;       // "--oledtext" is 10 chars
    int oFont = 0, oHold = 60;
    for(;;)
    {
        while(*p == ' ') p++;
        if(strncmp(p, "-10", 3) == 0 && (p[3] == ' ' || p[3] == 0x00)) { oFont = 1; p += 3; }
        else if(strncmp(p, "-t", 2) == 0 && p[2] >= '0' && p[2] <= '9') { oHold = atoi(p + 2); p += 2; while(*p >= '0' && *p <= '9') p++; }
        else break;
    }
    char otext[170] = {0};
    snprintf(otext, sizeof(otext), "%s", p);
    size_t ol = strlen(otext);
    while(ol > 0 && (otext[ol-1] == '\n' || otext[ol-1] == '\r')) otext[--ol] = 0;
    int orc = oledTextTest(otext, oFont, oHold);
    Serial.printf("[OLEDTEXT];%s;font;%s;hold_s;%d\n", orc == 0 ? "ok" : (orc == 1 ? "no display" : "usage: --oledtext [-10] [-t<s>] <text>"),
                  oFont ? "10x20" : "6x10", oHold);
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && defined(NRF52_SERIES)
static CmdEnd cmdEthdropHw(CmdCtx &ctx)
{
    // ETH-06 bench hook: force the W5100S hardware-reset recovery path (DB0AIS 2026-11-14)
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    #else
    extern void ethDrop(bool forceHwReset);
    ethDrop(true);
    #endif
    return CMD_DONE;
}

static CmdEnd cmdEthdrop(CmdCtx &ctx)
{
    // TM-35 bench hook: run the firmware's recovery path (resetDHCP), timed
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    #else
    extern void ethDrop(bool forceHwReset);
    ethDrop(false);
    #endif
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && defined(ESP32)
static CmdEnd cmdWifidrop(CmdCtx &ctx)
{
    // TM-34 bench hook: driver-side disconnect + re-select, no config change
    wifiDrop();
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED
static CmdEnd cmdOledlogOn(CmdCtx &ctx)
{
    bOledLog = true;
    Serial.println("[OLED];log;1");
    return CMD_DONE;
}

static CmdEnd cmdOledlogOff(CmdCtx &ctx)
{
    bOledLog = false;
    Serial.println("[OLED];log;0");
    return CMD_DONE;
}

static CmdEnd cmdInjectmsg(CmdCtx &ctx)
{
    char dst[32] = {0};
    const char *p = ctx.msg + 12;
    while(*p == ' ') p++;
    unsigned int di = 0;
    while(*p && *p != ' ' && di < sizeof(dst) - 1) dst[di++] = *p++;
    while(*p == ' ') p++;
    char text[220] = {0};
    snprintf(text, sizeof(text), "%s", p);
    size_t tl = strlen(text);
    while(tl > 0 && (text[tl-1] == '\n' || text[tl-1] == '\r')) text[--tl] = 0;
    inject_text_message(dst, text, NULL, -60, 8);
    return CMD_DONE;
}

static CmdEnd cmdInjectraw(CmdCtx &ctx)
{
    // TM-06(a): feeds hex through the REAL RX path (OnRxDone -> decodeAPRS
    // -> dedup/mheard/relay/display), unlike --injectmsg above. Markers:
    // [INJ];raw;err;<reason> immediately on a bad command, or
    // [INJ];raw;len;<bytes>;res;<decodeAPRS-return> once actually drained
    // (see test_inject_service() in lora_functions.cpp).
    test_inject_raw(ctx.msg + 12);
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && (defined(ESP32) || defined(BOARD_RAK4630))
// RX-DEAF-01/02 bench: --rxlatch sets is_receiving once, as a TX-gate IRQ-poll hit does
// (esp32_main.cpp TX gate) or the nRF52 OnHeaderDetect() ISR latch (RX-DEAF-02); --rxlatch state only reads it. Both run in the loop task, like checkRX().
static CmdEnd cmdRxlatchState(CmdCtx &ctx)
{
    Serial.printf("[INJ];rxlatch;state;%u\n", (unsigned)(bool)is_receiving);
    return CMD_DONE;
}

static CmdEnd cmdRxlatch(CmdCtx &ctx)
{
    const bool was = is_receiving;
    is_receiving = true;
    Serial.printf("[INJ];rxlatch;set;was;%u\n", (unsigned)was);
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED
static CmdEnd cmdInjecttempnanOn(CmdCtx &ctx)
{
    // POS-NAN-01 bench: the temperature fed into PositionToAPRS() becomes NaN (RAM only)
    const bool on = commandMatches(ctx.msg+2, "injecttempnan on");
    test_inject_tempnan_set(on);
    Serial.printf("[INJ];tempnan;%u\n", (unsigned)on);
    return CMD_DONE;
}

static CmdEnd cmdInject(CmdCtx &ctx)
{
    // G9-HN bench (INSTRUMENT builds only, RAM only): "rxdrop <CALL>|off",
    // "fakegw <CALL>|off", "g9alias on|off". Calls are matched exactly (uppercase).
    if(!test_inject_command(ctx.msg+9))
        Serial.println("[INJ];inject;err;usage");
    return CMD_DONE;
}

static CmdEnd cmdLoratx(CmdCtx &ctx)
{
    // TM-06(b): non-blocking TX burst -- n frames (cap 20) at ms intervals
    // (floor 100) into the normal TX ring, for LoRa SPI/TX bench work.
    int n = 0, ms = 0;
    if(sscanf(ctx.msg+9, "%d %d", &n, &ms) == 2)
        test_inject_loratx(n, ms);
    else
        Serial.println("[INJ];loratx;err;usage");
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
static CmdEnd cmdTouch(CmdCtx &ctx)
{
    // --touch tap <x> <y> [ms] | --touch down <x> <y> | --touch up
    char subcmd[8] = {0};
    int  x = 0, y = 0, ms = 0;
    const int nf = sscanf(ctx.msg+8, "%7s %d %d %d", subcmd, &x, &y, &ms);   // LIVE-HAZ-01: subcmd alone, or with x y
    if((nf == 1 && strcmp(subcmd, "up") == 0) || nf >= 3)   // tap/down need coordinates
        tdeck_touch_inject(subcmd, x, y, ms);
    else
        Serial.println("[TOUCH];err;usage");
    return CMD_DONE;
}

static CmdEnd cmdUistat(CmdCtx &ctx)
{
    tdeck_dbg_uistat();
    return CMD_DONE;
}

static CmdEnd cmdTabList(CmdCtx &ctx)
{
    tdeck_dbg_tab_list();
    return CMD_DONE;
}

static CmdEnd cmdTab(CmdCtx &ctx)
{
    int idx = -1;
    if(!cmdArgInt(ctx.msg+6, &idx))
        idx = -1;
    tdeck_dbg_tab(idx);
    return CMD_DONE;
}

static CmdEnd cmdKey(CmdCtx &ctx)
{
    // --key <text>   inject keyboard characters (\n = Enter, \b = Backspace)
    tdeck_dbg_key(ctx.msg+6);
    return CMD_DONE;
}

static CmdEnd cmdBalledges(CmdCtx &ctx)
{
    tdeck_dbg_balledges(strstr(ctx.msg, "reset") != NULL);
    return CMD_DONE;
}

static CmdEnd cmdBall(CmdCtx &ctx)
{
    // --ball <up|down|left|right|click> <n>
    char dir[8] = {0};
    int n = 0;
    if(sscanf(ctx.msg+7, "%7s %d", dir, &n) == 2)
        tdeck_dbg_ball(dir, n);
    else
        Serial.println("[BALL];err;usage");
    return CMD_DONE;
}

static CmdEnd cmdScroll(CmdCtx &ctx)
{
    // --scroll <tab> <dy>   dy > 0 scrolls down, < 0 up
    int tab = 0, dy = 0;
    if(sscanf(ctx.msg+9, "%d %d", &tab, &dy) == 2)
        tdeck_dbg_scroll(tab, dy);
    else
        Serial.println("[SCROLL];err;usage");
    return CMD_DONE;
}

static CmdEnd cmdFramedump(CmdCtx &ctx)
{
    tdeck_dbg_framedump_arm(true);   // dumps at the next full-screen flush
    tdeck_dbg_invalidate();
    return CMD_DONE;
}

static CmdEnd cmdBlink(CmdCtx &ctx)
{
    int n = 10;
    if(!cmdArgInt(ctx.msg+8, &n))
        n = 10;
    tdeck_dbg_blink(n);
    return CMD_DONE;
}

static CmdEnd cmdDisptest(CmdCtx &ctx)
{
    // TM-41: --disptest [full|invert|colors|square|circle|triangle] [stride]
    char phase[16] = {0};
    int stride = 0;
    if(sscanf(ctx.msg+10, "%15s %d", phase, &stride) < 2)   // LIVE-HAZ-01
        stride = 0;
    tdeck_dbg_disptest(phase, stride);
    return CMD_DONE;
}

static CmdEnd cmdMapzoomIn(CmdCtx &ctx)
{
    tdeck_dbg_mapzoom(1);
    return CMD_DONE;
}

static CmdEnd cmdMapzoomOut(CmdCtx &ctx)
{
    tdeck_dbg_mapzoom(-1);
    return CMD_DONE;
}

static CmdEnd cmdReflush(CmdCtx &ctx)
{
    tdeck_dbg_reflush();
    return CMD_DONE;
}

static CmdEnd cmdInvalidate(CmdCtx &ctx)
{
    tdeck_dbg_invalidate();
    return CMD_DONE;
}

static CmdEnd cmdSdtest(CmdCtx &ctx)
{
    unsigned long t0 = millis();
    bool ex = SD.exists("/mc_probe_does_not_exist");
    Serial.printf("[SDTEST];exists;%d;t_ms;%lu\n", ex ? 1 : 0, (unsigned long)(millis() - t0));
    return CMD_DONE;
}

static CmdEnd cmdAudiodbg(CmdCtx &ctx)
{
    int iAudNew = 0;
    if(cmdArgInt(ctx.msg+11, &iAudNew))   // LIVE-HAZ-01: not a number -> mode unchanged
        audio_dbg_mode = iAudNew;
    Serial.printf("[AUDIO];dbg;mode;%d\n", audio_dbg_mode);
    return CMD_DONE;
}

static CmdEnd cmdTftState(CmdCtx &ctx)
{
    tdeck_dbg_tft(2);
    return CMD_DONE;
}

static CmdEnd cmdScreencrc(CmdCtx &ctx)
{
    tdeck_dbg_screencrc();
    return CMD_DONE;
}

static CmdEnd cmdPlaytone(CmdCtx &ctx)
{
    char what[64] = {0};
    snprintf(what, sizeof(what), "%s", ctx.msg+11);
    size_t wl = strlen(what);
    while(wl > 0 && (what[wl-1] == '\n' || what[wl-1] == '\r' || what[wl-1] == ' ')) what[--wl] = 0;
    audio_play_tone(what);
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED
static CmdEnd cmdInstreset(CmdCtx &ctx)
{
    instrument_reset();
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED && ((defined(ESP32) && !defined(DISABLE_NET_CONSOLE)) || defined(NRF52_SERIES))
// DISABLE_NET_CONSOLE (E22_XML): kein WiFi-Include-Pfad und kein RAM-Budget
// fuer den Bench-Hook -- der Block entfaellt dort komplett.
//
// nRF52 was added 2026-09-11: `bench_srvip` already linked there
// (udp_functions.cpp is in the nRF52 build filter) but nothing read it, so
// the board could only ever talk to a real MeshCom server -- it has no DNS
// resolver on the Ethernet path and every branch of NrfETH::startUDP()
// assigns a hardcoded literal. Without this the UDP-1990 golden captures
// of the test plan's steps H6/H7 cannot be driven on RAK4631 at all.
// The override is RAM-only on both platforms and must therefore be applied
// in place, never across a reboot.
static CmdEnd cmdSrvip(CmdCtx &ctx)
{
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    return CMD_DONE;
    #endif
    // TM-31 bench hook: MeshCom server override (0.0.0.0 clears), RAM only,
    // takes effect at the next startMeshComUDP() (--reboot or WiFi restart).
    extern IPAddress bench_srvip;
    #if defined(NRF52_SERIES)
    extern void nrfEthRestartUDP();
    #endif
    IPAddress ip;
    if(ip.fromString(ctx.msg+8))
    {
        bench_srvip = ip;
        // Octets, not ip.toString(): the nRF52 IPAddress (RAK13800_W5100S)
        // has no toString(). The rendered text is identical on both
        // platforms, so the console line stays byte-for-byte what it was.
        Serial.printf("[SRVIP];%i.%i.%i.%i;set\n", ip[0], ip[1], ip[2], ip[3]);
        // Re-run the UDP bring-up now so the override takes effect without a
        // reboot (the override lives in RAM only). Keyed on the driver state,
        // not on hasIPaddress: after the boot retry gave up, a driver-side
        // reconnect is never harvested (TM-34 F3 blind window, seen live
        // 2026-08-29: got_ip at 53 s, no startMeshComUDP() until the 5-min
        // restart) -- this hook doubles as the manual harvest for the bench.
        #if defined(ESP32)
        if(WiFi.status() == WL_CONNECTED)
        {
            extern WiFiUDP Udp;
            Udp.stop();
            startMeshComUDP();
        }
        else
            Serial.println("[SRVIP];note;WiFi not connected, applies at the next bring-up");
        #else
        // nRF52: apply now, exactly as the ESP32 branch does. The override
        // lives in RAM only, so "use --reboot" -- the first shape of this
        // hook -- destroyed the value before startUDP() could read it, and
        // the node went on talking to the hardcoded server. Re-entering
        // startUDP() from here is safe: it is public, and its normal
        // caller initethDHCP() runs in the same loop task that dispatches
        // this command.
        nrfEthRestartUDP();
        #endif
    }
    else
        Serial.println("[SRVIP];err;usage --srvip a.b.c.d");
    return CMD_DONE;
}
#endif

#if INSTRUMENT_ENABLED
static CmdEnd cmdNtpsync(CmdCtx &ctx)
{
    // NTP-01 bench hook: trigger an immediate NtpAsync refresh outside
    // the normal 15-min caller cadence (esp32_main.cpp / nrf52_main.cpp
    // both force requestNow() every 15 min, see docs/ntp-timing.md).
    // Shared across both platforms: exactly one `timeClient` global is
    // linked per build -- udp_functions.cpp on ESP32, nrf_eth.cpp on
    // nRF52, both guarded by their own #ifdef -- so a plain extern
    // resolves either way, same as bench_srvip above resolves only on
    // ESP32. The class is non-blocking by design (src/ntp_async.h): this
    // command only triggers the request, the outcome (ok/timeout/
    // txfail/kod) prints asynchronously off the [NTP];... markers
    // NtpAsync::loop()/tryConsume() already emit -- see
    // tools/bench/experiments/ntpsync.py, which parses exactly those.
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    return CMD_DONE;
    #endif
    extern NtpAsync timeClient;

    if(!meshcom_settings.node_hasIPaddress)
    {
        Serial.println("[NTPSYNC];err;no IP address");
    }
    else if(timeClient.isPending())
    {
        // requestNow() only rewrites _nextDueMs -- while a request is
        // already in flight that has no effect until its own <=2.5s
        // timeout (ntp_async.h::isPending() doc comment). Report it
        // instead of silently doing nothing.
        Serial.println("[NTPSYNC];busy;request already in flight");
    }
    else
    {
        timeClient.requestNow();
        // NTP-01 Nachtrag (Bench-Regression): mit GPS-Fix pumpt der
        // 15-min-Block in esp32_main.cpp nicht -- ein Pump hier feuert
        // den Send sofort, danach haelt dort (!posinfo_fix ||
        // isPending()) den Block offen, bis ok/timeout gemeldet ist.
        timeClient.loop();
        Serial.println("[NTPSYNC];requested");
    }

    return CMD_DONE;
}

static CmdEnd cmdFlashpoke(CmdCtx &ctx)
{
    // TM-32 bench hook: write a raw (possibly out-of-range) radio value to
    // the settings and save -- the next boot must report [FLASH]...sanitized.
    char field[16] = {0};
    float fval = 0;
    char valText[24] = {0};
    if(sscanf(ctx.msg+12, "%15s %23s", field, valText) == 2 && scanNum(valText, &fval) == 1)
    {
        bool ok = true;
        if(strcmp(field, "sf") == 0) meshcom_settings.node_sf = (int)fval;
        else if(strcmp(field, "cr") == 0) meshcom_settings.node_cr = (int)fval;
        else if(strcmp(field, "bw") == 0) meshcom_settings.node_bw = fval;
        else if(strcmp(field, "power") == 0) meshcom_settings.node_power = (int)fval;
        else if(strcmp(field, "freq") == 0) meshcom_settings.node_freq = fval;
        else if(strcmp(field, "country") == 0) meshcom_settings.node_country = (int)fval;
        else ok = false;
        if(ok)
        {
            save_settings();
            Serial.printf("[FLASHPOKE];%s;%g;saved\n", field, (double)fval);
        }
        else
            Serial.println("[FLASHPOKE];err;unknown field (sf|cr|bw|power|freq|country)");
    }
    else
        Serial.println("[FLASHPOKE];err;usage --flashpoke <field> <value>");
    return CMD_DONE;
}

static CmdEnd cmdInstr(CmdCtx &ctx)
{
    instrument_report_heap("instr");
    instrument_report_heapwifi();
    instrument_report_timing();
    instrument_report_gui();
    return CMD_DONE;
}
#endif

extern const CmdRow CMD_ROWS_BENCH[] = {
#if INSTRUMENT_ENABLED && defined(ESP32)
    {"autest ", cmdAutest},
    {"autest", cmdAutestShow},
#endif
#if INSTRUMENT_ENABLED
    {"heapmarks", cmdHeapmarks},
    {"heaplog ", cmdHeaplog},
    {"heapeat ", cmdHeapeat},
#endif
#if INSTRUMENT_ENABLED && defined(ESP32)
    {"heaptrace", cmdHeaptrace},
    {"heapwatch", cmdHeapwatch},
    {"heapgap", cmdHeapgap},
    {"heapstep", cmdHeapstep},
    {"heapsites", cmdHeapsites},
    {"heapowners", cmdHeapowners},
    {"heapmap", cmdHeapmap},
    {"heapprobe", cmdHeapprobe},
#endif
#if INSTRUMENT_ENABLED
    {"wifips ", cmdWifips},
    {"heap ", cmdHeap},
    {"heap", cmdHeapShow},
    {"battprobe", cmdBattprobe},
    {"cetsrc", cmdCetsrc},
    {"airgap on", cmdAirgapOn},
    {"airgap off", cmdAirgapOff},
    {"airgap", cmdAirgap},
    {"injectpos ", cmdInjectpos},
    {"btn ", cmdBtn},
    {"oledstat", cmdOledstat},
    {"udphold", cmdUdphold},
    {"clockstat", cmdClockstat},
    {"timesrc", cmdTimesrc},
    {"oledshot", cmdOledshot},
    {"tdshot", cmdTdshot},
#endif
#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
    {"tdpattern", cmdTdpattern},
#endif
#if INSTRUMENT_ENABLED && MC_HAS_U8G2
    {"oledtext", cmdOledtext},
#endif
#if INSTRUMENT_ENABLED && defined(NRF52_SERIES)
    {"ethdrop hw", cmdEthdropHw},
    {"ethdrop", cmdEthdrop},
#endif
#if INSTRUMENT_ENABLED && defined(ESP32)
    {"wifidrop", cmdWifidrop},
#endif
#if INSTRUMENT_ENABLED
    {"oledlog on", cmdOledlogOn},
    {"oledlog off", cmdOledlogOff},
    {"injectmsg ", cmdInjectmsg},
    {"injectraw ", cmdInjectraw},
#endif
#if INSTRUMENT_ENABLED && (defined(ESP32) || defined(BOARD_RAK4630))
    {"rxlatch state", cmdRxlatchState},
    {"rxlatch", cmdRxlatch},
#endif
#if INSTRUMENT_ENABLED
    {"injecttempnan on", cmdInjecttempnanOn},
    {"injecttempnan off", cmdInjecttempnanOn},
    {"inject ", cmdInject},
    {"loratx ", cmdLoratx},
#endif
#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
    {"touch ", cmdTouch},
    {"uistat", cmdUistat},
    {"tab list", cmdTabList},
    {"tab ", cmdTab},
    {"key ", cmdKey},
    {"balledges", cmdBalledges},
    {"ball ", cmdBall},
    {"scroll ", cmdScroll},
    {"framedump", cmdFramedump},
    {"blink ", cmdBlink},
    {"disptest", cmdDisptest},
    {"mapzoom in", cmdMapzoomIn},
    {"mapzoom out", cmdMapzoomOut},
    {"reflush", cmdReflush},
    {"invalidate", cmdInvalidate},
    {"sdtest", cmdSdtest},
    {"audiodbg ", cmdAudiodbg},
    {"tft state", cmdTftState},
    {"screencrc", cmdScreencrc},
    {"playtone ", cmdPlaytone},
#endif
#if INSTRUMENT_ENABLED
    {"instreset", cmdInstreset},
#endif
#if INSTRUMENT_ENABLED && ((defined(ESP32) && !defined(DISABLE_NET_CONSOLE)) || defined(NRF52_SERIES))
    {"srvip ", cmdSrvip},
#endif
#if INSTRUMENT_ENABLED
    {"ntpsync", cmdNtpsync},
    {"flashpoke ", cmdFlashpoke},
    {"instr", cmdInstr},
#endif
    {nullptr, nullptr}
};
