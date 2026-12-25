// Console commands: gateway, network console, KISS, App Link, web server, passwords, BLE. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "ble_policy.h"
#include "wifi_start_gate.h"   // wifiSsidMissingBlocksStart()
#include "../phone_gw.h"       // --gwphone

// "--applink on" refusal reason, NULL when it would go through. One text for the console and the web switch
// (setparam "why"), so the web page can say why instead of "Value could not be set."
const char *applinkOnRefusal(void)
{
#if !defined(HAS_APPLINK)
    return "AppLink not available on this board";
#else
    if(!applinkPasswordSet())
        return "AppLink needs a password: set it first (Settings, External Interfaces, or --passwd)";
#if defined(NRF52_SERIES)
    if(bEXTUDP)
        return "RAK: --extudp off first (4 Ethernet sockets)";
#endif
    return NULL;
#endif
}

// APPLINK-STATE-01 (fork issue #4): the AppLink state as the web Info shows it. A cleared password keeps the
// "on" setting (contract state nopw, it resumes once a password is set), so "on" alone read as running.
const char *applinkStateLabel(void)
{
#if !defined(HAS_APPLINK)
    return "off";
#else
    if(!bAPPLINK)
        return "off";
    if(!applinkPasswordSet())
        return "on, stopped: no password";
#if defined(NRF52_SERIES)
    if(bEXTUDP)
        return "on, stopped: ext UDP on";
#endif
    return "on";
#endif
}

#if defined(HAS_APPLINK)
// --applink [on|off] from the phone: the resulting state as one JSON register frame.
static void sendApplinkJson(void)
{
    JsonDocument aldoc;
    aldoc["TYP"] = "AL";
    aldoc["ON"] = bAPPLINK ? 1 : 0;
    aldoc["IP"] = meshcom_settings.node_ip;
    aldoc["PORT"] = APPLINK_PORT;
    aldoc["PW"] = applinkPasswordSet() ? 1 : 0;
    aldoc["SES"] = applinkSessionUp() ? 1 : 0;
    sendBleJsonRegister(aldoc);
}
#endif

// RM GUI: the ONE place that changes node_passwd (console --passwd and the web Remote page). pw must already
// have passed rmPasswordProblemN() (the callers do); nullptr, "" or "none" clears the password (open access).
// Re-keys the net console 2323 and KISS (ESP32), saves the settings. Every change (set or clear) lifts
// the RM receiver lockout (the operator at the node may always unlock it); clearing the password also
// switches remote management off (same statement as --remotemgmt off), persisted by the one save below.
void nodePasswdApply(const char *pw)
{
    if(pw == nullptr || pw[0] == 0x00 || strcmp(pw, "none") == 0)
    {
        memset(meshcom_settings.node_passwd, 0, sizeof(meshcom_settings.node_passwd));
        #if defined(ESP32) && !defined(DISABLE_NET_CONSOLE)
        netConsoleSetPassword("");
        #endif
        #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
        kissSetPassword("");
        #endif
        applinkSetPassword("");
        if(bAPPLINK)
            printfdeb("...AppLink stopped: no password\n");
        printfdeb("...node password cleared: net console open access, remote management, AppLink and KISS auth off\n");
        // D6: KISS auth without a password is never on; clear it here, the save below persists it
        if(bKISSAUTH || (meshcom_settings.node_sset4 & 0x0080))
        {
            bKISSAUTH = false;
            meshcom_settings.node_sset4 &= ~0x0080;
            printfdeb("...KISS auth off: no password\n");
        }
        meshcom_settings.node_rm = 0;
        Serial.printf("[RM];off;passwd_cleared\n");
    }
    else
    {
        snprintf(meshcom_settings.node_passwd, sizeof(meshcom_settings.node_passwd), "%-14.14s", pw);
        #if defined(ESP32) && !defined(DISABLE_NET_CONSOLE)
        netConsoleSetPassword(meshcom_settings.node_passwd);
        #endif
        #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
        kissSetPassword(meshcom_settings.node_passwd);
        #endif
        applinkSetPassword(meshcom_settings.node_passwd);
    }

    rmRuntimeReceiverUnlock();
    save_settings();
}

static CmdEnd cmdBleshort(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        addBLECommandBack((char*)"--bleshort");
    }

    bBLElong=false;
    
    meshcom_settings.node_sset = meshcom_settings.node_sset & 0xF7FF;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, false); // 5 Sekunden
    #endif

    return CMD_DONE;
}

static CmdEnd cmdBlelong(CmdCtx &ctx)
{
    if(ctx.ble)
    {
        addBLECommandBack((char*)"--blelong");
    }

    bBLElong=true;
    
    meshcom_settings.node_sset |= 0x0800;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, false); // 5 Sekunden
    #endif

    return CMD_DONE;
}

static CmdEnd cmdGatewayPos(CmdCtx &ctx)
{
    bGATEWAY_NOPOS=false;
    
    meshcom_settings.node_sset2 = meshcom_settings.node_sset2 & 0xFFFFFEFF;

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

static CmdEnd cmdGatewayNopos(CmdCtx &ctx)
{
    bGATEWAY_NOPOS=true;
    
    meshcom_settings.node_sset2 |= 0x0100;

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

#if INSTRUMENT_ENABLED
// BULK-PR-01 Q4: the lab gateway setter is instrumentation only; a stored LB still resolves.
static CmdEnd cmdGatewayLab(CmdCtx &ctx)
{
    // F1: lab hub for instrumentation. host or IPv4, optional :port.
    char _labhost[sizeof(meshcom_settings.node_gwlab)];
    bool _labip = false;
    uint8_t _labipv[4];
    uint16_t _labport = 0;
    char _labarg[sizeof(meshcom_settings.node_gwlab)];
    snprintf(_labarg, sizeof(_labarg), "%s", ctx.msg+14);

    if(!gwParseLab(_labarg, _labhost, sizeof(_labhost), &_labip, _labipv, &_labport)
       || strlen(ctx.msg+14) >= sizeof(meshcom_settings.node_gwlab))
    {
        printfdeb("\nGateway lab fault <%s> use host, a.b.c.d or host:port\n", ctx.msg+14);
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_gwlab, sizeof(meshcom_settings.node_gwlab), "%s", _labarg);
    snprintf(meshcom_settings.node_gwsrv, sizeof(meshcom_settings.node_gwsrv), "%s", GW_LAB_CODE);

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();

    if(bGATEWAY)
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        printfdeb("Gateway lab %s. ", meshcom_settings.node_gwlab);
        armAutoReboot(5000, true); // 5 Sekunden
        #endif
    }
    return CMD_TAIL;
}
#endif

static CmdEnd cmdGatewaySrv(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+14);

    String strCtry = _owner_c;
    strCtry.toUpperCase();

    char _gwcodes[8][3];
    int _gwn = gwCodes(_gwcodes, 8);
    bool _gwok = false;
    for(int _gi = 0; _gi < _gwn; _gi++)
    {
        if(strCtry == _gwcodes[_gi])
            _gwok = true;
    }

    if(!_gwok)
    {
        char _gwl[24];
        gwCodesList(_gwl, sizeof(_gwl), ',');
        printfdeb("\nGateway-Server fault <%s> please only %s\n", strCtry.c_str(), _gwl);
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_gwsrv, sizeof(meshcom_settings.node_gwsrv), "%s", strCtry.c_str());

    if(ctx.ble)
    {
        ctx.wantNode=true;
    }

    ctx.handled = true;

    save_settings();

    if(bGATEWAY)
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(5000, true); // 5 Sekunden
        #endif
    }
    return CMD_TAIL;
}

#if !defined(DISABLE_NET_CONSOLE)
static CmdEnd cmdNetconsoleOn(CmdCtx &ctx)
{
    char _owner_c[300];

    bNETCONSOLE=true;
    meshcom_settings.node_sset2 |= 0x1000;

    save_settings();
    if(ctx.ble)
        sendNodeSetting();

    snprintf(_owner_c, sizeof(_owner_c), "on (%s port 2323)", meshcom_settings.node_ip);
    printfdeb("...net console %s\n", _owner_c);
    return CMD_DONE;
}

static CmdEnd cmdNetconsoleOff(CmdCtx &ctx)
{
    bNETCONSOLE=false;
    meshcom_settings.node_sset2 = meshcom_settings.node_sset2 & 0xFFFFEFFF;

    save_settings();
    if(ctx.ble)
        sendNodeSetting();

    printfdeb("...net console off\n");
    return CMD_DONE;
}

static CmdEnd cmdNetconsole(CmdCtx &ctx)
{
    char _owner_c[300];

    // show current net console status; return early to prevent match against --tls... handler
    snprintf(_owner_c, sizeof(_owner_c), "on (%s port 2323)", meshcom_settings.node_ip);
    printfdeb("...net console is %s\n", bNETCONSOLE ? _owner_c : "off");
    return CMD_DONE;
}
#endif

#if defined(ESP32) && !defined(DISABLE_KISS_TCP)
static CmdEnd cmdKissOn(CmdCtx &ctx)
{
    bKISS = true;
    meshcom_settings.node_sset4 |= 0x0010;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP on (%s port %d)\n", meshcom_settings.node_ip, KISS_TCP_PORT);
    return CMD_DONE;
}

static CmdEnd cmdKissOff(CmdCtx &ctx)
{
    bKISS = false;
    meshcom_settings.node_sset4 &= ~0x0010;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP off\n");
    return CMD_DONE;
}

static CmdEnd cmdKissTxOn(CmdCtx &ctx)
{
    bKISSTX = true;
    meshcom_settings.node_sset4 |= 0x0020;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP TX on\n");
    return CMD_DONE;
}

static CmdEnd cmdKissTxOff(CmdCtx &ctx)
{
    bKISSTX = false;
    meshcom_settings.node_sset4 &= ~0x0020;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP TX off\n");
    return CMD_DONE;
}

static CmdEnd cmdKissMetaOn(CmdCtx &ctx)
{
    bKISSMETA = true;
    meshcom_settings.node_sset4 |= 0x0040;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP RxMeta on\n");
    return CMD_DONE;
}

static CmdEnd cmdKissMetaOff(CmdCtx &ctx)
{
    bKISSMETA = false;
    meshcom_settings.node_sset4 &= ~0x0040;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP RxMeta off\n");
    return CMD_DONE;
}

static CmdEnd cmdKissAuthOn(CmdCtx &ctx)
{
    // D6: without a node password the auth would not be enforced; refuse instead of a silent "on"
    if(meshcom_settings.node_passwd[0] == 0x00 || meshcom_settings.node_passwd[0] == ' ')
    {
        cmdRefuse("kiss auth on: set the node password first (--passwd)\n");
        return CMD_DONE;
    }
    bKISSAUTH = true;
    meshcom_settings.node_sset4 |= 0x0080;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP auth on\n");
    return CMD_DONE;
}

static CmdEnd cmdKissAuthOff(CmdCtx &ctx)
{
    bKISSAUTH = false;
    meshcom_settings.node_sset4 &= ~0x0080;
    save_settings();
    if(ctx.ble)
        sendNodeSetting();
    printfdeb("...KISS/TCP auth off\n");
    return CMD_DONE;
}

static CmdEnd cmdKiss(CmdCtx &ctx)
{
    printfdeb("...KISS/TCP is %s", bKISS ? "on" : "off");
    if(bKISS)
        printfdeb(" (%s port %d)", meshcom_settings.node_ip, KISS_TCP_PORT);
    printfdeb("  TX:%s  RxMeta:%s  Auth:%s\n", bKISSTX ? "on" : "off", bKISSMETA ? "on" : "off", bKISSAUTH ? "on" : "off");
    {
        // KISS-RATE-01 (P9): admission counters of the TX gate
        uint32_t kAcc = 0, kInt = 0, kBud = 0, kBusy = 0, kRetry = 0, kAir = 0;
        kissRateCounters(&kAcc, &kInt, &kBud, &kBusy, &kRetry, &kAir);
        printfdeb("...KISS TX gate accepted %u / refused: interval %u budget %u busy %u retry %u / airtime used %u ms\n",
                  (unsigned)kAcc, (unsigned)kInt, (unsigned)kBud, (unsigned)kBusy, (unsigned)kRetry, (unsigned)kAir);
    }
    return CMD_DONE;
}
#endif

// AppLink: "applink on"/"applink off" first, the bare form (status) last. The web switch reaches
// this through commandAction("--applink on|off"), so refusals and persistence are the same.
// Boards without AppLink (T114, T-Echo: no WiFi, no Ethernet) answer "not available".
static CmdEnd cmdApplinkOn(CmdCtx &ctx)
{
    const char *_alWhy = applinkOnRefusal();
    #if !defined(HAS_APPLINK)
    printfdeb("...%s\n", _alWhy);
    #else
    if(_alWhy != NULL)
    {
        printfdeb("...%s\n", _alWhy);
    }
    else
    {
        bAPPLINK = true;
        APPLINK_SSET_WORD(meshcom_settings) = applinkSettingWrite(APPLINK_SSET_WORD(meshcom_settings), true);
        save_settings();
        applinkApplySetting();
        if(ctx.ble)
            sendNodeSetting();
        printfdeb("...AppLink on (port 8002)\n");
    }
    if(ctx.ble)
        sendApplinkJson();
    #endif
    return CMD_DONE;
}

static CmdEnd cmdApplinkOff(CmdCtx &ctx)
{
    #if !defined(HAS_APPLINK)
    printfdeb("...AppLink not available on this board\n");
    #else
    // A3: sent over AppLink itself, the session closes below; its JSON reply would wait in the ring for the next owner
    const bool _viaNet = phoneLinkOwnedBy(&g_phoneLink, PL_NET);
    bAPPLINK = false;
    APPLINK_SSET_WORD(meshcom_settings) = applinkSettingWrite(APPLINK_SSET_WORD(meshcom_settings), false);
    save_settings();
    applinkApplySetting();
    if(ctx.ble && !_viaNet)
        sendNodeSetting();
    printfdeb("...AppLink off\n");
    if(ctx.ble && !_viaNet)
        sendApplinkJson();
    #endif
    return CMD_DONE;
}

static CmdEnd cmdApplink(CmdCtx &ctx)
{
    #if !defined(HAS_APPLINK)
    printfdeb("...AppLink not available on this board\n");
    #else
    char _alst[160];
    applinkStatus(_alst, sizeof(_alst));
    printfdeb("...%s\n", _alst);
    if(ctx.ble)
        sendApplinkJson();
    #endif
    return CMD_DONE;
}

static CmdEnd cmdWebserverOn(CmdCtx &ctx)
{
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    ctx.handled = true;
    #else
    #ifndef BOARD_RAK4630
    if(meshcom_settings.node_netmode == 0 && strlen(meshcom_settings.node_ssid) < 3)
    {
        printfdeb("Please set SSID first");
    }
    else
    #endif
    {
        bWEBSERVER=true;
        meshcom_settings.node_sset2 |= 0x0040;    // mask 0x0040

        bWIFIAP=false;
        meshcom_settings.node_sset2 &= ~0x0080;    // mask 0x0080

        if(ctx.ble)
        {
            ctx.wantNode=true;
        }


        save_settings();
    }

    ctx.handled = true;
    #endif
    return CMD_TAIL;
}

static CmdEnd cmdWebpwd(CmdCtx &ctx)
{
    char _owner_c[300];
    String sVar = ctx.msg;

    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    return CMD_DONE;
    #endif
    cmdArgCopyTrim(_owner_c, sizeof(_owner_c), ctx.msg+9);
    sVar = _owner_c;

    sVar.trim();

    if(cmdRefusedNoneSpelling(sVar.c_str(), "webpwd"))
        return CMD_DONE;

    if(sVar == "none")
        sVar = "";

    // CMD-11: refused, not cut: a cut password does not match the one typed at the login. Bytes, not characters.
    if(sVar.length() > sizeof(meshcom_settings.node_webpwd) - 1)
    {
        cmdRefuse("webpwd: longer than %u bytes, not changed\n", (unsigned)(sizeof(meshcom_settings.node_webpwd) - 1));
        if(ctx.ble)
            sendNodeSetting();   // the app shows the stored value again
        return CMD_DONE;
    }

    snprintf(meshcom_settings.node_webpwd, sizeof(meshcom_settings.node_webpwd), "%s", sVar.c_str());
    webAuthReset(); // WEB-AUTH-01: a new web password drops every session and nonce

    if(ctx.ble)
    {
        addBLECommandBack((char*)ctx.msg);
    }

    save_settings();

    // resend SN/SN1 so the app shows the new web password (WSPWD in SN1)
    if(ctx.ble)
    {
        sendNodeSetting();
    }

    return CMD_DONE;
}

static CmdEnd cmdWebtimer0(CmdCtx &ctx)
{
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    return CMD_DONE;
    #endif
    web_timer = 0;

    return CMD_DONE;
}

static CmdEnd cmdPasswd(CmdCtx &ctx)
{
    char _owner_c[300];

    snprintf(_owner_c, sizeof(_owner_c), "%s", ctx.msg+9);

    if(cmdRefusedNoneSpelling(_owner_c, "passwd"))
        return CMD_DONE;

    // RM GUI: strip trailing blanks as every key derivation does, then reject (never truncate) a password
    // that RM would silently ignore: leading blank, longer than 14, non-printable or non-ASCII.
    {
        size_t pwl = strlen(_owner_c);
        while(pwl > 0 && _owner_c[pwl - 1] == ' ')
            _owner_c[--pwl] = 0x00;

        if(strcmp(_owner_c, "none") != 0)
        {
            const RmPasswdProblem pwp = rmPasswordProblemN(_owner_c, pwl);
            if(pwp != RM_PW_OK)
            {
                cmdRefuse("...passwd refused: %s\n", rmPasswordProblemText(pwp));
                return CMD_DONE;
            }
        }
    }

    nodePasswdApply(_owner_c);   // already validated above; "none" clears

    return CMD_DONE;
}

static CmdEnd cmdPasswdShow(CmdCtx &ctx)
{
    // --passwd without argument: show current status (never print the actual password)
    bool hasPasswd = (meshcom_settings.node_passwd[0] != 0x00 && meshcom_settings.node_passwd[0] != ' ');
    printfdeb("...passwd is %s\n", hasPasswd ? "SET" : "EMPTY (open access)");
    return CMD_DONE;
}

#if HAS_PHONE_GW
// --gwphone on|off: relay the server link over the phone. Needs a Bluetooth code.
static CmdEnd cmdGwphoneOn(CmdCtx &ctx)
{
    if(meshcom_settings.bt_code <= 0 || meshcom_settings.bt_code > 999999)
    {
        cmdRefuse("--gwphone on needs a Bluetooth code, set --btcode 999999 first\n");
        return CMD_DONE;
    }
    meshcom_settings.node_gwphone = true;
    save_settings();
    printfdeb("...gateway over the phone on%s\n", bGATEWAY ? "" : " (needs --gateway on)");
    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdGwphoneOff(CmdCtx &ctx)
{
    meshcom_settings.node_gwphone = false;
    save_settings();
    printfdeb("...gateway over the phone off\n");
    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdGwphone(CmdCtx &ctx)
{
    (void)ctx;
    char st[96];
    phoneGwStatusText(st, sizeof(st));
    printfdeb("...gateway over the phone is %s\n", st);
    return CMD_DONE;
}
#endif

static CmdEnd cmdBtcode(CmdCtx &ctx)
{
    int new_bt_code = 0;
    if(!cmdArgInt(ctx.msg+9, &new_bt_code))   // LIVE-HAZ-01: garbage must not read as 0 = security off
    {
        cmdRefuse("Wrong BT Code only >= 100000 and <= 999999\n");
        return CMD_DONE;
    }

    // 000000 disables BLE security — only allowed on an already-authenticated connection
    if(new_bt_code == 0)
    {
        // strtol reads "0abc" or "0x1E240" as 0 too: security off only for an argument of 1..6 zeros
        const char *z = ctx.msg+9;
        while(*z == ' ' || *z == '\t')
            z++;
        const size_t nz = strspn(z, "0");
        const char *ze = z + nz;
        while(*ze == ' ' || *ze == '\t' || *ze == '\r' || *ze == '\n')
            ze++;
        if(nz == 0 || nz > 6 || *ze != 0)
        {
            cmdRefuse("Wrong BT Code only >= 100000 and <= 999999\n");
            return CMD_DONE;
        }

        printfdeb("BT Code reset to 000000 - BLE security disabled\n");

    }
    else if(new_bt_code < 100000 || new_bt_code > 999999)
    {
        cmdRefuse("Wrong BT Code only >= 100000 and <= 999999\n");
        return CMD_DONE;
    }

    meshcom_settings.bt_code = new_bt_code;
#if HAS_PHONE_GW
    phoneGwCodeChanged();   // ends a relay over the phone until the next login
#endif

    save_settings();

    if(ctx.ble)
    {
        ctx.wantInfo=true;
    }

    ctx.handled = true;
    return CMD_TAIL;
}

void cmdTell(const char *fmt, ...)
{
    char buf[120];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    printfdeb("%s", buf);
    cmdRefusePhone(buf);   // the phone half of an answer, refusal or not
}

bool netWayInLeft(bool bleStored, bool wifiGoingOff)
{
    bool wifiStored = false;   // nRF52 has no WiFi and no such setting
    NetWays w = {};
#if defined(NRF52_SERIES)
    (void)wifiGoingOff;
    w.ethernet = true;
    w.ethUp = meshcom_settings.node_hasIPaddress;
    w.service = bWEBSERVER;
#else
    wifiStored = meshcom_settings.node_wifion && !wifiGoingOff;
    #if defined(HAS_ETHERNET)
    w.ethernet = meshcom_settings.node_netmode == 1;
    w.ethUp = meshcom_settings.node_hasIPaddress;
    #endif
    w.wifiSetUp = !wifiSsidMissingBlocksStart(bWIFIAP, meshcom_settings.node_ssid);
    w.service = bWEBSERVER || bNETCONSOLE || bAPPLINK;
#endif
    return netWayLeft(bleStored, wifiStored, w);
}

static CmdEnd cmdBleOn(CmdCtx &ctx)
{
    const bool on = commandMatches(ctx.msg+2, "ble on");
    const bool confirmed = commandMatchesBare(ctx.msg+2, "ble off confirm");
    if(!on && !confirmed && meshcom_settings.node_bleon && !netWayInLeft(false, false))
    {
        cmdRefuse("Bluetooth stays on: no other way in over the network. To switch it off anyway: --ble off confirm\n");
        return CMD_DONE;
    }

    meshcom_settings.node_bleon = on;
    save_settings();
    Serial.printf("[BLE ];bleon;%d\n", on ? 1 : 0);

    // a linked phone still gets these: the link is dropped BLE_OFF_DELAY_MS later
    const unsigned left = on ? 0 : (unsigned)(bleBootLeftMs() / 1000);
    if(left > 0)
        cmdTell("Bluetooth off is stored. It runs %u:%02u min longer, until 5 minutes after the restart.\n", left / 60, left % 60);
    if(confirmed)
        cmdTell("%s", CMD_WAYS_BACK);

#if defined(ESP32)
    esp32SetBleEnabled(on);
#else
    nrf52BleSetEnabled(on);
#endif
    return CMD_DONE;
}

extern const CmdRow CMD_ROWS_SERVICES[] = {
    {"bleshort", cmdBleshort},
    {"blelong", cmdBlelong},
    {"gateway pos", cmdGatewayPos},
    {"gateway nopos", cmdGatewayNopos},
#if INSTRUMENT_ENABLED
    {"gateway lab ", cmdGatewayLab},
#endif
    {"gateway srv ", cmdGatewaySrv},
#if !defined(DISABLE_NET_CONSOLE)
    {"netconsole on", cmdNetconsoleOn},
    {"netconsole off", cmdNetconsoleOff},
    {"netconsole", cmdNetconsole},
#endif
#if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    {"kiss on", cmdKissOn},
    {"kiss off", cmdKissOff},
    {"kiss tx on", cmdKissTxOn},
    {"kiss tx off", cmdKissTxOff},
    {"kiss meta on", cmdKissMetaOn},
    {"kiss meta off", cmdKissMetaOff},
    {"kiss auth on", cmdKissAuthOn},
    {"kiss auth off", cmdKissAuthOff},
    {"kiss", cmdKiss},
#endif
    {"applink on", cmdApplinkOn},
    {"applink off", cmdApplinkOff},
    {"applink", cmdApplink},
    {"webserver on", cmdWebserverOn},
    {"webpwd ", cmdWebpwd},
    {"webtimer 0", cmdWebtimer0},
    {"passwd ", cmdPasswd},
    {"passwd", cmdPasswdShow},
    {"btcode ", cmdBtcode},
#if HAS_PHONE_GW
    {"gwphone on", cmdGwphoneOn},
    {"gwphone off", cmdGwphoneOff},
    {"gwphone", cmdGwphone},
#endif
    {"ble on", cmdBleOn},
    {"ble off", cmdBleOn},
    {nullptr, nullptr}
};
