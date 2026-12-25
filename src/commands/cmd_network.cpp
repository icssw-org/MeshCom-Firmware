// Console commands: WiFi, Ethernet, addresses, Hamnet/Internet choice, EXTUDP. Table and calling rules: cmd_table.h.
#include "cmd_common.h"
#include "ble_policy.h"
#include "ipv4_check.h"   // CMD-06

// CMD-06: the restart armed by cmdOwnNetRebootCheck(), and the last refused address
static unsigned long s_ownNetArmed = 0;
static uint32_t s_ownNetRefusedMs = 0;
static bool s_ownNetRefused = false;

// A new command line may correct a refused address and must get its restart. The web form sends its fields one by one
// without a line, there the 2 s below hold the set together.
void cmdOwnNetNewLine()
{
    s_ownNetRefused = false;
}

// Auto-reboot after a --setown* change once ip/gw/ms are either all set or all empty (the setown* rungs).
static void cmdOwnNetRebootCheck()
{
    // the other addresses of a set with a refused one must not restart the node into a mix of old and new
    if(s_ownNetRefused && (uint32_t)millis() - s_ownNetRefusedMs < 2000)
        return;

    if((strlen(meshcom_settings.node_ownip) >= 7 && strlen(meshcom_settings.node_owngw) >= 7 && strlen(meshcom_settings.node_ownms) >= 7) ||
       (strlen(meshcom_settings.node_ownip) < 7 && strlen(meshcom_settings.node_owngw) < 7 && strlen(meshcom_settings.node_ownms) < 7))
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, true);
        s_ownNetArmed = rebootAuto;
        #endif
    }
}

// CMD-06: copy a trimmed --setownip/gw/ms/dns argument into its field. False (refusal sent): not an IPv4 address,
// "none" or empty; the field stays and no restart for the addresses is pending.
static bool cmdOwnAddrSet(char *dst, size_t dstSize, const char *arg, bool mask, const char *label)
{
    String value = arg;
    value.trim();

    if(!(mask ? ipv4MaskOk(value.c_str()) : ipv4SettingOk(value.c_str())))
    {
        // Also when another command (--setcall) had armed a restart before: it would come up with a mix of old and
        // new addresses. The corrected address arms it again.
        const bool cancel = rebootAuto != 0 && rebootAuto == s_ownNetArmed;
        if(cancel)
            rebootAuto = 0;
        s_ownNetRefused = true;
        s_ownNetRefusedMs = (uint32_t)millis();
        cmdRefuse("%s: not a valid IPv4 %s (a.b.c.d or none), not saved%s. Correct it before the next restart\n", label,
                  mask ? "netmask" : "address", cancel ? ", restart cancelled" : "");
        return false;
    }

#if defined(NRF52_SERIES)
    // the nRF52 Ethernet code takes "0.0.0.0" as a static address: store it as empty
    uint32_t addr = 0;
    if(ipv4Parse(value.c_str(), &addr) && addr == 0)
        value = "";
#endif

    snprintf(dst, dstSize, "%s", value.c_str());
    return true;
}

// Same for --setssid/--setpwd (inline: only referenced outside BOARD_RAK4630, avoids -Wunused-function there).
inline void cmdWifiRebootCheck()
{
    if((strlen(meshcom_settings.node_pwd) > 1 && strlen(meshcom_settings.node_ssid) > 1) ||
       (strlen(meshcom_settings.node_pwd) == 0 && strlen(meshcom_settings.node_ssid) == 0))
    {
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, true);
        #endif
    }
}

// Copy a --setssid/--setpwd argument; "none" clears the field.
inline void cmdWifiCredSet(char *dst, size_t dstSize, const char *arg)
{
    snprintf(dst, dstSize, "%s", arg);

    if(is_equ(dst, "none"))
        memset(dst, 0x00, dstSize);
}

// --sethamnet/--setinet/--setnet: store the mode, echo to the app, save and schedule the reboot (bInfo stays in the rung).
static void cmdSetHamnetOnly(int mode, bool ble, const char *msg_text)
{
    meshcom_settings.node_hamnet_only = mode;

    if(ble)
    {
        addBLECommandBack((char*)msg_text);
    }

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, false);
    #endif
}

static CmdEnd cmdExtudpOn(CmdCtx &ctx)
{
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    #else
    if(!extudp_target_set(meshcom_settings.node_extern))
    {
        cmdRefuse("Please set --extudpip first\n");
    }
    #if defined(NRF52_SERIES)
    else if(bAPPLINK)
    {
        printfdeb("...RAK: --applink off first (4 Ethernet sockets)\n");
    }
    #endif
    else
    {
        // nRF52 opens the socket on request only, otherwise at the 15 minute tick. Not when it is already on: that
        // would close and reopen a working socket.
        if(!bEXTUDP)
            extudpRequestPeerRefresh();

        bEXTUDP=true;

        meshcom_settings.node_sset = meshcom_settings.node_sset | 0x02000;   //

        if(ctx.ble)
        {
            ctx.wantWifi=true;
        }

        save_settings();
    }
    #endif

    ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdExtudpip(CmdCtx &ctx)
{
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    return CMD_DONE;
    #endif
    // EXT-01: "--extudpip" with no argument used to read past the terminator
    // into stale buffer content ("EXT IP 5 t=219029" seen on the bench);
    // an argument-less call clears the field like "none".
    String arg = (strlen(ctx.msg) > 11) ? ctx.msg+11 : "none";
    arg.trim();

    if(cmdRefusedNoneSpelling(arg.c_str(), "extudpip"))
        return CMD_DONE;

    char target[sizeof(meshcom_settings.node_extern)] = {};
    snprintf(target, sizeof(target), "%s", arg.c_str());

    if(is_equ(target, "none"))
    {
        memset(target, 0x00, sizeof(target));
    }
    else
    {
        // #1252: a value that cannot work is refused here, not cut or found out when the socket starts
        #if defined(NRF52_SERIES)
        const bool names = false;   // no resolver
        #else
        const bool names = true;
        #endif
        const char *why = extudp_target_set(arg.c_str()) ? extudp_target_unusable(arg.c_str(), sizeof(target), names) : "write none to clear";
        if(why != nullptr)
        {
            cmdRefuse("extudpip: not changed, %s\n", why);
            return CMD_DONE;
        }

        // EXT-03: no broadcast/multicast target (a 255.255.255.255 was seen in
        // the field: every heard frame went to the whole LAN); own IP as before
        // EXT-04: checked before it is stored, a refused target leaves the working one alone
        ExtudpTargetVerdict tv = extudp_target_check(target, meshcom_settings.node_ip, meshcom_settings.node_subnet);
        if(tv != EXTUDP_TARGET_OK)
        {
            cmdRefuse("EXTERNAL-IP:%s refused - %s\n", target, extudp_target_reason(tv));
            return CMD_DONE;
        }
    }
    memcpy(meshcom_settings.node_extern, target, sizeof(target));

    if(ctx.ble)
    {
        ctx.wantWifi=true;
    }

    save_settings();

    extudpRequestPeerRefresh();   // EXT-PEER-01: socket task re-resolves apip, see extudp_functions.cpp

    ctx.handled = true;
    return CMD_TAIL;
}

// Issues #1183/#1190: user MTU on every board (key node_ethmtu). On RAK it is applied as
// MSS = MTU - 40 on the next listening socket (web_functions.cpp); elsewhere via the netif
// MTU. Unlike --pingmax a bad value is rejected, not reset: a typo must not silently
// change the path MTU. --ethmtu is the old name, kept as an alias with its own offset.
static CmdEnd cmdMtu(CmdCtx &ctx)
{
    int iVar = 0;

    const bool bMtuShort = (commandMatches(ctx.msg+2, "mtu "));
    const char *mtuArg = bMtuShort ? ctx.msg+6 : ctx.msg+9;
    const CmdSetResult res = cmdStoreInt(mtuArg, &meshcom_settings.node_ethmtu, 1280, 1500, &iVar);

    if(res == CMD_SET_NAN) { cmdArgNotNumber(bMtuShort ? "mtu" : "ethmtu", mtuArg); return CMD_DONE; }

    if(res == CMD_SET_RANGE)
    {
        cmdRefuse("mtu %i not between 1280 and 1500, ignored\n", iVar);

        if(ctx.ble)
        {
            addBLECommandBack((char*)ctx.msg);
        }

        return CMD_DONE;
    }

    printfdeb("set mtu to %i (MSS %i)\n", meshcom_settings.node_ethmtu, meshcom_settings.node_ethmtu - 40);

    #if defined(ESP32)
    // NMTU-01: live netifs take it now (new TCP connections); the event hooks
    // re-apply it on the next link-up.
    netif_mtu::applyConfiguredMtu(meshcom_settings.node_ethmtu);
    #endif

    if(ctx.ble)
    {
        ctx.wantNode = true;
    }

    ctx.handled = true;

    save_settings();
    return CMD_TAIL;
}

#if !defined(BOARD_RAK4630)
static CmdEnd cmdSetssid(CmdCtx &ctx)
{
    // max. 32 char
    ctx.msg[10+32]=0x00;

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    if(cmdRefusedNoneSpelling(ctx.msg+10, "setssid"))
        return CMD_DONE;

    cmdWifiCredSet(meshcom_settings.node_ssid, sizeof(meshcom_settings.node_ssid), ctx.msg+10);

    save_settings();

    cmdWifiRebootCheck();

    return CMD_DONE;
}

static CmdEnd cmdSetpwd(CmdCtx &ctx)
{
    // max. 63 char
    ctx.msg[63+9]=0x00;

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    if(cmdRefusedNoneSpelling(ctx.msg+9, "setpwd"))
        return CMD_DONE;

    cmdWifiCredSet(meshcom_settings.node_pwd, sizeof(meshcom_settings.node_pwd), ctx.msg+9);

    save_settings();

    cmdWifiRebootCheck();

    return CMD_DONE;
}
#endif

#if !defined(BOARD_RAK4630) && defined(HAS_ETHERNET)
// --- network or wifi mode ---
static CmdEnd cmdNetmodeWifi(CmdCtx &ctx)
{
        meshcom_settings.node_netmode = 0;

        printfdeb("[CMD] netmode -> WiFi");

        save_settings();

        armAutoReboot(5000, false);

        ctx.handled = true;
    return CMD_TAIL;
}

static CmdEnd cmdNetmodeEth(CmdCtx &ctx)
{
        meshcom_settings.node_netmode = 1;

        printfdeb("[CMD] netmode -> Ethernet");
        //printfdeb("node_netmode=%d\n", meshcom_settings.node_netmode); // solo per debug

        save_settings();

        armAutoReboot(5000, false);

        ctx.handled = true;
    return CMD_TAIL;
}
#endif

#if !defined(BOARD_RAK4630)
static CmdEnd cmdWifiapOn(CmdCtx &ctx)
{
    bWIFIAP=true;
    meshcom_settings.node_sset2  = meshcom_settings.node_sset2 | 0x0080;    // mask 0x0080

    bWEBSERVER=true;
    meshcom_settings.node_sset2  = meshcom_settings.node_sset2 | 0x0040;    // mask 0x0040

    bGATEWAY=false;
    meshcom_settings.node_sset &= ~0x1000;   // mask 0x1000
    heyGatewayChanged();                     // GW-02: neighbours learn HG->H now, same hook as tg_post_gateway

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    ctx.handled = true;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, true); // 5 Sekunden
    #endif
    return CMD_TAIL;
}

static CmdEnd cmdWifiapOff(CmdCtx &ctx)
{
    bWIFIAP=false;
    meshcom_settings.node_sset2 &= ~0x0080;    // mask 0x0080

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    ctx.handled = true;

    save_settings();

    #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    armAutoReboot(5000, false); // 5 Sekunden
    #endif
    return CMD_TAIL;
}
#endif

#if defined(NRF52_NO_ETH)
// The static IP set is read by the W5100S driver only; storing it here would just trigger
// the auto-reboot below. The fields stay as they are so the settings layout is unchanged.
static CmdEnd cmdSetownNoEthernet(CmdCtx &ctx)
{
    printfdeb(NRF52_NO_ETH_MSG);
    return CMD_DONE;
}
#endif

static CmdEnd cmdSetownip(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    if(!cmdOwnAddrSet(meshcom_settings.node_ownip, sizeof(meshcom_settings.node_ownip), ctx.msg+11, false, "setownip"))
        return CMD_DONE;

    save_settings();

    cmdOwnNetRebootCheck();

    return CMD_DONE;
}

static CmdEnd cmdSetowndns(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    if(!cmdOwnAddrSet(meshcom_settings.node_owndns, sizeof(meshcom_settings.node_owndns), ctx.msg+12, false, "setowndns"))
        return CMD_DONE;

    save_settings();

    // Audit-Defekt 2 (Welle 1, Betreiberentscheidung 2026-09-12): --setowndns war das
    // EINZIGE der fuenf setown*-Kommandos ohne diesen Auto-Reboot -- setownip (:3975),
    // setowngw, setownms und setownntp haben ihn alle. Die Pruefung stand nur in einem
    // zweiten, unerreichbaren setowndns-Block weiter unten (commandMatches() ist ein
    // Praefix-Vergleich und kehrt beim ersten Treffer zurueck, der zweite Block lief
    // also nie). Dieser tote Block ist geloescht und die Pruefung hierher geholt, statt
    // die Asymmetrie mit ihm zu entsorgen. Der tote Block trug ausserdem msg_text+11
    // statt +12 -- das haette dem Wert ein Leerzeichen vorangestellt, "setowndns " belegt
    // die Indizes 2..11.
    cmdOwnNetRebootCheck();

    return CMD_DONE;
}

static CmdEnd cmdSetowngw(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    if(!cmdOwnAddrSet(meshcom_settings.node_owngw, sizeof(meshcom_settings.node_owngw), ctx.msg+11, false, "setowngw"))
        return CMD_DONE;

    save_settings();

    cmdOwnNetRebootCheck();

    return CMD_DONE;
}

static CmdEnd cmdSetownms(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    if(!cmdOwnAddrSet(meshcom_settings.node_ownms, sizeof(meshcom_settings.node_ownms), ctx.msg+11, true, "setownms"))
        return CMD_DONE;

    save_settings();

    cmdOwnNetRebootCheck();

    return CMD_DONE;
}

static CmdEnd cmdSetownntp(CmdCtx &ctx)
{
    // max. 40 char
    ctx.msg[50]=0x00;

    snprintf(meshcom_settings.node_ownntp, sizeof(meshcom_settings.node_ownntp), "%s", ctx.msg+12);

    if(ctx.ble)
    {
        ctx.wantWifi = true;
    }

    save_settings();

    cmdOwnNetRebootCheck();

    return CMD_DONE;
}

static CmdEnd cmdSethamnetOn(CmdCtx &ctx)
{
    cmdSetHamnetOnly(1, ctx.ble, ctx.msg);

    ctx.wantInfo=true;

    return CMD_DONE;
}

static CmdEnd cmdSetinetOn(CmdCtx &ctx)
{
    cmdSetHamnetOnly(3, ctx.ble, ctx.msg);

    ctx.wantInfo=true;

    return CMD_DONE;
}

static CmdEnd cmdSetnetAuto(CmdCtx &ctx)
{
    cmdSetHamnetOnly(2, ctx.ble, ctx.msg);

    ctx.wantInfo=true;

    return CMD_DONE;
}

static CmdEnd cmdSetnetInet(CmdCtx &ctx)
{
    cmdSetHamnetOnly(3, ctx.ble, ctx.msg);

    ctx.wantInfo=true;

    return CMD_DONE;
}

static CmdEnd cmdSetnetHamnet(CmdCtx &ctx)
{
    cmdSetHamnetOnly(1, ctx.ble, ctx.msg);

    ctx.wantInfo=true;

    return CMD_DONE;
}

static CmdEnd cmdSetnet(CmdCtx &ctx)
{
    const char *_nsa = ctx.msg + 8;
    while(*_nsa == ' ')
        _nsa++;

    if(*_nsa != 0)
        printfdeb("\n--setnet auto/inet/hamnet\n");
    else
        printfdeb("\nNetwork mode: %s (in use: %s)\n", gwModeText(), gwNetInUse());

    return CMD_DONE;
}

static CmdEnd cmdWifitxpower(CmdCtx &ctx)
{
    int iVar = 0;

    if(!cmdNumber(ctx, "wifitxpower", &iVar))
        return CMD_DONE;

    if(iVar < 2 || iVar > 20)
    {
        cmdRefuse("wifitxpower %i not between 2dBm and max 20 dBm\n", iVar);
    }
    else
    {
        meshcom_settings.node_wifi_power = iVar;

        printfdeb("set wifitxpower to %i dBm\n", iVar);

        save_settings();
        
        #if !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
        armAutoReboot(15000, true); // 15 Sekunden
        #endif
    }

    return CMD_DONE;
}

#if defined(NRF52_SERIES)
//
///////////////////////////////////////////////////////////////////////////
// Field diagnostics for gateway operators. Deliberately NOT part of the
// INSTRUMENT_ENABLED bench surface below: a node in the field has to be
// able to log its UDP / WiFi / Ethernet path without a special build.
//
static CmdEnd cmdEthstat(CmdCtx &ctx)
{
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    #else
    extern void ethStat();
    ethStat();
    #endif
    return CMD_DONE;
}

static CmdEnd cmdUdplogOn(CmdCtx &ctx)
{
    // TM-38 follow-up / TM-39: nRF52 parity for the per-datagram [UDP];rx/tx marker
    #if defined(NRF52_NO_ETH)
    printfdeb(NRF52_NO_ETH_MSG);
    #else
    extern bool bUDPLOG;
    bUDPLOG = (commandMatches(ctx.msg+2, "udplog on"));
    Serial.printf("[UDP];log;%d\n", bUDPLOG ? 1 : 0);
    #endif
    return CMD_DONE;
}
#endif

#if defined(ESP32)
static CmdEnd cmdWifistat(CmdCtx &ctx)
{
    wifiStat();
    return CMD_DONE;
}

static CmdEnd cmdUdpstat(CmdCtx &ctx)
{
    // RX/TX counters of the MeshCom UDP socket
    udpPrintStat();
    return CMD_DONE;
}

static CmdEnd cmdUdplogOn(CmdCtx &ctx)
{
    // one [UDP];rx / [UDP];tx line per datagram
    bUDPLOG = (commandMatches(ctx.msg+2, "udplog on"));
    Serial.printf("[UDP];log;%d\n", bUDPLOG ? 1 : 0);
    return CMD_DONE;
}

static CmdEnd cmdWifiOn(CmdCtx &ctx)
{
    // WIFI-OFF-01: every ESP32 board (HL-01/TD-30: was T-Deck only); shared with the web switch and the T-Deck UI
    const bool on = commandMatches(ctx.msg+2, "wifi on");
    const bool confirmed = commandMatchesBare(ctx.msg+2, "wifi off confirm");
    if(!on && !confirmed && meshcom_settings.node_wifion && !netWayInLeft(meshcom_settings.node_bleon, true))
    {
        cmdRefuse("WiFi stays on: no other way in over the network. To switch it off anyway: --wifi off confirm\n");
        return CMD_DONE;
    }
    if(confirmed)
        cmdTell("%s", CMD_WAYS_BACK);
    esp32SetWifiEnabled(on);
    return CMD_DONE;
}
#endif

extern const CmdRow CMD_ROWS_NETWORK[] = {
    {"extudp on", cmdExtudpOn},
    {"extudpip", cmdExtudpip},
    {"mtu ", cmdMtu},
    {"ethmtu ", cmdMtu},
#if !defined(BOARD_RAK4630)
    {"setssid ", cmdSetssid},
    {"setpwd ", cmdSetpwd},
#endif
#if !defined(BOARD_RAK4630) && defined(HAS_ETHERNET)
    {"netmode wifi", cmdNetmodeWifi},
    {"netmode eth", cmdNetmodeEth},
#endif
#if !defined(BOARD_RAK4630)
    {"wifiap on", cmdWifiapOn},
    {"wifiap off", cmdWifiapOff},
#endif
#if defined(NRF52_NO_ETH)
    {"setownip ", cmdSetownNoEthernet},
    {"setowndns ", cmdSetownNoEthernet},
    {"setowngw ", cmdSetownNoEthernet},
    {"setownms ", cmdSetownNoEthernet},
    {"setownntp ", cmdSetownNoEthernet},
#endif
    {"setownip ", cmdSetownip},
    {"setowndns ", cmdSetowndns},
    {"setowngw ", cmdSetowngw},
    {"setownms ", cmdSetownms},
    {"setownntp ", cmdSetownntp},
    {"sethamnet on", cmdSethamnetOn},
    {"setinet off", cmdSethamnetOn},
    {"setinet on", cmdSetinetOn},
    {"sethamnet off", cmdSetinetOn},
    {"setnet auto", cmdSetnetAuto},
    {"setinet auto", cmdSetnetAuto},
    {"setnet inet", cmdSetnetInet},
    {"setnet hamnet", cmdSetnetHamnet},
    {"setnet", cmdSetnet},
    {"wifitxpower ", cmdWifitxpower},
#if defined(NRF52_SERIES)
    {"ethstat", cmdEthstat},
    {"udplog on", cmdUdplogOn},
    {"udplog off", cmdUdplogOn},
#endif
#if defined(ESP32)
    {"wifistat", cmdWifistat},
    {"udpstat", cmdUdpstat},
    {"udplog on", cmdUdplogOn},
    {"udplog off", cmdUdplogOn},
    {"wifi on", cmdWifiOn},
    {"wifi off", cmdWifiOn},
#endif
    {nullptr, nullptr}
};
