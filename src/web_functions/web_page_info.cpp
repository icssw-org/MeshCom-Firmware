#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"
#include "../phone_gw_core.h"   // HAS_PHONE_GW
#include "ble_policy.h"
#include "gps_functions.h"   // nodeAltNow()
#include "alt_qnh.h"   // ALT_UNSET, altKnown()
#include "tbeam1w_pa_cap.h"   // TBEAM1W-PWR-02: T-Beam 1W power text; lost in the page split (7eee254d)
#include "pos_precision.h"   // WEB-UI-02 D2: precision name and rounding
#include "pos_values.h"   // POSFRAME-BUILDER: posValsToKw
#include "aprs_is_format.h"   // MCFW-WX1: aprsIsWxCall (the WX call as the reports use it)
#include "fw_expiry_runtime.h"   // IDEE-08 firmware-age row
#include "lowpower_profile.h"   // MC_LP_SUPPORTED, lowpowerActive()
#include "esp32/pa_control.h"   // paHasRxBypass()
#include <fw_schedule.h>   // install plan defaults (FWSCHED_*)

/**
 * ###########################################################################################################################
 * resolves the NTP server the node actually uses (WEB-01): own override if set, else the same
 * default selection udp_functions.cpp:1495-1536 applies when connecting. No clean read-only
 * extern exposes that resolved choice, so the selection is duplicated here (read-only mirror).
 */
static String getEffectiveNtpServer()
{
    // nRF52 STATIC-IP node: the path uses the configured node_ownip and the legacy rule for the
    // stored mode 0 (44er -> Hamnet); gwEffectiveMode keeps this status equal to that path.
    bool staticLegacy = false;
    const char *webNtpIpText = meshcom_settings.node_ip;
#if defined(NRF52_SERIES)
    if (ethIsStaticConfigured())
    {
        staticLegacy = true;
        webNtpIpText = meshcom_settings.node_ownip;
    }
#endif
    IPAddress webNtpIp;
    webNtpIp.fromString(webNtpIpText);
    uint8_t ownIp[4] = {webNtpIp[0], webNtpIp[1], webNtpIp[2], webNtpIp[3]};
    const uint8_t netMode = gwEffectiveMode((uint8_t)meshcom_settings.node_hamnet_only, ownIp, staticLegacy);

    // nRF52 has no DNS resolver: an own NTP host name is ignored there (gwResolve sets ownntp_ignored)
#if defined(NRF52_SERIES)
    const bool hasResolver = false;
#else
    const bool hasResolver = true;
#endif

    GwTarget t;
    if (!gwResolveNode(meshcom_settings.node_gwsrv, netMode, ownIp,
                       meshcom_settings.node_ownntp, hasResolver, &t))
        return String("n/a");

    // own NTP in effect (IPv4 literal, or host name where a resolver exists)
    if (strlen(meshcom_settings.node_ownntp) >= 7 && !t.ownntp_ignored)
    {
        if (t.ntp_host != NULL)
            return String(t.ntp_host);
        char obuf[20];
        snprintf(obuf, sizeof(obuf), "%u.%u.%u.%u", t.ntp_ip[0], t.ntp_ip[1], t.ntp_ip[2], t.ntp_ip[3]);
        return String(obuf);
    }

    String def;
    if (t.ntp_host != NULL)
    {
        def = String(t.ntp_host) + " (default)";
    }
    else
    {
        char buf[32];
        snprintf(buf, sizeof(buf), "%u.%u.%u.%u (default)", t.ntp_ip[0], t.ntp_ip[1], t.ntp_ip[2], t.ntp_ip[3]);
        def = String(buf);
    }
    if (t.ownntp_ignored)
        def += " (own NTP ignored)";
    return def;
}

// LED-08: charge LED text for the info page: the stored console value, plus the RM override while one
// is active ("auto (RM on)"), as in --info.
static const char *webChargeLedText()
{
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
    const char *stored = bCHARGE_LED ? "auto" : "off";
    if (!chargeLedOverrideActive())
        return stored;
    static char txt[24];
    snprintf(txt, sizeof(txt), "%s (RM %s)", stored, chargeLedModeName(chargeLedEffective()));
    return txt;
#else
    return "off";
#endif
}

// WEB-UI-02 wave 2 (C): the info page mirrors the setup values in the setup card order, one table row per card,
// one "Label: value<br>" line per setting. The two helpers keep the ~40 on/off lines to one call each; the
// label is the setup switch label verbatim (lint scripts read infoOnOff("<Label>", ...)).
// detail (optional, escaped here) is printed in brackets behind the state.
static void infoOnOff(const char *label, bool on, const char *detail = NULL)
{
    web_client.printf("%s: %s", label, on ? "on" : "off");
    if (detail != NULL && detail[0])
        web_client.printf(" (%s)", htmlEscape(String(detail)).c_str());
    web_client.print("<br>");
}

// "Label: text<br>" with the text escaped; an empty text reads "none"
static void infoText(const char *label, const char *text)
{
    web_client.printf("%s: %s<br>", label, (text != NULL && text[0]) ? htmlEscape(String(text)).c_str() : "none");
}

/**
 * ###########################################################################################################################
 * delivers the info-page to be injected into the scaffold
 */
void sub_page_info()
{
    _create_meshcom_subheader("Node Information");
    web_client.println("<div id=\"content_inner\">");


    web_client.println("<table class=\"table mw-600\">");
    web_client.println("<thead><tr class=\"font-bold\"><td>Item</td><td>Value</td></tr></thead>");

    // ---- Firmware and battery ----
    web_client.printf("<tr><td>Firmware</td><td>Meshcom %-4.4s%s<br>(build: %s / %s)<br>(flash-version %i)<br>Start Date: %s</td></tr>\n", SOURCE_VERSION, SOURCE_VERSION_WEB_SUB, __DATE__, __TIME__, meshcom_settings.node_fversion, meshcom_settings.node_update);
    // Hardware stays its own row: scrapers (e.g. OTA flash scripts) read "Hardware</td><td>NAME" to refuse a wrong-board OTA
    web_client.printf("<tr><td>Hardware</td><td>%s</td></tr>\n", nbrHardwareName(BOARD_HARDWARE));
    // BAT-01: global_batt==0.0 is the established "no reading" convention (grounded pin, or
    // the ADC-path no-battery detection in batt_functions.cpp) -- same check the on-device
    // displays already use, see loop_functions.cpp.
    {   // BAT-04: charge state appended inside the same cell; BCS_UNKNOWN leaves the HTML unchanged
        const BattChargeInfo bci = global_batt_charge;
        char bcsText[40];
        bcsText[0] = '\0';
        // A charger that reports "no battery" (AXP2101 on the T-Beam) means USB power, even when the ADC reads the
        // 5 V rail ("5.205V (100%), no battery" instead of "USB (no battery)" as on the Heltec).
        const bool usbOnly = (global_batt == 0.0) || (bci.state == BCS_NO_BATT);
        if (bci.state != BCS_UNKNOWN && bci.state != BCS_NO_BATT) battChargeFormat(bcsText, sizeof(bcsText), bci);
        if (usbOnly) {
            web_client.print("<tr><td>Battery</td><td>USB (no battery)");
        } else {
            web_client.printf("<tr><td>Battery</td><td>%.3fV (%d%%)", global_batt / 1000.0, global_proz);
        }
        if (bcsText[0]) web_client.printf(", %s", bcsText);
        web_client.print("</td></tr>\n");
    }

    // ---- Station ----
    web_client.print("<tr><td>Station</td><td>");
    infoText("Call", meshcom_settings.node_call);
    infoOnOff("Via", bVIA, meshcom_settings.node_via);   // switch and call in one line
    web_client.printf("Country: %s<br>", getCountry(meshcom_settings.node_country).c_str());
    #if defined(BOARD_TBEAM_1W)
    {
        char _ptxt[96];   // TBEAM1W-PWR-02: setting, effective setting, estimated output
        tbeam1wPowerText(_ptxt, sizeof(_ptxt), getPower(), tbeam1wCurrentCap(), tbeam1wCapBatteryBand());
        web_client.printf("TX Power: %s<br>", _ptxt);
    }
    #else
    web_client.printf("TX Power: %i dBm (%.2f mW)<br>", getPower(), 1000 * powf(10, ((float)getPower() - 30) / 10));
    #endif
    web_client.printf("LoRa: %.4f MHz, BW %.0f kHz, SF %i, CR %i<br>", getFreq(), getBW(), getSF(), getCR());
    web_client.printf("Max Hop: text %i, position %i<br>", meshcom_settings.max_hop_text, meshcom_settings.max_hop_pos);
    web_client.print("</td></tr>\n");

    // ---- Mesh and gateway ----
    web_client.print("<tr><td>Mesh and gateway</td><td>");
    infoOnOff("Mesh", bMESH);
    { // GW-LINK: switch and MeshCom server path (Internet/Hamnet) with the answer state in one line
        char gwl[96];
        gwLinkFormat(gwl, sizeof(gwl), bGATEWAY, meshcom_settings.node_hasIPaddress, millis());
        infoOnOff("Gateway", bGATEWAY, bGATEWAY ? gwl : NULL);
        #if HAS_PHONE_GW
        infoOnOff("Gateway over the phone", meshcom_settings.node_gwphone);
        #endif
    }
    // Neighbourhood: console-only --nbr* flags, no setup switch, but the relay-decision state
    web_client.printf("NBR: debug %s, relay %s, sym %s<br>", (bNBRDEBUG ? "on" : "off"), (bNBRCANCEL ? "on" : (bNBRRELAY ? "count" : "off")), (bNBRSYM ? "on" : "off"));
    web_client.print("</td></tr>\n");

    // ---- Time ----
    web_client.print("<tr><td>Time</td><td>");
    web_client.printf("UTC Offset: %.1f [%s]<br>", meshcom_settings.node_utcoff, cTimeSource);
    // TZ-01: escaped, see sub_page_setup(); an unparsable value (config import) is flagged
    web_client.printf("Timezone: %s%s<br>",
        meshcom_settings.node_tz[0] ? htmlEscape(String(meshcom_settings.node_tz)).c_str() : "none",
        (meshcom_settings.node_tz[0] && !tzActiveAbbrev()) ? " (invalid, ignored)" : "");
    #if defined ENABLE_RTC
    if (bRTCON)
        web_client.printf("RTC UTC Date/Time: %s<br>", getStringRTCNow().c_str());
    #endif
    web_client.print("</td></tr>\n");

    // ---- Display and power ----
    web_client.print("<tr><td>Display and power</td><td>");
    web_client.printf("Max voltage: %.2f V<br>", meshcom_settings.node_maxv);
    infoOnOff("Voltage", bDisplayVolt);
    infoOnOff("Display", !bDisplayOff);
    infoOnOff("Message wake", bMsgWake);   // T114-DARK-01 (#1314)
    { // LED-08: outside the battery branch (USB-powered nodes too); labels equal the setup switch labels (info_switch_lint)
        const LedFitted ledHw = ledFittedNow();
        web_client.printf("Board LED: %s<br>", !ledHw.board ? "not fitted" : !bUSER_BOARD_LED ? "off" : boardLedPinUsable() ? boardLedModeName(boardLedModeGet()) : (boardLedModeGet() == BOARD_LED_MODE_STEADY ? "steady (pin busy)" : "flash (pin busy)"));   // as --info, WEB-LED-01
        web_client.printf("Charge LED: %s<br>", ledHw.charge ? webChargeLedText() : "not fitted");
    }
    #if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
    infoOnOff("Low battery sleep", meshcom_settings.node_lowbattsleep == 1);   // TBEAM1W-UVLO-01
    #endif
    #if MC_LP_SUPPORTED
    infoText("Low power", lpStatus(lowpowerActive(), MC_LP_CPU_FIXED, MC_LP_TWO_PLLS, lowpowerCpuMhz()));   // --lowpower, as --info
    if(lowpowerKeptReason()[0])
        infoText("Low-power hint", lowpowerKeptReason());   // what holds the light sleep off
    #endif
    if(paHasRxBypass())
        infoOnOff("Receive amplifier", meshcom_settings.node_rxamp);
    web_client.print("</td></tr>\n");

    // IDEE-08: firmware age, a row only when the firmware is expired or has fewer than 30 days left
    {
        const char *fwBanner = fwExpiryBannerText();
        if (fwBanner != nullptr)
            web_client.printf("<tr id=\"fwage_tr\"><td>Firmware age</td><td><b>%s</b></td></tr>\n", fwBanner);
    }

    // ---- Firmware update (the au_* row; ids and fixed lines as before, the page JS fills the rest from GET /austatus) ----
#if defined(ESP32)
    { // AU web GUI: the fixed lines come from here, the message and the action button are filled by the page JS from GET /austatus
        const char *auChan = meshcom_settings.node_updchan ? "dev" : "prod";
        web_client.printf("<tr id=\"au_tr\"><td>Firmware update</td><td id=\"au_row\" data-bleguard=\"%d\">mode %s, channel %s<br>env %s, running %s",
            AU_BLE_PAUSE ? 1 : 0, // AU-31: forced pause (BLE guard) exists: classic ESP32 only; mcau.js shows the phone hint there
            meshcom_settings.node_autoupd == 2 ? "auto (notify only)" : "notify", auChan,
            MC_ENV_NAME[0] ? MC_ENV_NAME : "(unknown)", MC_BUILD_TAG[0] ? MC_BUILD_TAG : "local");
        if (meshcom_settings.node_autoupd == 2) // no plan on notify, same rule as the Setup card
        {   // install plan of the Firmware update card: weekday replaces the delay (src/fw_schedule.h)
            static const char *const dayName[] = {"", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"};
            const int pDay = (meshcom_settings.node_auday >= 1 && meshcom_settings.node_auday <= 7) ? meshcom_settings.node_auday : 0;
            const int pDelay = (meshcom_settings.node_audelay >= 0 && meshcom_settings.node_audelay <= FWSCHED_DELAY_MAX) ? meshcom_settings.node_audelay : FWSCHED_DELAY_DEFAULT;
            const int pTm = (meshcom_settings.node_autime >= 0 && meshcom_settings.node_autime <= 1439) ? meshcom_settings.node_autime : FWSCHED_TIME_DEFAULT;
            if (pDay)
                web_client.printf("<br>plan: %s %02d:%02d", dayName[pDay], pTm / 60, pTm % 60);
            else
                web_client.printf("<br>plan: %d days after release, %02d:%02d", pDelay, pTm / 60, pTm % 60);
        }
        web_client.print("<div id=\"au_msg\"></div><div id=\"au_sched\"></div><div id=\"au_err\"></div><div id=\"au_hint\"></div><button type=\"button\" id=\"au_btn\" disabled>Check now</button></td></tr>\n");
    }
#endif

    // ---- Remote Admin ----
    web_client.print("<tr><td>Remote Admin</td><td>");
    { // RM-07 (#1189): label equals the setup switch label (info_switch_lint); counters as in --info, no passwd, no tag
        const RmStats &rm = g_rmStats;
        unsigned long rmRej = (unsigned long)rm.rej_format + rm.rej_tag + rm.rej_replay + rm.rej_blocked +
                              rm.rej_rate + rm.rej_lockout + rm.rej_disabled;
        char rmc[40];
        snprintf(rmc, sizeof(rmc), "ok=%lu rej=%lu", (unsigned long)rm.ok, rmRej);
        infoOnOff("Remote management", meshcom_settings.node_rm == 1, rmc);
        infoOnOff("RM strict security", meshcom_settings.node_rmstrict == 1);   // BF-01
    }
    web_client.print("</td></tr>\n");

    // ---- IP network (config and runtime state) ----
    web_client.print("<tr><td>IP network</td><td>");
    #if defined(HAS_ETHERNET)
    infoOnOff("Ethernet Mode", meshcom_settings.node_netmode == 1);
    #endif
    #ifndef BOARD_RAK4630
    if (!meshcom_settings.node_wifion)
        web_client.print("WiFi: switched off<br>");   // WIFI-OFF-01, seen over Ethernet
    else if (meshcom_settings.node_netmode == 0)
    {
        if (bWIFIAP)
            web_client.printf("WiFi: access point %s<br>", htmlEscape(String(cBLEName)).c_str());
        else
            // WEB-02: BSSID shows which AP the node associated with when several APs share the same SSID (mesh sets)
            web_client.printf("WiFi: %s (BSSID %s), RSSI %i, power %i dBm<br>", htmlEscape(String(meshcom_settings.node_ssid)).c_str(), WiFi.BSSIDstr().c_str(), WiFi.RSSI(), WiFi.getTxPower()/4);
    }
    #endif
    web_client.printf("IP address: %s<br>", meshcom_settings.node_hasIPaddress ? htmlEscape(String(meshcom_settings.node_ip)).c_str() : "none");
    if (meshcom_settings.node_hasIPaddress)
    {
        web_client.printf("Subnet: %s<br>", htmlEscape(String(meshcom_settings.node_subnet)).c_str());
        if (!bWIFIAP)
            web_client.printf("Gateway address: %s, DNS: %s, NTP: %s<br>", htmlEscape(String(meshcom_settings.node_gw)).c_str(), htmlEscape(String(meshcom_settings.node_dns)).c_str(), htmlEscape(getEffectiveNtpServer()).c_str());
    }
    // NMTU-01 / #1190: configured MTU and the MSS derived from it (all boards); WEB-UI-02: in IP network as on setup
    web_client.printf("MTU: %i (MSS %i)<br>", (int)meshcom_settings.node_ethmtu, (int)meshcom_settings.node_ethmtu - 40);
    infoText("Bluetooth", bleStateText(meshcom_settings.node_bleon, bleRadioRunning()));
    infoOnOff("External UDP", bEXTUDP, meshcom_settings.node_extern);   // switch and peer IP in one line
    #if defined(HAS_APPLINK)
    web_client.printf("App Link: %s<br>", applinkStateLabel());   // APPLINK-STATE-01
    #endif
    #if !defined(BOARD_RAK4630) && !defined(DISABLE_NET_CONSOLE)
    infoOnOff("Net Console", bNETCONSOLE);
    #endif
    web_client.print("</td></tr>\n");

    // ---- KISS ----
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    web_client.print("<tr><td>KISS</td><td>");
    infoOnOff("KISS/TCP", bKISS);
    // security: flag transmit-enabled KISS clients with no HMAC auth gate
    web_client.printf("KISS TX: %s%s<br>", (bKISSTX ? "on" : "off"), (bKISSTX && bKISS && !bKISSAUTH) ? " (!)" : "");
    infoOnOff("KISS RxMeta", bKISSMETA);
    infoOnOff("KISS Auth", bKISSAUTH);
    web_client.print("</td></tr>\n");
    #endif

    // ---- Position frame (the card of the same name on the Position page; POS-CFG-01 w5: the former "Position" and "APRS"
    // rows and the INA226 transmit switch live here; the position is the value that goes out, rounded by the precision of D2) ----
    web_client.print("<tr><td>Position frame</td><td>");
    {
        const int pre = (meshcom_settings.node_pospre >= 0 && meshcom_settings.node_pospre < POSPRE_COUNT) ? meshcom_settings.node_pospre : 0;
        const double slat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
        const double slon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);
        if (altKnown(nodeAltNow()))
            web_client.printf("Latitude / Longitude: %.4f / %.4f, altitude %i m<br>", slat, slon, nodeAltNow());
        else
            web_client.printf("Latitude / Longitude: %.4f / %.4f, altitude not set<br>", slat, slon);
        web_client.printf("Position precision: %s", posPrecisionName(pre));
        if (pre != POSPRE_EXACT)
            web_client.printf(" (goes out as %.4f / %.4f)", posPrecisionRound(slat, pre), posPrecisionRound(slon, pre));
        web_client.print("<br>");
    }
    #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    infoOnOff("GPS", bGPSON);
    #endif
    infoOnOff("Track", bDisplayTrack);
    infoText("Operator Name", meshcom_settings.node_name);
    infoText("APRS Comment", meshcom_settings.node_atxt);
    {   // the two symbol characters are free input: escaped, "none" while unset
        char sym[2] = {0, 0};
        sym[0] = meshcom_settings.node_symid;
        const String symId = sym[0] ? htmlEscape(String(sym)) : String("none");
        sym[0] = meshcom_settings.node_symcd;
        const String symCd = sym[0] ? htmlEscape(String(sym)) : String("none");
        web_client.printf("Symbol table / symbol: %s %s<br>", symId.c_str(), symCd.c_str());
    }
    #if defined (ENABLE_INA226)
    infoOnOff("INA226 transmit", meshcom_settings.node_inatx);   // moved from Sensors: it sets the tag family of this frame
    #endif
    {   // APRS-TXT-03: only while the beacon drops the comment and/or name (as --info)
        char ptxt[80];
        if (posTextInfoLine(ptxt, sizeof(ptxt), POS_TEXT_BUDGET) > 0)
            web_client.printf("%s<br>", htmlEscape(String(ptxt)).c_str());
    }
    {   // D5: the frame the next beacon would carry (dry run, nothing is sent or recorded)
        char dropped[40];
        dropped[0] = '\0';
        const String pf = buildOwnPositionPayload(true, dropped, sizeof(dropped));
        web_client.print("Frame: ");
        if (pf.length() == 0)
            web_client.print("none (no position set)");
        else
            web_client.printf("<span style=\"overflow-wrap:anywhere\">%s</span><br>%u bytes", htmlEscape(pf).c_str(), (unsigned)pf.length());
        if (dropped[0])
            web_client.printf("<br>dropped: %s", htmlEscape(String(dropped)).c_str());
    }
    web_client.print("</td></tr>\n");

    // ---- APRS-IS weather (MCFW-WX1, ESP32): the passcode is never shown, only whether it is set ----
    #if defined(ESP32)
    {
        char wxc[16];
        const bool callOk = aprsIsWxCall(wxc, sizeof(wxc), meshcom_settings.node_aprswxcall, meshcom_settings.node_call);
        web_client.print("<tr><td>APRS-IS weather</td><td>");
        infoOnOff("Weather reports", meshcom_settings.node_aprswx != 0);
        web_client.printf("Report interval: %i min<br>", meshcom_settings.node_aprswxint);
        infoText("WX call", callOk ? wxc : "");
        web_client.printf("Server: %s:%i<br>", htmlEscape(String(meshcom_settings.node_aprsisserver)).c_str(), meshcom_settings.node_aprsisport);
        web_client.printf("Passcode: %s<br>", meshcom_settings.node_aprsispass[0] ? "set" : "not set");
        web_client.print("</td></tr>\n");
    }
    #endif

    // ---- Telemetry ----
    web_client.print("<tr><td>Telemetry</td><td>");
    infoText("PARM", meshcom_settings.node_parm);
    infoText("UNIT", meshcom_settings.node_unit);
    infoText("VALUES", memcmp(meshcom_settings.node_values, "T:", 2) == 0 ? "" : meshcom_settings.node_values);   // "T:" is a SOFTSER leftover, not sent
    web_client.printf("Interval: %i min<br>", meshcom_settings.node_parm_time);
    {   // POS-CFG-01 w3 --uvtag; a board without the LTR390 driver can switch it but never sends /S=
        const char *uvNote = NULL;
        #if !defined(ENABLE_LTR390)
        uvNote = "no UV sensor in this build";
        #endif
        infoOnOff("UV index tag (/S=)", meshcom_settings.node_uvtag, uvNote);
    }
    infoOnOff("Keep battery, altitude, neighbours", meshcom_settings.node_posparmk);   // POS-PARM-01 --posparmkeep
    {   // POSFRAME-BUILDER --posvalues
        char pvkw[POS_VALS_KW_MAX];
        const bool pvuse = posValsInUse(meshcom_settings.node_posvals);   // the one rule; a corrupt value is the classic frame
        posValsToKw(pvuse ? meshcom_settings.node_posvals : "", pvkw, sizeof(pvkw));   // "-" reads "none" like the console
        infoText("Position values", !pvuse ? "classic frame" : (pvkw[0] ? pvkw : "none"));
    }
    web_client.print("</td></tr>\n");
    {   // D5: what the next telemetry beacon would carry
        char tf[200];
        web_client.print("<tr><td>Telemetry frame</td><td>");
        tf[0] = '\0';
        if (!telemetryPreview(tf, sizeof(tf)))
            web_client.print("off");
        else if (tf[0] == '\0')
            web_client.print("nothing due now");
        else
            web_client.printf("<span style=\"overflow-wrap:anywhere\">%s</span><br>%u bytes", htmlEscape(String(tf)).c_str(), (unsigned)strlen(tf));
        web_client.print("</td></tr>\n");
    }

    // ---- Sensors, one line per sensor (switch and detail together) ----
    web_client.print("<tr><td>Sensors</td><td>");
    // alphabetical, as the setup Sensors card (WEB-UI-02)
    #if defined(ENABLE_AHT20)
    infoOnOff("AHT20", bAHT20ON);
    #endif
    #if defined(ENABLE_WIND)
    {
        char wnd[96];
        char swm[12] = "-", swg[12] = "-";
        float fwm = 0.0f, fwg = 0.0f;
        if(bWINDON)
        {
            if(wxMeanGet(&wx_wind_mean, &fwm)) snprintf(swm, sizeof(swm), "%.1f", fwm);
            if(wxGustGet(&wx_wind_gust, &fwg)) snprintf(swg, sizeof(swg), "%.1f", fwg);
        }
        snprintf(wnd, sizeof(wnd), "%.2f km/h per Hz, now %.1f km/h, mean %s, gust %s", meshcom_settings.node_wind_cal, wx_wind_last_kmh, swm, swg);
        infoOnOff("Anemometer", bWINDON, bWINDON ? wnd : NULL);
    }
    #endif
    #if defined(ENABLE_BMX280)
    infoOnOff("BME280", bBMEON);
    infoOnOff("BME680", bBME680ON);
    infoOnOff("BMP280", bBMPON);
    #endif
    #if defined(ENABLE_BMP390)
    infoOnOff("BMP390", bBMP3ON);
    #endif
    #if defined (ENABLE_INA226)
    {
        char ina[96];   // units as the firmware values: node_vbus V, node_vshunt mV, node_vcurrent mA, node_vpower mW
        snprintf(ina, sizeof(ina), "vBUS %.2fV, vSHUNT %.2fmV, vCURRENT %.1fmA, vPOWER %.1fmW", meshcom_settings.node_vbus, meshcom_settings.node_vshunt, meshcom_settings.node_vcurrent, meshcom_settings.node_vpower);
        infoOnOff("INA226", bINA226ON, bINA226ON ? ina : NULL);
    }
    #endif
    #if defined(LPS33)
    infoOnOff("LPS33", bLPS33);
    #endif
    #if defined(ENABLE_BMX280)
    infoOnOff("MCU811", bMCU811ON);
    #endif
    #if defined(ENABLE_SHT21)
    infoOnOff("SHT21", bSHT21ON);
    #endif
    #if defined(ENABLE_LTR390)
    {
        char uv[96];
        float fuv = 0.0f;
        if(wxMeanGet(&wx_uv_mean, &fuv))
            snprintf(uv, sizeof(uv), "%s, UVI %.1f, mean %.1f (n=%lu)", (ltr390_found ? "found" : "error"), wx_uv_last, fuv, (unsigned long)wxMeanCount(&wx_uv_mean));
        else
            snprintf(uv, sizeof(uv), "%s, UVI %.1f, mean - (n=0)", (ltr390_found ? "found" : "error"), wx_uv_last);
        infoOnOff("UV (LTR390)", bUVON, bUVON ? uv : NULL);
    }
    #endif
    #ifdef OneWire_GPIO
    {
        char dht[24];
        snprintf(dht, sizeof(dht), "DHT%i", meshcom_settings.node_dht_type);
        infoOnOff("1-Wire (DS18B20, DHT11, DHT22)", bONEWIRE, bONEWIRE ? dht : NULL);
    }
    #endif
    infoOnOff("Swap indoor/outdoor temp", meshcom_settings.node_temp_swap != 0);   // TEMP-SWAP-01
    web_client.printf("Temp Offset: indoor %.1f, outdoor %.1f<br>", meshcom_settings.node_tempi_off, meshcom_settings.node_tempo_off);
    #if defined(ANALOG_PIN)
    {
        char ana[120];   // GPIO number or the paused hint, then calibration and the last value
        if (meshcom_settings.node_analog_pin <= 0 || meshcom_settings.node_analog_pin >= 99)
            snprintf(ana, sizeof(ana), "GPIO not set, measurement paused, factor %.4f", meshcom_settings.node_analog_faktor);
        else
            snprintf(ana, sizeof(ana), "GPIO %i, factor %.4f, slope %.4f, offset %.4f, value %.2fV", meshcom_settings.node_analog_pin, meshcom_settings.node_analog_faktor, meshcom_settings.node_analog_slope, meshcom_settings.node_analog_offset, fAnalogValue);
        infoOnOff("Analog", bAnalogCheck, bAnalogCheck ? ana : NULL);
        char flt[40];   // WEB-UI-02: filter state, alpha and (ESP32) attenuation, set on the Pins page
        #if defined(ESP32)
        snprintf(flt, sizeof(flt), "alpha %.3f, atten %i", meshcom_settings.node_analog_alpha, (int)meshcom_settings.node_analog_atten);
        #else
        snprintf(flt, sizeof(flt), "alpha %.3f", meshcom_settings.node_analog_alpha);
        #endif
        infoOnOff("Analog filter", bAnalogFilter, flt);
    }
    #endif
    #if defined(ENABLE_SOFTSER)
    infoOnOff("SoftSer", bSOFTSERON);
    #endif
    web_client.print("</td></tr>\n");

    // ---- Groups / messaging ----
    web_client.print("<tr><td>Groups / messaging</td><td>");
    {
        String grp;
        for (int i = 0; i < (int)(sizeof(meshcom_settings.node_gcb) / sizeof(meshcom_settings.node_gcb[0])); i++)
            if (meshcom_settings.node_gcb[i] != 0)
                grp += (grp.length() ? ", " : "") + String(meshcom_settings.node_gcb[i]);
        infoText("Groups", grp.c_str());
    }
    infoOnOff("No MSG All", bNoMSGtoALL);
    infoOnOff("Only own DMs", (meshcom_settings.node_sset3 & 0x8000) != 0);   // D1, --nopmother
    web_client.print("</td></tr>\n");

    // ---- Store node (the Mailbox page card of the same name; "Notify sender" is its switch label there) ----
    #if defined(ENABLE_MSGSTORE)
    web_client.print("<tr><td>Store node</td><td>");
    web_client.printf("Store messages for: %s<br>", msgstoreModeName(msgstoreMode()));
    infoText("Callsign list", msgstoreListCsv());
    web_client.printf("Hold time: %u h, slots: %u<br>", (unsigned)msgstoreHoldHours(), (unsigned)msgstoreSlots());
    infoOnOff("Notify sender", msgstoreNotice());
    web_client.print("</td></tr>\n");
    #endif

    // ---- Alarm / beeper ----
    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    web_client.print("<tr><td>Alarm / beeper</td><td>");
    infoOnOff("Beeper", meshcom_settings.node_beep);
    infoOnOff("Beeper alarm", meshcom_settings.node_beep_alarm != 0);
    web_client.printf("Alarm time: %i s, emergency group %i<br>", meshcom_settings.node_beep_time, meshcom_settings.node_beep_emgrp);
    infoOnOff("Beeper active low", meshcom_settings.node_beep_pol != 0);
    infoOnOff("Beeper for DM", meshcom_settings.node_beep_dm_off != 1);
    infoOnOff("Beeper for groups", meshcom_settings.node_beep_grp_off != 1);
    web_client.printf("Melody DM %i, group %i, alarm %i<br>", meshcom_settings.node_beep_mel_dm, meshcom_settings.node_beep_mel_grp, meshcom_settings.node_beep_mel_alm);
    web_client.print("</td></tr>\n");
    #endif

    // ---- Userbutton, blocked calls, persistence, debug ----
    web_client.print("<tr><td>Userbutton</td><td>");
    infoOnOff("Userbutton", bButtonCheck);
    web_client.print("</td></tr>\n");

    { // BLK-01
        char blkcsv[BLOCKLIST_CSV_MAX];
        blockListGet(blkcsv, sizeof(blkcsv));
        String blkshow = blkcsv[0] ? String(blkcsv) : String("none");
        blkshow.replace(",", ", ");
        web_client.printf("<tr><td>Blocked callsigns</td><td>%s (dropped %lu)</td></tr>\n", htmlEscape(blkshow).c_str(), (unsigned long)blockListDrops());
    }

    #if defined(ESP32) && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO))
    web_client.print("<tr><td>Persistence</td><td>");
    infoOnOff("SD", meshcom_settings.node_persist_to_sd);
    infoOnOff("Flash", meshcom_settings.node_persist_to_flash);
    web_client.print("</td></tr>\n");
    #endif

    web_client.print("<tr><td>Debug</td><td>");
    infoOnOff("Debug", bDEBUG);
    infoOnOff("Debug LoRa", bLORADEBUG);
    infoOnOff("Debug GPS", iGPSDEBUG);
    infoOnOff("Debug WX", bWXDEBUG);
    infoOnOff("Debug BLE", bBLEDEBUG);
    web_client.print("</td></tr>\n");

    web_client.println("</table></div>");
    web_client.println(); // The HTTP response ends with another blank line
}

#endif
