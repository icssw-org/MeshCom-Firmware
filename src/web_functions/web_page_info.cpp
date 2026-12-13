#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"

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

    web_client.printf("<tr><td>Firmware</td><td>Meshcom %-4.4s%s<br>(build: %s / %s)<br>(flash-version %i)</td></tr>\n", SOURCE_VERSION, SOURCE_VERSION_WEB_SUB, __DATE__, __TIME__, meshcom_settings.node_fversion);
    web_client.printf("<tr><td>Start Date</td><td>%s</td></tr>\n", meshcom_settings.node_update);
    web_client.printf("<tr><td>Call</td><td>%s</td></tr>\n", meshcom_settings.node_call);
    web_client.printf("<tr><td>Hardware</td><td>%s</td></tr>\n", nbrHardwareName(BOARD_HARDWARE));
    web_client.printf("<tr><td>UTC offset</td><td>%.1f [%s]</td></tr>\n", meshcom_settings.node_utcoff, cTimeSource);
    // TZ-01: escaped, see sub_page_setup(); an unparsable value (config import) is flagged
    web_client.printf("<tr><td>Timezone</td><td>%s%s</td></tr>\n",
        meshcom_settings.node_tz[0] ? htmlEscape(String(meshcom_settings.node_tz)).c_str() : "none",
        (meshcom_settings.node_tz[0] && !tzActiveAbbrev()) ? " (invalid, ignored)" : "");
    // BAT-01: global_batt==0.0 is the established "no reading" convention (grounded pin, or
    // the ADC-path no-battery detection in batt_functions.cpp) -- same check the on-device
    // displays already use, see loop_functions.cpp.
    {   // BAT-04: charge state appended inside the same cell; BCS_UNKNOWN leaves the HTML unchanged
        const BattChargeInfo bci = global_batt_charge;
        char bcsText[40];
        bcsText[0] = '\0';
        if (bci.state != BCS_UNKNOWN) battChargeFormat(bcsText, sizeof(bcsText), bci);
        if (global_batt == 0.0) {
            web_client.print("<tr><td>Battery</td><td>USB (no battery)");
        } else {
            web_client.printf("<tr><td>Battery</td><td>%.3fV (%d%%) max %.3fV", global_batt / 1000.0, global_proz, meshcom_settings.node_maxv);
        }
        if (bcsText[0]) web_client.printf(", %s", bcsText);
        web_client.print("</td></tr>\n");
    }
#if defined(ESP32)
    { // AU web GUI: the fixed lines come from here, the message and the action button are filled by the page JS from GET /austatus
        const char *auChan = meshcom_settings.node_updchan ? "dev" : "prod";
        web_client.printf("<tr id=\"au_tr\"><td>Auto update</td><td id=\"au_row\" data-bleguard=\"%d\">mode %s, channel %s<br>env %s, running %s",
            AU_BLE_PAUSE ? 1 : 0, // AU-31: forced pause (BLE guard) exists: classic ESP32 only; mcau.js shows the phone hint there
            meshcom_settings.node_autoupd == 2 ? "auto (notify only)" : "notify", auChan,
            MC_ENV_NAME[0] ? MC_ENV_NAME : "(unknown)", MC_BUILD_TAG[0] ? MC_BUILD_TAG : "local");
        web_client.print("<div id=\"au_msg\"></div><div id=\"au_sched\"></div><div id=\"au_err\"></div><div id=\"au_hint\"></div><button type=\"button\" id=\"au_btn\" disabled>Check now</button></td></tr>\n");
    }
#endif
    // WEB-SW: grouped switch overview, one <tr> per group, labels matching
    // sub_page_setup()'s _create_setup_switch_element() calls verbatim, same
    // #if guards as there. test/golden/info_switch_lint.py checks every
    // setup-page switch label appears somewhere on this page.
    web_client.printf("<tr><td>Settings</td><td>");
    web_client.printf("Gateway: %s<br>", (bGATEWAY ? "on" : "off"));
    web_client.printf("Mesh: %s<br>", (bMESH ? "on" : "off"));
    { // RM-07 (#1189): label equals the setup switch label (info_switch_lint); counters as in --info, no passwd, no tag
        const RmStats &rm = g_rmStats;
        unsigned long rmRej = (unsigned long)rm.rej_format + rm.rej_tag + rm.rej_replay + rm.rej_blocked +
                              rm.rej_rate + rm.rej_lockout + rm.rej_disabled;
        web_client.printf("Remote management (RM1): %s (ok=%lu rej=%lu)<br>", (meshcom_settings.node_rm == 1 ? "on" : "off"), (unsigned long)rm.ok, rmRej);
        web_client.printf("RM strict security: %s<br>", (meshcom_settings.node_rmstrict == 1 ? "on" : "off")); // BF-01
        #if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
        web_client.printf("Low battery sleep: %s<br>", (meshcom_settings.node_lowbattsleep == 1 ? "on" : "off")); // TBEAM1W-UVLO-01, matches the setup switch label
        #endif
    }
    web_client.printf("Via: %s<br>", (bVIA ? "on" : "off"));
    web_client.printf("Userbutton: %s<br>", (bButtonCheck ? "on" : "off"));
    { // LED-08: outside the battery branch (USB-powered nodes too); labels equal the setup switch labels (info_switch_lint)
        const LedFitted ledHw = ledFittedNow();
        web_client.printf("Board LED: %s<br>", !ledHw.board ? "not fitted" : !bUSER_BOARD_LED ? "off" : boardLedPinUsable() ? boardLedModeName(boardLedModeGet()) : (boardLedModeGet() == BOARD_LED_MODE_STEADY ? "steady (pin busy)" : "flash (pin busy)"));   // as --info, WEB-LED-01
        web_client.printf("Charge LED: %s<br>", ledHw.charge ? webChargeLedText() : "not fitted");
    }
    #if defined(ANALOG_PIN)
    if (!bAnalogCheck)
        web_client.printf("Analog: off<br>");
    else if (meshcom_settings.node_analog_pin <= 0 || meshcom_settings.node_analog_pin >= 99)
        web_client.printf("Analog: on (GPIO not set, measurement paused)<br>");
    else
        web_client.printf("Analog: on (GPIO %i)<br>", meshcom_settings.node_analog_pin);
    #endif
    web_client.printf("</td></tr>\n");

    web_client.printf("<tr><td>Display</td><td>");
    web_client.printf("Display: %s<br>", (!bDisplayOff ? "on" : "off"));
    web_client.printf("Voltage: %s<br>", (bDisplayVolt ? "on" : "off"));
    web_client.printf("Message wake: %s<br>", (bMsgWake ? "on" : "off"));   // T114-DARK-01 (#1314)
    web_client.printf("</td></tr>\n");

    web_client.printf("<tr><td>Network</td><td>");
    { // GW-LINK: MeshCom server path (Internet/Hamnet) and whether it still answers
        char gwl[96];
        gwLinkFormat(gwl, sizeof(gwl), bGATEWAY, meshcom_settings.node_hasIPaddress, millis());
        web_client.printf("Gateway: %s<br>", htmlEscape(String(gwl)).c_str());
    }
    #if defined(HAS_ETHERNET)
    web_client.printf("Ethernet Mode: %s<br>", (meshcom_settings.node_netmode == 1 ? "on" : "off"));
    #endif
    web_client.printf("ext UDP: %s<br>", (bEXTUDP ? "on" : "off"));
    #if defined(HAS_APPLINK)
    web_client.printf("AppLink: %s<br>", applinkStateLabel());   // APPLINK-STATE-01
    #endif
    #if !defined(BOARD_RAK4630) && !defined(DISABLE_NET_CONSOLE)
    web_client.printf("net console: %s<br>", (bNETCONSOLE ? "on" : "off"));
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    web_client.printf("KISS/TCP: %s<br>", (bKISS ? "on" : "off"));
    // security: flag transmit-enabled KISS clients with no HMAC auth gate
    web_client.printf("KISS TX: %s%s<br>", (bKISSTX ? "on" : "off"), (bKISSTX && bKISS && !bKISSAUTH) ? " (!)" : "");
    web_client.printf("KISS RxMeta: %s<br>", (bKISSMETA ? "on" : "off"));
    web_client.printf("KISS Auth: %s<br>", (bKISSAUTH ? "on" : "off"));
    #endif
    web_client.printf("</td></tr>\n");

    web_client.printf("<tr><td>Position</td><td>");
    #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    web_client.printf("GPS: %s<br>", (bGPSON ? "on" : "off"));
    #endif
    web_client.printf("Track: %s<br>", (bDisplayTrack ? "on" : "off"));
    web_client.printf("</td></tr>\n");

    web_client.printf("<tr><td>Sensors</td><td>");
    web_client.printf("Temperature swap: %s<br>", (meshcom_settings.node_temp_swap ? "on" : "off")); // TEMP-SWAP-01
    #ifdef OneWire_GPIO
    web_client.printf("1-Wire: %s<br>", (bONEWIRE ? "on" : "off"));
    #endif
    #if defined(ENABLE_BMX280)
    web_client.printf("BMP280: %s<br>", (bBMPON ? "on" : "off"));
    web_client.printf("BME280: %s<br>", (bBMEON ? "on" : "off"));
    web_client.printf("BME680: %s<br>", (bBME680ON ? "on" : "off"));
    web_client.printf("MCU811: %s<br>", (bMCU811ON ? "on" : "off"));
    #endif
    #if defined (ENABLE_INA226)
    web_client.printf("INA226: %s<br>", (bINA226ON ? "on" : "off"));
    web_client.printf("INA226 transmit: %s<br>", (meshcom_settings.node_inatx ? "on" : "off"));
    #endif
    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    web_client.printf("Beeper: %s<br>", (meshcom_settings.node_beep ? "on" : "off"));
    web_client.printf("Beeper alarm: %s<br>", (meshcom_settings.node_beep_alarm ? "on" : "off"));
    web_client.printf("Beeper active low: %s<br>", (meshcom_settings.node_beep_pol ? "on" : "off"));
    #endif
    #if defined(ENABLE_AHT20)
    web_client.printf("AHT20: %s<br>", (bAHT20ON ? "on" : "off"));
    #endif
    #if defined(ENABLE_LTR390)
    {
        float fuv = 0.0f;
        if(bUVON)
        {
            if(wxMeanGet(&wx_uv_mean, &fuv))
                web_client.printf("UV (LTR390): on (%s), UVI %.1f, mean %.1f (n=%lu)<br>", (ltr390_found ? "found" : "error"), wx_uv_last, fuv, (unsigned long)wxMeanCount(&wx_uv_mean));
            else
                web_client.printf("UV (LTR390): on (%s), UVI %.1f, mean - (n=0)<br>", (ltr390_found ? "found" : "error"), wx_uv_last);
        }
        else
            web_client.printf("UV (LTR390): off<br>");
    }
    #endif
    #if defined(ENABLE_WIND)
    {
        float fwm = 0.0f, fwg = 0.0f;
        if(bWINDON)
        {
            char swm[12] = "-", swg[12] = "-";
            if(wxMeanGet(&wx_wind_mean, &fwm)) snprintf(swm, sizeof(swm), "%.1f", fwm);
            if(wxGustGet(&wx_wind_gust, &fwg)) snprintf(swg, sizeof(swg), "%.1f", fwg);
            web_client.printf("Anemometer: on (pin %i), %.1f km/h, mean %s, gust %s<br>", meshcom_settings.node_wind_pin, wx_wind_last_kmh, swm, swg);
        }
        else
            web_client.printf("Anemometer: off<br>");
    }
    #endif
    #if defined(ENABLE_SHT21)
    web_client.printf("SHT21: %s<br>", (bSHT21ON ? "on" : "off"));
    #endif
    #if defined(ENABLE_SOFTSER)
    web_client.printf("SoftSer: %s<br>", (bSOFTSERON ? "on" : "off"));
    #endif
    web_client.printf("</td></tr>\n");

    web_client.printf("<tr><td>Messaging</td><td>");
    web_client.printf("No MSG All: %s<br>", (bNoMSGtoALL ? "on" : "off"));
    #if defined(ENABLE_MSGSTORE)
    web_client.printf("Notify sender: %s<br>", msgstoreNotice() ? "on" : "off"); // info_switch_lint: matches sub_page_setup()'s "storenotice" label
    #endif
    web_client.printf("</td></tr>\n");

    // Neighbourhood: not on the setup page (no _create_setup_switch_element there --
    // these are console-only --nbr* flags), so info_switch_lint.py does not require
    // them, but they are the security/behaviour-relevant state for mesh relay decisions.
    web_client.printf("<tr><td>Neighbourhood</td><td>");
    web_client.printf("NBR debug: %s<br>", (bNBRDEBUG ? "on" : "off"));
    web_client.printf("NBR relay: %s<br>", (bNBRCANCEL ? "on" : (bNBRRELAY ? "count" : "off")));
    web_client.printf("NBR sym: %s<br>", (bNBRSYM ? "on" : "off"));
    web_client.printf("</td></tr>\n");

    #if defined(ESP32) && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO))
    web_client.printf("<tr><td>Persistence</td><td>");
    web_client.printf("SD: %s<br>", (meshcom_settings.node_persist_to_sd ? "on" : "off"));
    web_client.printf("Flash: %s<br>", (meshcom_settings.node_persist_to_flash ? "on" : "off"));
    web_client.printf("</td></tr>\n");
    #endif

    web_client.printf("<tr><td>Debug</td><td>");
    web_client.printf("Debug: %s<br>", (bDEBUG ? "on" : "off"));
    web_client.printf("Debug LoRa: %s<br>", (bLORADEBUG ? "on" : "off"));
    web_client.printf("Debug GPS: %s<br>", (iGPSDEBUG ? "on" : "off"));
    web_client.printf("Debug WX: %s<br>", (bWXDEBUG ? "on" : "off"));
    web_client.printf("Debug BLE: %s<br>", (bBLEDEBUG ? "on" : "off"));
    web_client.printf("</td></tr>\n");
    web_client.printf("<tr><td>APRS text</td><td>%s</td></tr>\n", htmlEscape(String(meshcom_settings.node_atxt)).c_str());
    web_client.printf("<tr><td>Mesh settings</td><td>");
    web_client.printf("max_hop_text: %i<br>", meshcom_settings.max_hop_text);
    web_client.printf("max_hop_pos: %i<br>", meshcom_settings.max_hop_pos);
    web_client.printf("</td></tr>\n");
    web_client.printf("<tr><td>Country</td><td>%s</td></tr>\n", getCountry(meshcom_settings.node_country).c_str());
    web_client.printf("<tr><td>Frequency</td><td>%.4f MHz</td></tr>\n", getFreq());
    web_client.printf("<tr><td>Bandwidth</td><td>%.0f kHz</td></tr>\n", getBW());
    web_client.printf("<tr><td>Spreading Factor (SF)</td><td>%i</td></tr>\n", getSF());
    web_client.printf("<tr><td>Coding Rate (CR)</td><td>%i</td></tr>\n", getCR());
    #if defined(BOARD_TBEAM_1W)
    {
        char _ptxt[96];   // TBEAM1W-PWR-02: setting, effective setting, estimated output
        tbeam1wPowerText(_ptxt, sizeof(_ptxt), getPower(), tbeam1wCurrentCap(), tbeam1wCapBatteryBand());
        web_client.printf("<tr><td>TX Power</td><td>%s</td></tr>\n", _ptxt);
    }
    #else
    web_client.printf("<tr><td>TX Power</td><td>%i dBm (%.2f mW)</td></tr>\n", getPower(), 1000 * powf(10, ((float)getPower() - 30) / 10));
    #endif

    #if defined(HAS_ETHERNET)
    web_client.printf("<tr><td>Netmode</td><td>%s</td></tr>\n", (meshcom_settings.node_netmode == 1 ? "Ethernet" : "WiFi"));
    #endif

    #ifndef BOARD_RAK4630
    if(meshcom_settings.node_netmode == 0)
    {
        if (bWIFIAP)
            web_client.printf("<tr><td>WiFi SSID</td><td>%s</td></tr>\n", htmlEscape(String(cBLEName)).c_str());
        else
        {
            web_client.printf("<tr><td>WiFi SSID</td><td>%s</td></tr>\n", htmlEscape(String(meshcom_settings.node_ssid)).c_str());
            // WEB-02: shows which AP the node associated with when several APs share the same SSID (mesh sets)
            web_client.printf("<tr><td>WiFi BSSID</td><td>%s</td></tr>\n", WiFi.BSSIDstr().c_str());
        }

        web_client.printf("<tr><td>WiFi AP</td><td>%s</td></tr>\n", (bWIFIAP ? "yes" : "no"));
        web_client.printf("<tr><td>WiFi RSSI</td><td>%i</td></tr>\n", WiFi.RSSI()); 
        web_client.printf("<tr><td>WiFi POWER SET</td><td>%i dBm\n</td></tr>\n", WiFi.getTxPower()/4);
    }
    #endif

    // wenn WIFI unterbrochen wird
    // if(meshcom_settings.node_hasIPaddress && strcmp(meshcom_settings.node_ip, "0.0.0.0") == 0)
    //    meshcom_settings.node_hasIPaddress = false;
    //    web_client.printf("<tr><td><b>hasIpAddress</b></td><td>%s</td></tr>\n", (meshcom_settings.node_hasIPaddress?"yes":"no"));
    
    web_client.printf("<tr><td>hasIpAddress</td><td>%s</td></tr>\n", (meshcom_settings.node_hasIPaddress ? "yes" : "no"));

    // NMTU-01 / #1190: configured MTU and the MSS derived from it (all boards)
    web_client.printf("<tr><td>MTU</td><td>MTU %i (MSS %i)</td></tr>\n", (int)meshcom_settings.node_ethmtu, (int)meshcom_settings.node_ethmtu - 40);

    if (meshcom_settings.node_hasIPaddress)
    {
        web_client.printf("<tr><td>IP address</td><td>%s</td></tr>\n", meshcom_settings.node_ip);
        web_client.printf("<tr><td>SUB-MASK</td><td>%s</td></tr>\n", meshcom_settings.node_subnet);

        if (!bWIFIAP)
        {
            web_client.printf("<tr><td>GW address</td><td>%s</td></tr>\n", meshcom_settings.node_gw);
            web_client.printf("<tr><td>DNS address</td><td>%s</td></tr>\n", meshcom_settings.node_dns);
            web_client.printf("<tr><td>NTP address</td><td>%s</td></tr>\n", getEffectiveNtpServer().c_str());
        }
    
    }

    if (bINA226ON)
    {
        web_client.println("<tr><td>INA226</td><td>");
        web_client.printf("vBUS: %.2fV<br>", meshcom_settings.node_vbus);
        web_client.printf("vSHUNT: %.2fmV<br>", meshcom_settings.node_vshunt);
        web_client.printf("vCURRENT: %.1fmA<br>", meshcom_settings.node_vcurrent);
        web_client.printf("vPOWER: %.1fmW<br>", meshcom_settings.node_vpower);
        web_client.printf("</td></tr>\n");
    }

    if (bAnalogCheck)
    {
        web_client.println("<tr><td>Analog</td><td>");
        if (meshcom_settings.node_analog_pin <= 0 || meshcom_settings.node_analog_pin >= 99)
            web_client.printf("ANALOG GPIO: not set (measurement paused)<br>");
        else
            web_client.printf("ANALOG GPIO: %i<br>", meshcom_settings.node_analog_pin);
        web_client.printf("Factor: %.4fV<br>", meshcom_settings.node_analog_faktor);
        web_client.printf("Value: %.2fV<br>", fAnalogValue);
        web_client.printf("</td></tr>\n");
    }

    #if defined ENABLE_RTC
        if (bRTCON)
        {
            web_client.printf("<tr><td>RTC UTC Date/Time</td><td>%s</td></tr>\n", getStringRTCNow().c_str());
        }
    #endif

    { // BLK-01
        char blkcsv[BLOCKLIST_CSV_MAX];
        blockListGet(blkcsv, sizeof(blkcsv));
        String blkshow = blkcsv[0] ? String(blkcsv) : String("none");
        blkshow.replace(",", ", ");
        web_client.printf("<tr><td>Blocked calls</td><td>%s (dropped %lu)</td></tr>\n", htmlEscape(blkshow).c_str(), (unsigned long)blockListDrops());
    }

    // web_client.printf("<tr><td></td><td></td></tr>\n", );
    // web_client.printf("<tr><td></td><td></td></tr>\n", );
    // web_client.printf("<tr><td></td><td></td></tr>\n", );
    web_client.println("</table></div>");
    web_client.println(); // The HTTP response ends with another blank line
}

#endif
