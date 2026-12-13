#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"

/**
 * ###########################################################################################################################
 * delivers the setup-page to be injected into the scaffold
 *
 */
void sub_page_setup()
{
    _create_meshcom_subheader("Node Setup");
    web_client.println("<div id=\"content_inner\">");

    // Manual Command Section
    web_client.println("<div class=\"cardlayout collapsablecard\">\n");
    web_client.println("<label class=\"cardlabel\">Manual Command</label>\n");
    web_client.println("<span>Open this to send a manual command.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid\">");
    web_client.println("<span>Enter manual command:</span>");
    web_client.println("<input type=\"text\" id=\"manualcommand\" maxlength=\"40\" size=\"20\" style=\"width:100%\">");
    web_client.println("<button onclick=\"setvalue('manualcommand', document.getElementById('manualcommand').value,false); document.getElementById('manualcommand').value='';\" style=\"justify-self:self-end;\">send command</button>");
    web_client.println("</div></div>");

    // Common Settings Section
    web_client.println("<div class=\"cardlayout collapsablecard cardopen\">");
    web_client.println("<label class=\"cardlabel\">Common Settings</label>");
    web_client.println("<span>Open this for common settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");
    _create_setup_textinput_element("nodecall", "Call-Sign", meshcom_settings.node_call, "AB1CDE-12", "setcall", 9, false, false); // create Textinput-Element including Label and Button
    _create_setup_textinput_element("viacall", "Via-Call-Sign", meshcom_settings.node_via, "AB1CDE-12", "setvia", 9, false, false); // create Textinput-Element including Label and Button

    web_client.println("<label for=\"country\">Country</label>");
    web_client.println("<select id=\"country\" name=\"country\">");
    for (int ic = 0; ic < 21; ic++)
    {
        if (getCountry(ic) != "none")
        {
            web_client.printf("\t<option value=\"%i\" %s>%s</option>\n", ic, (ic == meshcom_settings.node_country) ? "selected" : "", getCountry(ic).c_str());
        }
    }
    web_client.println("</select>");
    web_client.println("<button onclick=\"setvalue('setctry', document.getElementById('country').value,false)\"><i class=\"btncheckmark\"></i></button>");

    _create_setup_numberinput_element("txpower", "TX Power", meshcom_settings.node_power, (int)TX_POWER_MIN, (int)TX_POWER_MAX, "txpower"); // D10: number input with the board range
    #if defined(BOARD_TBEAM_1W)
    {
        // TBEAM1W-PWR-02: chip power vs antenna port, current cap (hint only, range and stored value unchanged)
        web_client.printf("<div class=\"font-small\" style=\"grid-column:1/-1\">Chip power setting; about +14 dB at the antenna port. Current supply limit: setting %i</div>\n", (int)tbeam1wCurrentCap());
    }
    #endif

    // CS-02: Max-Hop als Drop-down. Angeboten werden 4/3/2; hat --maxhop einen
    // Wert ausserhalb dieser Liste gesetzt (1, 5, 6), steht er zusaetzlich drin,
    // damit die Seite den echten Zustand zeigt statt ihn stillschweigend zu
    // aendern. Die Liste baut maxhop.h, dieselbe Quelle wie die serielle Pruefung.
    {
        int hops[MAXHOP_OPTION_MAX];
        int nhops = maxHopOptionList(meshcom_settings.max_hop_text, hops, MAXHOP_OPTION_MAX);

        web_client.println("<label for=\"maxhop\">Max Hop</label>");
        web_client.println("<select id=\"maxhop\" name=\"maxhop\">");
        for (int ih = 0; ih < nhops; ih++)
        {
            web_client.printf("\t<option value=\"%i\" %s>%i</option>\n", hops[ih], (hops[ih] == meshcom_settings.max_hop_text) ? "selected" : "", hops[ih]);
        }
        web_client.println("</select>");
        web_client.println("<button onclick=\"setvalue('maxhop', document.getElementById('maxhop').value,false)\"><i class=\"btncheckmark\"></i></button>");
    }

    _create_setup_textinput_element("utcoffset", "UTC Offset", String(meshcom_settings.node_utcoff, 1).c_str(), "1.0", "utcoffset", 4, false, false); // create Textinput-Element including Label and Button
    // TZ-01: a set POSIX TZ rule overrides the fixed offset above; the offset then shows the derived value
    // node_tz is HTML-escaped: tzParse() accepts any alnum name inside <...>
    // (e.g. "<plaintext>-1"); a config import refuses a value tzParse() rejects (TZ-02).
    _create_setup_textinput_element("tz", "Timezone (POSIX TZ)", String(meshcom_settings.node_tz), "CET-1CEST,M3.5.0,M10.5.0/3", "tz", 39, false, false);
    web_client.println("<p class=\"font-small\" style=\"grid-column:1/-1\">A set POSIX TZ rule overrides the fixed UTC offset (DST handled automatically); the UTC offset field then shows the derived value. Empty or &quot;none&quot; = fixed offset only.</p>");
    _create_setup_textinput_element("maxv", "max. Voltage", String(meshcom_settings.node_maxv, 3), "4.125", "maxv", 5, false, false);                 // create Textinput-Element including Label and Button

    web_client.println("</div><div class=\"grid grid2\">");

    _create_setup_switch_element("display", "Display", "keep display active permanently", !bDisplayOff);        // create Switch-Element inclucing Label and Description
    //NOT USED _create_setup_switch_element("small", "small Display", "reduce content for small displays", bSMALLDISPLAY); // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("volt", "Voltage", "show batt. voltage, not percent", bDisplayVolt);           // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("msgwake", "Message wake", "an incoming message turns an off display on", bMsgWake);   // T114-DARK-01 (#1314)
    _create_setup_switch_element("mesh", "Mesh", "enable mesh/forwarding of received LoRa messages", bMESH);    // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("via", "Via", "enable via", bVIA);    // create Switch-Element inclucing Label and Description
    { // LED-08: only on a node that has the LED (the info page says "not fitted" otherwise); same console row as --charge led.
      // The Board LED control lives on the Pins page only (operator 2026-11-07); its /setparam boardled handler stays.
        const LedFitted ledHw = ledFittedNow();
        if (ledHw.charge)
            _create_setup_switch_element("chargeled", "Charge LED", "on = follows charging, off = dark", bCHARGE_LED);
    }
    { // WEB-LOOK-01: look of this web page only (per browser, localStorage); buttons are marked by mcLookMark() after the page loads
        // WEBLOOK-HTML-BEGIN
        static const char *const themeNames[3] = {"auto", "light", "dark"};
        static const char *const fontNames[3] = {"s", "m", "l"};
        web_client.println("<div class=\"mcsegrow\"><label id=\"weblook_theme_lbl\">Web page theme <span class=\"font-small\">(this page, this browser)</span></label>");
        web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"weblook_theme_lbl\">");
        for (int i = 0; i < 3; i++)
            web_client.printf("<button type=\"button\" class=\"mctab mcledbtn\" id=\"weblook_theme_%s\" aria-pressed=\"false\" onclick=\"mcLookSet('mcTheme','%s')\">%s</button>\n", themeNames[i], themeNames[i], themeNames[i]);
        web_client.println("</div></div>");
        web_client.println("<div class=\"mcsegrow\"><label id=\"weblook_font_lbl\">Web page font size <span class=\"font-small\">(this page, this browser)</span></label>");
        web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"weblook_font_lbl\">");
        for (int i = 0; i < 3; i++)
            web_client.printf("<button type=\"button\" class=\"mctab mcledbtn\" id=\"weblook_font_%s\" aria-pressed=\"false\" onclick=\"mcLookSet('mcFont','%s')\">%s</button>\n", fontNames[i], fontNames[i], fontNames[i]);
        web_client.println("</div></div>");
        // WEBLOOK-HTML-END
    }
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    { // TD-THEME-01 W3: T-Deck DISPLAY theme (not the web page theme); stored value 0 auto, 1 dark, 2 light; setparam tdecktheme -> --theme
        // TD-HTML-BEGIN
        web_client.println("<div class=\"mcsegrow\"><label id=\"tdtheme_lbl\">T-Deck display theme</label>");
        web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"tdtheme_lbl\">");
        static const int themeOrder[3] = {0, 2, 1}; // stored 0 auto, 1 dark, 2 light; shown auto - light - dark
        for (int k = 0; k < 3; k++)
        {
            const int i = themeOrder[k];
            const bool on = (meshcom_settings.node_tdeck_theme == i) || (i == 0 && meshcom_settings.node_tdeck_theme > 2);
            web_client.printf("<button type=\"button\" class=\"mctab mcledbtn%s\" id=\"tdtheme_%s\" aria-pressed=\"%s\" onclick=\"tdSet('%s')\">%s</button>\n",
                              on ? " mctab-on" : "", tdeck_theme_name(i), on ? "true" : "false", tdeck_theme_name(i), tdeck_theme_name(i));
        }
        web_client.println("</div></div>");
        // TD-HTML-END
    }
    { // WEB-TD-01: T-Deck font size, display (backlight mode) and brightness, same order as the T-Deck setup page
        // TD2-HTML-BEGIN
        static const char *const fontNames[3] = {"s", "m", "l"};
        static const char *const dispNames[3] = {"auto", "light", "dark"};
        const int fontCur = meshcom_settings.node_tdeck_chatfont > 2 ? 0 : meshcom_settings.node_tdeck_chatfont;
        const int dispCur = (int)brightness_mode_to_seg(brightnessMode());
        web_client.println("<div class=\"mcsegrow\"><label id=\"tdfont_lbl\">T-Deck font size</label>");
        web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"tdfont_lbl\">");
        for (int i = 0; i < 3; i++)
            web_client.printf("<button type=\"button\" class=\"mctab mcledbtn%s\" id=\"tdfont_%s\" aria-pressed=\"%s\" onclick=\"tdFont('%s')\">%s</button>\n",
                              fontCur == i ? " mctab-on" : "", fontNames[i], fontCur == i ? "true" : "false", fontNames[i], fontNames[i]);
        web_client.println("</div></div>");
        web_client.println("<div class=\"mcsegrow\"><label id=\"tddisp_lbl\">T-Deck display backlight</label>");
        web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"tddisp_lbl\">");
        for (int i = 0; i < 3; i++)
            web_client.printf("<button type=\"button\" class=\"mctab mcledbtn%s\" id=\"tddisp_%s\" aria-pressed=\"%s\" onclick=\"tdDisp('%s')\">%s</button>\n",
                              dispCur == i ? " mctab-on" : "", dispNames[i], dispCur == i ? "true" : "false", dispNames[i], dispNames[i]);
        web_client.println("</div></div>");
        web_client.printf("<div class=\"mcsegrow\"><label for=\"tdbright\">T-Deck brightness</label><div class=\"mcsegval\"><input type=\"range\" id=\"tdbright\" min=\"1\" max=\"16\" value=\"%d\" oninput=\"document.getElementById('tdbright_val').textContent=this.value\" onchange=\"tdBright(this.value)\"> <span id=\"tdbright_val\">%d</span></div></div>\n",
                          (int)brightnessActiveLevel(), (int)brightnessActiveLevel());
        // TD2-HTML-END
    }
#endif

// We support OTA only for ESP based devices, not RAK
#ifdef ESP32
// We support OTA only for ESP based devices, not RAK
#ifdef ESP32
    web_client.println("<span>Reboot into OTA Updater</span>");
    web_client.println("<button onclick=\"if(confirm('Node will reboot to OTA Updater, are you sure?')){callfunction('otaupdate', '');setTimeout(function(){window.location.reload();},10000);}\"><i class=\"btncheckmark\"></i></button>");
#endif
#endif

    web_client.println("</div></div>");

#if defined(ESP32)
    // AU-09 (#1187): firmware auto update, ONE dropdown off / prod / dev. It applies on change through
    // setparam aumode (web_setup.cpp runs --updchan + --autoupdate, read-back is the stored state).
    // The old params autoupdate / updchan stay valid for the Web API but have no select any more.
    {
        const int au_mode = meshcom_settings.node_autoupd;                 // 1 notify (default), 2 auto (console only, blocked)
        const int au_chan = meshcom_settings.node_updchan ? 1 : 0;         // 0 prod, 1 dev
        const bool au_sb_ok = fwNetSafebootCapable();                      // AU-12: Safeboot new enough for staged updates
        web_client.println("<div class=\"cardlayout collapsablecard\">");
        web_client.println("<label class=\"cardlabel\">Firmware Update</label>");
        web_client.println("<span>Open this for the firmware update settings.</span>\n");
        web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
        web_client.println("<div class=\"grid grid2\">");
        web_client.println("<label for=\"aumode\">Auto update</label>");
        web_client.printf("<select id=\"aumode\" name=\"aumode\"%s onchange=\"setvalue('aumode',this.value,true);\">\r\n", au_sb_ok ? "" : " disabled");
        // D3: notify (prod), notify (dev), auto greyed. A console-set auto shows greyed and selected.
        web_client.printf("\t<option value=\"prod\" %s>notify (prod, icssw-org releases)</option>\n", (au_mode != 2 && au_chan == 0) ? "selected" : "");
#if defined(MC_AU_DEV_CHANNEL)   // dev channel: fork builds only (fw_update.h)
        web_client.printf("\t<option value=\"dev\" %s>notify (dev, DK5EN releases)</option>\n", (au_mode != 2 && au_chan == 1) ? "selected" : "");
#endif
        web_client.printf("\t<option value=\"auto\" disabled %s>auto (coming soon)</option>\n", (au_mode == 2) ? "selected" : "");
        web_client.println("</select>");
        web_client.println("<p class=\"font-small\" style=\"grid-column:1/-1\">auto: coming soon -- for now the node notifies only. Install new firmware from the Info page.</p>");
        { // install schedule: shown on the Info page, nothing installs by itself (src/fw_schedule.h)
            static const char *const dayVal[] = {"off", "mon", "tue", "wed", "thu", "fri", "sat", "sun"};
            static const char *const dayTxt[] = {"none (use the delay)", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"};
            const int s_day = (meshcom_settings.node_auday >= 0 && meshcom_settings.node_auday <= 7) ? meshcom_settings.node_auday : 0;
            const int s_delay = (meshcom_settings.node_audelay >= 0 && meshcom_settings.node_audelay <= FWSCHED_DELAY_MAX) ? meshcom_settings.node_audelay : FWSCHED_DELAY_DEFAULT;
            const int s_tm = (meshcom_settings.node_autime >= 0 && meshcom_settings.node_autime <= 1439) ? meshcom_settings.node_autime : FWSCHED_TIME_DEFAULT;
            char s_tms[8];
            snprintf(s_tms, sizeof(s_tms), "%02d:%02d", s_tm / 60, s_tm % 60);
            web_client.println("</div><div class=\"grid grid3\">"); // text fields emit label + field + button
            _create_setup_textinput_element("audelay", "Planned install: days after release (0-7)", String(s_delay), "3", "audelay", 1, false, false);
            web_client.println("<label for=\"auday\">Planned install: weekday :</label>");
            web_client.println("<select id=\"auday\" name=\"auday\" style=\"grid-column:2/-1\" onchange=\"setvalue('auday',this.value,true);\">");
            for (int i = 0; i < 8; i++)
                web_client.printf("\t<option value=\"%s\" %s>%s</option>\n", dayVal[i], i == s_day ? "selected" : "", dayTxt[i]);
            web_client.println("</select>");
            _create_setup_textinput_element("autime", "Planned install: time (HH:MM)", String(s_tms), "03:00", "autime", 5, false, false);
            web_client.println("<p class=\"font-small\" style=\"grid-column:1/-1\">The plan is shown on the Info page. A weekday replaces the delay. Automatic install is not active in this firmware: the node does not install by itself, use Download or Install on the Info page.</p>");
        }
        if (!au_sb_ok && !fwNetBootloaderQio())
        {
            // AU-16: a DIO bootloader cannot start the Safeboot; the web flasher renews both
            web_client.println("<p class=\"font-small\" style=\"grid-column:1/-1\">Auto update is locked: the bootloader (DIO) cannot start the Safeboot. Flash this node once with the web flasher to renew bootloader and Safeboot; OTA and auto update never replace them.</p>");
        }
        else if (!au_sb_ok)
        {
            // AU-12: update is locked until Safeboot is new enough; OTA and auto update never replace Safeboot
            const int au_sb_ver = fwNetSafebootVersion();
            char au_sb_found[16];
            if (au_sb_ver >= 1)
                snprintf(au_sb_found, sizeof(au_sb_found), "v%d", au_sb_ver);
            else
                snprintf(au_sb_found, sizeof(au_sb_found), "%s", au_sb_ver == 0 ? "none (old)" : "unreadable");
            web_client.printf("<p class=\"font-small\" style=\"grid-column:1/-1\">Auto update needs a newer Safeboot (found: %s, required: v%d). Flash this node once with the web flasher to install it; OTA and auto update never replace Safeboot.</p>\n",
                au_sb_found, AU_SAFEBOOT_MIN);
        }
        web_client.println("</div>");
        web_client.println("</div>");
    }
#endif

    // NMTU-01 / #1190: MTU card, collapsible like every other card (UI-04 / D5), all boards. Applies on change through
    // setparam mtu (--mtu, read-back node_ethmtu); the MSS shown is MTU - 40. A stored value outside the
    // three presets (console --mtu 1350) gets its own selected "custom" option so the page never lies.
    {
        const int mtu_cur = meshcom_settings.node_ethmtu;
        const bool mtu_preset = (mtu_cur == 1280 || mtu_cur == 1400 || mtu_cur == 1500);
        web_client.println("<div class=\"cardlayout collapsablecard\">");
        web_client.println("<label class=\"cardlabel\">MTU</label>");
        web_client.println("<span>Open this for the Ethernet MTU.</span>\n");
        web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
        web_client.println("<div class=\"grid grid3\">");
        web_client.println("<label for=\"mtu\">MTU</label>");
        web_client.println("<select id=\"mtu\" name=\"mtu\" onchange=\"document.getElementById('mtu_mss').textContent='MSS '+(parseInt(this.value)-40);setvalue('mtu',this.value,true);\">");
        web_client.printf("\t<option value=\"1280\" %s>1280 (HAMNET / VPN, default)</option>\n", (mtu_cur == 1280) ? "selected" : "");
        web_client.printf("\t<option value=\"1400\" %s>1400</option>\n", (mtu_cur == 1400) ? "selected" : "");
        web_client.printf("\t<option value=\"1500\" %s>1500 (plain LAN)</option>\n", (mtu_cur == 1500) ? "selected" : "");
        if (!mtu_preset)
            web_client.printf("\t<option value=\"%i\" selected>custom (%i)</option>\n", mtu_cur, mtu_cur);
        web_client.println("</select>");
        web_client.printf("<span id=\"mtu_mss\">MSS %i</span>\n", mtu_cur - 40);
        web_client.println("</div>");
        web_client.println("</div>");
    }

    // Remote Admin card: password and remote management of this node (moved from the Remote page). Filled by raSt().
    // RA-HTML-BEGIN
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Remote Admin</label>");
    web_client.println("<span>Open this for the node password (remote management and App Link).</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");
    web_client.println("<label for=\"ra_on\">Remote management</label><span></span>"
                       "<input type=\"checkbox\" role=\"switch\" id=\"ra_on\" disabled onchange=\"raOn()\">"
                       "<span id=\"ra_hint\" class=\"font-small\" style=\"grid-column:1/-1\"></span>"
                       "<style>#ra_hint:empty,#ra_msg:empty{display:none}</style>");
    web_client.println("<label for=\"ra_pw\">Password :</label>"
                       "<input type=\"password\" id=\"ra_pw\" maxlength=\"14\" size=\"10\" autocomplete=\"new-password\" placeholder=\"New password\">"
                       "<button id=\"ra_set\" onclick=\"raSet()\">Set</button>");
    web_client.println("<span id=\"ra_st\" class=\"font-small\" style=\"grid-column:1/3\"></span><button id=\"ra_clr\" onclick=\"raClr()\">Clear</button>"
                       "<p id=\"ra_msg\" class=\"font-small\" style=\"grid-column:1/-1\"></p>"
                       "<p class=\"font-small\" style=\"grid-column:1/-1\">This one node password is also the App Link password (app over LAN, port 8002) and protects the net console (port 2323) and the KISS port.</p>");
    web_client.println("</div></div>");
    // RA-HTML-END

    // Web login password card (WEB-PWD-01): the login of this web page, not the RM/KISS password of the card above.
    // WP-HTML-BEGIN
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Web login password</label>");
    web_client.println("<span>Open this for the password that protects this web page.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");
    web_client.println("<p class=\"font-small\" style=\"grid-column:1/-1\">This is the login of this web page. It is not the Remote Admin password (RM, net console, KISS) above.</p>"
                       "<style>#wp_msg:empty{display:none}</style>");
    web_client.println("<label for=\"wp_pw\">New password :</label>"
                       "<input type=\"password\" id=\"wp_pw\" maxlength=\"19\" size=\"10\" autocomplete=\"new-password\" placeholder=\"New web password\"><span></span>"
                       "<label for=\"wp_pw2\">Repeat :</label>"
                       "<input type=\"password\" id=\"wp_pw2\" maxlength=\"19\" size=\"10\" autocomplete=\"new-password\" placeholder=\"Repeat\">"
                       "<button id=\"wp_set\" onclick=\"wpSet()\">Set</button>");
    web_client.print("<span id=\"wp_st\" class=\"font-small\" style=\"grid-column:1/3\">");
#define WP_ST_SET "web login password: set"
#define WP_ST_NOT "web login password: not set"
    web_client.print(strlen(meshcom_settings.node_webpwd) > 0 ? WP_ST_SET : WP_ST_NOT);   // only set / not set, never the password
    web_client.println("</span><button id=\"wp_clr\" onclick=\"wpClr()\">Clear</button>"
                       "<p id=\"wp_msg\" class=\"font-small\" style=\"grid-column:1/-1\"></p>"
                       "<p class=\"font-small\" style=\"grid-column:1/-1\">1 to 19 plain characters. After setting or changing it you are logged out and log in again.</p>");
    web_client.println("</div></div>");
    // WP-HTML-END

    // IP Network Settings Section
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">IP Network Settings</label>");
    web_client.println("<span>Open this for network-specific settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");

    #ifndef BOARD_RAK4630
    _create_setup_textinput_element("wifissid", "SSID", String(meshcom_settings.node_ssid), "wifi-name", "setssid", 50, false, true);  // create Textinput-Element including Label and Button
    _create_setup_textinput_element("wifipassword", "WiFi Password", String(meshcom_settings.node_pwd), "", "setpwd", 50, true, true); // create Textinput-Element including Label and Button
    #endif

    _create_setup_textinput_element("ownip", "fixed IP", String(meshcom_settings.node_ip), "192.168.2.100", "setownip", 50, false, true);        // create Textinput-Element including Label and Button
    _create_setup_textinput_element("ownsn", "Subnet Mask", String(meshcom_settings.node_subnet), "255.255.255.0", "setownms", 50, false, true); // create Textinput-Element including Label and Button
    _create_setup_textinput_element("owngw", "Gateway", String(meshcom_settings.node_gw), "192.168.2.1", "setowngw", 50, false, true);           // create Textinput-Element including Label and Button
    _create_setup_textinput_element("owndns", "DNS", String(meshcom_settings.node_dns), "192.168.2.1", "setowndns", 50, false, true);             // create Textinput-Element including Label and Button
    _create_setup_textinput_element("ownntp", "NTP", String(meshcom_settings.node_ownntp), "192.168.2.1", "setownntp", 50, false, true);          // create Textinput-Element including Label and Button

    _create_setup_textinput_element("extudpip", "ext. UDP IP", String(meshcom_settings.node_extern), "192.168.100.100", "extudpip", 50, false, false); // create Textinput-Element including Label and Button

    web_client.println("</div><div class=\"grid grid2\">");
    #if defined(HAS_ETHERNET)
    _create_setup_switch_element("netmode", "Ethernet Mode", "switch between WiFi and Ethernet", meshcom_settings.node_netmode == 1);
    #endif
    _create_setup_switch_element("extudp", "ext UDP", "enable ext. UDP", bEXTUDP); // create Switch-Element inclucing Label and Description
    #if defined(HAS_APPLINK)
    _create_setup_switch_element("applink", "AppLink", "app over LAN (port 8002, needs the node password from Remote Admin; RAK: not together with ext UDP)", bAPPLINK);
    #endif
    #if !defined(BOARD_RAK4630) && !defined(DISABLE_NET_CONSOLE)
    _create_setup_switch_element("netconsole", "net console", "enable net console (port 2323, HMAC auth)", bNETCONSOLE); // create Switch-Element inclucing Label and Description
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    _create_setup_switch_element("kiss", "KISS/TCP", "enable KISS interface (port 8001)", bKISS);
    _create_setup_switch_element("kisstx", "KISS TX", "allow transmit from KISS clients", bKISSTX);
    _create_setup_switch_element("kissmeta", "KISS RxMeta", "send RSSI/SNR frames (KISS port 1)", bKISSMETA);
    _create_setup_switch_element("kissauth", "KISS Auth", "require HMAC auth on port 8001 (uses --passwd)", bKISSAUTH);
    #endif
    _create_setup_switch_element("gateway", "Gateway", "enable gateway", bGATEWAY);   // create Switch-Element inclucing Label and Description
    // BF-01: remote-management brute-force protection (--rmstrictsecurity). Console and web only, never over RM.
    _create_setup_switch_element("rmstrict", "RM strict security", "brute-force protection: lockout and rate limits for remote management", meshcom_settings.node_rmstrict == 1);
    #if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
    // TBEAM1W-UVLO-01 (--lowbattsleep): deep sleep below the cut-off voltage, timer wake until the pack is recharged
    _create_setup_switch_element("lowbattsleep", "Low battery sleep", "deep sleep when the battery is low, wakes by itself once recharged", meshcom_settings.node_lowbattsleep == 1);
    #endif
    web_client.println("</div></div>");

    // Position Settings Section
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Position Settings</label>");
    web_client.println("<span>Open this for position-specific settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");

    _create_setup_textinput_element("latitude", "Position Latitude (+/-)", String(meshcom_settings.node_lat, 8), "48.26940877", "setlat", 12, false, false);   // create Textinput-Element including Label and Button
    _create_setup_textinput_element("longitude", "Position Longitude (+/-)", String(meshcom_settings.node_lon, 8), "16.40922749", "setlon", 12, false, false); // create Textinput-Element including Label and Button
    _create_setup_textinput_element("altitude", "Position Altitude (meter)", String(meshcom_settings.node_alt), "300", "setalt", 5, false, false);             // create Textinput-Element including Label and Button

    web_client.println("</div><div class=\"grid grid2\">");

    #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    _create_setup_switch_element("gps", "GPS", "enable GPS", bGPSON);                                  // create Switch-Element inclucing Label and Description
    #endif
    _create_setup_switch_element("track", "Track", "enable display of SmartBeaconing", bDisplayTrack, TRACK_WARNING_TEXT, bDisplayTrack); // create Switch-Element inclucing Label and Description; TRK-01: Warnhinweis neben dem Switch

    web_client.println("</div></div>");

    // APRS Settings Section
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">APRS Settings</label>");
    web_client.println("<span>Open this for APRS-specific settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");

    _create_setup_textinput_element("nametext", "Operator Name", String(meshcom_settings.node_name), "aprsname", "setname", 25, false, false); // create Textinput-Element including Label and Button
    _create_setup_textinput_element("aprstext", "APRS Comment", String(meshcom_settings.node_atxt), "aprstext", "atxt", 25, false, false);    // create Textinput-Element including Label and Button
    _create_setup_textinput_element("aprssymbol", "APRS Group", String(meshcom_settings.node_symid), "S", "symid", 1, false, false);      // create Textinput-Element including Label and Button
    _create_setup_textinput_element("aprsgroup", "APRS Symbol", String(meshcom_settings.node_symcd), "/", "symcd", 1, false, false);        // create Textinput-Element including Label and Button

    web_client.println("</div></div>");

    // Hardware Settings Section
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">External Hardware Settings</label>");
    web_client.println("<span>Open this for hardware-related settings like sensors.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");

    #ifdef OneWire_GPIO
    _create_setup_textinput_element("owgpio", "1-Wire GPIO", String(meshcom_settings.node_owgpio), "36", "onewiregpio", 3, false, false); // create Textinput-Element including Label and Button
    #endif
    #if defined(ENABLE_WIND)
    _create_setup_textinput_element("windpin", "Anemometer GPIO", String(meshcom_settings.node_wind_pin), "0", "windpin", 2, false, false);
    _create_setup_textinput_element("windcal", "Anemometer km/h per Hz", String(meshcom_settings.node_wind_cal, 2), "2.4", "windcal", 6, false, false);
    #endif
    // NOTIFY-01 beeper (ESP32 boards with the beeper; the T-Deck uses --mute, no other web board has one)
    // grid3 = label + input + button: the beeper text inputs here, its switches in the grid2 block below
    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    _create_setup_textinput_element("beeptime", "Beeper alarm time (s)", String(meshcom_settings.node_beep_time), "60", "beeptime", 4, false, false);
    _create_setup_textinput_element("beepemgrp", "Beeper emergency group", String(meshcom_settings.node_beep_emgrp), "0", "beepemgrp", 6, false, false);
    _create_setup_textinput_element("beeppinf", "Beeper GPIO", String(meshcom_settings.node_beep_pin), "0", "beeppin", 2, false, false);
    _create_setup_textinput_element("beepledf", "Beeper LED GPIO", String(meshcom_settings.node_beep_led), "0", "beepled", 2, false, false);
    #endif

    web_client.println("</div><div class=\"grid grid2\">");

    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    _create_setup_switch_element("beep", "Beeper", "tone for a new message, callsign in Morse for a DM", meshcom_settings.node_beep);
    _create_setup_switch_element("beepalarm", "Beeper alarm", "repeat the DM pattern until a click or the time-out", meshcom_settings.node_beep_alarm != 0);
    _create_setup_switch_element("beeppol", "Beeper active low", "buzzer module triggered by a low level", meshcom_settings.node_beep_pol != 0);
    #endif

    #ifdef OneWire_GPIO
    _create_setup_switch_element("onewire", "1-Wire", "enable 1-Wire capability", bONEWIRE); // create Switch-Element inclucing Label and Description
    #endif

    _create_setup_switch_element("tempswap", "Temperature swap", "main sensor sent as outdoor (/O=), second sensor (1-Wire/SHT21) as indoor (/T=)", meshcom_settings.node_temp_swap != 0); // TEMP-SWAP-01

    web_client.println("</div>");
    web_client.println("<div class=\"grid grid3\">");

    #ifndef BOARD_T_DECK_PRO
    int iButtonPin = 0;
    #ifdef BUTTON_PIN
        iButtonPin = BUTTON_PIN;
    #else
        iButtonPin = 99;
    #endif

    if(meshcom_settings.node_button_pin > 0)
        iButtonPin = meshcom_settings.node_button_pin;

    _create_setup_textinput_element("ubgpio", "Userbutton GPIO", String(iButtonPin), "0", "buttongpio", 3, false, false); // create Textinput-Element including Label and Button
    #endif

    web_client.println("</div>");
    web_client.println("<div class=\"grid grid2\">");

    _create_setup_switch_element("button", "Userbutton", "enable user-button", bButtonCheck); // create Switch-Element inclucing Label and Description

    web_client.println("</div>");

    web_client.println("<div class=\"grid grid3\">");

    #if defined(ANALOG_PIN)
    _create_setup_textinput_element("angpio", "Analog GPIO", String(meshcom_settings.node_analog_pin), "2", "angpio", 3, false, false);                // create Textinput-Element including Label and Button
    _create_setup_textinput_element("afactor", "Analog Factor", String(meshcom_settings.node_analog_faktor, 6), "1.000", "afactor", 10, false, false); // create Textinput-Element including Label and Button
    _create_setup_textinput_element("aslope", "Analog Slope", String(meshcom_settings.node_analog_slope, 6), "1.000", "aslope", 10, false, false); // create Textinput-Element including Label and Button
    _create_setup_textinput_element("aoffset", "Analog Offset", String(meshcom_settings.node_analog_offset, 6), "0", "aoffset", 3, false, false); // create Textinput-Element including Label and Button
    #endif

    web_client.println("</div>");
    web_client.println("<div class=\"grid grid2\">");

    #if defined(ANALOG_PIN)
    _create_setup_switch_element("analogcheck", "Analog", "enable analog GPIO measurement", bAnalogCheck); // create Switch-Element inclucing Label and Description
    #endif
    #if defined(ENABLE_BMX280)
    _create_setup_switch_element("bmp", "BMP280", "enable BMP280 sensor", bBMPON);                         // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("bme", "BME280", "enable BME280 sensor", bBMEON);                         // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("680", "BME680", "enable BME680 sensor", bBME680ON);                      // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("811", "MCU811", "enable MCU811 sensor", bMCU811ON);                      // create Switch-Element inclucing Label and Description
    #endif
    #if defined (ENABLE_INA226)
    _create_setup_switch_element("ina226", "INA226", "enable INA226 sensor", bINA226ON);                   // create Switch-Element inclucing Label and Description
    _create_setup_switch_element("inatx", "INA226 transmit", "send the INA226 values in the position frame (off: weather tags)", meshcom_settings.node_inatx);
    #endif
    #if defined(ENABLE_AHT20)
    _create_setup_switch_element("aht20", "AHT20", "enable AHT20 sensor", bAHT20ON);                       // create Switch-Element inclucing Label and Description
    #endif
    #if defined(ENABLE_LTR390)
    _create_setup_switch_element("uv", "UV (LTR390)", "enable LTR390 UV sensor", bUVON);
    #endif
    #if defined(ENABLE_WIND)
    _create_setup_switch_element("wind", "Anemometer", "enable anemometer (reed contact)", bWINDON);
    #endif
    #if defined(ENABLE_SHT21)
    _create_setup_switch_element("sht21", "SHT21", "enable SHT21 sensor", bSHT21ON);                       // create Switch-Element inclucing Label and Description
    #endif
    #if defined(ENABLE_SOFTSER)
    _create_setup_switch_element("softser", "SoftSer", "enable software serial console", bSOFTSERON);      // create Switch-Element inclucing Label and Description
    #endif

    web_client.println("</div>");
    
    web_client.println("<div class=\"grid grid3\">");
    _create_setup_textinput_element("tempoffi", "Indoor Temp Offset", String(meshcom_settings.node_tempi_off), "0.0", "tempoffsetindoor", 6, false, false);                // create Textinput-Element including Label and Button
    _create_setup_textinput_element("tempoffa", "Outdoor Temp Offset", String(meshcom_settings.node_tempo_off), "0.0", "tempoffsetoutdoor", 6, false, false); // create Textinput-Element including Label and Button
    web_client.println("</div>");

    // TELE-WEB-01: APRS telemetry lists. Validation lives in the console setters (telemetry_parm.h).
    {
        web_client.println("<label class=\"cardlabel\">Telemetry (APRS PARM / UNIT)</label>");
        web_client.println("<div class=\"grid grid3\">");

        char tonclick[160];
        char tcaption[40];
        snprintf(tcaption, sizeof(tcaption), "<i class=\"btncheckmark\"></i>");

        // PARM / UNIT: an empty field is sent as "none" (clears the list)
        web_client.printf("<label for=\"telparm\">PARM :</label>\n");
        web_client.printf("<input type=\"text\" name=\"telparm\" id=\"telparm\" value=\"%s\" maxlength=\"49\" size=\"10\" placeholder=\"Temp,Hum,Press\">\n", htmlEscape(String(meshcom_settings.node_parm)).c_str());
        snprintf(tonclick, sizeof(tonclick), "setvalue('parm', document.getElementById('telparm').value||'none', false)");
        uic_button(&web_client, tonclick, tcaption);

        web_client.printf("<label for=\"telunit\">UNIT :</label>\n");
        web_client.printf("<input type=\"text\" name=\"telunit\" id=\"telunit\" value=\"%s\" maxlength=\"49\" size=\"10\" placeholder=\"degC,%%,hPa\">\n", htmlEscape(String(meshcom_settings.node_unit)).c_str());
        snprintf(tonclick, sizeof(tonclick), "setvalue('unit', document.getElementById('telunit').value||'none', false)");
        uic_button(&web_client, tonclick, tcaption);

        // VALUES: five selects, joined to a comma list by the button ("none" if all are empty)
        #if defined(ENABLE_LTR390) || defined(ENABLE_WIND)
        const size_t telKeyCount = telValueKeywordCount(true);
        #else
        const size_t telKeyCount = telValueKeywordCount(false);
        #endif

        char telSel[TEL_LIST_MAX_ITEMS][TEL_LIST_MAX_BYTES + 1];
        for(int i = 0; i < TEL_LIST_MAX_ITEMS; i++)
            telValuesSlot(meshcom_settings.node_values, i, telSel[i], sizeof(telSel[i]));

        web_client.println("<label for=\"telv1\">VALUES :</label>");
        web_client.println("<div style=\"grid-column:2/-1\">");
        for(int i = 0; i < TEL_LIST_MAX_ITEMS; i++)
        {
            web_client.printf("<select id=\"telv%i\" name=\"telv%i\">", i + 1, i + 1);
            web_client.printf("<option value=\"\"%s>-</option>", telSel[i][0] ? "" : " selected");
            bool telOffered = (telSel[i][0] == 0);
            for(size_t k2 = 0; k2 < telKeyCount; k2++)
            {
                const bool telIsSel = strcmp(telSel[i], TEL_VALUE_KEYWORDS[k2]) == 0;
                if(telIsSel) telOffered = true;
                web_client.printf("<option value=\"%s\"%s>%s</option>", TEL_VALUE_KEYWORDS[k2], telIsSel ? " selected" : "", TEL_VALUE_KEYWORDS[k2]);
            }
            // a stored keyword this build does not offer (imported config, wx keyword on a non-wx build)
            // stays visible instead of silently showing "-"
            if(!telOffered)
            {
                const String telX = htmlEscape(String(telSel[i]));
                web_client.printf("<option value=\"%s\" selected>%s (unsupported)</option>", telX.c_str(), telX.c_str());
            }
            web_client.println("</select>");
        }
        web_client.println("</div>");

        web_client.println("<span></span>");
        if(memcmp(meshcom_settings.node_values, "T:", 2) == 0)
            web_client.println("<span class=\"font-small\">Stored VALUES is a leftover of the SOFTSER app and is not sent; set the five slots and press the button.</span>");
        else
            web_client.println("<span class=\"font-small\">Set the five value slots, then press the button.</span>");
        char vonclick[320];
        snprintf(vonclick, sizeof(vonclick),
                 "var v=[];for(var i=1;i<=5;i++)v.push(document.getElementById('telv'+i).value);while(v.length&&!v[v.length-1])v.pop();setvalue('values', v.length?v.join(','):'none', false)");
        uic_button(&web_client, vonclick, tcaption);

        _create_setup_textinput_element("telptime", "Telemetry interval (min, 5-120)", String(meshcom_settings.node_parm_time), "15", "ptime", 3, false, false);

        web_client.println("</div>");
        web_client.println("<div class=\"font-small\">PARM and UNIT: up to 13 entries (5 values + 8 bits), VALUES: 5 slots, a gap stays an empty slot; max 49 bytes each. With PARM set, the position beacon carries no weather tags, which frees room for the APRS name and comment; the values then go out as telemetry frames every interval, but only when PARM, UNIT and VALUES are all set. Enter none to clear.</div>");
    }

    web_client.println("</div>");

    // Groups Settings Section
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Groups / Messaging</label>");
    web_client.println("<span>Open this for messaging-groups-related settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid2\">");

    for (int i = 0; i < (int)sizeof(meshcom_settings.node_gcb) / (int)sizeof(meshcom_settings.node_gcb[0]); i++)
    {
        web_client.printf("<label for=\"grp%i\">Listen to Group:</label>\n", i);
        web_client.printf("<input type=\"text\" id=\"grp%i\" value=\"%i\" maxlength=\"5\" size=\"20\" placeholder=\"0\"/>\n", i, meshcom_settings.node_gcb[i]);
    }
    web_client.println("<i></i>");
    web_client.println("<button onclick=\"setvalue('setgrc', (document.getElementById('grp0').value+';'+document.getElementById('grp1').value+';'+document.getElementById('grp2').value+';'+document.getElementById('grp3').value+';'+document.getElementById('grp4').value+';'+document.getElementById('grp5').value),false)\"><i class=\"btncheckmark\"></i></button>");

    _create_setup_switch_element("nomsgall", "No MSG All", "do not show messages send to all", bNoMSGtoALL); // create Switch-Element inclucing Label and Description

    web_client.println("</div>");
    web_client.println("</div>");

#if defined(ENABLE_MSGSTORE)
    // Store node card (stage 3, docs/dm-stage3-wave-plan-20260914.md / M7). The mode select is
    // hand-built like --maxhop above rather than _create_setup_switch_element, because it has
    // four states and switching away from "off" must confirm() first and revert the select on
    // cancel -- a plain on/off switch can't carry that. storecall/storetime/storeslots are
    // ordinary text settings and do fit _create_setup_textinput_element.
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Store node</label>");
    web_client.println("<span>Open this for the message store node settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"cardbody\">"); // one body div: the sub-grids below live inside it
    web_client.println("<div class=\"grid grid2\">");
    {
        static const char *s_storemode_val[4] = {"off", "own", "list", "heard"};
        static const char *s_storemode_lbl[4] = {"off", "own callsign, all SSIDs", "callsign list", "every station heard directly (12 h)"};
        const char *cur_mode = msgstoreModeName(msgstoreMode());

        web_client.println("<label for=\"storemode\">Store messages for</label>");
        web_client.printf("<select id=\"storemode\" name=\"storemode\" data-prev=\"%s\" onchange=\"var s=this;if(s.value!='off' && !confirm('This node must run 24/7 on continuous power. Stored messages live in RAM only; a reboot discards all of them without notice.')){s.value=s.getAttribute('data-prev');return;}s.setAttribute('data-prev',s.value);setvalue('store',s.value,true);\">\n", cur_mode);
        for (int im = 0; im < 4; im++)
        {
            web_client.printf("\t<option value=\"%s\" %s>%s</option>\n", s_storemode_val[im], (strcmp(s_storemode_val[im], cur_mode) == 0) ? "selected" : "", s_storemode_lbl[im]);
        }
        web_client.println("</select>");
    }
    // Textfelder liefern Label + Feld + Knopf, brauchen also grid3 (wie die Node-Karte oben).
    web_client.println("</div><div class=\"grid grid3\">");
    _create_setup_textinput_element("storecall", "Callsign list (list mode, up to 16)", msgstoreListCsv(), "OE1KBC-4,DK5EN-14", "storecall", MSGSTORE_LIST_MAX * MSGSTORE_CALL_MAX, false, false);
    _create_setup_textinput_element("storetime", "Hold time in hours (1 to 168)", String(msgstoreHoldHours()), "24", "storetime", 3, false, false);
    _create_setup_textinput_element("storeslots", "Slots (1 to 50)", String(msgstoreSlots()), "50", "storeslots", 3, false, false);
    web_client.println("</div><div class=\"grid grid2\">");
    _create_setup_switch_element("storenotice", "Notify sender", "tell the sender when a message is held", msgstoreNotice()); // stage 4: --storenotice on|off
    web_client.println("</div>");
    web_client.printf("<div class=\"mbx-warn\"><b>Before you switch this on.</b> This node must run 24/7 on continuous power. Stored messages live in RAM only; a reboot discards all of them without notice, and nobody is told. About %.1f kB of RAM is reserved for %u slots.</div>\n",
                       (float)(msgstoreSlots() * sizeof(struct MsgStoreEntry)) / 1024.0f, (unsigned)msgstoreSlots());
    web_client.println("</div>"); // cardbody
    web_client.println("</div>");
#endif

    // BLK-01: blocked callsigns card (not tied to the store node).
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Blocked callsigns</label>");
    web_client.println("<span>Open this to drop frames from unwanted stations.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"cardbody\">");
    web_client.println("<div class=\"grid grid3\">");
    {
        char blkcsv[BLOCKLIST_CSV_MAX];
        blockListGet(blkcsv, sizeof(blkcsv));
        _create_setup_textinput_element("blockcall", "Callsign list (up to 16)", String(blkcsv), "DL1ABC,DL2XYZ-12", "blockcall", BLOCKLIST_CSV_MAX + BLOCKLIST_MAX, false, false);
    }
    web_client.println("</div>");
    web_client.println("<div class=\"mbx-warn\">Frames from, or relayed by, a listed call are dropped: not shown, not uploaded, not relayed. A call without SSID blocks all its SSIDs. An empty field clears the list.</div>");
    web_client.println("</div>"); // cardbody
    web_client.println("</div>");

    // Config Backup / Restore Section (CS-03)
    // The download is a plain navigation to /config.json -- the response
    // carries a Content-Disposition, so the browser saves it instead of
    // rendering it. uploadconfig() lives in the scaffold's script block
    // (this page is injected with innerHTML, an inline <script> would not run).
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Config Backup / Restore</label>");
    web_client.println("<span>Open this to save the whole node configuration to a file, or to restore it.</span>\n");
    web_client.println("<button class=\"cardtoggle\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid2\">");
    web_client.println("<span><b>The file contains secrets in clear text</b> &ndash; the WiFi password, the web password and the BT code. Keep it like a password store.</span><i></i>");
    web_client.println("<span>Download the configuration as JSON</span>");
    web_client.println("<button onclick=\"window.location='/config.json';\">download</button>");
    web_client.println("<span>Restore a configuration file. The node checks the layout version and the checksum, applies all values at once and then reboots.</span><i></i>");
    web_client.println("<input type=\"file\" id=\"cfgfile\" accept=\".json,application/json\">");
    web_client.println("<button onclick=\"uploadconfig();\">restore</button>");
    web_client.println("</div></div>");

    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

#endif
