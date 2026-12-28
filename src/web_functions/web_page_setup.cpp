#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "settings_sanitize.h"   // txPowerAllowed(), txPowerClamp()
#include "web_page_common.h"
#include "gps_functions.h"   // nodeAltNow()
#include "alt_qnh.h"   // ALT_UNSET, altKnown()
#include "tbeam1w_pa_cap.h"   // TBEAM1W-PWR-02: T-Beam 1W power text; lost in the page split (7eee254d)
#include "lowpower_profile.h"   // MC_LP_SUPPORTED (the "Low power" switch)
#include "esp32/pa_control.h"   // paHasRxBypass()
#include "pos_precision.h"   // WEB-UI-02 D2: POSPRE_NAMES for the position precision select
#include "../phone_gw_core.h"   // HAS_PHONE_GW
#include "web_page_cards.h"   // webTelemetryCard(), webAprsWxCard()
#include "aprs_wx_fields.h"   // aprsWxFieldsMaskOrDefault(): the effective APRS-IS field list for data-fields
#include "pos_ina226_tx.h"   // POSFRAME-BUILDER: posTagSet(), why the classic frame left /B /A /N out
#include <batt_functions.h>   // battHardwarePresent(): a missing /B= is "no battery" or "telemetry is on"
#include "web_pos_frame.h"   // POS-CFG-01 w5: webPosFrameTag(), the tag block of the position payload; POSFRAME-BUILDER: webPosValMax(), webPosValSource()

// ---------------------------------------------------------------------------------------------------------------------
// WEB-UI-02: small helpers of the setup page (one header per card, the check-mark button of a select, hints).
// The card classes (collapsablecard / cardlabel / cardtoggle / cardopen) are the ones mc.js (togglecard, mcCardsApply)
// and the web tests rely on. gridClass "grid2" = label + switch rows, "grid3" = label + field + button rows,
// nullptr = the caller opens its own body.
// ---------------------------------------------------------------------------------------------------------------------
static void setupCardOpen(const char *title, const char *hint, bool open, const char *gridClass)
{
    web_client.printf("<div class=\"cardlayout collapsablecard%s\">\n", open ? " cardopen" : "");
    web_client.printf("<label class=\"cardlabel\">%s</label>\n", title);
    web_client.printf("<span>%s</span>\n", hint);
    // BITV: the toggle has no text, so it carries its name and state (mc.js keeps aria-expanded in sync)
    web_client.printf("<button class=\"cardtoggle\" aria-label=\"Open/close %s\" aria-expanded=\"%s\" onclick=\"togglecard(this);\"><i></i></button>\n", title, open ? "true" : "false");
    if (gridClass != nullptr)
        web_client.printf("<div class=\"grid %s\">\n", gridClass);
}

void webSymbolPickerButton(char symTable, char symCode);   // web_functions.cpp (SYMPICK: the sprite tag lives where web_assets.h is included)

static void setupGrid(const char *gridClass)   // close the open grid, start the next one inside the same card
{
    web_client.printf("</div><div class=\"grid %s\">\n", gridClass);
}

static void setupCardClose()
{
    web_client.println("</div></div>");
}

// the check-mark button of a select: sends the selected value as setparam <param>
static void setupSelButton(const char *selId, const char *param, const char *label)
{
    char onclick[100];
    char caption[120];
    snprintf(onclick, sizeof(onclick), "setvalue('%s', document.getElementById('%s').value,false)", param, selId);
    _setup_check_caption(caption, sizeof(caption), label);
    uic_button(&web_client, onclick, caption);
}

static void setupOption(const char *value, const char *label, bool selected)
{
    web_client.printf("\t<option value=\"%s\"%s>%s</option>\n", value, selected ? " selected" : "", label);
}

// hint line pointing at the Pins page (it owns every GPIO number); the link is a no-op without a Pins nav entry
static void setupPinsHint(const char *what)
{
    web_client.printf("<p class=\"hint\">%s: see page <a href=\"#\" onclick=\"var b=document.querySelector('.nav_button[title=Pins]');if(b)loadPage('pins',b,true);return false;\">Pins</a>.</p>\n", what);
}

// latitude / longitude: shown with 4 decimals (about 11 m) as text and placeholder only. The field starts EMPTY and
// the check mark sends nothing while it is empty, so the shortened text is never written back over the stored
// full-precision position.
static void setupPosInput(const char *id, const char *label, double cur, const char *param)
{
    char onclick[160];
    char caption[120];
    snprintf(onclick, sizeof(onclick), "var v=document.getElementById('%s').value.trim();if(v)setvalue('%s',v,false)", id, param);
    _setup_check_caption(caption, sizeof(caption), label);
    const String now = String(cur, 4);
    web_client.printf("<label for=\"%s\">%s:</label>\n", id, label);   // WEB-UI-02: the placeholder shows the stored value
    web_client.printf("<input type=\"text\" name=\"%s\" id=\"%s\" value=\"\" maxlength=\"12\" size=\"10\" inputmode=\"decimal\" placeholder=\"%s\">\n", id, id, now.c_str());
    uic_button(&web_client, onclick, caption);
}

// like latitude and longitude, the altitude field starts empty and its placeholder shows the
// altitude in use (nodeAltNow(): GPS while it has a fix, else the stored one); only a typed value is sent (--setalt)
static void setupAltInput()
{
    char caption[120];
    const int altNow = nodeAltNow();
    const String now = altKnown(altNow) ? String(altNow) : String("not set");
    _setup_check_caption(caption, sizeof(caption), "Altitude (meter)");
    web_client.println("<label for=\"altitude\">Altitude (meter):</label>");
    web_client.printf("<input type=\"text\" name=\"altitude\" id=\"altitude\" value=\"\" maxlength=\"5\" size=\"10\" inputmode=\"numeric\" placeholder=\"%s\">\n", now.c_str());
    char onclick[100];
    snprintf(onclick, sizeof(onclick), "var v=document.getElementById('altitude').value.trim();if(v)setvalue('setalt',v,false)");
    uic_button(&web_client, onclick, caption);
}

// does the node run the sensor behind a telemetry keyword (TelSensor of telemetry_parm.h)?
static bool setupTelSensorOn(TelSensor s)
{
    switch (s)
    {
        case TEL_SENS_ENV:     return bBMPON || bBMEON || bBME680ON || bSHT21ON || bAHT20ON || bBMP3ON;
        case TEL_SENS_ONEWIRE: return bONEWIRE;
        case TEL_SENS_BME680:  return bBME680ON;
        case TEL_SENS_MCU811:  return bMCU811ON;
        case TEL_SENS_INA226:  return bINA226ON;
        case TEL_SENS_LTR390:  return bUVON;
        case TEL_SENS_WIND:    return bWINDON;
        default:               return true;   // TEL_SENS_ALWAYS
    }
}

// is the keyword offered by this build (the wx keywords only with their sensor driver)?
static bool setupTelSensorBuilt(TelSensor s)
{
#if !defined(ENABLE_LTR390)
    if (s == TEL_SENS_LTR390) return false;
#endif
#if !defined(ENABLE_WIND)
    if (s == TEL_SENS_WIND) return false;
#endif
    (void)s;
    return true;
}

/**
 * ###########################################################################################################################
 * delivers the setup-page to be injected into the scaffold
 * Card order: concept-web-ui-cleanup-20261212.md section 3 (17 cards, "Station" open by default).
 */
// the sensor class behind a value of the position table (telemetry rules: setupTelSensorBuilt / setupTelSensorOn)
static TelSensor setupPosValSensor(char letter)
{
    switch (letter)
    {
        case 'P': case 'H': case 'T': case 'F': case 'Q': return TEL_SENS_ENV;
        case 'O': return TEL_SENS_ONEWIRE;
        case 'G': return TEL_SENS_BME680;
        case 'C': return TEL_SENS_MCU811;
        case 'U': case 'I': return TEL_SENS_INA226;
        case 'S': return TEL_SENS_LTR390;
        default:  return TEL_SENS_ALWAYS;   // 'D': MCP23017 bits, present says it
    }
}

// why a mandatory tag is not in the frame now: the source text of its row in the builder (never empty)
static const char *posAbsentReason(bool hasFrame, bool telHeld, const char *own)
{
    if (!hasFrame)
        return "no position yet";
    if (telHeld)
        return "not sent now: telemetry is on";
    return own;
}

// WEB-UI-02: the position settings live on the Position page, next to the values
// they set. The page refreshes itself; mc.js autorefresh() skips while a field of the page has the focus.
// POS-CFG-01 w5: card "Position frame" (concept-pos-frames section 4.1): what the frame must carry (fixed rows with their
// bytes from the firmware's own frame), what the user sets, and the preview with payload bytes and airtime.
void webPositionCard()
{
    char dropped[40];
    dropped[0] = '\0';
    int tagsAt = -1;
    const String pf = buildOwnPositionPayload(true, dropped, sizeof(dropped), &tagsAt);   // same dry run as the Info page row
    const bool hasFrame = pf.length() >= 19;
    setupCardOpen("Position frame and Sensor Data", "What the position beacon carries: the mandatory parts and the values you choose, within the byte budget.", true, "grid3");
    // POSFRAME-BUILDER: the old locked-row table (position, symbol, /B /A /N /R) is gone; the builder below shows them
    setupPosInput("latitude", "Latitude (+/-)", nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c), "setlat");
    setupPosInput("longitude", "Longitude (+/-)", nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c), "setlon");
    setupAltInput();
    web_client.println("<p class=\"hint\">Altitude in use: from GPS while it has a fix, else the stored one. Type a value to store it; -1 clears it.</p>");
    { // WEB-UI-02 D2: position precision of the beacon, Track and APRS-IS (setparam posprec -> --posprec)
        static const char *const preLbl[POSPRE_COUNT] = {"exact", "0.01'", "0.1'", "1'", "10'"};
        web_client.println("<label for=\"posprec\">Position precision:</label>");
        web_client.println("<select id=\"posprec\" name=\"posprec\">");
        for (int i = 0; i < (int)POSPRE_COUNT; i++)
            setupOption(POSPRE_NAMES[i], preLbl[i], meshcom_settings.node_pospre == i);
        web_client.println("</select>");
        setupSelButton("posprec", "posprec", "Position precision");
    }
    // moved from the APRS card (one place per setting)
    // SYMPICK: picker button + dialog (mc.js block SYMPICK-JS); a pick saves symid, then symcd. All boards: 32 tiles + names.
    web_client.println("<label for=\"symbtn\">Symbol:</label>");
    webSymbolPickerButton(meshcom_settings.node_symid, meshcom_settings.node_symcd);
    web_client.println("<span></span>");
    _create_setup_textinput_element("pfcomment", "APRS Comment", String(meshcom_settings.node_atxt), "aprstext", "atxt", 25, false, false);
    _create_setup_textinput_element("pfname", "Operator Name", String(meshcom_settings.node_name), "aprsname", "setname", 25, false, false);
    web_client.println("<p class=\"hint\">Comment and name count toward the frame budget in the builder below; shorten them when the frame is too long.</p>");
    setupGrid("grid2");
    #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
    _create_setup_switch_element("gps", "GPS", "enable GPS", bGPSON);
    #endif
    _create_setup_switch_element("track", "Track", "enable display of SmartBeaconing", bDisplayTrack, TRACK_WARNING_TEXT, bDisplayTrack); // TRK-01: Warnhinweis neben dem Switch
    web_client.println("</div>");   // end of the switch grid; the builder and the preview are not grid rows
    // POSFRAME-BUILDER w3a (D1, D9-D11): the frame builder. posparmk, uvtag and inatx have no switch any more (console
    // --posparmkeep / --uvtag / --inatx edit the same selection), the interval is the select below, the temperature
    // swap is the select of the builder rows. Markup contract with mc.js (posframe builder, id prefix "pos").
    {
        const bool inUse = posValsInUse(meshcom_settings.node_posvals);
        size_t pbA = 0, pbN = 0, pbG = 0;
        bool pbT = false;
        posBudgetInputs(&pbA, &pbN, &pbG, &pbT);
        PosValueNow now[16];
        const size_t nNow = posValuesNow(now, 16);
        char kw[POS_VALS_KW_MAX];
        if (inUse)
            posValsToKw(meshcom_settings.node_posvals, kw, sizeof(kw));
        else
        {   // the classic frame: the values its own dry frame really sends (not those that merely have a reading), in table order;
            // the swapped temperatures are mapped back to temp / onewire (webPosClassicLetters, host-testable)
            char cl[16];
            kw[0] = '\0';
            if (webPosClassicLetters(pf.c_str(), tagsAt, meshcom_settings.node_temp_swap != 0, cl, sizeof(cl)) > 0)
                posValsToKw(cl, kw, sizeof(kw));
        }
        char left[POS_VALS_KW_MAX];   // "" = nothing was left out (posValsToKw("") would say "off")
        left[0] = '\0';
        if (posValsDroppedLast()[0] != '\0')
            posValsToKw(posValsDroppedLast(), left, sizeof(left));
        // the mandatory parts as the dry frame sends them ("" = absent), with their source text
        char tB[48], tA[48], tN[48], tR[48];
        const bool gpsOn =
        #if defined (ENABLE_GPS) or defined(BOARD_RAK4630) or defined(BOARD_HELTEC_T114) or defined(BOARD_T_ECHO)
            bGPSON;
        #else
            false;
        #endif
        const int nB = hasFrame ? webPosFrameTag(pf.c_str(), tagsAt, 'B', tB, sizeof(tB)) : 0;
        const int nA = hasFrame ? webPosFrameTag(pf.c_str(), tagsAt, 'A', tA, sizeof(tA)) : 0;
        const int nN = hasFrame ? webPosFrameTag(pf.c_str(), tagsAt, 'N', tN, sizeof(tN)) : 0;
        const int nR = hasFrame ? webPosFrameTag(pf.c_str(), tagsAt, 'R', tR, sizeof(tR)) : 0;
        char bsrc[56], asrc[56], nsrc[56], possrc[96], head[24];
        // the classic frame leaves /B /A /N out while --parm is set (and /N under INA226): then the reason is that, not a missing reading
        const bool parmSet = meshcom_settings.node_parm[0] != '\0' && strcmp(meshcom_settings.node_parm, "none") != 0;
        const PosTagSet classicTags = inUse ? POS_TAGS_WEATHER : posTagSet(parmSet, bINA226ON, meshcom_settings.node_inatx, meshcom_settings.node_posparmk);
        const bool telHeld = classicTags == POS_TAGS_NONE;
        const int altNow = nodeAltNow();   // the altitude in use, like the Position information page
        if (nB > 0) snprintf(bsrc, sizeof(bsrc), "battery %i %%", atoi(tB + 2)); else snprintf(bsrc, sizeof(bsrc), "%s", posAbsentReason(hasFrame, telHeld && battHardwarePresent(), "no battery reading on this board (USB)"));
        if (nA > 0 && altKnown(altNow)) snprintf(asrc, sizeof(asrc), "%i m, %s", altNow, gpsOn ? "GPS" : "stored"); else snprintf(asrc, sizeof(asrc), "%s", posAbsentReason(hasFrame, telHeld && altKnown(altNow), "not set"));
        if (nN > 0) snprintf(nsrc, sizeof(nsrc), "%i %s heard directly", atoi(tN + 1), atoi(tN + 1) == 1 ? "node" : "nodes"); else snprintf(nsrc, sizeof(nsrc), "%s", posAbsentReason(hasFrame, telHeld, classicTags == POS_TAGS_INA226 ? "not sent in the INA226 frame" : "no neighbour heard"));
        head[0] = '\0';
        if (hasFrame)
        {
            snprintf(head, sizeof(head), "%.19s", pf.c_str());
            snprintf(possrc, sizeof(possrc), "%s, precision %s; symbol %c%c", gpsOn ? "GPS" : "stored position", POSPRE_NAMES[meshcom_settings.node_pospre < POSPRE_COUNT ? meshcom_settings.node_pospre : 0], pf.c_str()[8], pf.c_str()[18]);
        }
        else
            snprintf(possrc, sizeof(possrc), "no position set");
        const int ptime = meshcom_settings.node_postime > 0 ? (int)meshcom_settings.node_postime : (int)POSINFO_INTERVAL;
        web_client.printf("<div id=\"poscard\" data-posvals=\"%s\" data-inuse=\"%i\" data-tswap=\"%i\" data-postime=\"%i\" data-budget=\"%i\" data-atxt=\"%u\" data-name=\"%u\" data-grc=\"%u\" data-left=\"%s\"\n",
                          htmlEscape(String(kw)).c_str(), inUse ? 1 : 0, meshcom_settings.node_temp_swap != 0 ? 1 : 0, ptime, POS_TEXT_BUDGET, (unsigned)pbA, (unsigned)pbN, (unsigned)pbG, htmlEscape(String(left)).c_str());
        web_client.printf(" data-b=\"%s\" data-bsrc=\"%s\" data-a=\"%s\" data-asrc=\"%s\" data-n=\"%s\" data-nsrc=\"%s\" data-r=\"%s\" data-pos=\"%s\" data-possrc=\"%s\">\n",
                          htmlEscape(String(nB > 0 ? String("/") + tB : String(""))).c_str(), htmlEscape(String(bsrc)).c_str(),
                          htmlEscape(String(nA > 0 ? String("/") + tA : String(""))).c_str(), htmlEscape(String(asrc)).c_str(),
                          htmlEscape(String(nN > 0 ? String("/") + tN : String(""))).c_str(), htmlEscape(String(nsrc)).c_str(),
                          htmlEscape(String(nR > 0 ? String("/") + tR : String(""))).c_str(), htmlEscape(String(head)).c_str(), htmlEscape(String(possrc)).c_str());
        web_client.println("<p class=\"hint\">Available values: click or press Enter on a value to add it to the frame, or drag it onto a row. A value already in the frame is greyed out.</p>");
        web_client.println("<div id=\"pospool\">");
        for (size_t i = 0; i < nNow; i++)
        {
            const PosValueDef *d = posValueByLetter(now[i].letter);
            if (d == NULL)
                continue;
            char mx[24];
            webPosValMax(mx, sizeof(mx), d->letter);
            // a sensor this build does not have gets no chip (the telemetry pool does the same), unless the stored
            // selection holds it (set on the console): then the chip stays so the browser counts its longest tag
            // like the node's budget check does; it never has a reading (data-off)
            if (!setupTelSensorBuilt(setupPosValSensor(d->letter)) &&
                !(posValsInUse(meshcom_settings.node_posvals) && strchr(meshcom_settings.node_posvals, d->letter) != NULL))
                continue;
            web_client.printf("<span class=\"telchip\" data-kw=\"%s\" data-unit=\"%s\" data-now=\"%s\" data-max=\"%s\" data-src=\"%s\"%s></span>\n",
                              d->kw, htmlEscape(String(d->unit)).c_str(), htmlEscape(String(now[i].tag)).c_str(), htmlEscape(String(mx)).c_str(),
                              htmlEscape(String(webPosValSource(d->letter))).c_str(), now[i].present ? "" : " data-off=\"1\"");   // data-off: built, but no reading now
        }
        web_client.println("</div>");
        web_client.println("<div id=\"posrows\"></div>");
        // D11: five web values, the console --postime stays free; any other stored value is shown as an extra option (Q2)
        static const int ptimes[] = {900, 1200, 1800, 2700, 3600};
        static const char *const plabels[] = {"15 min", "20 min", "30 min (default)", "45 min", "60 min"};
        web_client.println("<div class=\"telbar\"><label for=\"posptime\">Interval:</label><select id=\"posptime\">");
        bool known = false;
        for (size_t i = 0; i < sizeof(ptimes) / sizeof(ptimes[0]); i++)
        {
            web_client.printf("<option value=\"%i\"%s>%s</option>\n", ptimes[i], ptimes[i] == ptime ? " selected" : "", plabels[i]);
            known = known || ptimes[i] == ptime;
        }
        if (!known)
            web_client.printf("<option value=\"%i\" selected>custom (%i min)</option>\n", ptime, (ptime + 30) / 60);
        web_client.println("</select><button type=\"button\" id=\"posreset\" aria-label=\"Reset position frame builder\">Reset</button>"
                           "<button type=\"button\" id=\"possave\" aria-label=\"Save position frame settings\"><i class=\"btncheckmark\"></i></button></div>");
        web_client.println("<p class=\"hint\">Save comment and name first; they count with their saved value.</p>");   // posBudgetInputs() reads the stored fields
        web_client.println("<pre id=\"posprev\"></pre>");
        web_client.println("<div id=\"posstat\" role=\"status\" aria-live=\"polite\"></div>");
        web_client.println("<p class=\"hint\">Bytes counts each value now and at its longest (a temperature of 1.3 is 6 bytes, -17.8 is 8). Comment, name and tags together must fit 100 bytes with every value at its longest, so a frame never loses a value later when the weather changes; a selection that does not fit is marked red and cannot be saved. Mandatory parts are sent whenever the node has a value and cannot be removed or moved. Comment and name come from their fields above and count with their current length; nothing is dropped behind your back. The two temperatures can trade places: choose in Sent as which one goes as indoor /T= and which as outdoor /O=. Values that also go out in telemetry are marked \"also in telemetry\".</p>");
        web_client.println("</div>");
    }

    // Preview: the frame the beacon would carry now. Air time: mc.js posFrameInit() (Semtech formula) from the data attributes.
    // On-air frame = payload + 6 (type, 4-byte id, flags/hop: encodeStartAPRS, aprs_functions.cpp:1057-1064) + call + ">" + "*"
    // + payload type byte (aprs_functions.cpp:1078-1080) + 9 trailer bytes (0x00, HW, MOD, FCS 2, FW, last HW, FW sub, 0x7E:
    // encodeAPRS, aprs_functions.cpp:1136-1166).
    const int ovh = 6 + (int)strlen(meshcom_settings.node_call) + 1 + 1 + 1 + 9;
    const int pre = meshcom_settings.node_preamplebits > 0 ? meshcom_settings.node_preamplebits : LORA_PREAMBLE_LENGTH;
    web_client.printf("<div id=\"pfcard\" class=\"pfprev\" data-sf=\"%i\" data-bw=\"%i\" data-cr=\"%i\" data-pre=\"%i\" data-ovh=\"%i\" data-plen=\"%u\" data-int=\"%lu\" data-hops=\"%i\">\n",
                      getSF(), (int)(getBW() * 1000.0f + 0.5f), getCR(), pre, ovh, (unsigned)(hasFrame ? pf.length() : 0), (unsigned long)posinfo_interval, meshcom_settings.max_hop_pos);
    web_client.println("<span class=\"pfcap\" id=\"pfcap\">Preview: the frame the next beacon carries</span>");
    if (hasFrame)
        web_client.printf("<pre class=\"pfpre\" id=\"pfpre\" aria-label=\"Position frame preview\">%s</pre>\n<p class=\"hint\" id=\"pfbytes\">payload %u bytes</p>\n", htmlEscape(pf).c_str(), (unsigned)pf.length());
    else
        web_client.println("<pre class=\"pfpre\" id=\"pfpre\" aria-label=\"Position frame preview\">none (no position set)</pre>");
    if (dropped[0])
        web_client.printf("<p class=\"hint\">dropped for the text budget: %s</p>\n", htmlEscape(String(dropped)).c_str());
    web_client.println("<p class=\"hint\" id=\"pfair\" role=\"status\"></p>");
    web_client.println("</div>");
    web_client.println("</div>");   // the grid was closed above: only the card is left
}

// WEB-UI-02: the temperature offsets live on the WX page, next to the temperatures (the swap moved to the position builder, POSFRAME-BUILDER D9).
void webTempCard()
{
    // Offsets belong to the sensor (main: node_tempi_off, second: node_tempo_off). Which sensor goes out as /T= and which
    // as /O= is chosen in the position frame builder (POSFRAME-BUILDER D9), not here.
    const String mainName = webTempMainName();
    const String secondName = webTempSecondName();
    setupCardOpen("Temperature", "Open this for the offsets of the two temperature sensors. Which one is sent as indoor /T= or outdoor /O= is set in the position frame builder on the Position page.", false, "grid3");
    {
        char lbl[96];
        snprintf(lbl, sizeof(lbl), "Offset main sensor (%s), &deg;C", mainName.length() ? mainName.c_str() : "main");
        _create_setup_textinput_element("tempoffi", lbl, String(meshcom_settings.node_tempi_off), "0.0", "tempoffsetindoor", 6, false, false);
        snprintf(lbl, sizeof(lbl), "Offset second sensor (%s), &deg;C", secondName.length() ? secondName.c_str() : "second");
        _create_setup_textinput_element("tempoffa", lbl, String(meshcom_settings.node_tempo_off), "0.0", "tempoffsetoutdoor", 6, false, false);
    }
    setupCardClose();
}

// Telemetry over LoRa (TELE-WEB-02, moved from Settings to the WX page 2026-12-13): the script is the TELE-JS block of
// mc.js (telInit() after the fragment is in). One setvalue('telemetry', 'values|parm|unit|ptime'); the node validates again (telApplyAll).
void webTelemetryCard()
{
    setupCardOpen("Telemetry over LoRa", "Sends the chosen sensor values as APRS telemetry over LoRa (group 100001). Gateways pass them to the MeshCom server, which forwards them to APRS-IS under the node call; aprs.fi shows them as telemetry graphs. Values that also go out here are marked in the position frame builder above.", false, nullptr);
    web_client.printf("<div id=\"telcard\" data-values=\"%s\" data-parm=\"%s\" data-unit=\"%s\" data-ptime=\"%i\">\n",
                      htmlEscape(String(meshcom_settings.node_values)).c_str(), htmlEscape(String(meshcom_settings.node_parm)).c_str(),
                      htmlEscape(String(meshcom_settings.node_unit)).c_str(), (int)meshcom_settings.node_parm_time);
    if (memcmp(meshcom_settings.node_values, "T:", 2) == 0)
        web_client.println("<p class=\"hint\">The stored VALUES is a leftover of the SOFTSER app and is not sent; build the channels below and press the check mark.</p>");
    web_client.println("<p class=\"hint\">Available values: click or press Enter on a value to add it to the first free channel, or drag it onto a channel. A value already in a channel is greyed out.</p>");
    web_client.println("<div id=\"telpool\">");
    for (size_t i = 0; i < sizeof(TEL_KEYWORD_INFO) / sizeof(TEL_KEYWORD_INFO[0]); i++)
    {
        const TelKeywordInfo &ki = TEL_KEYWORD_INFO[i];
        if (!setupTelSensorBuilt(ki.sensor))
            continue;
        web_client.printf("<span class=\"telchip\" data-kw=\"%s\" data-label=\"%s\" data-unit=\"%s\"%s></span>\n", ki.kw, ki.label, ki.unit, setupTelSensorOn(ki.sensor) ? "" : " data-off=\"1\"");
    }
    web_client.println("</div>");
    web_client.println("<div id=\"telrows\"></div>");
    web_client.println("<div class=\"telbar\"><label for=\"telptime\">Interval (min, 5-120):</label>"
                       "<input id=\"telptime\" type=\"number\" min=\"5\" max=\"120\" step=\"1\">"
                       "<button type=\"button\" id=\"teloff\">Telemetry off</button>"
                       "<button type=\"button\" id=\"telsave\" aria-label=\"Save telemetry settings\"><i class=\"btncheckmark\"></i></button></div>");
    web_client.println("<pre id=\"telprev\"></pre>");
    web_client.println("<div id=\"telstat\" role=\"status\" aria-live=\"polite\"></div>");
    web_client.println("<p class=\"hint\">PARM and UNIT: up to 13 entries (5 values + 8 bits), VALUES: 5 slots, a gap stays an empty slot; max 49 bytes per list; sent every interval once all three are set.</p>");
    web_client.println("</div>");
    web_client.println("</div>");
}

// Weather to APRS-IS over Wi-Fi (MCFW-WX1, ESP32: the reports go out over Wi-Fi), moved from Settings to the WX page 2026-12-13.
// Writes go through the console commands (--aprswx, --aprswxint, --aprswxcall, --aprsis server|port|pass, --aprswxfields);
// the passcode is write-only. The configurator and the preview are the APRSWX-JS block of mc.js (awxInit()); chip
// availability uses the telemetry rules (setupTelSensorBuilt / setupTelSensorOn).
void webAprsWxCard()
{
    #if defined(ESP32)
    // the wx chips: kw = word of --aprswxfields, "wind"/"gust" need the wind sensor driver, the rest the ENV sensors; the second
    // temperature is the 1-Wire / SHT21 sensor (webTempSecondName() is empty when none of them is switched on)
    struct AwxChip { const char *kw; const char *label; TelSensor sensor; };
    static const AwxChip chips[] = {
        {"wind",       "wind",          TEL_SENS_WIND},
        {"gust",       "gust",          TEL_SENS_WIND},
        {"t:main",     "temp main",     TEL_SENS_ENV},
        {"t:second",   "temp second",   TEL_SENS_ONEWIRE},
        {"hum",        "hum",           TEL_SENS_ENV},
        {"b:qnh",      "press QNH",     TEL_SENS_ENV},
        {"b:station",  "press station", TEL_SENS_ENV},
    };
    setupCardOpen("Weather to APRS-IS over Wi-Fi", "Sends this node's weather data directly to APRS-IS over Wi-Fi, independent of LoRa. aprs.fi shows it as a weather station under the WX call. Every report carries the node position (rounded to the position precision) and the values chosen below. Needs a WX call that differs from the node call, an APRS-IS passcode and Wi-Fi.", false, "grid2");
    _create_setup_switch_element("aprswx", "Weather reports", "send a weather report to APRS-IS", meshcom_settings.node_aprswx != 0);
    web_client.println("</div>");   // end of the switch grid; the configurator and the preview are not grid rows
    web_client.println("<p id=\"awx_missing\" role=\"status\" style=\"color:var(--mcred);font-weight:bold\" hidden></p>");
    // data-fields = the list the node actually uses (canonical; an invalid stored value falls back to the default exactly like
    // the report builder, aprsWxFieldsMaskOrDefault): the configurator starts from it, never from raw NVS text; the preview may fail
    char awxEff[48];
    aprsWxFieldsToString(aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld), awxEff, sizeof(awxEff));
    web_client.printf("<div id=\"awxcard\" data-fields=\"%s\">\n", htmlEscape(String(awxEff)).c_str());
    web_client.println("<div id=\"awxpool\">");
    for (size_t i = 0; i < sizeof(chips) / sizeof(chips[0]); i++)
    {
        const AwxChip &c = chips[i];
        if (!setupTelSensorBuilt(c.sensor))
            continue;
        const bool on = (c.sensor == TEL_SENS_ONEWIRE) ? (setupTelSensorOn(c.sensor) || webTempSecondName().length() > 0) : setupTelSensorOn(c.sensor);
        web_client.printf("<span class=\"telchip\" data-kw=\"%s\" data-label=\"%s\"%s></span>\n", c.kw, c.label, on ? "" : " data-off=\"1\"");
    }
    web_client.println("</div>");
    web_client.println("<div id=\"awxrows\"></div>");
    web_client.println("<div class=\"telbar\"><button type=\"button\" id=\"awxsave\" aria-label=\"Save weather report fields\"><i class=\"btncheckmark\"></i></button></div>");
    web_client.println("<pre id=\"awxcmd\" style=\"font-family:monospace;white-space:pre-wrap;overflow-wrap:anywhere\"></pre>");
    web_client.println("<div id=\"awxstat\" role=\"status\" aria-live=\"polite\"></div>");
    web_client.println("<pre id=\"awxline\" style=\"font-family:monospace;white-space:pre-wrap;overflow-wrap:anywhere;padding:6px;border:solid 1px var(--mcline);border-radius:5px\"></pre>");
    web_client.println("<div id=\"awxtext\"></div>");
    web_client.println("<div id=\"awxlast\"></div>");
    web_client.println("</div>");
    web_client.println("<div class=\"grid grid3\">");
    _create_setup_textinput_element("aprswxint", "Interval (min, 5-1440)", String(meshcom_settings.node_aprswxint), "10", "aprswxint", 4, false, false);
    _create_setup_textinput_element("aprswxcall", "WX call (CALL-SSID)", String(meshcom_settings.node_aprswxcall), "not set", "aprswxcall", 9, false, false);
    _create_setup_textinput_element("aprsisserver", "Server", String(meshcom_settings.node_aprsisserver), "euro.aprs2.net", "aprsisserver", 39, false, false);
    _create_setup_textinput_element("aprsisport", "Port", String(meshcom_settings.node_aprsisport), "14580", "aprsisport", 5, false, false);
    _create_setup_textinput_element("aprsispass", "Passcode", "", meshcom_settings.node_aprsispass[0] ? "set" : "not set", "aprsispass", 15, true, false);
    web_client.println("<p class=\"hint\">Never shown, only whether it is set.</p>");   // belongs to the Passcode field above
    web_client.println("<label for=\"aprswx_send\">Weather report:</label>");   // field column of the grid3 above, not the check column
    // awxSendNow() (APRSWX-JS block of mc.js) reads the callfunction answer: a refusal comes with "why" and lands in #awx_sendst; then the preview is refreshed
    web_client.println("<button type=\"button\" id=\"aprswx_send\" onclick=\"awxSendNow()\">Send weather report now</button><span></span>");
    web_client.println("<p id=\"awx_sendst\" class=\"hint\" role=\"status\" style=\"color:var(--mcred);font-weight:bold\"></p>");
    setupCardClose();
    #endif
}

// WEB-UI-02: the analog input settings live on the Pins page, next to the pin assignment.
// Called from sub_page_pins() inside #content_inner. No analog pin on the board: one line instead of hiding silently.
// The alpha value is a combined number (adc_functions.cpp): xxxx.999 = filter coefficient 0.001..0.999, hundreds =
// output interval s, last two digits = sampling interval ms; there is no separate console command for the intervals.
void webAnalogCard()
{
    #if defined(ANALOG_PIN)
    setupCardOpen("Analog input", "Open this for the analog measurement at one GPIO (the pin is set in the table above).", false, "grid2");
    _create_setup_switch_element("analogcheck", "Analog", "enable analog GPIO measurement", bAnalogCheck);
    _create_setup_switch_element("afilter", "Analog filter", "smooth the measured value", bAnalogFilter);
    setupGrid("grid3");
    _create_setup_textinput_element("afactor", "Analog Factor", String(meshcom_settings.node_analog_faktor, 6), "1.000", "afactor", 10, false, false);
    _create_setup_textinput_element("aslope", "Analog Slope", String(meshcom_settings.node_analog_slope, 6), "1.000", "aslope", 10, false, false);
    _create_setup_textinput_element("aoffset", "Analog Offset (mV)", String(meshcom_settings.node_analog_offset, 6), "0", "aoffset", 3, false, false);
    #if defined(ESP32)
    _create_setup_textinput_element("aatten", "Attenuation (0-3)", String((int)meshcom_settings.node_analog_atten), "0", "aatten", 1, false, false);
    #endif
    _create_setup_textinput_element("aalpha", "Filter alpha (SSMM.aaa)", String(meshcom_settings.node_analog_alpha, 3), "0.100", "aalpha", 9, false, false);
    web_client.println("<p class=\"hint\">Alpha is one number: SS = output interval in s, MM = sampling interval in ms (2-99), aaa = filter coefficient (0.001-0.999).</p>");
    setupCardClose();
    const int pin = meshcom_settings.node_analog_pin;
    const bool pinSet = pin > 0 && pin < 99;
    const int alphaInt = (int)meshcom_settings.node_analog_alpha;
    web_client.println("<table class=\"table mw-600\" id=\"pn_analog\"><caption class=\"font-small\">Analog values (as of page load)</caption>");
    web_client.println("<thead><tr class=\"font-bold\"><th scope=\"col\">Value</th><th scope=\"col\">Now</th></tr></thead><tbody>");
    if (pinSet)
        web_client.printf("<tr><td>Pin</td><td>GPIO %i</td></tr>\n", pin);
    else
        web_client.println("<tr><td>Pin</td><td>not set, measurement paused</td></tr>");
    web_client.printf("<tr><td>ADC value</td><td>%.3f V</td></tr>\n", fAnalogValue);
    #if defined(ESP32)
    web_client.printf("<tr><td>Raw</td><td>%u</td></tr>\n", (unsigned)ADCraw);
    web_client.printf("<tr><td>Filtered 1</td><td>%.1f</td></tr>\n", ADCexp1);
    web_client.printf("<tr><td>Filtered 2</td><td>%.1f</td></tr>\n", ADCexp2);
    #endif
    web_client.printf("<tr><td>Factor</td><td>%.6f</td></tr>\n", meshcom_settings.node_analog_faktor);
    web_client.printf("<tr><td>Slope</td><td>%.6f</td></tr>\n", meshcom_settings.node_analog_slope);
    web_client.printf("<tr><td>Offset</td><td>%.0f mV</td></tr>\n", meshcom_settings.node_analog_offset);
    #if defined(ESP32)
    web_client.printf("<tr><td>Attenuation</td><td>%i</td></tr>\n", (int)meshcom_settings.node_analog_atten);
    #endif
    web_client.printf("<tr><td>Output interval</td><td>%i s</td></tr>\n", alphaInt / 100);
    web_client.printf("<tr><td>Sampling interval</td><td>%i ms</td></tr>\n", alphaInt % 100);
    web_client.printf("<tr><td>Filter alpha</td><td>%.3f</td></tr>\n", meshcom_settings.node_analog_alpha);
    web_client.printf("<tr><td>Filter</td><td>%s</td></tr>\n", bAnalogFilter ? "on" : "off");
    web_client.printf("<tr><td>Check</td><td>%s</td></tr>\n", bAnalogCheck ? "on" : "off");
    web_client.println("</tbody></table>");
    #else
    web_client.println("<p class=\"hint\">This board has no analog input pin.</p>");
    #endif
}

// WEB-UI-02: the group settings live on the Messages page, next to the group tabs they
// define. Saving reloads the page so the tabs follow at once. Uses the setup card helpers of this file.
void webGroupsCard()
{
    setupCardOpen("Groups / messaging", "Open this for messaging-groups-related settings.", false, "grid2");
    for (int i = 0; i < (int)sizeof(meshcom_settings.node_gcb) / (int)sizeof(meshcom_settings.node_gcb[0]); i++)
    {
        web_client.printf("<label for=\"grp%i\">Group %i:</label>\n", i, i + 1);
        web_client.printf("<input type=\"text\" id=\"grp%i\" value=\"%i\" maxlength=\"5\" size=\"20\" placeholder=\"0\"/>\n", i, meshcom_settings.node_gcb[i]);
    }
    web_client.println("<i></i>");
    web_client.println("<button aria-label=\"Save groups\" onclick=\"setvalue('setgrc', (document.getElementById('grp0').value+';'+document.getElementById('grp1').value+';'+document.getElementById('grp2').value+';'+document.getElementById('grp3').value+';'+document.getElementById('grp4').value+';'+document.getElementById('grp5').value),true)\"><i class=\"btncheckmark\"></i></button>");
    _create_setup_switch_element("nomsgall", "No MSG All", "do not show messages send to all", bNoMSGtoALL);
    // WEB-UI-02 D1: --nopmother (node_sset3 0x8000); foreign DMs reach no output path, relaying is unchanged
    _create_setup_switch_element("nopmother", "Only own DMs", "foreign DMs reach no output: ext. UDP, KISS", (meshcom_settings.node_sset3 & 0x8000) != 0);
    setupCardClose();
}

void sub_page_setup()
{
    _create_meshcom_subheader("Node Setup");
    web_client.println("<div id=\"content_inner\">");

    // 1. Station
    setupCardOpen("Station", "Open this for call sign, via, country and LoRa TX power.", true, "grid3");
    _create_setup_textinput_element("nodecall", "Call-Sign", meshcom_settings.node_call, "AB1CDE-12", "setcall", 9, false, false);
    // Via: switch and call field in ONE row (switch off greys the field; mc.js). Param setvia stays for the call.
    {
        char onclick[100];
        char caption[120];
        snprintf(onclick, sizeof(onclick), "setvalue('setvia', document.getElementById('viacall').value,false)");
        _setup_check_caption(caption, sizeof(caption), "Via call sign");
        web_client.println("<div class=\"mcsegrow\" id=\"via_row\"><label for=\"via\">Via:</label>");
        web_client.printf("<div class=\"mcsegval\"><input type=\"checkbox\" role=\"switch\" id=\"via\" %s onchange=\"viaWarn(this)\"/>\n", bVIA ? "checked" : "");
        web_client.printf("<input type=\"text\" name=\"viacall\" id=\"viacall\" value=\"%s\" maxlength=\"9\" size=\"10\" placeholder=\"AB1CDE-12\" aria-label=\"Via call sign\"%s>\n", htmlEscape(String(meshcom_settings.node_via)).c_str(),
                          bVIA ? "" : " class=\"dim\" aria-disabled=\"true\"");   // never disabled: a disabled field cannot be typed into, so via could not be switched on
        uic_button(&web_client, onclick, caption);
        web_client.println("</div></div>");
    }

    web_client.println("<label for=\"country\">Country:</label>");
    web_client.println("<select id=\"country\" name=\"country\">");
    for (int ic = 0; ic < 21; ic++)
    {
        if (getCountry(ic) != "none")
            setupOption(String(ic).c_str(), getCountry(ic).c_str(), ic == meshcom_settings.node_country);
    }
    web_client.println("</select>");
    setupSelButton("country", "setctry", "Country");

    { // TX power: dropdown TX_POWER_MIN..TX_POWER_MAX in 1 dB steps; a stored value outside the range stays visible, selected
        const int pw = meshcom_settings.node_power;
        const bool inRange = (txPowerAllowed(pw, TX_POWER_MIN, TX_POWER_MAX));
        web_client.println("<label for=\"txpower\">LoRa TX power:</label>");
        web_client.println("<select id=\"txpower\" name=\"txpower\">");
        if (!inRange)
        {
            char lbl[48];
            snprintf(lbl, sizeof(lbl), "%i dBm (outside the board range)", pw);
            setupOption(String(pw).c_str(), lbl, true);
        }
        for (int p = (int)TX_POWER_MIN; p <= (int)TX_POWER_MAX; p++)
        {
            if (!txPowerAllowed(p, TX_POWER_MIN, TX_POWER_MAX))
                continue;
            char lbl[16];
            snprintf(lbl, sizeof(lbl), "%i dBm", p);
            setupOption(String(p).c_str(), lbl, p == pw);
        }
        web_client.println("</select>");
        setupSelButton("txpower", "txpower", "LoRa TX power");
    }
    #if defined(BOARD_TBEAM_1W)
    // TBEAM1W-PWR-02: chip power vs antenna port, current cap (hint only, range and stored value unchanged)
    web_client.printf("<div class=\"hint\">Chip power setting; about +14 dB at the antenna port. Current supply limit: setting %i</div>\n", (int)tbeam1wCurrentCap());
    #endif
    #if defined(LORA_MODULE_PA_HINT)
    // the module cannot be detected, so this is a hint only: range and stored value unchanged
    web_client.println("<div class=\"hint\">This drives the radio chip, not the antenna: E22 modules with 30S or 33S in the name amplify it. E22-900M33S: set 9 dBm (reported by users).</div>");
    #endif

    // CS-02: Max-Hop als Drop-down. Angeboten werden 4/3/2; hat --maxhop einen
    // Wert ausserhalb dieser Liste gesetzt (1, 5, 6), steht er zusaetzlich drin,
    // damit die Seite den echten Zustand zeigt statt ihn stillschweigend zu
    // aendern. Die Liste baut maxhop.h, dieselbe Quelle wie die serielle Pruefung.
    {
        int hops[MAXHOP_OPTION_MAX];
        int nhops = maxHopOptionList(meshcom_settings.max_hop_text, hops, MAXHOP_OPTION_MAX);

        web_client.println("<label for=\"maxhop\">Max hop:</label>");
        web_client.println("<select id=\"maxhop\" name=\"maxhop\">");
        for (int ih = 0; ih < nhops; ih++)
            setupOption(String(hops[ih]).c_str(), String(hops[ih]).c_str(), hops[ih] == meshcom_settings.max_hop_text);
        web_client.println("</select>");
        setupSelButton("maxhop", "maxhop", "Max hop");
    }
    setupCardClose();

    // 2. Mesh and gateway (right after Station)
    setupCardOpen("Mesh and gateway", "Open this for mesh forwarding and the gateway.", false, "grid2");
    _create_setup_switch_element("mesh", "Mesh", "enable mesh/forwarding of received LoRa messages", bMESH);
    _create_setup_switch_element("gateway", "Gateway", "HamNet/Internet gateway", bGATEWAY);
    #if HAS_PHONE_GW
    _create_setup_switch_element("gwphone", "Gateway over the phone", "Without an own network the app carries the server link. Needs a Bluetooth code.", meshcom_settings.node_gwphone);
    #endif
    setupGrid("grid3");
    { // WEB-GWSRV-01: country server of the gateway, from the central table (gw_servers.cpp); setparam gwsrv -> --gateway srv
        #if defined(MC_AU_DEV_CHANNEL)
        const bool devBuild = true;
        #else
        const bool devBuild = false;
        #endif
        const bool lab = strncmp(meshcom_settings.node_gwsrv, GW_LAB_CODE, 2) == 0;
        const GwServer *cur = gwFind(meshcom_settings.node_gwsrv);
        char codes[16][3];
        const int n = gwCodes(codes, 16);
        web_client.println("<label for=\"gwsrv\">Country server:</label>");
        web_client.println("<select id=\"gwsrv\" name=\"gwsrv\">");
        if (lab)   // --gateway lab <host>: shown, never offered
            web_client.println("\t<option value=\"\" selected disabled>Lab server</option>");
        for (int i = 0; i < n; i++)
        {
            if (!gwOffered(codes[i], meshcom_settings.node_gwsrv, devBuild))
                continue;
            const GwServer *row = gwFind(codes[i]);
            char lbl[64];
            snprintf(lbl, sizeof(lbl), "%s%s", row->label, gwHamnetOnly(row) ? ", HAMNET only" : "");
            setupOption(codes[i], lbl, !lab && row == cur);
        }
        web_client.println("</select>");
        setupSelButton("gwsrv", "gwsrv", "Country server");
        #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        web_client.println("<p class=\"hint\">Used while the gateway is on. A change takes effect after a reboot.</p>");
        #else
        web_client.println("<p class=\"hint\">Used while the gateway is on. With the gateway on, the node reboots 5 seconds after a change.</p>");
        #endif
    }
    setupCardClose();

    // 3. Time
    setupCardOpen("Time", "Open this for the UTC offset and the timezone.", false, "grid3");
    _create_setup_textinput_element("utcoffset", "UTC Offset", String(meshcom_settings.node_utcoff, 1).c_str(), "1.0", "utcoffset", 4, false, false);
    // TZ-01: a set POSIX TZ rule overrides the fixed offset above; the offset then shows the derived value
    // node_tz is HTML-escaped: tzParse() accepts any alnum name inside <...>
    // (e.g. "<plaintext>-1"); a config import refuses a value tzParse() rejects (TZ-02).
    _create_setup_textinput_element("tz", "Timezone (POSIX TZ)", String(meshcom_settings.node_tz), "CET-1CEST,M3.5.0,M10.5.0/3", "tz", 39, false, false);
    web_client.println("<p class=\"hint\">A set POSIX TZ rule overrides the fixed UTC offset (DST handled automatically); the UTC offset field then shows the derived value. Empty or &quot;none&quot; = fixed offset only.</p>");
    setupCardClose();

    // 4. Display and power
    setupCardOpen("Display and power", "Open this for display, battery and the look of this web page.", false, "grid3");
    _create_setup_textinput_element("maxv", "Max batt. voltage", String(meshcom_settings.node_maxv, 2), "4.12", "maxv", 5, false, false);
    setupGrid("grid2");
    _create_setup_switch_element("volt", "Voltage", "show batt. voltage, not percent", bDisplayVolt);
    _create_setup_switch_element("display", "Display", "keep display active permanently", !bDisplayOff);
    // shown as "Keep display off" (on = --msgwake off); hand-built because the switch is inverted
    web_client.println("<label for=\"keepdark\">Keep display off <span class=\"font-small\">(an incoming message does not turn an off display on)</span></label>");
    web_client.printf("<input type=\"checkbox\" role=\"switch\" id=\"keepdark\" %s onchange=\"setvalue('msgwake',this.checked?'off':'on',false)\"/>\n", bMsgWake ? "" : "checked");   // T114-DARK-01 (#1314)
    { // LED-08: the Charge LED switch lives on the Pins page only (slimming item 2); shown here as a hint on a node that has the LED
        const LedFitted ledHw = ledFittedNow();
        if (ledHw.charge)
            setupPinsHint("Charge LED");
    }
    #if MC_LP_SUPPORTED
    // --lowpower
    _create_setup_switch_element("lowpower", "Low power", MC_LP_LIGHT_SLEEP && MC_LP_TWO_PLLS ? "cap CPU clock at 80 MHz after a reboot, light sleep (not while WiFi, GPS or Bluetooth is on)"
        : MC_LP_LIGHT_SLEEP ? "cap CPU clock, light sleep (not while WiFi or GPS is on)"
        : MC_LP_CPU_FIXED ? "no effect on the T-Deck yet"
        : MC_LP_TWO_PLLS ? "cap CPU clock at 80 MHz after a reboot" : "cap CPU clock at 80 MHz", meshcom_settings.node_lowpower);
    #endif
    if(paHasRxBypass())
        _create_setup_switch_element("rxamp", "Receive amplifier", "Off saves about 8 mA, for solar nodes. The node then hears weak stations less well.", meshcom_settings.node_rxamp);
    #if defined(BAT_UVLO_SUPPORT) && defined(ESP32)
    // TBEAM1W-UVLO-01 (--lowbattsleep): deep sleep below the cut-off voltage, timer wake until the pack is recharged
    _create_setup_switch_element("lowbattsleep", "Low battery sleep", "deep sleep when the battery is low, wakes by itself once recharged", meshcom_settings.node_lowbattsleep == 1);
    #endif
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
            web_client.printf("<button type=\"button\" class=\"mctab mcledbtn%s\" id=\"tdtheme_%s\" aria-pressed=\"%s\" onclick=\"tdTheme('%s')\">%s</button>\n",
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
    setupCardClose();

#if defined(ESP32)
    // 5. Firmware update
    // AU-09 (#1187): firmware auto update, ONE dropdown off / prod / dev. It applies on change through
    // setparam aumode (web_setup.cpp runs --updchan + --autoupdate, read-back is the stored state).
    // The old params autoupdate / updchan stay valid for the Web API but have no select any more.
    {
        const int au_mode = meshcom_settings.node_autoupd;                 // 1 notify (default), 2 auto (console only, blocked)
        const int au_chan = meshcom_settings.node_updchan ? 1 : 0;         // 0 prod, 1 dev
        const bool au_sb_ok = fwNetSafebootCapable();                      // AU-12: Safeboot new enough for staged updates
        setupCardOpen("Firmware update", "Open this for the firmware update settings.", false, "grid3");
        web_client.println("<label for=\"aumode\">Auto update:</label>");
        web_client.printf("<select id=\"aumode\" name=\"aumode\"%s onchange=\"setvalue('aumode',this.value,true);\">\r\n", au_sb_ok ? "" : " disabled");
        // D3: notify (prod), notify (dev), auto greyed. A console-set auto shows greyed and selected.
        setupOption("prod", "notify (prod, icssw-org releases)", au_mode != 2 && au_chan == 0);
#if defined(MC_AU_DEV_CHANNEL)   // dev channel: fork builds only (fw_update.h)
        setupOption("dev", "notify (dev, DK5EN releases)", au_mode != 2 && au_chan == 1);
#endif
        web_client.printf("\t<option value=\"auto\" disabled %s>auto (coming soon)</option>\n", (au_mode == 2) ? "selected" : "");
        web_client.println("</select><span></span>");   // WEB-UI-02: field column like every other row (focus ring not clipped at the card edge)
        web_client.println("<p class=\"hint\">auto: coming soon -- for now the node notifies only. Install new firmware from the Info page.</p>");
        if (au_mode == 2) // the plan only matters for "auto": hidden on notify; the select reloads the page on change
        { // install schedule: shown on the Info page, nothing installs by itself (src/fw_schedule.h)
            static const char *const dayVal[] = {"off", "mon", "tue", "wed", "thu", "fri", "sat", "sun"};
            static const char *const dayTxt[] = {"none (use the delay)", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday", "Sunday"};
            const int s_day = (meshcom_settings.node_auday >= 0 && meshcom_settings.node_auday <= 7) ? meshcom_settings.node_auday : 0;
            const int s_delay = (meshcom_settings.node_audelay >= 0 && meshcom_settings.node_audelay <= FWSCHED_DELAY_MAX) ? meshcom_settings.node_audelay : FWSCHED_DELAY_DEFAULT;
            const int s_tm = (meshcom_settings.node_autime >= 0 && meshcom_settings.node_autime <= 1439) ? meshcom_settings.node_autime : FWSCHED_TIME_DEFAULT;
            char s_tms[8];
            snprintf(s_tms, sizeof(s_tms), "%02d:%02d", s_tm / 60, s_tm % 60);
            _create_setup_textinput_element("audelay", "Planned install: days after release (0-7)", String(s_delay), "3", "audelay", 1, false, false);
            web_client.println("<label for=\"auday\">Planned install: weekday:</label>");
            web_client.println("<select id=\"auday\" name=\"auday\" onchange=\"setvalue('auday',this.value,true);\">");
            for (int i = 0; i < 8; i++)
                setupOption(dayVal[i], dayTxt[i], i == s_day);
            web_client.println("</select><span></span>");
            _create_setup_textinput_element("autime", "Planned install: time (HH:MM)", String(s_tms), "03:00", "autime", 5, false, false);
            web_client.println("<p class=\"hint\">The plan is shown on the Info page. A weekday replaces the delay. Automatic install is not active in this firmware: the node does not install by itself, use Download or Install on the Info page.</p>");
        }
        if (!au_sb_ok && !fwNetBootloaderQio())
        {
            // AU-16: a DIO bootloader cannot start the Safeboot; the web flasher renews both
            web_client.println("<p class=\"hint\">Auto update is locked: the bootloader (DIO) cannot start the Safeboot. Flash this node once with the web flasher to renew bootloader and Safeboot; OTA and auto update never replace them.</p>");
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
            web_client.printf("<p class=\"hint\">Auto update needs a newer Safeboot (found: %s, required: v%d). Flash this node once with the web flasher to install it; OTA and auto update never replace Safeboot.</p>\n",
                au_sb_found, AU_SAFEBOOT_MIN);
        }
        // We support OTA only for ESP based devices, not RAK
        setupGrid("grid2");
        web_client.println("<span>Reboot into OTA Updater</span>");
        // OTA-BTN-01: mc.js otaGo() reports a refusal with its reason and follows the node into Safeboot
        web_client.println("<button aria-label=\"Reboot into OTA Updater\" onclick=\"mcConfirm('Reboot into OTA Updater?','The node reboots into the OTA Updater.','Reboot',otaGo);\"><i class=\"btncheckmark\"></i></button>");
        web_client.println("<p id=\"ota_st\" class=\"hint\" role=\"status\" aria-live=\"polite\"></p>");
        setupCardClose();
    }
#endif

    // 6. External Interfaces (A.3 of the WebUI concept): the node password and the interfaces it protects. Filled by raSt().
    // The two blocks below stay literal markup (the RA test renders them): the first ends before the interface switches
    // (App Link, Net Console, KISS/TCP are board dependent C++ calls), the second is the RM1 switch; the card's closing tags follow.
    // A set password is shown as the grey placeholder ***** (never the password); mc.js pwPh() keeps it in sync.
    const bool nodePwSet = meshcom_settings.node_passwd[0] != 0x00 && meshcom_settings.node_passwd[0] != ' ';   // same test as the --kiss auth on refusal (command_functions.cpp)
    const char *raPh1 = nodePwSet ? "*****" : "New password";
    const char *raPh2 = nodePwSet ? "*****" : "Repeat";
    // RA-HTML-BEGIN
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">External Interfaces</label>");
    web_client.println("<span>Open this for the node password and the interfaces it protects.</span>\n");
    web_client.println("<button class=\"cardtoggle\" aria-label=\"Open/close External Interfaces\" aria-expanded=\"false\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");
    web_client.println("<style>#ra_hint:empty,#ra_msg:empty,#wp_msg:empty{display:none}</style>"
                       "<p class=\"hint\">This sets the password used to access App Link (LAN port 8002), Net Console (LAN port 2323), "
                       "KISS (LAN port 8001, with KISS Auth on) and RM1 LoRa remote management.</p>");
    web_client.printf("<label for=\"ra_pw\">New password:</label>"
                       "<input type=\"password\" id=\"ra_pw\" maxlength=\"14\" size=\"10\" autocomplete=\"new-password\" placeholder=\"%s\"><button id=\"ra_clr\" onclick=\"raClr()\">Clear</button>"
                       "<label for=\"ra_pw2\">Repeat:</label>"
                       "<input type=\"password\" id=\"ra_pw2\" maxlength=\"14\" size=\"10\" autocomplete=\"new-password\" placeholder=\"%s\">"
                       "<button id=\"ra_set\" onclick=\"raSet()\"><i class=\"btncheckmark\" role=\"img\" aria-label=\"Set the node password\"></i></button>\n", raPh1, raPh2);
    web_client.println("<p id=\"ra_msg\" class=\"hint\" role=\"status\" aria-live=\"polite\"></p>");
    // RA-HTML-END
    setupGrid("grid2");
    #if defined(HAS_APPLINK)
    _create_setup_switch_element("applink", "App Link", "app over LAN, port 8002; RAK: not together with ext UDP", bAPPLINK);
    #endif
    #if !defined(BOARD_RAK4630) && !defined(DISABLE_NET_CONSOLE)
    _create_setup_switch_element("netconsole", "Net Console", "port 2323, HMAC auth", bNETCONSOLE);
    #endif
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    _create_setup_switch_element("kiss", "KISS/TCP", "port 8001; TX, RxMeta and Auth in the KISS card", bKISS);
    #endif
    // RA-RM-HTML-BEGIN
    web_client.println("<label for=\"ra_on\">RM1 LoRa remote management</label>"
                       "<input type=\"checkbox\" role=\"switch\" id=\"ra_on\" disabled onchange=\"raOn()\">"
                       "<span id=\"ra_hint\" class=\"hint\"></span>");
    // RA-RM-HTML-END
    // RM strict security (--rmstrictsecurity): no switch in the web UI (A8). The web setter rmstrict stays for config import and scripts.
    setupCardClose();

    // 7. Web login password card (WEB-PWD-01): the login of this web page, not the node password of the card above.
    const bool webPwSet = strlen(meshcom_settings.node_webpwd) > 0;   // only set / not set, never the password
    const char *wpPh1 = webPwSet ? "*****" : "New web password";
    const char *wpPh2 = webPwSet ? "*****" : "Repeat";
    // WP-HTML-BEGIN
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Web login password</label>");
    web_client.println("<span>Open this for the password that protects this web page.</span>\n");
    web_client.println("<button class=\"cardtoggle\" aria-label=\"Open/close Web login password\" aria-expanded=\"false\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"grid grid3\">");
    web_client.println("<p class=\"hint\">This is the login of this web page. It is not the node password of External Interfaces above.</p>");
    web_client.printf("<label for=\"wp_pw\">New password:</label>"
                       "<input type=\"password\" id=\"wp_pw\" maxlength=\"19\" size=\"10\" autocomplete=\"new-password\" placeholder=\"%s\"><button id=\"wp_clr\" onclick=\"wpClr()\">Clear</button>"
                       "<label for=\"wp_pw2\">Repeat:</label>"
                       "<input type=\"password\" id=\"wp_pw2\" maxlength=\"19\" size=\"10\" autocomplete=\"new-password\" placeholder=\"%s\">"
                       "<button id=\"wp_set\" onclick=\"wpSet()\"><i class=\"btncheckmark\" role=\"img\" aria-label=\"Set the web login password\"></i></button>\n", wpPh1, wpPh2);
    web_client.println("<p id=\"wp_msg\" class=\"hint\" role=\"status\" aria-live=\"polite\"></p>"
                       "<p class=\"hint\">1 to 19 plain characters. After setting or changing it you are logged out and log in again.</p>");
    web_client.println("</div></div>");
    // WP-HTML-END

    // 8. IP network
    setupCardOpen("IP network", "Open this for WiFi, addresses, MTU and ext UDP.", false, "grid3");
    #ifndef BOARD_RAK4630
    _create_setup_textinput_element("wifissid", "SSID", String(meshcom_settings.node_ssid), "wifi-name", "setssid", 50, false, true);
    _create_setup_textinput_element("wifipassword", "WiFi Password", String(meshcom_settings.node_pwd), "", "setpwd", 50, true, true);
    #endif
    _create_setup_textinput_element("ownip", "fixed IP", String(meshcom_settings.node_ip), "192.168.2.100", "setownip", 50, false, true);
    _create_setup_textinput_element("ownsn", "Subnet Mask", String(meshcom_settings.node_subnet), "255.255.255.0", "setownms", 50, false, true);
    _create_setup_textinput_element("owngw", "Gateway", String(meshcom_settings.node_gw), "192.168.2.1", "setowngw", 50, false, true);
    _create_setup_textinput_element("owndns", "DNS", String(meshcom_settings.node_dns), "192.168.2.1", "setowndns", 50, false, true);
    _create_setup_textinput_element("ownntp", "NTP", String(meshcom_settings.node_ownntp), "192.168.2.1", "setownntp", 50, false, true);
    #if defined(NRF52_SERIES)
    const char *const extLabel = "ext. UDP IP";   // no resolver
    #else
    const char *const extLabel = "ext. UDP host (IP or name)";
    #endif
    _create_setup_textinput_element("extudpip", extLabel, String(meshcom_settings.node_extern), "192.168.100.100", "extudpip", sizeof(meshcom_settings.node_extern) - 1, false, false);
    // WEB-UI-02: MTU sits in the IP network card. NMTU-01 / #1190: applies on change through setparam mtu (--mtu, read-back node_ethmtu).
    // A stored value outside the three presets (console --mtu 1350) gets its own selected "custom" option so the page never lies.
    {
        const int mtu_cur = meshcom_settings.node_ethmtu;
        const bool mtu_preset = (mtu_cur == 1280 || mtu_cur == 1400 || mtu_cur == 1500);
        web_client.println("<label for=\"mtu\">MTU:</label>");   // same grid as the addresses above
        web_client.println("<select id=\"mtu\" name=\"mtu\" onchange=\"setvalue('mtu',this.value,true);\">");
        setupOption("1280", "1280 (HAMNET / VPN, default)", mtu_cur == 1280);
        setupOption("1400", "1400", mtu_cur == 1400);
        setupOption("1500", "1500 (plain LAN)", mtu_cur == 1500);
        if (!mtu_preset)
            web_client.printf("\t<option value=\"%i\" selected>custom (%i)</option>\n", mtu_cur, mtu_cur);
        web_client.println("</select>");
        web_client.println("<span></span>");   // MSS readout removed
    }
    setupGrid("grid2");
    #if defined(HAS_ETHERNET)
    _create_setup_switch_element("netmode", "Ethernet Mode", "switch between WiFi and Ethernet", meshcom_settings.node_netmode == 1);
    #endif
    #if defined(ESP32)
    // --wifi and --ble: switching off is confirmed in mc.js setvalue(), which then posts "off confirm"
    _create_setup_switch_element("wifi", "WiFi", "off saves power; this page is then not reachable over WiFi", meshcom_settings.node_wifion);
    #endif
    _create_setup_switch_element("ble", "Bluetooth", "Off saves power. Bluetooth still runs for 5 minutes after every restart.", meshcom_settings.node_bleon);
    _create_setup_switch_element("extudp", "Enable external UDP", "", bEXTUDP);
    setupCardClose();

    // 9. KISS (ESP32 only): TX, RxMeta and Auth are greyed while KISS/TCP is off; Auth also needs the node password
    // (hint kissauth_pw, toggled by mc.js from /rmstatus).
    #if defined(ESP32) && !defined(DISABLE_KISS_TCP)
    setupCardOpen("KISS", "Open this for the KISS/TCP interface (port 8001).", false, "grid2");
    web_client.println("<p class=\"hint\">KISS/TCP is switched on in External Interfaces.</p>");   // the switch itself (id kiss) lives in External Interfaces
    _create_setup_switch_element("kisstx", "KISS TX", "allow transmit from KISS clients", bKISSTX, nullptr, false, !bKISS);
    _create_setup_switch_element("kissmeta", "KISS RxMeta", "send RSSI/SNR frames (KISS port 1)", bKISSMETA, nullptr, false, !bKISS);
    const bool pwSet = nodePwSet;   // computed with the External Interfaces card above
    _create_setup_switch_element("kissauth", "KISS Auth", "require HMAC auth on port 8001 (node password from External Interfaces)", bKISSAUTH, nullptr, false, !bKISS || !pwSet);
    web_client.printf("<span id=\"kissauth_pw\" class=\"hint\"%s>set the node password in External Interfaces first</span>\n", pwSet ? " hidden" : "");   // visible whenever no password is set, KISS on or off
    setupCardClose();
    #endif

    // 10. Position: on the Position page (webPositionCard())

    // 11. APRS: name, comment and symbol are in the Position frame card (webPositionCard(), POS-CFG-01 w5)

    // 11b. APRS-IS weather and 12. Telemetry: on the WX page (webAprsWxCard(), webTelemetryCard())

    // 13. Sensors: switches and sensor settings only; every GPIO number is on the Pins page.
    setupCardOpen("Sensors", "Open this for sensors and their calibration.", false, "grid2");
    // WEB-UI-02: sensors in alphabetical order (same order on the info and WX pages)
    #if defined(ENABLE_AHT20)
    _create_setup_switch_element("aht20", "AHT20", "enable AHT20 sensor", bAHT20ON);
    #endif
    #if defined(ENABLE_WIND)
    _create_setup_switch_element("wind", "Anemometer", "enable anemometer (reed contact)", bWINDON);
    setupGrid("grid3");
    _create_setup_textinput_element("windcal", "Anemometer km/h per Hz", String(meshcom_settings.node_wind_cal, 2), "2.4", "windcal", 6, false, false);
    setupGrid("grid2");
    #endif
    #if defined(ENABLE_BMX280)
    _create_setup_switch_element("bme", "BME280", "enable BME280 sensor", bBMEON);
    _create_setup_switch_element("680", "BME680", "enable BME680 sensor", bBME680ON);
    _create_setup_switch_element("bmp", "BMP280", "enable BMP280 sensor", bBMPON);
    #endif
    #if defined(ENABLE_BMP390)
    _create_setup_switch_element("bmp390", "BMP390", "enable BMP390 sensor; restart the node if it is not found after switching on", bBMP3ON);
    #endif
    #if defined (ENABLE_INA226)
    _create_setup_switch_element("ina226", "INA226", "enable INA226 sensor", bINA226ON);
    #endif
    #if defined(LPS33)
    _create_setup_switch_element("lps33", "LPS33", "enable LPS33 pressure sensor; restart the node if it is not found after switching on", bLPS33);
    #endif
    #if defined(ENABLE_BMX280)
    _create_setup_switch_element("811", "MCU811", "enable MCU811 sensor", bMCU811ON);
    #endif
    #if defined(ENABLE_SHT21)
    _create_setup_switch_element("sht21", "SHT21", "enable SHT21 sensor", bSHT21ON);
    #endif
    #if defined(ENABLE_LTR390)
    _create_setup_switch_element("uv", "UV (LTR390)", "enable LTR390 UV sensor", bUVON);
    #endif
    #if defined(ENABLE_SOFTSER)
    _create_setup_switch_element("softser", "SoftSer", "enable software serial console", bSOFTSERON);
    #endif
    #ifdef OneWire_GPIO
    web_client.println("<p class=\"hint font-bold\">1-Wire / DHT</p>");
    _create_setup_switch_element("onewire", "1-Wire (DS18B20, DHT11, DHT22)", "enable 1-Wire capability", bONEWIRE);
    setupGrid("grid3");
    web_client.println("<label for=\"dht\">DHT type:</label>");
    web_client.println("<select id=\"dht\" name=\"dht\">");
    setupOption("11", "DHT11", meshcom_settings.node_dht_type != 22);
    setupOption("22", "DHT22", meshcom_settings.node_dht_type == 22);
    web_client.println("</select>");
    setupSelButton("dht", "dht", "DHT type");
    setupGrid("grid2");
    #endif
    // Swap and temperature offsets: on the WX page (webTempCard())
    // Analog input: on the Pins page (webAnalogCard())
    setupPinsHint("Sensor GPIOs and the analog input");
    setupCardClose();

    // 14. Groups / messaging: on the Messages page (webGroupsCard())

    // 15. Alarm / Beeper (NOTIFY-01: ESP32 boards with the beeper; the T-Deck uses --mute, no other web board has one)
    #if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)
    setupCardOpen("Alarm / beeper", "Open this for the beeper and the alarm.", false, "grid2");
    _create_setup_switch_element("beep", "Beeper", "tone for a new message, callsign in Morse for a DM", meshcom_settings.node_beep);
    _create_setup_switch_element("beepalarm", "Beeper alarm", "repeat the alarm for a DM or the emergency group until a click or the time-out", meshcom_settings.node_beep_alarm != 0);
    setupGrid("grid3");
    _create_setup_textinput_element("beeptime", "Beeper alarm time (s)", String(meshcom_settings.node_beep_time), "60", "beeptime", 4, false, false);
    _create_setup_textinput_element("beepemgrp", "Beeper emergency group", String(meshcom_settings.node_beep_emgrp), "0", "beepemgrp", 6, false, false);
    setupGrid("grid2");
    _create_setup_switch_element("beepdm", "Beeper for DM", "off: no DM tone and no DM alarm", meshcom_settings.node_beep_dm_off != 1);
    _create_setup_switch_element("beepgroup", "Beeper for groups", "off: no group tone; the emergency alarm stays with Beeper alarm", meshcom_settings.node_beep_grp_off != 1);
    setupGrid("grid3");
    _create_setup_textinput_element("beepmeldm", "Melody DM, alarm off (0-3)", String((int)meshcom_settings.node_beep_mel_dm), "0", "beepmeldm", 1, false, false);
    _create_setup_textinput_element("beepmelgroup", "Melody group (0-3)", String((int)meshcom_settings.node_beep_mel_grp), "0", "beepmelgroup", 1, false, false);
    _create_setup_textinput_element("beepmelalarm", "Melody alarm (0-3)", String((int)meshcom_settings.node_beep_mel_alm), "0", "beepmelalarm", 1, false, false);
    setupGrid("grid2");
    _create_setup_switch_element("beeppol", "Beeper active low", "buzzer module triggered by a low level", meshcom_settings.node_beep_pol != 0);
    setupPinsHint("Beeper GPIO and LED GPIO");
    setupCardClose();
    #endif

    // 16. Userbutton: the switch only; the pin is on the Pins page
    setupCardOpen("Userbutton", "Open this for the user button.", false, "grid2");
    _create_setup_switch_element("button", "Userbutton", "use the board's button (PRG/USER) or a button on the Userbutton GPIO", bButtonCheck);
    // WEB-UI-02: say what the button does. Mirrors src/onebutton_functions.cpp
    // (singleClick, doubleClick, tripleClick, PressLong); the long press depends on the board.
    #if defined(WP_DISP) || defined(BOARD_TRACKER) || defined(BOARD_HELTEC_V2) || defined(BOARD_HELTEC_V3) || defined(BOARD_HELTEC_V4) || defined(BOARD_HELTEC_T114) || defined(BOARD_TLORA_OLV216)
    const char *btnLong = "deep sleep (press again to wake)";
    #elif defined(BOARD_T_ECHO)
    const char *btnLong = "power off";
    #elif defined(BOARD_E290)
    const char *btnLong = "back to the main display page";
    #else
    const char *btnLong = "display off / on";
    #endif
    web_client.printf("<p class=\"hint\">Click: next display page (also wakes the display and ends a beeper alarm). Double click: display off / on. Triple click: track (SmartBeaconing) on / off. Long press: %s.</p>\n", btnLong);
    #ifndef BOARD_T_DECK_PRO
    setupPinsHint("Userbutton GPIO");
    #endif
    setupCardClose();

    // 17a. Blocked callsigns (BLK-01, not tied to the store node)
    setupCardOpen("Blocked callsigns", "Open this to drop frames from unwanted stations.", false, nullptr);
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

    // 17b. Config Backup / Restore (CS-03)
    // The download is a plain navigation to /config.json -- the response
    // carries a Content-Disposition, so the browser saves it instead of
    // rendering it. uploadconfig() lives in the scaffold's script block
    // (this page is injected with innerHTML, an inline <script> would not run).
    setupCardOpen("Config backup / restore", "Open this to save the whole node configuration to a file, or to restore it.", false, "grid2");
    web_client.println("<span><b>The file contains secrets in clear text</b> &ndash; the WiFi password, the web password, the node password (console and remote management), the MeshCom server password and the BT code. Keep it like a password store.</span><i></i>");
    web_client.println("<span>Download the configuration as JSON</span>");
    web_client.println("<button onclick=\"window.location='/config.json';\">download</button>");
    web_client.println("<span>Restore a configuration file. The node checks the layout version and the checksum, applies all values at once and then reboots.</span><i></i>");
    web_client.println("<input type=\"file\" id=\"cfgfile\" aria-label=\"Configuration file to restore\" accept=\".json,application/json\">");
    web_client.println("<button onclick=\"uploadconfig();\">restore</button>");
    setupCardClose();

    // 17c. Manual command
    setupCardOpen("Manual command", "Open this to send a manual command.", false, "grid");
    web_client.println("<label for=\"manualcommand\">Enter manual command:</label>");
    web_client.println("<input type=\"text\" id=\"manualcommand\" maxlength=\"40\" size=\"20\" style=\"width:100%\">");
    web_client.println("<button onclick=\"setvalue('manualcommand', document.getElementById('manualcommand').value,false); document.getElementById('manualcommand').value='';\" style=\"justify-self:self-end;\">send command</button>");
    setupCardClose();

    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

#endif
