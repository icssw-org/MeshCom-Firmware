#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
/**
 *  @author      Ralph Weich (DD5RW)
 *  @date        2025-12-03
 */
#include "gps_functions.h"   // ALT-QNH: nodeAltNow()
#include "alt_qnh.h"         // ALT-QNH: altKnown()
#include "web_page_common.h"
#include "fw_expiry_runtime.h" // IDEE-08: fwExpiryActive()
#include "lora_web_wait.h"   // TDECK-LAG-01
#include "web_page_cards.h"    // webTelemetryCard() (Position page, POSFRAME-BUILDER D15)
#include "web_sym_top.h"      // WEB_SYM_TOP: the 32 symbol pairs of aprs-sym-top.png (tools/build_sym_assets.py)
#include "web_assets.h"        // gzip blobs of the GUI's CSS/JS (tools/gen_web_assets.py); include here only
// RM GUI W1c: set per request in work_webpage() (webGuardCorsAllowed). No CORS headers are emitted any more
// (the GUI is same-origin and there is no documented cross-origin consumer); kept for the request plumbing.
bool web_cors_ok = true;
#if defined(ESP32)
static void sub_au_status(); // GET /austatus (defined next to call_function)
static void sub_aprswx_preview(); // GET /aprswxpreview (WEBUI-EXT-APRSWX B.6)
#endif


CommonWebServer web_server(80);
CommonWebClient web_client;

void web_client_html(CommonWebClient web_client);

// NBR-W2: lokale Vorwaertsdeklaration, damit der Dispatcher weiter oben in
// dieser Datei sub_page_neighbours() aufrufen kann, ohne web_functions.h
// anzufassen (das liegt ausserhalb dieses Datei-Sets). Gehoert dort neben
// die anderen sub_page_*()-Deklarationen -- das ist ein Punkt fuer den
// naechsten, der web_functions.h anfassen darf.
void sub_page_neighbours();




String web_header;

unsigned long web_currentTime = millis(); // Current time
unsigned long web_previousTime = 0;       // Previous time
bool bweb_server_running = false;

#if defined(BOARD_RAK4630)
#include "nrf52/eth_mss.h"   // ethApplyWebServerMss (W5100S MSS glue, #1183)
#endif

// WEB-AUTH-01: login nonces and session tokens draw from mcRandomFill (hw_random.h, WebAuthRng signature)
#include "hw_random.h"
#include "clock_valid.h"
#if defined(ESP32)
#include "aprs_is_client.h"   // WEBUI-EXT-APRSWX B.6: aprsWxPreview()
#endif
#include "tbeam1w_pa_cap.h"  // TBEAM1W-PWR-02: effective TX power text (T-Beam 1W)

// WEB-AUTH-01: client address for the serial log lines (IPAddress::toString() does not exist on nRF52)
static const char *web_remote_ip(char *buf, size_t n)
{
    IPAddress ip = web_client.remoteIP();
    snprintf(buf, n, "%i.%i.%i.%i", ip[0], ip[1], ip[2], ip[3]);
    return buf;
}

// gps_functions.cpp instanziiert das TinyGPSPlus-Objekt unbedingt (auch ohne
// ENABLE_GPS); hier nur fuer distanceBetween() auf der MHeard-Seite genutzt.
extern TinyGPSPlus gps;

double dlat;
double dlon;
char clat;
char clon;

bool bMDNSOK=true;

/**
 * ###########################################################################################################################
 * initialize the Web Server
 */
void startWebserver()
{
    // esp32loop() calls this every pass while iWlanWait == 0; without an IP
    // the debug line came out ~125 times per second (TM-21). Log the state
    // once, again only after it changed.
    static bool s_noIpLogged = false;

    if (bweb_server_running)
        return;
    #ifdef HAS_ETHERNET
        if (meshcom_settings.node_netmode == 0)
        {
            if (strlen(meshcom_settings.node_ip) < 7 && !bWIFIAP)
            {
                if(bDEBUG && !s_noIpLogged)
                {
                    Serial.print("[WEB]...no ip set :");
                    Serial.println(meshcom_settings.node_ip);
                    s_noIpLogged = true;
                }

                stopWebserver();
                return;
            }
        }
    #else
        if (strlen(meshcom_settings.node_ip) < 7 && !bWIFIAP)
        {
            if(bDEBUG && !s_noIpLogged)
            {
                Serial.print("[WEB]...no ip set :");
                Serial.println(meshcom_settings.node_ip);
                s_noIpLogged = true;
            }

            stopWebserver();
            return;
        }
    #endif

    s_noIpLogged = false;               // IP is set now; log again if it goes away

#ifdef ESP32
    // Check if WiFi is actually connected or AP is active before trying to start MDNS
    bool is_connected = (WiFi.status() == WL_CONNECTED);
    bool is_ap_active = (WiFi.getMode() == WIFI_MODE_AP) || (WiFi.getMode() == WIFI_MODE_APSTA);

    #ifdef HAS_ETHERNET
    bool ethernet_mode = (meshcom_settings.node_netmode == 1);
    #else
    bool ethernet_mode = false;
    #endif

    if (!is_connected && !is_ap_active && !ethernet_mode)
    {
        return;
    }

    web_server.stop();

    MDNS.end();

    // Set up mDNS responder:
    // - first argument is the domain name, in this example
    //   the fully-qualified domain name is "esp32.local"
    // - second argument is the IP address to advertise
    //   we send our IP address on the WiFi network
    if(bMDNSOK)
    {
        if (!MDNS.begin(meshcom_settings.node_call))
        {
            Serial.print(getTimeString());
            Serial.println("[Web]...Error setting up MDNS responder!");
            
            stopWebserver();

            bMDNSOK=false;

            return;
        }
        else
        {
            if (bDEBUG)
            {
                Serial.print(getTimeString());
                Serial.println("[Web]...mDNS responder started");
            }
        }
    }

    applinkMdnsRefresh();   // AppLink: MDNS.end()/begin() above dropped its _meshcom._tcp service

    netif_mtu::applyConfiguredMtu(meshcom_settings.node_ethmtu); // NMTU-01: before the first accept
    web_server.begin();


#else
    if (web_server.server_port[1] == 0)
    {
        web_server.begin();
    }
    #if defined(BOARD_RAK4630)
    ethApplyWebServerMss(web_server);
    #endif
#endif
    bweb_server_running = true;

    if (bDEBUG)
    {
        Serial.print(getTimeString());
        Serial.println("[Web]...WEBServer started");
    }
}

/**
 * ###########################################################################################################################
 * Stop the Web Server
 */
void stopWebserver()
{
    // startWebserver() calls this every loop pass without an IP (WEB-STOP-01)
    if (!webStopShouldAct(bweb_server_running))
        return;

#ifdef ESP32
    MDNS.end();
    web_server.stop();
#endif
    bweb_server_running = false;
    applinkMdnsRefresh();   // AppLink: MDNS.end() dropped its service; it re-registers and owns mDNS now

    if (bDEBUG)
    {
        Serial.print(getTimeString());
        Serial.println("[Web]...WEBServer stopped");
    }
}

/**
 * ###########################################################################################################################
 * loop function for Web Server
 */
void loopWebserver()
{
    if (!bweb_server_running)
        return;

    #ifdef HAS_ETHERNET
    if (meshcom_settings.node_netmode == 0)
    {
        if (strlen(meshcom_settings.node_ip) < 7)
        {
            return;
        }
    }
    #else
    if (strlen(meshcom_settings.node_ip) < 7)
    {
        return;
    }
    #endif

    web_client = web_server.available(); // Create a client connection.

    #if defined(BOARD_RAK4630)
    ethApplyWebServerMss(web_server);   // #1183: available() may just have re-listened on a fresh socket
    #endif

    // HTML Page formating
    if (web_client)
    {
        // If a new client connects,
        loraWebWaitArm(true);    // TDECK-LAG-01: LoRa TX stays serviced while a slow socket holds the loop
        web_client_html(web_client);
        loraWebWaitArm(false);
    }

    // Close the connection
    web_client.stop();
}

/**
 * ###########################################################################################################################
 * Web Client Handler
 */
void web_client_html(CommonWebClient web_client)
{
    if (bDEBUG)
    {
        Serial.print("[Web]...Client IP: ");
        Serial.println(web_client.remoteIP());
    }

    // WEB-AUTH-01: the login state is a session cookie, checked in work_webpage()
    work_webpage();
}

/**
 * ###########################################################################################################################
 * RM-09 / W2 (#1189): remote management web endpoints -- POST /rmsend and GET /rmstatus.
 *
 * Both run in the loop task (the ESP32 and the nRF52 web server are both driven from there), which is
 * what the rm_runtime.h sender/status API requires.
 *
 * W2-1: the TARGET's password travels in the BODY of POST /rmsend only. It is therefore never part of a
 * request line, so it never reaches web_header or web_currentLine (the request-line Strings), the bDEBUG
 * request echo in work_webpage() (that one is switched off for /rmsend anyway), /setparam, /callfunction or
 * any param print. The handler reads the body straight from the socket into ONE fixed stack buffer, parses
 * it in place, hands the password pointer to rmSendCommand() (no copy there either) and wipes the buffer
 * with volatile stores before it returns.
 */

/** POST /rmsend   body: dst=<call>&pw=<target password>&cmd=<cmd>&args=<args>   (all percent-encoded)
 *             or: slot=<0..2>&cmd=<cmd>&args=<args>   (a saved node: its key comes from the store, never a password)
 *             optional &force=1: use the one "try once more" after a re-key (only where canForce is reported)
 *             optional &call=<CALL> (slot form only): refused with "slot" unless the slot holds exactly that call
 *  answer: {"ok":true,"ctr":N[,"viaSync":true]} or {"ok":false,"err":"<reason>","msg":"<sentence>","retry":S,"canForce":0|1}
 *  err "range" (txpower outside the range learnt for that target) adds "range":"<min>..<max>"
 *  -- never an echo of any input */
static void sub_rm_send(long content_length)
{
    char body[RM_FORM_BODY_MAX + 1];
    char err[16] = {0};
    uint32_t ctr = 0;
    bool ok = false;
    bool viaSync = false; // RM GUI W1b: the command waits behind an automatic sync (ctr 0)
    uint32_t retryS = 0;  // refusal only: seconds until the target accepts a send again
    bool canForce = false; // refusal only: the one "try once more" after a re-key is available (force=1)
    char rangeDst[16] = {0}; // refusal "range" only: the target call, copied before the body is wiped

    body[0] = '\0';

    // RM GUI W2a: shared absolute-deadline body read and the pure parser (web_rm_parse.h)
    const char *e = rmReadBody(body, sizeof(body), content_length);
    if (e != nullptr)
        snprintf(err, sizeof(err), "%s", e);
    else
    {
        const RmSendReq q = rmParseSendBody(body);
        if (q.err != nullptr)
            snprintf(err, sizeof(err), "%s", q.err);
        else if (q.slot >= 0)
        {
            ok = rmSendBySlot(q.slot, q.cmd, q.args, err, sizeof(err), &ctr, &viaSync, q.force, q.call);
            if (!ok)
                rmSlotTargetInfo(q.slot, &retryS, &canForce, rangeDst, sizeof(rangeDst));
        }
        else
        {
            ok = rmSendCommand(q.dst, q.pw, q.cmd, q.args, err, sizeof(err), &ctr, &viaSync, q.force);
            if (!ok)
            {
                rmTargetMaySend(q.dst, &retryS, &canForce);
                snprintf(rangeDst, sizeof(rangeDst), "%s", q.dst != nullptr ? q.dst : "");
            }
        }
    }

    rm_wipe(body, sizeof(body)); // dst/pw/cmd/args point into it: the password is gone from here on

    // B10: a body that stalled before Content-Length bytes arrived is a 408, not a 422
    send_http_header(ok ? 200 : (strcmp(err, "short") == 0 ? 408 : 422), RESPONSE_TYPE_JSON);
    if (ok)
        web_client.printf("{\"ok\":true,\"ctr\":%lu%s}\n", (unsigned long)ctr, viaSync ? ",\"viaSync\":true" : "");
    else
    {
        const char *tok = err[0] ? err : "send";
        web_client.print("{\"ok\":false,\"err\":");
        rm_json_str(tok);
        web_client.print(",\"msg\":");
        rm_json_str(rmErrTokenMessage(tok)); // the sentence comes from rmTokenTable, the JS keeps no copy
        int rMin = 0, rMax = 0;
        if (strcmp(tok, "range") == 0 && rmTargetTxRange(rangeDst, &rMin, &rMax))
            web_client.printf(",\"range\":\"%d..%d\"", rMin, rMax); // the txpower range learnt for that target
        web_client.printf(",\"retry\":%lu,\"canForce\":%d}\n", (unsigned long)retryS, canForce ? 1 : 0);
    }
}

/** GET /rmstatus -- this node's RM state, the last 5 executed commands, the whole sent book (<= 12) and
 *  every managed node (distinct dst of the book + the pending chain's target); streamed entry by entry.
 *  Never a key, a tag or a password. All text is printable ASCII, < > & escaped (rm_json_str).
 *  {"on":0|1,"pw":0|1,"ok":N,"rej":N,"lock":0|1,"lockS":N,"hwm":N,
 *   "log":[{"ago":S,"src":"","ctr":N,"cmd":"","res":""},...],
 *   "sent":[{"dst":"","ctr":N,"cmd":"","ago":S,"rep":0|1,"ver":0|1,"reply":"","st":"queued|waiting|noanswer|ok|err|unverified","msg":""},...],
 *   "targets":[{"dst":"","locked":0|1,"retry":S,"canForce":0|1,"pending":0|1,"chainErr":null|"token","chainMsg":null|"sentence"},...]} */
static void sub_rm_status(void)
{
    const uint32_t now = (uint32_t)millis();

    send_http_header(200, RESPONSE_TYPE_JSON);

    {
        RmStatusHead st;
        rmGetStatusHead(st);
        const unsigned long rej = (unsigned long)st.stats.rej_format + st.stats.rej_tag + st.stats.rej_replay +
                                  st.stats.rej_blocked + st.stats.rej_rate + st.stats.rej_lockout + st.stats.rej_disabled;
        web_client.printf("{\"on\":%d,\"pw\":%d,\"ok\":%lu,\"rej\":%lu,\"lock\":%d,\"lockS\":%lu,\"hwm\":%lu,\"log\":[",
                          st.on ? 1 : 0, st.passwdSet ? 1 : 0, (unsigned long)st.stats.ok, rej, st.lockActive ? 1 : 0,
                          (unsigned long)st.lockRemainS, (unsigned long)st.hwm);
        RmLogEntry le; // one entry at a time (P10): no copy of the whole log on the stack
        for (uint8_t i = 0, shown = 0; i < rmLogCount() && rmLogAt(i, &le); i++, shown++)
        {
            web_client.printf("%s{\"ago\":%lu,\"src\":", shown ? "," : "", (unsigned long)((uint32_t)(now - le.ms) / 1000UL));
            rm_json_str(le.src);
            web_client.printf(",\"ctr\":%lu,\"cmd\":", (unsigned long)le.ctr);
            rm_json_str(le.cmd);
            web_client.print(",\"res\":");
            rm_json_str(le.result);
            web_client.print("}");
        }
        web_client.print("]");
    }

    {
        RmSent sent; // the whole book (<= 12), one entry at a time
        web_client.print(",\"sent\":[");
        for (uint8_t i = 0; rmSentAt(i, &sent); i++)
        {
            web_client.printf("%s{\"dst\":", i ? "," : "");
            rm_json_str(sent.dst);
            web_client.printf(",\"ctr\":%lu,\"cmd\":", (unsigned long)sent.ctr);
            rm_json_str(sent.cmd);
            web_client.printf(",\"ago\":%lu,\"rep\":%d,\"ver\":%d,\"reply\":", (unsigned long)((uint32_t)(now - sent.sentMs) / 1000UL),
                              sent.replied ? 1 : 0, sent.verified ? 1 : 0);
            rm_json_str(sent.reply);
            web_client.print(",\"st\":");
            rm_json_str(sent.stateName);
            web_client.print(",\"msg\":");
            rm_json_str(sent.msg);
            web_client.print("}");
        }
        web_client.print("]");
    }

    {   // RM GUI W1b: per managed node, the sender policy as the GUI needs it (locked after 2 unanswered sends)
        RmTarget tg; // every distinct dst of the book plus the pending chain's target, one at a time
        web_client.print(",\"targets\":[");
        for (uint8_t i = 0; rmTargetAt(i, &tg); i++)
        {
            web_client.printf("%s{\"dst\":", i ? "," : "");
            rm_json_str(tg.dst);
            web_client.printf(",\"locked\":%d,\"retry\":%lu,\"canForce\":%d,\"pending\":%d,\"chainErr\":", tg.locked ? 1 : 0,
                              (unsigned long)tg.retryS, tg.canForce ? 1 : 0, tg.pending ? 1 : 0);
            if (tg.chainErr != nullptr)
                rm_json_str(tg.chainErr);
            else
                web_client.print("null");
            web_client.print(",\"chainMsg\":");
            if (tg.chainMsg != nullptr)
                rm_json_str(tg.chainMsg);
            else
                web_client.print("null");
            web_client.print("}");
        }
        web_client.print("]");
    }

    web_client.println("}");
}

/**
 * ###########################################################################################################################
 * Serves one of the static GUI assets (web_assets.h): gzip blob, own header (send_http_header() says no-cache and
 * text/html). Needs no login: the login page is the scaffold and loads them too. The URL carries the content tag
 * (?v=), so the browser may keep the file. The body goes out through write(): print()/printf() would stop at a 0 byte
 * or, on the nRF, over-read the printf buffer. Returns false when the request line names no asset.
 */
static bool deliver_web_asset(const String &req)
{
    const uint8_t *blob = NULL;
    size_t len = 0;
    const char *type = "application/javascript";
    bool raw = false; // PNG: no Content-Encoding
    if (req.startsWith("GET /mc.css"))
    {
        blob = web_mc_css_gz;
        len = sizeof(web_mc_css_gz);
        type = "text/css";
    }
    else if (req.startsWith("GET /mc.js"))
    {
        blob = web_mc_js_gz;
        len = sizeof(web_mc_js_gz);
    }
    else if (req.startsWith("GET /mcrm.js"))
    {
        blob = web_mc_rm_js_gz;
        len = sizeof(web_mc_rm_js_gz);
    }
#if defined(ESP32)
    else if (req.startsWith("GET /mcau.js"))
    {
        blob = web_mc_au_js_gz;
        len = sizeof(web_mc_au_js_gz);
    }
#endif
    else if (req.startsWith("GET /aprs-sym-top.png")) // SYMPICK: the 32 most-used symbol tiles, raw PNG (all boards)
    {
        blob = web_aprs_sym_top_png;
        len = sizeof(web_aprs_sym_top_png);
        type = "image/png";
        raw = true;
    }
    else
        return false;

    webSendFixedHead(200, type, len, raw ? NULL : "Content-Encoding: gzip\r\n", "public, max-age=31536000, immutable");
    web_client.write(blob, len);
    return true;
}

/**
 * SYMPICK: the button of the APRS symbol picker on the Position page (mc.js block SYMPICK-JS draws the dialog and puts the
 * symbol name into the label). aprs-sym-top.png holds only the 32 most-used symbols (WEB_SYM_TOP, tools/build_sym_assets.py),
 * 8 tiles of 24 px per row; an overlay (table neither / nor \\) uses the alternate-table tile with the overlay character on
 * top. Any other symbol shows as its two characters. All boards (about 8 KB with the names in mc.js).
 */
void webSymbolPickerButton(char symTable, char symCode)
{
    const char base = (symTable == '/') ? '/' : '\\';
    const char *top = WEB_SYM_TOP;
    int idx = -1;
    for (int i = 0; top[i] && top[i + 1]; i += 2)
        if (top[i] == base && top[i + 1] == symCode) { idx = i / 2; break; }
    const String t = htmlEscape(String(symTable));
    const String c = htmlEscape(String(symCode));
    web_client.printf("<button type=\"button\" id=\"symbtn\" onclick=\"sympOpen()\" data-t=\"%s\" data-c=\"%s\" data-s=\"/aprs-sym-top.png?v=" WEB_APRS_SYM_TOP_TAG "\" aria-label=\"APRS symbol: table %s symbol %s. Change symbol\">",
                      t.c_str(), c.c_str(), t.c_str(), c.c_str());
    if (idx >= 0)
    {
        web_client.printf("<span class=\"symtile\" style=\"background-image:url(/aprs-sym-top.png?v=" WEB_APRS_SYM_TOP_TAG ");background-position:%dpx %dpx\">", -(idx % 8) * 24, -(idx / 8) * 24);
        if (symTable != '/' && symTable != '\\')
            web_client.printf("<span class=\"symov\">%s</span>", t.c_str());
        web_client.print("</span>");
    }
    web_client.printf("<span class=\"symcode\">%s%s</span></button>\n", t.c_str(), c.c_str());
}

#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
// First request: switch the shadow on and force a redraw, 503 until the frame is there. Afterwards
// every flush is already in the copy, so a later request is current.
static void sub_screen_rgb565(void)
{
    const uint8_t *buf = tdeck_dbg_shadow_buf();
    if (buf == NULL)
    {
        tdeck_dbg_shadow_on();
        webSendFixedHead(503, NULL, 0, "Retry-After: 1\r\n", NULL);
        return;
    }
    const size_t len = tdeck_dbg_shadow_bytes();
    webSendFixedHead(200, "application/octet-stream", len, "X-Screen-Format: rgb565be\r\n", "no-store");
    web_client.write(buf, len);
}
#endif

/**
 * ###########################################################################################################################
 * Handle Web requests and call the matching sub function
 */

/**
 * The 404 / 405 answer of a parsed request no built table route serves (B1): a short JSON body, and for 405 an Allow
 * header built from the method mask. Never the scaffold.
 */
static void web_send_refusal(uint8_t route, uint8_t allow)
{
    if (route == WRD_NOT_ALLOWED)
    {
        char allow_hdr[40]; // "Allow: GET, POST, HEAD, OPTIONS" is 31 bytes
        webRouteFormatAllow(allow_hdr, sizeof(allow_hdr), allow);
        send_http_header(405, RESPONSE_TYPE_JSON, allow_hdr);
        web_client.println("{\"ok\":false,\"err\":\"method not allowed\"}");
    }
    else
    {
        send_http_header(404, RESPONSE_TYPE_JSON);
        web_client.println("{\"ok\":false,\"err\":\"not found\"}");
    }
}

/**
 * Decision (c): the request head (web_header, a global String whose buffer outlives the request) and the request line
 * (wg_path, freed unwiped when work_webpage leaves the block) are overwritten on EVERY exit after the head is complete.
 * Covers these two Strings only. The API handlers (setparam / getparam / call_function / send_message) read the parsed
 * request and wipe their decoded copies since step 5; the login argument and a few setter copies are still freed
 * unwiped (BACKLOG WEB-WIPE-COPIES-01).
 */
static void web_wipe_request(String &head, String &line)
{
    rm_wipe_string(head);
    rm_wipe_string(line);
}

/**
 * What the router knows about the request in the window (B1, B2): parsed = webReqParse accepted the head;
 * page_shaped = GET "/" whose first query key is "page" (decision (a)); route = webRouteDecideCore's answer (a table
 * route, WRL_PAGE_UNKNOWN, WRD_NOT_FOUND or WRD_NOT_ALLOWED; a refused parse never routes, it is a 400); allow = the method
 * mask of the Allow header of a WRD_NOT_ALLOWED.
 */
struct WebRouteVerdict
{
    uint8_t route;
    uint8_t allow;
    bool parsed;
    bool page_shaped;
    uint8_t wrq; // webReqParse's code (WRQ_OK when parsed); webRouteBadRequest(wrq) answers 400 right after the guard
    WebReq req;  // the parsed request (valid when parsed); its spans point into web_acc->head, which lives to the end of the request block
};

/**
 * The route of the request in the window (B1 + B2, exact match): a parsed request goes to the table's route when its
 * handler is built into this board (feature mask below), to the 404 page when it is page-shaped, else to the 404 / 405
 * refusal (never the scaffold; GET / is the table's scaffold row). A request the parser refuses (B3/B6) is a 400 since
 * step 4 and never gets here. The rules are webRouteDecideCore / webRouteRefusal (web_route.h, unit-tested); this
 * function only gathers the inputs and returns the route, the whole verdict is in *out.
 */
static uint8_t __attribute__((noinline)) webRouteDecide(const WebHeadAcc *acc, WebRouteVerdict *out)
{
    WebRouteVerdict &v = *out; // the parse lands in out->req: the router switch reads it, nothing is parsed twice
    v.allow = 0;
    v.page_shaped = false;
    WebReq &wr = v.req;
    uint8_t table = WR_NONE;
    v.wrq = webReqParse(acc->head, acc->head_len, (acc->flags & WEB_HF_CUT) != 0, &wr);
    v.parsed = v.wrq == WRQ_OK;
    if (v.parsed)
        table = webRouteMatch(wr.method, wr.path, wr.query);
    // the build's features: the same conditions as the guarded cases of the router switch (and deliver_web_asset for
    // /mcau.js), read here, after every include (OLED_SHOT_WEB comes from web_oled_shot.h)
    static constexpr uint8_t built = 0
#if defined(ESP32)
                                     | WRB_ESP32
#endif
#if defined(ENABLE_MSGSTORE)
                                     | WRB_MSGSTORE
#endif
#if OLED_SHOT_WEB
                                     | WRB_OLED_SHOT
#endif
#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
                                     | WRB_RGB565
#endif
        ;
    uint8_t refusal = WRD_NOT_FOUND;
    if (v.parsed)
    {
        v.page_shaped = webRouteIsPageShaped(wr.method, wr.path, wr.query);
        refusal = webRouteRefusal(wr.path, wr.query, built, &v.allow);
    }
    v.route = webRouteDecideCore(v.parsed, table, v.page_shaped, refusal, built);
    return v.route;
}

void work_webpage(void)
{
    // RAM-Rueckgewinn (2026-09-20): der 1-kB-Sammelpuffer web_header_collect
    // lag als statisches Feld im DRAM und wurde am Ende ohnehin in den String
    // kopiert. Jetzt sammelt der String selbst; reserve() holt die 1 kB EINMAL
    // beim ersten Aufruf vom Heap und behaelt sie (der String ist global),
    // also kein Wachsen und kein Freigeben je Anfrage -- dieselbe Obergrenze
    // wie vorher (WEB_HEADER_MAX), nur dass sie nicht mehr im Linkerbild steht.
    // Das ist eine Verschiebung aus dem statischen Bild in den Heap, kein
    // Byte weniger zur Laufzeit; sie entlastet die Linkregion, die auf den
    // klassischen ESP32 knapp ist.
    static const uint16_t WEB_HEADER_MAX = 1023;
    static_assert(WEB_HEADER_MAX == WEB_HEAD_MAX, "web_header window and the head accumulator window must match");
    web_header.reserve(WEB_HEADER_MAX + 1);
    web_header = "";

    // FORMAL-02 web step 3: the head loop runs on the accumulator of web_request.h. It holds the 1023-byte
    // window, the line in progress, the Content-Length (CS-03: picked off the line as it completes, so it
    // does not depend on the window) and the "mcs=" cookie pair (WEB-AUTH-01). web_header is built from the
    // window once, when the blank line arrives.
    //
    // The accumulator (~2.4 kB) is one heap block for the duration of this call only: the head is read to its end (or to
    // the deadline) inside this call, no partial head survives a loop pass, and the single exit at the bottom frees it.
    // Nothing is held between requests (d787c11b held it for good: -2.3 kB idle heap).
    WebHeadAcc *web_acc = (WebHeadAcc *)malloc(sizeof(WebHeadAcc));
    if (web_acc == NULL)
    {
        static bool s_noAccLogged = false; // once per boot
        if (!s_noAccLogged)
        {
            s_noAccLogged = true;
            Serial.println("[WEB]...no heap for the request head accumulator, requests answer 503");
        }
        // no heap for the accumulator: refuse cleanly, the server stays up
        static const char kNoMem[] = "{\"ok\":false,\"err\":\"out of memory\"}";
        web_cors_ok = false;
        webSendFixedHead(503, NULL, sizeof(kNoMem) - 1, "Content-Type: application/json\r\n", NULL);
        web_client.write((const uint8_t *)kNoMem, sizeof(kNoMem) - 1);
        web_client.stop();
        return;
    }
    webHeadInit(web_acc);

    web_currentTime = millis();
    web_previousTime = web_currentTime;

    bool web_rm_quiet = false; // W2-1: set once the request line is /rmsend, suppresses the bDEBUG echo
                               // (WEB-AUTH-01: also /?login= and the legacy /?nodepassword=)

    if (bDEBUG)
    {
        #ifdef ESP
        Serial.printf("%s;[HEAP]Cnew;%d;(free)\n", getTimeString().c_str(), ESP.getFreeHeap());
        #endif
        Serial.println("New Client."); // print a message out in the serial port
    }
       
    bool web_head_bytes = false; // B10: at least one byte of the head arrived
    while (web_client.connected() && (web_currentTime - web_previousTime) <= WEB_TIMEOUT_TIME)
    { // loop while the client's connected
        loraWebWaitService(); // TDECK-LAG-01: keep LoRa TX serviced while the head arrives
        yield();
        meshcom_wdt_feed(); // B10: bounded by WEB_TIMEOUT_TIME
        web_currentTime = millis();
        if (web_client.available())
        {
            // if there's bytes to read from the client,
            char c = web_client.read(); // read a byte, then
            web_head_bytes = true;

            // the byte enters the window (while < WEB_HEADER_MAX), the line, and the Cookie/Content-Length logic
            const WebHeadRes web_hres = webHeadPush(web_acc, c);

            // W2-1: nothing of a /rmsend request is echoed to the serial monitor (its body is never
            // read here, but a GET variant would carry the target password in the request line)
            if (!web_rm_quiet && ((web_acc->head_len == 8 && memcmp(web_acc->head, "POST /rm", 8) == 0) ||
                                  (web_acc->head_len == 7 && memcmp(web_acc->head, "GET /rm", 7) == 0)))
                web_rm_quiet = true; // /rmsend, /rmpasswd, /rmnodes, ... (RM GUI W2 adds more /rm* paths)
            if (!web_rm_quiet && ((web_acc->head_len == 12 && memcmp(web_acc->head, "GET /?login=", 12) == 0) ||
                                  (web_acc->head_len == 19 && memcmp(web_acc->head, "GET /?nodepassword=", 19) == 0)))
                web_rm_quiet = true; // WEB-AUTH-01: login argument / legacy plaintext password

            // WEB-AUTH-01: the Cookie line (session token) is not echoed; the accumulator sets the flag
            // before the byte after "cookie:" and clears it at the line end, as the old web_line_quiet did
            if (bDEBUG && !web_rm_quiet && (!(web_acc->flags & WEB_HF_QUIET) || c == '\n'))
                Serial.write(c); // print it out the serial monitor

            if (web_hres == WH_DONE)
            {
                // the blank line: the head is complete.
                {
                    // the router and the guard keep reading web_header (the 1023-byte window), byte for byte
                    // (NUL bytes included, the guard gets the length). Appended per byte on purpose: the nRF52
                    // String::concat(const char *, unsigned) is a strcpy and would stop at a NUL.
                    for (uint16_t wi = 0; wi < web_acc->head_len; wi++)
                        web_header += web_acc->head[wi];
                    const char *const web_cookie = web_acc->cookie;
                    const size_t web_cookie_len = web_acc->cookie_len;
                    const long web_content_length = webHeadContentLength(web_acc);
                    // Serial.println(web_header);

                    // WEB-GUARD-OFF-01 (2026-12-02): no request guard any more (Host allowlist, cross-site
                    // and X-MC rules refused DynDNS names, reverse proxies and scripts; web_guard.h). The
                    // request path is still derived here for the router, the AU admission and the CORS flag.
                    String wg_path = "/";
                    {
                        int wa = web_header.indexOf(' ');
                        int wb = (wa >= 0) ? web_header.indexOf(' ', wa + 1) : -1;
                        if (wa >= 0 && wb > wa)
                            wg_path = web_header.substring(wa + 1, wb);
                    }
                    web_cors_ok = webGuardCorsAllowed(wg_path.c_str(), web_header.startsWith("POST"));

                    // B1/B3/B6: the router decides once, here (parse, table, refusal); the no-session gate below reads the
                    // same verdict. A request the parser refuses (B3 request line, B6 Content-Length in the window) or whose
                    // Content-Length the accumulator refused on any head line, also past the 1023-byte window (B6), is a 400
                    // -- after the guard (its 403 stays first), before the AU-busy 503, assets, login and every route, with
                    // or without a session.
                    WebRouteVerdict web_verdict;
                    webRouteDecide(web_acc, &web_verdict);
                    if (webRouteBadRequest(web_verdict.wrq) || webHeadBadContentLength(web_acc))
                    {
                        web_wipe_request(web_header, wg_path);
                        send_http_header(400, RESPONSE_TYPE_JSON);
                        web_client.println("{\"ok\":false,\"err\":\"bad request\"}");
                        web_client.stop();
                        continue;
                    }

#if defined(ESP32)
                    // OTA-LOWHEAP-01 A4: while an AU session runs (gate to TLS end) only /austatus and the GUI assets
                    // are served; every other request, the 10 s mailbox refresh included, would take heap the TLS
                    // handshake needs (a page costs 4.5-7 KB peak, about 3 KB held in TIME_WAIT). The page JS retries.
                    if (!fwWebAdmit(fwNetSessionActive(), wg_path.c_str()))
                    {
                        static const char kBusy[] = "{\"ok\":false,\"err\":\"au_session_active\"}";
                        // a full page load (reload, bookmark) gets a readable page that reloads itself
                        static const char kBusyHtml[] =
                            "<!DOCTYPE html><meta charset=utf-8><meta http-equiv=refresh content=10>"
                            "<p>Update l\u00e4uft, die Seite l\u00e4dt in 10 s neu. / Update running, reloading in 10 s.";
                        const bool page = wg_path == "/" || wg_path.startsWith("/?");
                        const char *body = page ? kBusyHtml : kBusy;
                        const unsigned blen = (unsigned)(page ? sizeof(kBusyHtml) - 1 : sizeof(kBusy) - 1);
                        web_cors_ok = false;
                        webSendFixedHead(503, NULL, blen,
                                         page ? "Retry-After: 10\r\nContent-Type: text/html; charset=utf-8\r\n"
                                              : "Retry-After: 10\r\nContent-Type: application/json\r\n",
                                         NULL);
                        web_client.write((const uint8_t *)body, blen);
                        web_wipe_request(web_header, wg_path);
                        web_client.stop();
                        continue;
                    }
#endif

                    // static CSS/JS of the GUI: before the login gate (the login page needs them), after the guard
                    if (deliver_web_asset(web_header))
                    {
                        web_wipe_request(web_header, wg_path);
                        web_client.stop();
                        continue;
                    }

                    // WEB-AUTH-01: login routes (Web-API_documentation.txt "Login"), after the guard and before the auth gate
                    if (wg_path.startsWith("/?loginnonce"))
                    {
                        char nonce[33];
                        if (webAuthIssueNonce(millis(), mcRandomFill, nonce))
                        {
                            send_http_header(200, RESPONSE_TYPE_TEXT);
                            web_client.print(nonce);
                        }
                        else
                        {
                            send_http_header(403, RESPONSE_TYPE_JSON);
                            web_client.println("{\"ok\":false,\"err\":\"throttled\"}");
                        }
                        web_wipe_request(web_header, wg_path);
                        web_client.stop();
                        continue;
                    }
                    if (wg_path.startsWith("/?login="))
                    {
                        String wa_arg = wg_path.substring(8);
                        int wa_amp = wa_arg.indexOf('&');
                        if (wa_amp >= 0)
                            wa_arg = wa_arg.substring(0, wa_amp);
                        char token[33];
                        char wa_ip[20];
                        WebAuthResult war = webAuthLogin(wa_arg.c_str(), wa_arg.length(), meshcom_settings.node_webpwd, millis(),
                                                         mcRandomFill, token);
                        if (war == WA_OK)
                        {
                            char hdr[96];
                            snprintf(hdr, sizeof(hdr), "Set-Cookie: mcs=%s; Path=/; HttpOnly; SameSite=Strict", token);
                            send_http_header(200, RESPONSE_TYPE_JSON, hdr);
                            web_client.println("{\"ok\":true}");
                            memset(hdr, 0, sizeof(hdr));
                            memset(token, 0, sizeof(token));
                            Serial.print(getTimeString());
                            Serial.printf(" WEBServer Password OK IP:<%s>\n", web_remote_ip(wa_ip, sizeof(wa_ip)));
                        }
                        else
                        {
                            send_http_header(403, RESPONSE_TYPE_JSON);
                            web_client.printf("{\"ok\":false,\"err\":\"%s\"}\n", webAuthErrCode(war));
                            Serial.print(getTimeString());
                            Serial.printf(" WEBServer Password rejected (%s) IP:<%s>\n", webAuthErrCode(war),
                                          web_remote_ip(wa_ip, sizeof(wa_ip)));
                        }
                        rm_wipe_string(wa_arg);
                        web_wipe_request(web_header, wg_path);
                        web_client.stop();
                        continue;
                    }
                    if (wg_path.startsWith("/?logout") || wg_path == "/?nodepassword=" || wg_path == "/?nodepassword")
                    {
                        webAuthLogout(web_cookie, web_cookie_len);
                        send_http_header(200, RESPONSE_TYPE_TEXT, "Set-Cookie: mcs=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict");
                        if (bDEBUG)
                            Serial.println("WebUI requested logout");
                        web_wipe_request(web_header, wg_path);
                        web_client.stop();
                        continue;
                    }
                    if (wg_path.startsWith("/?nodepassword="))
                    {
                        // legacy plaintext login: refused, the value is neither used nor logged
                        web_wipe_request(web_header, wg_path);
                        send_http_header(403, RESPONSE_TYPE_JSON);
                        web_client.println("{\"ok\":false,\"err\":\"plaintext\"}");
                        web_client.stop();
                        continue;
                    }

                    // WEB-AUTH-01: a password is set and the request carries no live session cookie
                    const bool bget_password = strlen(meshcom_settings.node_webpwd) > 0 &&
                                               !webAuthSessionValid(web_cookie, web_cookie_len, millis());

                    // in every other case, we check if authentication is required but not yet provided
                    if (bget_password)
                    {
                        // only a parsed request gets here (a refused parse is a 400 right after the guard)
                        const uint8_t gate = webRouteNoSession(web_verdict.page_shaped, web_verdict.route);
                        switch (gate)
                        {
                        case WRD_LOGIN_PAGE: // user requested a page ? Send a login page instead.
                            send_http_header(200, RESPONSE_TYPE_TEXT);
                            sub_page_login();
                            break;
                        case WRD_UNAUTH: // user requested anything else (but not just "/")? Send a 401 - Unauthorized as answear
                            send_http_header(401, RESPONSE_TYPE_TEXT);
                            break;
                        case WRD_NOT_FOUND: // B1: no route there, no session: the same 404 / 405 as with a session
                        case WRD_NOT_ALLOWED:
                            web_send_refusal(gate, web_verdict.allow);
                            break;
                        default: // WR_SCAFFOLD: just "/", the login scaffold
                            Serial.print(getTimeString());
                            {
                                char wa_ip[20];
                                Serial.printf(" WEBServer no session IP:<%s> show LOGIN\n", web_remote_ip(wa_ip, sizeof(wa_ip)));
                            }
                            deliver_scaffold(true);
                            break;
                        }
                    }
                    else
                    {

                        switch (web_verdict.route)
                        {
                        case WR_RM_SEND: // W2-1: remote management send, the password is in the BODY, read by the handler
                                sub_rm_send(web_content_length);
                                break;
                        case WR_RM_STATUS: // W2: status + sent list for the remote management card
                                sub_rm_status();
                                break;
                        case WR_RM_PASSWD: // RM GUI: set / clear node_passwd, the password is in the BODY
                                sub_rm_passwd(web_content_length);
                                break;
                        case WR_WEB_PASSWD: // WEB-PWD-01: set / clear the web login password, the password is in the BODY
                                sub_web_passwd(web_content_length);
                                break;
                        case WR_PIN_STATUS: // Pins page: cached state of the board LED, charge LED and MCP23017 pins, read-only, GET only
                                sub_pin_status();
                                break;
                        case WR_PIN_ASSIGN: // Pins page: the four pin assignments (1-Wire, button, analog, anemometer), read-only, GET only
                                sub_pin_assign();
                                break;
                        case WR_GPIO_STATUS: // Pins page: the free GPIOs and the gpio control state, read-only, GET only
                                sub_gpio_status();
                                break;
                        case WR_RM_NODES_GET: // RM GUI: the three saved nodes (slot, used, call), never a key
                                sub_rm_nodes_get();
                                break;
                        case WR_RM_NODES_POST: // RM GUI: save / delete / forget saved nodes, the password is in the BODY
                                sub_rm_nodes_post(web_content_length);
                                break;
                        case WR_RM_HEARD: // RM GUI: up to 12 heard nodes for the Remote page chips
                                sub_rm_heard();
                                break;
                        case WR_PAGE_REMOTE: // RM GUI: the Remote page
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_remote();
                                break;
#if defined(ESP32)
                        case WR_AU_STATUS: // AU web GUI: read-only update state for the Info page row, no CORS (node-local)
                                web_cors_ok = false;
                                sub_au_status();
                                break;
                        case WR_APRSWX_PREVIEW: // WEBUI-EXT-APRSWX B.6: the APRS-IS weather line as it would be sent, no CORS (node-local)
                                web_cors_ok = false;
                                sub_aprswx_preview();
                                break;
#endif
                        case WR_CALLFUNCTION: // user requested to invoke a function
                                // ### !!function will generate a HTML header itself
                                call_function(web_verdict.req, web_header);
                                break;
                        case WR_SENDMESSAGE: // user requested to send a message to the mesh
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                send_message(web_verdict.req);
                                break;
                        case WR_GETMESSAGES: // user requested to retrieve the stored messages
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_content_messages();
                                break;
                        case WR_SETPARAM: // user requested to set a parameter
                                // ### !!function will generate a HTML header itself
                                setparam(web_verdict.req, web_header);
                                break;
                        case WR_GETPARAM: // user requested to get a parameter
                                // ### !!function will generate a HTML header itself
                                getparam(web_verdict.req);
                                break;
#if INSTRUMENT_ENABLED && (defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS))
                        case WR_SCREEN_RGB565: // bench screenshot, tools/bench/tdeck_screenshot.py
                                sub_screen_rgb565();
                                break;
#endif
#if OLED_SHOT_WEB
                        case WR_SCREEN_OLED: // bench screenshot, tools/bench/oled_screenshot.py
                                sub_screen_oled();
                                break;
#endif
                        case WR_CONFIG_GET: // CS-03: download the configuration as a file
                                // ### !!function will generate a HTML header itself
                                sub_config_download();
                                break;
                        case WR_CONFIG_POST: // CS-03: restore a configuration file, then reboot
                                // ### !!function will generate a HTML header itself
                                sub_config_upload(web_content_length);
                                break;
                        case WR_PAGE_SETUP:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_setup();
                                break;
                        case WR_PAGE_POSITION:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_position();
                                break;
                        case WR_PAGE_WX:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_wx();
                                break;
                        case WR_PAGE_MHEARD:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_mheard();
                                break;
                        case WR_PAGE_NEIGHBOURS: // NBR-W2: the neighbour-matrix page
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_neighbours();
                                break;
                        case WR_PAGE_MESSAGES:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_messages();
                                break;
#if defined(ENABLE_MSGSTORE)
                        case WR_PAGE_MAILBOX: // the mailbox (store node) page, stage 3
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_mailbox();
                                break;
#endif
                        case WR_PAGE_RXLOG:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_rxlog();
                                break;
                        case WR_PAGE_PATH:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_path();
                                break;
                        case WR_PAGE_SPECTRUM:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_spectrum();
                                break;
                        case WR_PAGE_MCP23017:   // WEB-UI-02: the MCP23017 page is part of the pins page now; old links get that page
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_pins();
                                break;
                        case WR_PAGE_PINS:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_pins();
                                break;
                        case WR_PAGE_INFO:
                                send_http_header(200, RESPONSE_TYPE_TEXT);
                                sub_page_info();
                                break;
                        case WRL_PAGE_UNKNOWN: // user requested a page we do not know
                                send_http_header(404, RESPONSE_TYPE_TEXT);
                                sub_page_unknown();
                                break;
                        case WRD_NOT_FOUND: // B1: no route, never the scaffold
                        case WRD_NOT_ALLOWED: // B1: the path has a route for another method, 405 + Allow
                                web_send_refusal(web_verdict.route, web_verdict.allow);
                                break;
                        default: // WR_SCAFFOLD: GET /
                                deliver_scaffold(bget_password);
                                break;
                        }
                    } // if (bget_password)

                    // decision (c): the request head and the request line leave no trace, on every exit
                    web_wipe_request(web_header, wg_path);
                    web_client.stop();
                }
            }
            else if (web_hres == WH_LINE_TOO_BIG)
            {
                // a line longer than WEB_HEADER_MAX: the accumulator has wiped its line and window (a GET
                // /rmsend line may carry the password)
                rm_wipe_string(web_header);
                web_cors_ok = false;
                send_http_header(431, RESPONSE_TYPE_JSON);
                web_client.println("{\"ok\":false,\"err\":\"header line too large\"}");
                web_client.stop();
                break;
            }
        }
    }
    // B10: the loop ran into the deadline with the peer still connected (a completed head and a 431 both stop the
    // client): the head never ended. Answer 408 when something arrived; a connection that sent nothing at all
    // (browser preconnect) is closed silently.
    if (web_head_bytes && web_client.connected() && (web_currentTime - web_previousTime) > WEB_TIMEOUT_TIME)
    {
        web_cors_ok = false;
        send_http_header(408, RESPONSE_TYPE_JSON);
        web_client.println("{\"ok\":false,\"err\":\"timeout\"}");
        web_client.stop();
    }
    if (bDEBUG)
    {
        Serial.println("Client disconnected.");
        #ifdef ESP
        Serial.printf("%s;[HEAP]Cdis;%d;(free)\n", getTimeString().c_str(), ESP.getFreeHeap());
        Serial.println("");
        #endif
    }

    // the session cookie, and any request line still in the accumulator (a /rmsend or login line). rm_wipe, not
    // memset: a memset right before free() is a dead store and GCC drops it, the secrets would go back to the heap
    rm_wipe(web_acc, sizeof(*web_acc));
    free(web_acc); // no use of web_acc, web_verdict spans, the cookie pointer or the Content-Length past this line
    web_acc = NULL;
}

/**
 * ###########################################################################################################################
 * decodes Percent-Coded Strings (e.g. URLs and its parameters)
 */
String decodeURLPercentCoding(const String &input)
{
    // #1173: full UTF-8 decode instead of a fixed list of escapes -- see url_decode.h
    std::vector<char> buf(input.c_str(), input.c_str() + input.length() + 1);
    urlDecode(buf.data(), input.length(), URLD_LEGACY); // NUL-terminates, drops %00
    return String(buf.data());
}

/**
 * The same decode as decodeURLPercentCoding() for a span of the parsed request (FORMAL-02 web step 5a): URLD_LEGACY, the
 * result is a String (the handlers keep their setupStruct Strings until B7). The temporary decode buffer is wiped before it
 * is freed: a value can be a password (setpwd).
 */
static String webDecodeSpan(WebSpan s)
{
    std::vector<char> buf(s.n + 1, 0);
    if (s.n != 0)
        memcpy(buf.data(), s.p, s.n);
    urlDecode(buf.data(), s.n, URLD_LEGACY); // NUL-terminates, drops %00
    String out(buf.data());
    rm_wipe(buf.data(), buf.size());
    return out;
}

/**
 * The span ends at the first raw NUL: today's String searches (indexOf = strstr) and c_str() decodes stop there, so the
 * text of a handler does too.
 */
static WebSpan webCutAtNul(WebSpan w)
{
    for (size_t i = 0; i < w.n; i++)
        if (w.p[i] == 0)
        {
            w.n = i;
            break;
        }
    return w;
}

/**
 * Offset of the first occurrence of the literal `lit` in the span, or -1 (indexOf on the cut text).
 */
static int webFindLit(WebSpan w, const char *lit)
{
    const size_t ll = strlen(lit);
    for (size_t i = 0; ll > 0 && i + ll <= w.n; i++)
        if (memcmp(w.p + i, lit, ll) == 0)
            return (int)i;
    return -1;
}

/**
 * The text setparam / getparam / call_function take their name and value from: the query. A request without '?'
 * ("GET /setparam/") has no query; today's header scan then cuts the header from byte 10 ("GET /setparam/" minus 10 =
 * "ram/") up to the HTTP version, and the name becomes "ram/" (a 422 answer). That window is kept in step 5a so no answer
 * changes; the target of such a request is exactly "/setparam/", "/getparam/" or "/callfunction/" (the route table
 * matches nothing else); `skip` is where the text starts inside the target: 6 for the param routes, 10 for
 * "/callfunction/" (the scan starts at indexOf("/callfunction/?") + 15 = 14 of "GET /callfunction/", "GET " is 4 bytes).
 * getparam keeps that window; setparam (B4, step 5b) takes an absent query as empty (legacyWindow = false) and refuses it,
 * like any query without '='.
 */
static WebSpan webParamText(const WebReq &wr, bool legacyWindow, uint16_t skip = 6)
{
    WebSpan w = wr.query;
    if (legacyWindow && wr.path.n == wr.target.n && wr.target.n > skip)
    {
        w = wr.target;
        w.p += skip;
        w.n -= skip;
    }
    return webCutAtNul(w);
}

#if defined(ESP32)
// AU web GUI: hooks of the shared loadPage() string; empty on the RAK so nRF52 gains no AU bytes.
#define AU_LP_LEAVE "if(typeof auPageLeave=='function')auPageLeave();"
#define AU_LP_INIT "if(page=='info'&&cpage=='info'&&typeof auPageInit=='function')auPageInit();"
#else
#define AU_LP_LEAVE ""
#define AU_LP_INIT ""
#endif

// WEB-LOAD-01: the RAK4631 (W5100S, 4 sockets, some held by the gateway UDP and NTP) refuses part of the parallel
// asset requests a browser makes for the scaffold head; a refused script left the page without mc.js (no theme
// switch, no card toggles, no queue chart). Every asset tag calls mcRe(this) on error: the element is replaced by a
// fresh copy after 250 ms x attempt, at most 8 attempts. mcLate() catches up what ran while the script was missing
// (the clock tick of DOMContentLoaded, the Auto Update row of the info page; auPageInit() starts with auPageLeave(),
// so a second call is harmless). The scripts may arrive in any order, so every late load runs both catch-ups.
// WEBLOAD-JS-BEGIN
static const char WEB_LOAD_JS[] =
    "function mcRe(e){var n=(e.mcN||0)+1;if(n>8)return;var c=e.tagName=='LINK',x=document.createElement(c?'link':'script');x.mcN=n;"
    "x.onerror=function(){mcRe(x);};if(c){x.rel='stylesheet';x.href=e.href;}else{x.src=e.src;x.onload=mcLate;}"
    "setTimeout(function(){if(e.parentNode)e.parentNode.replaceChild(x,e);else document.head.appendChild(x);},250*n);}"
    "function mcLate(){if(typeof mcClockTick=='function')mcClockTick();"
    "if(typeof cpage!='undefined'&&cpage=='info'&&typeof auPageInit=='function')auPageInit();}";
// WEBLOAD-JS-END

/**
 * ###########################################################################################################################
 * delivers the WebUI scaffold including the info page
 */
void deliver_scaffold(bool bget_password)
{
    send_http_header(200, RESPONSE_TYPE_TEXT);

    // Serial.println("Sending Scaffold");
    web_client.println("<!DOCTYPE html>\n<html>\n<head>\n");
    web_client.println("<meta charset=\"utf-8\">\n");
    web_client.println("<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n");
    web_client.printf("<title>%s - Meshcom</title>\n",  meshcom_settings.node_call);

    // The static CSS/JS are gzip blobs served as /mc.css, /mc.js, /mcau.js, /mcrm.js (web_assets.h, made by
    // tools/gen_web_assets.py from src/web_functions/web/). The ?v= tag is their content hash. mc.js comes first:
    // it wraps fetch() with the X-MC header. Sub-pages are injected with innerHTML, their <script> never runs,
    // so every script a sub-page needs is loaded here, in the head.
    web_client.print("<script>");
    web_client.print(WEB_LOAD_JS);   // WEB-LOAD-01: before the first asset tag
    web_client.println("</script>");
    web_client.println("<link rel=\"stylesheet\" href=\"/mc.css?v=" WEB_MC_CSS_TAG "\" onerror=\"mcRe(this)\">");
    web_client.println("<script src=\"/mc.js?v=" WEB_MC_JS_TAG "\" onerror=\"mcRe(this)\"></script>");
    // Inline: what depends on the build or on the headers (rmLen, the AU hook in loadPage, the mailbox refresh)
    web_client.println("<script type=\"text/javascript\">\n");
    rmScaffoldJs(); // var rmLen=...: mcrm.js reads it while it loads
#if defined(ENABLE_MSGSTORE)
    web_client.println("function autorefreshMbox(){if(cpage=='mailbox'&&!document.querySelector('.mcdlg'))loadPage('mailbox',csender,false);}setInterval(autorefreshMbox,10000);");
#endif
    // WEB-AUTH-01: login(), logout(), mcLoginFocus() -- challenge-response, must stay after the X-MC wrapper (mc.js above)
    webLoginScaffoldJs();
    // this function is used to load content depending on the navigation button pressed
    web_client.println("function loadPage(page,sender,useSpinner) {" AU_LP_LEAVE "if(typeof rmPageLeave=='function')rmPageLeave();if(typeof pinsLeave=='function')pinsLeave();if(cpage=='spectrum'&&page!='spectrum'&&typeof specLeave=='function')specLeave();cpage=page;csender=sender;if(useSpinner){document.getElementById(\"content_layer\").innerHTML=\"<span class=\\\"loader\\\"></span>\"};var xhttp = new XMLHttpRequest(); xhttp.onreadystatechange=function(){if(this.readyState==4 && this.status==200){document.getElementById(\"content_layer\").innerHTML=this.responseText;if(typeof mcLoginFocus=='function')mcLoginFocus();if(typeof mcClockTick=='function')mcClockTick();if(typeof mcCardsApply=='function')mcCardsApply();if(typeof telInit=='function')telInit();mcRenderQueue();if(page=='messages' && document.getElementById('messages_panel'))mcRenderHistory();if(page=='remote'&&cpage=='remote')rmPageInit();if(page=='pins'&&cpage=='pins'&&typeof pinsInit=='function')pinsInit();if(page=='neighbours'&&cpage=='neighbours'&&typeof nbrFit=='function')nbrFit();if(page=='spectrum'&&cpage=='spectrum'&&typeof specAfterLoad=='function')specAfterLoad();" AU_LP_INIT "if(page=='setup'&&typeof raSt=='function')raSt();if(page=='setup'&&typeof mcLookMark=='function')mcLookMark();}else if(this.readyState==4&&useSpinner)document.getElementById('content_layer').innerHTML='Node did not answer completely. Please reload.';};xhttp.open(\"GET\",\"?page=\"+page,true);xhttp.send();Array.from(document.querySelectorAll('.nav_button.nbactive ')).forEach((el) => el.classList.remove('nbactive')); sender.classList.add('nbactive');}\n");
    web_client.println("</script>\n");
#if defined(ESP32)
    web_client.println("<script src=\"/mcau.js?v=" WEB_MC_AU_JS_TAG "\" onerror=\"mcRe(this)\"></script>"); // AU web GUI: Info page Auto update row
#endif
    web_client.println("<script src=\"/mcrm.js?v=" WEB_MC_RM_JS_TAG "\" onerror=\"mcRe(this)\"></script>\n"); // RM GUI W2b: Remote page scripts

    // scaffold body
    web_client.println("</head>\n<body>\n");
    web_client.println("<div id=\"nav_layer\">\n");
    // MC Logo (Image as base64 and split to several print() to adress limited print buffer
    web_client.print("<svg id=\"mc_logo\" width=\"48px\" height=\"48px\" viewBox=\"0 0 270.93332 270.93332\" xmlns=\"http://www.w3.org/2000/svg\"><g transform=\"translate(21.572702,-6.7150369)\">");
    web_client.print("<path style=\"fill:none;stroke:#ff0000;stroke-width:6.00001;stroke-dasharray:none\" d=\"M 43.312893,84.905251 C 59.073749,118.8832 128.87181,227.98106 128.87181,227.98106 L 136.6499,64.641293 36.353556,");
    web_client.print("184.58753 192.73397,156.95486 Z M 30.622336,75.899048 25.505175,189.50001 124.98278,237.806 206.65266,155.52206 146.06547,48.880441 c 0,0 -75.488902,17.574879 -115.443134,27.018607 z\"/>");
    web_client.print("<path style=\"fill:#000;stroke:#ff0000;stroke-width:6\" d=\"M 55.701471,187.15109 A 29.524067,29.524067 0 0 1 26.177404,216.67516 29.524067,29.524067 0 0 1 -3.3466625,187.15109 29.524067,29.524067 0 0 1 ");
    web_client.print("26.177404,157.62703 29.524067,29.524067 0 0 1 55.701471,187.15109 Z m 98.954169,47.625 a 29.524067,29.524067 0 0 1 -29.52407,29.52407 29.524067,29.524067 0 0 1 -29.524068,-29.52407 29.524067,29.524067 0 0 ");
    web_client.print("1 29.524068,-29.52406 29.524067,29.524067 0 0 1 29.52407,29.52406 z m 78.58126,-80.16874 a 29.524067,29.524067 0 0 1 -29.52407,29.52406 29.524067,29.524067 0 0 1 -29.52407,-29.52406 29.524067,29.524067 0 0 1 ");
    web_client.print("29.52407,-29.52407 29.524067,29.524067 0 0 1 29.52407,29.52407 z M 175.02855,49.303177 A 29.524067,29.524067 0 0 1 145.50449,78.827244 29.524067,29.524067 0 0 1 115.98042,49.303177 29.524067,29.524067 0 0 1 ");
    web_client.print("145.50449,19.77911 29.524067,29.524067 0 0 1 175.02855,49.303177 Z M 60.993137,76.290672 A 29.524067,29.524067 0 0 1 31.46907,105.81474 29.524067,29.524067 0 0 1 1.9450035,76.290672 29.524067,29.524067 0 0 1 ");
    web_client.print("31.46907,46.766605 29.524067,29.524067 0 0 1 60.993137,76.290672 Z\"/><circle style=\"fill:#ff0000;fill-opacity:1;stroke:none;stroke-width:6.35477;stroke-dasharray:none\" id=\"mclogo_circle\" cx=\"108.51074\" ");
    web_client.print("cy=\"139.66409\" r=\"52.916668\"/><text xml:space=\"preserve\" style=\"font-size:63.5px;text-align:start;writing-mode:lr-tb;direction:ltr;text-anchor:start;display:inline;fill:#ffffff;fill-opacity:1;");
    web_client.print("stroke:#ffffff;stroke-width:6.00001;stroke-dasharray:none\" x=\"63.16748\" y=\"161.0486\"><tspan style=\"font-style:normal;font-variant:normal;font-weight:bold;font-stretch:normal;font-size:63px;");
    web_client.println("font-family:sans-serif;stroke:none;stroke-width:6\" x=\"63.16748\" y=\"161.0486\">" MESHCOM_VERSION_SHORT "</tspan></text></g></svg>");
    
    

    web_client.println("<Button class=\"nav_button nbactive\" onclick=\"loadPage('info',this,true)\"><svg viewBox=\"-0.5 0 25 25\" fill=\"none\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g> <path d=\"M12 21.5C17.1086 21.5 21.25 17.3586 21.25 12.25C21.25 7.14137 17.1086 3 12 3C6.89137 3 2.75 7.14137 2.75 12.25C2.75 17.3586 6.89137 21.5 12 21.5Z\" stroke=\"currentColor\" stroke-width=\"1.5\" stroke-linecap=\"round\" stroke-linejoin=\"round\"></path> <path d=\"M12.9309 8.15005C12.9256 8.39231 12.825 8.62272 12.6509 8.79123C12.4767 8.95974 12.2431 9.05271 12.0008 9.05002C11.8242 9.04413 11.6533 8.98641 11.5093 8.884C11.3652 8.7816 11.2546 8.63903 11.1911 8.47415C11.1275 8.30927 11.1139 8.12932 11.152 7.95675C11.19 7.78419 11.278 7.6267 11.405 7.50381C11.532 7.38093 11.6923 7.29814 11.866 7.26578C12.0397 7.23341 12.2192 7.25289 12.3819 7.32181C12.5446 7.39072 12.6834 7.506 12.781 7.65329C12.8787 7.80057 12.9308 7.97335 12.9309 8.15005ZM11.2909 16.5301V11.1501C11.2882 11.0556 11.3046 10.9615 11.3392 10.8736C11.3738 10.7857 11.4258 10.7057 11.4922 10.6385C11.5585 10.5712 11.6378 10.518 11.7252 10.4822C11.8126 10.4464 11.9064 10.4286 12.0008 10.43C12.094 10.4299 12.1863 10.4487 12.272 10.4853C12.3577 10.5218 12.4352 10.5753 12.4997 10.6426C12.5642 10.7099 12.6143 10.7895 12.6472 10.8767C12.6801 10.9639 12.6949 11.0569 12.6908 11.1501V16.5301C12.6908 16.622 12.6727 16.713 12.6376 16.7979C12.6024 16.8828 12.5508 16.96 12.4858 17.025C12.4208 17.09 12.3437 17.1415 12.2588 17.1767C12.1738 17.2119 12.0828 17.23 11.9909 17.23C11.899 17.23 11.8079 17.2119 11.723 17.1767C11.6381 17.1415 11.5609 17.09 11.4959 17.025C11.4309 16.96 11.3793 16.8828 11.3442 16.7979C11.309 16.713 11.2909 16.622 11.2909 16.5301Z\" fill=\"currentColor\"></path> </g></svg></Button>\n");
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('messages',this,true)\"><svg viewBox=\"0 0 24 24\" fill=\"none\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g> <path d=\"M7 9H17M7 13H17M21 20L17.6757 18.3378C17.4237 18.2118 17.2977 18.1488 17.1656 18.1044C17.0484 18.065 16.9277 18.0365 16.8052 18.0193C16.6672 18 16.5263 18 16.2446 18H6.2C5.07989 18 4.51984 18 4.09202 17.782C3.71569 17.5903 3.40973 17.2843 3.21799 16.908C3 16.4802 3 15.9201 3 14.8V7.2C3 6.07989 3 5.51984 3.21799 5.09202C3.40973 4.71569 3.71569 4.40973 4.09202 4.21799C4.51984 4 5.0799 4 6.2 4H17.8C18.9201 4 19.4802 4 19.908 4.21799C20.2843 4.40973 20.5903 4.71569 20.782 5.09202C21 5.51984 21 6.0799 21 7.2V20Z\" stroke=\"currentColor\" stroke-width=\"2\" stroke-linecap=\"round\" stroke-linejoin=\"round\"></path> </g></svg></Button>\n");
#if defined(ENABLE_MSGSTORE)
    // Stage 3 store node: envelope icon from docs/design/mailbox-page-mockup.html, placed
    // right after Messages. Non-eligible boards never emit this button, so a stray click
    // would 404 anyway, but there is no click to have.
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('mailbox',this,true)\"><svg viewBox=\"0 0 24 24\" fill=\"none\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g> <path d=\"M3 8l9 6 9-6\" stroke=\"currentColor\" stroke-width=\"1.6\" stroke-linecap=\"round\" stroke-linejoin=\"round\"></path> <rect x=\"3\" y=\"5\" width=\"18\" height=\"14\" rx=\"2\" stroke=\"currentColor\" stroke-width=\"1.6\"></rect> </g></svg></Button>\n");
#endif
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('wx',this,true)\"><svg version=\"1.1\" xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" viewBox=\"0 0 512 512\" xml:space=\"preserve\" fill=\"#000000\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g > <style type=\"text/css\"> .st0{fill:currentColor;} </style> <g> <path class=\"st0\" d=\"M115.958,269.922c16.999-10.12,36.842-15.916,58.04-15.916c2.556,0,5.127,0.078,7.682,0.234 c7.199-24.681,20.957-46.355,39.203-63.12c-3.49-39.437-36.562-70.32-76.879-70.32c-42.647,0-77.207,34.56-77.207,77.199 C66.798,230.766,87.194,258.719,115.958,269.922z\"></path> <rect x=\"135.652\" y=\"54.002\" class=\"st0\" width=\"16.696\" height=\"45.911\"></rect> <polygon class=\"st0\" points=\"102.184,108.88 79.232,69.116 64.772,77.467 87.724,117.232 \"></polygon> <polygon class=\"st0\" points=\"15.114,133.233 54.878,156.185 63.23,141.726 23.466,118.774 \"></polygon> <polygon class=\"st0\" points=\"45.919,189.654 0,189.654 0,206.35 45.919,206.342 \"></polygon> <polygon class=\"st0\" points=\"15.114,262.77 23.466,277.23 63.23,254.27 54.878,239.811 \"></polygon> <rect x=\"240.478\" y=\"114.523\" transform=\"matrix(0.4998 0.8661 -0.8661 0.4998 243.5358 -146.7501)\" class=\"st0\" width=\"16.694\" height=\"45.913\"></rect> <polygon class=\"st0\" points=\"223.228,77.467 208.776,69.116 185.817,108.88 200.269,117.232 \"></polygon> <path class=\"st0\" d=\"M431.997,298c-0.031,0-0.062,0.008-0.101,0.008c0.054-1.332,0.101-2.665,0.101-4.004 C431.997,229.932,380.064,178,316,178c-60.012,0-109.382,45.575-115.388,104.006c-8.414-2.602-17.342-4.005-26.614-4.005 C124.294,278.001,84,318.295,84,368c0,49.704,40.294,89.998,89.998,89.998h257.999c44.182,0,80.003-35.814,80.003-79.995 C512,333.814,476.178,298,431.997,298z\"></path> </g> </g></svg></Button>\n");
    { // Pins page: any switchable pin (board LED, charge LED, MCP23017) or a pin assignment; the page, /pinstatus and /pinassign show what exists
        const LedFitted pinHw = ledFittedNow();
        bool pinAsg = false;
        for (int i = 0; i < (int)PIN_FN_COUNT; i++)
            pinAsg = pinAsg || pinAssignAvail((PinFunc)i);
        if (pinHw.board || pinHw.charge || bMCP23017 || pinAsg || pinFreeRows(NULL, 0))
            web_client.println("<Button class=\"nav_button\" title=\"Pins\" aria-label=\"Pins\" onclick=\"loadPage('pins',this,true)\"><svg viewBox=\"0 0 24 24\" fill=\"none\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke=\"currentColor\" stroke-width=\"1.6\" stroke-linecap=\"round\"><circle cx=\"7\" cy=\"7\" r=\"2.5\"></circle><circle cx=\"17\" cy=\"7\" r=\"2.5\" fill=\"currentColor\"></circle><circle cx=\"7\" cy=\"17\" r=\"2.5\" fill=\"currentColor\"></circle><circle cx=\"17\" cy=\"17\" r=\"2.5\"></circle></g></svg></Button>\n");
    }
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('position',this,true)\"><svg viewBox=\"0 0 512 512\" xmlns=\"http://www.w3.org/2000/svg\" fill=\"currentColor\" stroke=\"currentColor\"><g stroke-width=\"0\"></g><g istroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g><path fill=\"currentColor\" d=\"M256 17.108c-75.73 0-137.122 61.392-137.122 137.122.055 23.25 6.022 46.107 11.58 56.262L256 494.892l119.982-274.244h-.063c11.27-20.324 17.188-43.18 17.202-66.418C393.122 78.5 331.73 17.108 256 17.108zm0 68.56a68.56 68.56 0 0 1 68.56 68.562A68.56 68.56 0 0 1 256 222.79a68.56 68.56 0 0 1-68.56-68.56A68.56 68.56 0 0 1 256 85.67z\"></path></g></svg></Button>\n");
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('remote',this,true)\"><svg viewBox=\"0 0 24 24\" fill=\"none\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke=\"currentColor\" stroke-width=\"1.6\" stroke-linecap=\"round\" stroke-linejoin=\"round\"><circle cx=\"12\" cy=\"11\" r=\"2\"></circle><path d=\"M8.5 7.5a5 5 0 0 0 0 7M15.5 7.5a5 5 0 0 1 0 7M5.5 4.5a9 9 0 0 0 0 13M18.5 4.5a9 9 0 0 1 0 13M12 13v8M9 21h6\"></path></g></svg></Button>\n");   // RM GUI W2b: Remote
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('mheard',this,true)\"><svg version=\"1.1\" xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" viewBox=\"0 0 32 32\" xml:space=\"preserve\" fill=\"#000000\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g> <style type=\"text/css\"> .linesandangles_een{fill:currentColor;} </style> <path class=\"linesandangles_een\" d=\"M25,13c0,3.348-2.208,7.455-4.286,9.618c-0.527,0.549-0.902,1.188-1.299,1.863 C18.447,26.131,17.35,28,14,28c-3.616,0-5.077-2.068-6.043-3.437c-0.238-0.337-0.464-0.657-0.664-0.856l1.414-1.414 C9.028,22.614,9.301,23,9.59,23.41C10.49,24.683,11.42,26,14,26c2.205,0,2.796-1.007,3.69-2.531 c0.417-0.711,0.891-1.517,1.581-2.236C21.064,19.366,23,15.687,23,13c0-3.86-3.14-7-7-7s-7,3.14-7,7H7c0-4.962,4.038-9,9-9 S25,8.038,25,13z M12,17h-1v2h1c1.206,0,3-0.799,3-3c0-1.639-0.994-2.5-2-2.833v-0.161C13.006,12.503,13.177,10,16,10 s2.994,2.503,3,3.005L20,13h1c0-1.729-1.045-5-5-5s-5,3.271-5,5l0.014,1.975L11.988,15C12.45,15.012,13,15.195,13,16 S12.45,16.988,12,17z\"></path> </g></svg></Button>\n");
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('path',this,true)\"><svg viewBox=\"0 0 16 16\" xmlns=\"http://www.w3.org/2000/svg\" fill=\"none\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g><path fill=\"currentColor\" fill-rule=\"evenodd\" d=\"M13 0a3 3 0 00-1.65 5.506 7.338 7.338 0 01-.78 1.493c-.22.32-.472.635-.8 1.025a1.509 1.509 0 00-.832.085 12.722 12.722 0 00-1.773-1.124c-.66-.34-1.366-.616-2.215-.871a1.5 1.5 0 10-2.708 1.204c-.9 1.935-1.236 3.607-1.409 5.838a1.5 1.5 0 101.497.095c.162-2.07.464-3.55 1.25-5.253.381-.02.725-.183.979-.435.763.23 1.367.471 1.919.756a11.13 11.13 0 011.536.973 1.5 1.5 0 102.899-.296c.348-.415.64-.779.894-1.148.375-.548.665-1.103.964-1.857A3 3 0 1013 0zm-1.5 3a1.5 1.5 0 113 0 1.5 1.5 0 01-3 0z\" clip-rule=\"evenodd\"></path></g></svg></Button>\n");
    // NBR-W2: Menueknopf fuer die Nachbarschaftsmatrix -- 3x3-Raster als Icon, Konzept 4.5.
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('neighbours',this,true)\"><svg viewBox=\"0 0 24 24\" xmlns=\"http://www.w3.org/2000/svg\" fill=\"none\"><g stroke=\"currentColor\" stroke-width=\"2\"><rect x=\"3\" y=\"3\" width=\"5\" height=\"5\"></rect><rect x=\"9.5\" y=\"3\" width=\"5\" height=\"5\"></rect><rect x=\"16\" y=\"3\" width=\"5\" height=\"5\"></rect><rect x=\"3\" y=\"9.5\" width=\"5\" height=\"5\"></rect><rect x=\"9.5\" y=\"9.5\" width=\"5\" height=\"5\"></rect><rect x=\"16\" y=\"9.5\" width=\"5\" height=\"5\"></rect><rect x=\"3\" y=\"16\" width=\"5\" height=\"5\"></rect><rect x=\"9.5\" y=\"16\" width=\"5\" height=\"5\"></rect><rect x=\"16\" y=\"16\" width=\"5\" height=\"5\"></rect></g></svg></Button>\n");
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('rxlog',this,true)\"><svg viewBox=\"0 0 32 32\" version=\"1.1\" xmlns=\"http://www.w3.org/2000/svg\" xmlns:xlink=\"http://www.w3.org/1999/xlink\" xmlns:sketch=\"http://www.bohemiancoding.com/sketch/ns\" fill=\"currentColor\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g> <title>book-album</title> <desc>Created with Sketch Beta.</desc><defs></defs><g stroke=\"none\" stroke-width=\"1\" fill=\"none\" fill-rule=\"evenodd\" sketch:type=\"MSPage\"> <g sketch:type=\"MSLayerGroup\" transform=\"translate(-412.000000, -99.000000)\" fill=\"currentColor\"> <path d=\"M442,124 C442,125.104 441.073,125.656 440,126 C440,126 434.557,127.515 429,128.977 L429,104 L440,101 C441.104,101 442,101.896 442,103 L442,124 L442,124 Z M427,128.998 C421.538,127.53 416,126 416,126 C414.864,125.688 414,125.104 414,124 L414,103 C414,101.896 414.896,101 416,101 L427,104 L427,128.998 L427,128.998 Z M440,99 C440,99 434.211,100.594 428.95,102 C428.291,102.025 427.627,102 426.967,102 C421.955,100.656 416,99 416,99 C413.791,99 412,100.791 412,103 L412,124 C412,126.209 413.885,127.313 416,128 C416,128 421.393,129.5 426.967,131 L428.992,131 C434.612,129.5 440,128 440,128 C442.053,127.469 444,126.209 444,124 L444,103 C444,100.791 442.209,99 440,99 L440,99 Z\" sketch:type=\"MSShapeGroup\"> </path> </g> </g> </g></svg></Button>\n");
    web_client.println("<Button class=\"nav_button\" onclick=\"loadPage('spectrum',this,true)\"><svg viewBox=\"0 0 24 24\" xmlns=\"http://www.w3.org/2000/svg\"><g><path d=\"M13,11v4M9,7v8m8-6v6\" style=\"fill:none;stroke:currentColor;stroke-linecap:round;stroke-linejoin:round;stroke-width:2;\"></path><path d=\"M3,19H21M5,3V21\" style=\"fill:none;stroke:currentColor;stroke-linecap:round;stroke-linejoin:round;stroke-width:2;\"></path></g></svg></Button>\n");

    // Setup Button (Image as base64 and split t0 several print() so RAK can handle it)
    web_client.print("<Button class=\"nav_button\" onclick=\"loadPage('setup',this,true)\"><img src=\"data:image/svg+xml;base64,PHN2ZyB2aWV3Qm94PSIwIDAgMjQgMjQiIGZpbGw9Im5vbmUiIHhtbG5zPSJodHRwOi8vd3d3LnczLm9yZy8yMDAwL3N2ZyI+PGcgc3Ryb2tlLXdpZHRoPSIwIj48L2c+PGcgc3Ryb2tlLWxpbmVjYXA9InJvdW5kIiBzdHJva2UtbGluZWpvaW49InJvdW5kIj48L2c+PGc+PGNpcmNsZSBjeD0iMTIiIGN5PSIxMiIgcj0iMyIgc3Ryb2tlPSIjZmZmZmZmIiBzdHJva2Utd2lkdGg9IjEuNSI+PC9jaXJjbGU+PHBhdGggZD0iTTEzLjc2NTQgMi4xNTIyNEMxMy4zOTc4IDIgMTIuOTMxOSAyIDEyIDJDMTEuMDY4MSAyIDEwLjYwMjIgMiAxMC4yMzQ2IDIuMTUyMjRDOS43NDQ1NyAyLjM1NTIzIDkuMzU1MjIgMi43NDQ1OCA5LjE1MjIzIDMuMjM0NjNDOS4wNTk1NyAzLjQ1ODM0IDkuMDIzMyAzLjcxODUgOS4wMDkxMSA0LjA5Nzk5QzguOTg4MjYgNC42NTU2OCA4LjcwMjI2IDUuMTcxODkgOC4yMTg5NCA1LjQ1MDkzQzcuNzM1NjQgNS43Mjk5NiA3LjE0NTU5IDUuNzE5NTQgNi42NTIxOSA1LjQ1ODc2QzYuMzE2NDUgNS4yODEzIDYuMDczMDEgNS4xODI2MiA1LjgzMjk0IDUuMTUxMDJDNS4zMDcwNCA1LjA4MTc4IDQuNzc1MTggNS4yMjQyOSA0LjM1NDM2IDUuNTQ3MkM0LjAzODc0IDUuNzg5MzggMy44MDU3NyA2LjE5MjkgMy4zMzk4MyA2Ljk5OTkzQzIuODczODkgNy44MDY5NyAyLjY0MDkyIDguMjEwNDggMi41ODg5OSA4LjYwNDkxQz");
    web_client.print("IuNTE5NzYgOS4xMzA4IDIuNjYyMjcgOS42NjI2NiAyLjk4NTE4IDEwLjA4MzVDMy4xMzI1NiAxMC4yNzU2IDMuMzM5NyAxMC40MzcgMy42NjExOSAxMC42MzlDNC4xMzM4IDEwLjkzNiA0LjQzNzg5IDExLjQ0MTkgNC40Mzc4NiAxMkM0LjQzNzgzIDEyLjU1ODEgNC4xMzM3NSAxMy4wNjM5IDMuNjYxMTggMTMuMzYwOEMzLjMzOTY1IDEzLjU2MjkgMy4xMzI0OCAxMy43MjQ0IDIuOTg1MDggMTMuOTE2NUMyLjY2MjE3IDE0LjMzNzMgMi41MTk2NiAxNC44NjkxIDIuNTg4OSAxNS4zOTVDMi42NDA4MiAxNS43ODk0IDIuODczNzkgMTYuMTkzIDMuMzM5NzMgMTdDMy44MDU2OCAxNy44MDcgNC4wMzg2NSAxOC4yMTA2IDQuMzU0MjYgMTguNDUyN0M0Ljc3NTA4IDE4Ljc3NTYgNS4zMDY5NCAxOC45MTgxIDUuODMyODQgMTguODQ4OUM2LjA3Mjg5IDE4LjgxNzMgNi4zMTYzMiAxOC43MTg2IDYuNjUyMDQgMTguNTQxMkM3LjE0NTQ3IDE4LjI4MDQgNy43MzU1NiAxOC4yNyA4LjIxODkgMTguNTQ5QzguNzAyMjQgMTguODI4MSA4Ljk4ODI2IDE5LjM0NDMgOS4wMDkxMSAxOS45MDIxQzkuMDIzMzEgMjAuMjgxNSA5LjA1OTU3IDIwLjU0MTcgOS4xNTIyMyAyMC43NjU0QzkuMzU1MjIgMjEuMjU1NCA5Ljc0NDU3IDIxLjY0NDggMTAuMjM0NiAyMS44NDc4QzEwLjYwMjIgMjIgMTEuMDY4MSAyMiAxMiAyMkMxMi45MzE5IDIyIDEzLjM5NzggMjIgMTMuNzY1NCAyMS44NDc4QzE0LjI1NTQgMjEuNjQ0OCAxNC42NDQ4IDIxLjI1NTQgMTQuODQ3NyAyMC43NjU0QzE0Ljk0MDQgM");
    web_client.print("jAuNTQxNyAxNC45NzY3IDIwLjI4MTUgMTQuOTkwOSAxOS45MDJDMTUuMDExNyAxOS4zNDQzIDE1LjI5NzcgMTguODI4MSAxNS43ODEgMTguNTQ5QzE2LjI2NDMgMTguMjY5OSAxNi44NTQ0IDE4LjI4MDQgMTcuMzQ3OSAxOC41NDEyQzE3LjY4MzYgMTguNzE4NiAxNy45MjcgMTguODE3MiAxOC4xNjcgMTguODQ4OEMxOC42OTI5IDE4LjkxODEgMTkuMjI0OCAxOC43NzU2IDE5LjY0NTYgMTguNDUyN0MxOS45NjEyIDE4LjIxMDUgMjAuMTk0MiAxNy44MDcgMjAuNjYwMSAxNi45OTk5QzIxLjEyNjEgMTYuMTkyOSAyMS4zNTkxIDE1Ljc4OTQgMjEuNDExIDE1LjM5NUMyMS40ODAyIDE0Ljg2OTEgMjEuMzM3NyAxNC4zMzcyIDIxLjAxNDggMTMuOTE2NEMyMC44Njc0IDEzLjcyNDMgMjAuNjYwMiAxMy41NjI4IDIwLjMzODcgMTMuMzYwOEMxOS44NjYyIDEzLjA2MzkgMTkuNTYyMSAxMi41NTggMTkuNTYyMSAxMS45OTk5QzE5LjU2MjEgMTEuNDQxOCAxOS44NjYyIDEwLjkzNjEgMjAuMzM4NyAxMC42MzkyQzIwLjY2MDMgMTAuNDM3MSAyMC44Njc1IDEwLjI3NTcgMjEuMDE0OSAxMC4wODM1QzIxLjMzNzggOS42NjI3MyAyMS40ODAzIDkuMTMwODcgMjEuNDExMSA4LjYwNDk3QzIxLjM1OTIgOC4yMTA1NSAyMS4xMjYyIDcuODA3MDMgMjAuNjYwMiA3QzIwLjE5NDMgNi4xOTI5NyAxOS45NjEzIDUuNzg5NDUgMTkuNjQ1NyA1LjU0NzI3QzE5LjIyNDkgNS4yMjQzNiAxOC42OTMgNS4wODE4NSAxOC4xNjcxIDUuMTUxMDlDMTcuOTI3MSA1LjE4MjY5IDE3LjY4MzcgNS4y");
    web_client.println("ODEzNiAxNy4zNDc5IDUuNDU4OEMxNi44NTQ1IDUuNzE5NTkgMTYuMjY0NCA1LjczMDAyIDE1Ljc4MTEgNS40NTA5NkMxNS4yOTc3IDUuMTcxOTEgMTUuMDExNyA0LjY1NTY2IDE0Ljk5MDkgNC4wOTc5NEMxNC45NzY3IDMuNzE4NDggMTQuOTQwNCAzLjQ1ODMzIDE0Ljg0NzcgMy4yMzQ2M0MxNC42NDQ4IDIuNzQ0NTggMTQuMjU1NCAyLjM1NTIzIDEzLjc2NTQgMi4xNTIyNFoiIHN0cm9rZT0iI2ZmZmZmZiIgc3Ryb2tlLXdpZHRoPSIxLjUiPjwvcGF0aD48L2c+PC9zdmc+\"></Button>\n");

    web_client.println("<Button class=\"nav_button extra_space\" onclick=\"mcConfirm('Reboot?','The node reboots now.','Reboot',function(){callfunction('reboot','');});\"><svg viewBox=\"0 0 16 16\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\" stroke=\"currentColor\" stroke-width=\"0.032\"></g><g><path d=\"m 8 0 c -0.550781 0 -1 0.449219 -1 1 v 5 c 0 0.550781 0.449219 1 1 1 s 1 -0.449219 1 -1 v -5 c 0 -0.550781 -0.449219 -1 -1 -1 z m -7 1 l 2.050781 2.050781 c -2.117187 2.117188 -2.652343 5.355469 -1.332031 8.039063 c 1.324219 2.683594 4.214844 4.238281 7.179688 3.851562 c 2.96875 -0.386718 5.367187 -2.625 5.960937 -5.554687 c 0.59375 -2.933594 -0.75 -5.929688 -3.335937 -7.433594 c -0.476563 -0.28125 -1.089844 -0.117187 -1.367188 0.359375 s -0.117188 1.089844 0.359375 1.367188 c 1.851563 1.078124 2.808594 3.207031 2.382813 5.3125 c -0.421876 2.101562 -2.128907 3.691406 -4.253907 3.96875 c -2.128906 0.273437 -4.183593 -0.828126 -5.128906 -2.753907 s -0.566406 -4.226562 0.949219 -5.742187 l 1.535156 1.535156 v -4.003906 c 0 -0.519532 -0.449219 -0.996094 -1 -0.996094 z m 0 0 \" fill=\"currentColor\"></path></g></svg></Button>\n");

    // if the suer has set a password, we deliver a logout button
    if (strlen(meshcom_settings.node_webpwd) > 0)
    {
        web_client.println("<Button class=\"nav_button\" onclick=\"mcConfirm('Log out?','You are logged out of this web page.','Log out',logout);\"><svg fill=\"currentColor\" viewBox=\"0 0 24 24\" xmlns=\"http://www.w3.org/2000/svg\"><g stroke-width=\"0\"></g><g stroke-linecap=\"round\" stroke-linejoin=\"round\"></g><g><path d=\"M7.707,8.707,5.414,11H17a1,1,0,0,1,0,2H5.414l2.293,2.293a1,1,0,1,1-1.414,1.414l-4-4a1,1,0,0,1,0-1.414l4-4A1,1,0,1,1,7.707,8.707ZM21,1H13a1,1,0,0,0,0,2h7V21H13a1,1,0,0,0,0,2h8a1,1,0,0,0,1-1V2A1,1,0,0,0,21,1Z\"></path></g></svg></Button>\n");
    }
    web_client.printf("</div>\n<div id=\"head_layer\"><p class=\"font-small\">Meshcom %s%s</p><p class=\"font-bold\">%s</p></div>\n</div>\n", SOURCE_VERSION, SOURCE_VERSION_WEB_SUB, meshcom_settings.node_call);
    if(gwRegBlocked())
        web_client.println("<div class=\"mbx-warn\">! node registration failed, please check support</div>");
    web_client.println("<div id=\"content_layer\">\n");

    // initial content
    if (bget_password)
    {
        sub_page_login();
    }
    else
    {
        sub_page_info();
#if defined(ESP32)
        web_client.println("<script type=\"text/javascript\">if(typeof auPageInit=='function')auPageInit();</script>"); // the row is filled from /austatus
#endif
    }

    web_client.println("</div>\n</body>\n</html>");
    web_client.println(); // The HTTP response ends with another blank line
}

/**
 * ###########################################################################################################################
 * delivers a page telling the user that the requested page is not known
 */
void sub_page_unknown()
{
    _create_meshcom_subheader("Oh no...(404)");
    web_client.println("<div id=\"content_inner\">");
    web_client.println("<p>The page you have requested is not known.</p>");
    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

/**
 * ###########################################################################################################################
 * Increments i by 1 within a modular range.
 */
static int increment_mod(int i, int n) {
    return (i + 1) % n;
}

/**
 * ###########################################################################################################################
 * escapes a string for safe inclusion in HTML output (WEB-03a: mesh-derived strings such as
 * message payloads, callsigns and paths are attacker-controlled and must not reach innerHTML raw)
 */
String htmlEscape(const String &input)
{
    String out;
    out.reserve(input.length());
    for (unsigned int i = 0; i < input.length(); i++)
    {
        char c = input.charAt(i);
        switch (c)
        {
            case '&':  out += "&amp;";  break;
            case '<':  out += "&lt;";   break;
            case '>':  out += "&gt;";   break;
            case '"':  out += "&quot;"; break;
            case '\'': out += "&#39;";  break;
            default:   out += c;        break;
        }
    }
    return out;
}

// percent-encode a value for use inside a URL query string (RFC 3986 unreserved set stays as is)
static String urlEncode(const char *input)
{
    String out;
    for (; input && *input; input++)
    {
        unsigned char c = (unsigned char)*input;
        if ((c >= '0' && c <= '9') || (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') || c == '-' || c == '.' || c == '_' || c == '~')
            out += (char)c;
        else
        {
            char pct[4];
            snprintf(pct, sizeof(pct), "%%%02X", c);
            out += pct;
        }
    }
    return out;
}

/**
 * ###########################################################################################################################
 * delivers the rxlog-page to be injected into the scaffold
 */
void sub_page_rxlog()
{
    // Start at the write slot: once the ring has wrapped it holds the oldest
    // line (addRingPointer() keeps the read pointer one slot ahead of it).
    int iRead = RAWLoRaWrite;
    _create_meshcom_subheader("RX Log");

    // WQ-01: LoRa Queue panel. This fragment only carries data-* attributes;
    // mcRenderQueue() (scaffold JS, see deliver_scaffold()) turns them into
    // the bars/text, because a <script> tag injected via innerHTML never
    // runs. stat_last_window_ms == 0 means no 5-min window has completed
    // since boot -- data-win covers that for the JS side.
    uint8_t mcqPrio[6] = {0};
    txRingPrioCounts(mcqPrio);
    uint8_t mcqWait[6] = {0};
    txRingAckWaitCounts(mcqWait);
    uint32_t mcqDedupWin = setlogDedupWindowMin(stat_last_window.newid, PRIO_STAT_INTERVAL_S, MAX_DEDUP_RING);
    uint32_t mcqDrop = 0;
    for (int i = 0; i < 5; i++)
    {
        mcqDrop += stat_last_window.drop[i];
    }
    uint32_t mcqAgeS = 0;
    if (stat_last_window_ms != 0)
    {
        mcqAgeS = (millis() - stat_last_window_ms) / 1000UL;
    }

    // WQ-01: the card lives inside #content_inner so it shares the 4 % left
    // margin of the log lines; fixed 600 px wide (max-width:100% keeps it on
    // a phone screen), it does not scale with the page.
    web_client.println("<div id=\"content_inner\" class=\"logoutput\">");
    web_client.println("<div class=\"cardlayout\" style=\"width:600px;max-width:100%;box-sizing:border-box;\">");
    web_client.println("<label class=\"cardlabel\">LoRa Queue</label>");
    web_client.println("<button id=\"mcqtogglebtn\" class=\"mcq-toggle\" onclick=\"mcQueueToggle(this)\">hide</button>");
    web_client.printf("<div id=\"mcq\" data-ring=\"%u\" data-p0=\"%u\" data-p1=\"%u\" data-p2=\"%u\" data-p3=\"%u\"\n",
                       (unsigned int)MAX_RING, (unsigned int)mcqPrio[0], (unsigned int)mcqPrio[1], (unsigned int)mcqPrio[2], (unsigned int)mcqPrio[3]);
    web_client.printf(" data-p4=\"%u\" data-p5=\"%u\" data-bp=\"%d\" data-bpname=\"%s\" data-qrs=\"%d\" data-qrsf=\"%d\" data-qrt=\"%d\"\n",
                       (unsigned int)mcqPrio[4], (unsigned int)mcqPrio[5], bpCurrentState(), bpStateName(), bpQrsThreshold(), bpQrsForecast((int)mcqPrio[0]), bpRefuseThreshold());
    web_client.printf(" data-win=\"%d\" data-rx=\"%lu\" data-tx=\"%lu\" data-int=\"%d\" data-newid=\"%lu\"\n",
                       (stat_last_window_ms != 0) ? 1 : 0, (unsigned long)stat_last_window.rx_ms, (unsigned long)stat_last_window.tx_ms,
                       (int)PRIO_STAT_INTERVAL_S, (unsigned long)stat_last_window.newid);
    web_client.printf(" data-dup=\"%lu\" data-dedup=\"%u\" data-dwin=\"%lu\" data-age=\"%lu\" data-drop=\"%lu\"\n",
                       (unsigned long)stat_last_window.dup, (unsigned int)MAX_DEDUP_RING, (unsigned long)mcqDedupWin, (unsigned long)mcqAgeS, (unsigned long)mcqDrop);
    web_client.printf(" data-w0=\"%u\" data-w1=\"%u\" data-w2=\"%u\" data-w3=\"%u\" data-w4=\"%u\" data-w5=\"%u\"></div>\n",
                       (unsigned int)mcqWait[0], (unsigned int)mcqWait[1], (unsigned int)mcqWait[2], (unsigned int)mcqWait[3], (unsigned int)mcqWait[4], (unsigned int)mcqWait[5]);
    web_client.println("</div>");

    web_client.println("<div style=\"overflow:scroll;\">");

    // R1-04: DIES ist die Stelle, die den Puffer ueberhaupt erst anlegt -- er
    // hat keinen anderen Leser. Der erste Aufruf dieser Seite kostet die
    // Zuteilung, ab dann fuellt der RX-Pfad ihn. Schlaegt sie fehl, bleibt die
    // Seite bedienbar und sagt warum, statt auf einem NULL-Zeiger zu landen.
    if(!rawLogEnsure())
    {
        web_client.println("<p class=\"no-wrap\">RX log buffer not available (out of memory)</p>");
    }
    else
    {
        do
        {
            // WQ-01: normal text size (was font-small) -- the page uses three sizes only:
            // title, normal (log lines, panel text), small (legend, notes, tick labels).
            // Empty slots (calloc'd, never written) are skipped.
            if (ringbufferRAWLoraRX[iRead][0] != 0x00)
            {
                // over-the-air text: escape. print() pieces, not printf: the escaped line can
                // reach several hundred bytes and Print::printf mallocs above 64 B.
                web_client.printf("<p class=\"no-wrap\"><%i>", iRead);
                web_client.print(htmlEscape(String((const char *)ringbufferRAWLoraRX[iRead])));
                web_client.print("</p>\n");
            }
            iRead = increment_mod(iRead, MAX_LOG);
        } while (RAWLoRaWrite != iRead);
    }
    web_client.println("</div></div>");
    web_client.println(); // The HTTP response ends with another blank line
}

/**
 * ###########################################################################################################################
 * delivers the position-page to be injected into the scaffold
 */
void sub_page_position()
{
    _create_meshcom_subheader("Position Information");
    web_client.println("<div id=\"content_inner\">");
    web_client.println("<table class=\"table mw-600\">");
    web_client.println("<thead><tr class=\"font-bold\"><td>Item</td><td>Value</td></tr></thead>");
    // Latitude, Longitude, Altitude and Symbol: fields of the Position frame card below
    web_client.printf("<tr><td>Satellites</td><td>%i - %s - HDOP %i</td></tr>\n", (int)posinfo_satcount, (posinfo_fix ? "fix" : "nofix"), (int)fposinfo_hdop);
    web_client.printf("<tr><td>Rate</td><td>%i</td></tr>\n", (int)posinfo_interval);
    web_client.printf("<tr><td>Next</td><td>%i sec</td></tr>\n", posinfoNextSeconds(millis(), (uint32_t)posinfo_timer, (uint32_t)posinfo_interval));
    web_client.printf("<tr><td>Distance</td><td>%.0lf m</td></tr>\n", posinfo_distance);
    web_client.printf("<tr><td>Dir (current)</td><td>%i&deg;</td></tr>\n", (int)posinfo_direction);
    web_client.printf("<tr><td>Dir (last)</td><td>%i&deg;</td></tr>\n", (int)posinfo_last_direction);
    web_client.printf("<tr><td>Date</td><td>%i.%02i.%02i %02i:%02i:%02i %s</td></tr>\n", meshcom_settings.node_date_year, meshcom_settings.node_date_month, meshcom_settings.node_date_day, meshcom_settings.node_date_hour, meshcom_settings.node_date_minute, meshcom_settings.node_date_second, getTimeZone().c_str());
    // GPS and Track: shown by the switches of the Position card below
    web_client.printf("<tr><td></td><td><button onclick=\"callfunction('sendpos','')\"><i class=\"btnrefresh\"></i>Send Position</button></td></tr>\n");
    // web_client.printf("<tr><td></td><td></td></tr>\n", );
    // web_client.printf("<tr><td></td><td></td></tr>\n", );
    web_client.println("</table>");
    webPositionCard();   // WEB-UI-02: position settings next to the values, inside #content_inner (styling, mc.js mcEditing)
    webTelemetryCard();   // POSFRAME-BUILDER D15: both builders on one page, Telemetry directly below the position frame card
    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

// Firmware-Stand als "v4.40a", "-" wenn unbekannt. Auf der Luft stehen nur
// die Stellen hinter "4." (msg_source_fw_version, 40 = 4.40) und der
// Buchstabe (msg_source_fw_sub_version). ver/sub kommen aus DERSELBEN
// Momentaufnahme wie das Rufzeichen der Zeile (NbrRowView/NbrMhView): ein
// zweites nbrRowGet() koennte auf nRF52 (OnRxDone im LORA-Task) schon eine
// neu vergebene Zeile lesen. Eigene Zeile: shortVERSION()/shortSUBVERSION().
static void webPrintFw(uint8_t ver, char sub)
{
    if (ver == 0)
        web_client.print("-");
    else if (sub >= 'a' && sub <= 'z')
        web_client.printf("v4.%02u%c", (unsigned)ver, sub);
    else
        web_client.printf("v4.%02u", (unsigned)ver);
}

/**
 * ###########################################################################################################################
 * delivers the mheard-page to be injected into the scaffold
 *
 * W4b (docs/meshcom5-campaign.md Welle 4, Konzept 4.6/4.9 in
 * docs/meshcom5-topologie/body/04-ansichten.html): liest nur noch ueber
 * src/nbr_views.h -- mheard_functions.* ist mit dieser Welle weg. Die
 * Zeilenauswahl kommt aus nbrMhRows() (schon neueste zuerst, 3h-Fenster wie
 * bisher), Detailwerte je Zeile aus nbrMhGet(). Ein Heap-Block fuer die
 * Zeilenindizes statt eines Stack-Arrays, dieselbe Begruendung wie
 * sub_page_neighbours() unten (Seite wird selten geoeffnet).
 */
void sub_page_mheard()
{
    // Konzept 4.6: dieselbe Minuten-seit-Boot-Uhr wie der OnRxDone-Haken und
    // die Neighbours-Seite (nbrFresh() etc.) -- alle Leser rechnen gegen
    // dieselbe Uhr.
    uint16_t now_min = uptimeMin16();

    // Konzept 4.6, Regel 2: ohne gueltige Uhr (Jahr vor dem Firmware-Baujahr, wie bisher
    // isWallClockValid() in mheard_functions.cpp) bleibt die Topologie
    // gueltig -- DATE/TIME zeigt dann nur das Alter in Minuten.
    bool bClockValid = (mcClockYearValid(meshcom_settings.node_date_year, mcBuildYear(__DATE__)));
    unsigned long nowEpoch = bClockValid ? getUnixClock() : 0;

    _create_meshcom_subheader("MHeard Information");
    web_client.println("<div id=\"content_inner\">");
    // W4d: Legende fuer die zweite Kaertchenzeile (title= wirkt auf dem
    // Telefon nicht, deshalb als Text).
    web_client.print("<p style=\"font-size:var(--fs-s);color:var(--mcmute);max-width:900px;\">"
                     "Stations I heard directly in the last 3 h, newest first. "
                     "Last heard: minutes since I last received it directly. "
                     "Hears me: its own reports say it hears me, at this SNR. "
                     "It hears: stations it hears, as far as my table knows. "
                     "Only it hears: of those, how many no other direct neighbour of mine hears -- its value as a relay for me. "
                     "Relay role: Super node = by far the most exclusive stations; Needed = at least one exclusive station; Redundant = everything it hears is heard by others too. "
                     "It reports: the neighbour count the station announces itself (NCNT). "
                     "Firmware: the version the station puts into its own frames, '-' until one arrives.</p>");

    uint8_t *idx = (uint8_t *)malloc((size_t)NBR_MAX_ROWS);
    if (idx == NULL)
    {
        web_client.println("<p>Not enough memory to render MHeard.</p>");
        web_client.println("</div>");
        web_client.println(); // The HTTP response ends with another blank line
        return;
    }

    int total = nbrMhRows(nbrMatrix, now_min, 180, idx, NBR_MAX_ROWS); // 3h Fenster wie bisher
    int shown = (total < NBR_MAX_ROWS) ? total : NBR_MAX_ROWS;

    for (int k = 0; k < shown; k++)
    {
        meshcom_wdt_feed(); // one feed per card; shown <= NBR_MAX_ROWS keeps the loop bounded
        NbrMhView v;
        if (!nbrMhGet(nbrMatrix, idx[k], now_min, &v))
            continue;

        web_client.printf("<div class=\"cardlayout\" style=\"max-width:900px;\">\n");
        web_client.printf("<label class=\"cardlabel\"><a href=\"https://aprs.fi/?call=%s\" target=\"_blank\">%s</a> <span class=\"font-small\">(", urlEncode(v.call).c_str(), htmlEscape(String(v.call)).c_str());
        if (bClockValid)
        {
            // Sekunde aus dem Slot statt der Zeilenminute (Konzept 4.6);
            // dieselbe utcoff-Umrechnung wie frueher fuer die Pfadseite.
            unsigned long base = nowEpoch - (nowEpoch % 60UL) - (unsigned long)v.age_min * 60UL;
            if (v.sec < 60)
                base += v.sec;
            base += (unsigned long)(long)(meshcom_settings.node_utcoff * 3600.0);
            web_client.print(convertUNIXtoString(base));
        }
        else
        {
            web_client.printf("%u min ago", (unsigned)v.age_min);
        }
        web_client.printf(")</span></label>");
        web_client.printf("<div class=\"flex-auto-wrap\">");
        {
            const char *ptype = nbrPayloadTypeName(v.plt);
            if (v.plt == ':')
                ptype = "Text message";
            else if (v.plt == '!')
                ptype = "Position";
            else if (v.plt == '@')
                ptype = "Heartbeat (HEY)";
            web_client.printf("<div><span class=\"font-bold\">Last frame:</span><br><span>%s</span></div>", ptype);
        }
        web_client.printf("<div><span class=\"font-bold\">Hardware:</span><br><span>%s</span></div>", nbrHardwareName(v.hw));
        web_client.print("<div><span class=\"font-bold\">Firmware:</span><br><span>");
        webPrintFw(v.fw_ver, v.fw_sub);
        web_client.print("</span></div>");
        web_client.printf("<div><span class=\"font-bold\">Country / mode:</span><br><span title=\"high nibble: country index, low nibble: LoRa modulation\">%01X / %01X</span></div>", (v.mod >> 4), (v.mod & 0x0f));
        if (v.rssi == NBR_MH_RSSI_UNKNOWN)
            web_client.printf("<div><span class=\"font-bold\">RSSI:</span><br><span></span></div>");
        else
            web_client.printf("<div><span class=\"font-bold\">RSSI:</span><br><span>%d dBm</span></div>", (int)v.rssi);
        if (v.snr == NBR_SNR_UNKNOWN)
            web_client.printf("<div><span class=\"font-bold\">SNR (avg):</span><br><span>-</span></div>");
        else
            web_client.printf("<div><span class=\"font-bold\">SNR (avg):</span><br><span>%d dB</span></div>", (int)v.snr);

        // DIST weiterhin aus der eigenen Position gerechnet, 0/0 = unbekannt
        // (dieselbe Regel wie src/mh_phone.h fuer den App-Rahmen).
        double dist = -1.0;
        if (nbrPosKnown(v.lat, v.lon) && !(meshcom_settings.node_lat == 0.0 && meshcom_settings.node_lon == 0.0))
            dist = gps.distanceBetween(v.lat, v.lon, nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c), nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c)) / 1000.0;
        if (dist >= 0.0)
            web_client.printf("<div><span class=\"font-bold\">Distance:</span><br><span>%.1lf km</span></div>", dist);
        else
            web_client.printf("<div><span class=\"font-bold\">Distance:</span><br><span>-</span></div>");

        // NCNT (Konzept 4.8) steht jetzt in der zweiten Zeile, bei den Nachbarschaftswerten.

        if (nbrPosKnown(v.lat, v.lon))
        {
            dlat = v.lat;
            clat = 'N';
            if (dlat < 0)
            {
                dlat = dlat * (-1);
                clat = 'S';
            }
            dlon = v.lon;
            clon = 'E';
            if (dlon < 0)
            {
                dlon = dlon * (-1);
                clon = 'W';
            }
            web_client.printf("<div><span class=\"font-bold\">Lat:</span><br><span>%c%06.3lf</span></div>", clat, dlat);
            web_client.printf("<div><span class=\"font-bold\">Lon:</span><br><span>%c%07.3lf</span></div>", clon, dlon);
        }
        else
        {
            web_client.printf("<div><span class=\"font-bold\">Lat:</span><br><span></span></div>");
            web_client.printf("<div><span class=\"font-bold\">Lon:</span><br><span></span></div>");
        }
        if (v.alt != NBR_MH_ALT_UNKNOWN)
            web_client.printf("<div><span class=\"font-bold\">Altitude:</span><br><span>%d m</span></div>", (int)v.alt);
        else
            web_client.printf("<div><span class=\"font-bold\">Altitude:</span><br><span>-</span></div>");

        // W4b, Konzept 4.9: die Nachbarschaftswerte -- W4d: eigene zweite
        // Zeile im Kaertchen, ausgeschriebene Namen statt AGE/HM/#X/#N/R,
        // Legende oben auf der Seite.
        web_client.printf("</div><div class=\"flex-auto-wrap\" style=\"margin-top:8px;\">");
        web_client.printf("<div><span class=\"font-bold\">Last heard:</span><br><span>%u min ago</span></div>", (unsigned)v.age_min);
        if (v.hm_snr == NBR_SNR_UNKNOWN)
            web_client.printf("<div><span class=\"font-bold\">Hears me:</span><br><span>not reported</span></div>");
        else
            web_client.printf("<div><span class=\"font-bold\">Hears me:</span><br><span>yes, %d dB</span></div>", (int)v.hm_snr);
        const char *role = "-";
        if (v.role == 'S')
            role = "Super node";
        else if (v.role == 'N')
            role = "Needed";
        else if (v.role == 'R')
            role = "Redundant";
        web_client.printf("<div><span class=\"font-bold\">Relay role:</span><br><span>%s</span></div>", role);
        web_client.printf("<div><span class=\"font-bold\">Only it hears:</span><br><span>%u station%s</span></div>", (unsigned)v.ex, v.ex == 1 ? "" : "s");
        web_client.printf("<div><span class=\"font-bold\">It hears:</span><br><span>%u station%s</span></div>", (unsigned)v.nb, v.nb == 1 ? "" : "s");
        web_client.printf("<div><span class=\"font-bold\">It reports:</span><br><span>%u neighbour%s</span></div>", (unsigned)v.ncnt, v.ncnt == 1 ? "" : "s");
        web_client.printf("<div><span class=\"font-bold\">Gateway:</span><br><span>%s</span></div>", v.gw ? "yes" : "no");
        web_client.printf("</div></div>");
    }
    free(idx);

    if (shown == 0)
        web_client.println("<p>No Nodes heard so far.</p>"); // no nodes available? Tell the user
    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

// W2c CONTRACT: jede Zeile ausserhalb von nbr_matrix.cpp liest nur ueber die
// oeffentliche API (nbrRowGet()/nbrEdgeGet()/die Maskenfunktionen aus
// nbr_matrix.h) -- die Zeilen- und Kantenfelder von NbrMatrix sind seit dem
// Kantenpool-Umbau (Welle 2) nicht mehr oeffentlich, und NBR_MAX_ROWS ist
// jetzt 64 (klassischer ESP32) bzw. 128 (S3, nRF52) statt vormals <= 21.
// nbrRowGet() ist ein O(1)-Zeilenzugriff (NbrMatrix.row[] ist ein Array, kein
// Pool) -- es GIBT bewusst kein Zeilen-Array als Zwischenspeicher mehr
// (Orchestrator-Review 2026-09-25: eine NbrRowView[NBR_MAX_ROWS]-Kopie kostet
// ~3.6 kB BSS auf S3/nRF52, fast die ganze Kampagnen-Ersparnis). Ein
// Rufzeichen wird deshalb hier geholt, jedes Mal wenn es gebraucht wird --
// nbrRowGet() nimmt die Scheduler-Klammer auf nRF52 selbst.
static void nbrPrintCall(uint8_t row)
{
    NbrRowView v;
    if (nbrRowGet(nbrMatrix, row, &v))
        web_client.print(htmlEscape(String(v.call)));
    else
        web_client.print("?");
}

/**
 * ###########################################################################################################################
 * delivers the path-page to be injected into the scaffold
 *
 * W4c (docs/meshcom5-topologie/, Zusammenlegung der alten Zeilentabelle der
 * Neighbours-Seite in diese Seite): EINE Tabelle, eine Zeile je bekannter
 * Station, sortiert nach Hops aufsteigend, dann Alter aufsteigend -- Hops 0
 * ist die eigene Zeile (immer gezeigt, solange die Topologie bereit ist),
 * Hops 1 die frischen Direktnachbarn (nbrDirectMask()), Hops 2 und mehr jeder
 * nbrRouteCount()/nbrRouteGet()-Eintrag (2-Hop-Zeile ODER Horizont). Die
 * Spalten Hears me/Covered by (Hops 1) und GW/Mesh/Hears me/Reach (2-Hop-
 * Zeile, ueber das neue NbrRouteView::row) sind aus der alten Zeilentabelle
 * von sub_page_neighbours() uebernommen -- Via/Covered by bei Hops >= 2 ist
 * die unveraenderte Via-Logik der alten Pfadseite (entry-Maske, Horizont
 * A&gt;B-Form).
 *
 * Sortierung: ein einziger transienter Heap-Block (dieselbe Begruendung wie
 * `scratch` in sub_page_neighbours() oben) haelt nur Art+Index je Zeile, nie
 * eine Kopie von NbrRowView/NbrRouteView (W2c CONTRACT oben). nbrRouteGet()
 * ist O(i) -- darum genau ein Aufruf je Weg-Eintrag im Sammeldurchlauf (fuer
 * Hops/Alter) und genau einer im Renderdurchlauf, keiner davon in der
 * Sortierschleife selbst (einfaches Einfuegesortieren).
 */
void sub_page_path()
{
    uint16_t now_min = uptimeMin16();

    _create_meshcom_subheader("Path Information");
    web_client.println("<div id=\"content_inner\">");

    NbrRowView r0;
    if (!nbrRowGet(nbrMatrix, 0, &r0) || r0.call[0] == 0)
    { // noch kein Frame ausgewertet -- Zeile 0 ist unbelegt (wie sub_page_neighbours())
        web_client.println("<p>No frames received yet.</p>");
        web_client.println("</div>");
        web_client.println(); // The HTTP response ends with another blank line
        return;
    }

    NbrMask directMask = nbrDirectMask(nbrMatrix, now_min);
    int route_total = nbrRouteCount(nbrMatrix, now_min);

    // Datensatz fuer die Sortierung: nur Art (0 eigene Zeile, 1 direkt, 2 Weg)
    // und Index (Matrixzeile bei 0/1, laufender Weg-Index bei 2), dazu die
    // beiden Sortierschluessel. Obergrenze: jede Matrixzeile hoechstens
    // einmal (eigene Zeile ODER direkt ODER 2-Hop-Zeile, nie mehrfach) plus
    // der Horizont -- NBR_MAX_ROWS + NBR_HZ_ENTRIES + 1 deckt das mit Reserve.
    struct PathRec
    {
        uint8_t  kind; // 0 eigene Zeile, 1 direkt, 2 Weg (2-Hop-Zeile oder Horizont)
        uint8_t  hops;
        uint16_t age;
        uint16_t idx;
    };
    size_t maxrec = (size_t)NBR_MAX_ROWS + (size_t)NBR_HZ_ENTRIES + 1;
    PathRec *rec = (PathRec *)malloc(maxrec * sizeof(PathRec));
    if (rec == NULL)
    {
        web_client.println("<p>Not enough memory to render the path table.</p>");
        web_client.println("</div>");
        web_client.println(); // The HTTP response ends with another blank line
        return;
    }
    size_t nrec = 0;

    rec[nrec].kind = 0;
    rec[nrec].hops = 0;
    rec[nrec].age = nbrRowAgeMin(nbrMatrix, 0, now_min);
    rec[nrec].idx = 0;
    nrec++;

    for (int X = nbrMaskNext(directMask, -1); X >= 0 && nrec < maxrec; X = nbrMaskNext(directMask, X))
    {
        rec[nrec].kind = 1;
        rec[nrec].hops = 1;
        rec[nrec].age = nbrRowAgeMin(nbrMatrix, (uint8_t)X, now_min);
        rec[nrec].idx = (uint16_t)X;
        nrec++;
    }

    for (int i = 0; i < route_total && nrec < maxrec; i++)
    {
        NbrRouteView r;
        if (!nbrRouteGet(nbrMatrix, i, now_min, &r))
            continue;
        rec[nrec].kind = 2;
        rec[nrec].hops = r.hops;
        rec[nrec].age = r.age_min;
        rec[nrec].idx = (uint16_t)i;
        nrec++;
    }
    meshcom_wdt_feed(); // once after collecting routes; loop bounded by route_total and maxrec

    // Einfuegesortieren nach Hops, dann Alter (beide aufsteigend) -- rec[0]
    // (eigene Zeile, Hops 0) bleibt dabei an erster Stelle.
    for (size_t a = 1; a < nrec; a++)
    {
        PathRec key = rec[a];
        long b = (long)a - 1;
        while (b >= 0 && (rec[b].hops > key.hops || (rec[b].hops == key.hops && rec[b].age > key.age)))
        {
            rec[b + 1] = rec[b];
            b--;
        }
        rec[b + 1] = key;
    }
    meshcom_wdt_feed(); // once after the sort; nrec <= maxrec

    // Tabelle DIREKT unter #content_inner, keine Wrapper-div: das Tabellen-
    // CSS des Scaffolds greift nur auf "#content_inner > table" (siehe
    // sub_page_neighbours() unten, Bench 2026-09-20).
    web_client.println("<table class=\"table\">");
    web_client.println("<thead><tr class=\"font-bold\"><td>Call</td><td>Hops</td><td>GW</td><td>Mesh</td>"
                        "<td>Firmware</td><td>Hears me</td><td>Via / Covered by</td><td>Reach</td><td>Age (min)</td></tr></thead>");

    for (size_t k = 0; k < nrec; k++)
    {
        meshcom_wdt_feed(); // one feed per record; nrec <= maxrec keeps the loop bounded
        PathRec &pr = rec[k];

        if (pr.kind == 0)
        { // eigene Zeile: dieselben Spaltenregeln wie eine direkte Zeile, ohne Hears me/Via
            web_client.printf("<tr><td><a href=\"https://aprs.fi/?call=%s\" target=\"_blank\">%s</a></td>", urlEncode(r0.call).c_str(), htmlEscape(String(r0.call)).c_str());
            web_client.print("<td>0</td>");
            web_client.printf("<td>%s</td>", (r0.flags & NBR_FLAG_GW) ? "Y" : "N");
            if (!(r0.flags & NBR_FLAG_POS))
                web_client.print("<td>-</td>");
            else
                web_client.printf("<td>%s</td>", (r0.flags & NBR_FLAG_MESH) ? "Y" : "N");
            web_client.print("<td>");
            webPrintFw(shortVERSION(), shortSUBVERSION());
            web_client.print("</td>");
            web_client.print("<td>-</td>"); // Hears me: keine Kante nach mir selbst
            web_client.print("<td>-</td>"); // Via / Covered by: nicht anwendbar auf die eigene Zeile

            int partner = -1;
            float reach = nbrReach(nbrMatrix, 0, now_min, &partner);
            if (reach >= 0 && partner >= 0)
            {
                web_client.printf("<td>%.1f km @ ", (double)reach);
                nbrPrintCall((uint8_t)partner);
                web_client.print("</td>");
            }
            else
                web_client.print("<td>-</td>");

            web_client.printf("<td>%u</td></tr>\n", (unsigned)pr.age);
            continue;
        }

        if (pr.kind == 1)
        { // direkte Zeile
            uint8_t X = (uint8_t)pr.idx;
            NbrRowView v;
            if (!nbrRowGet(nbrMatrix, X, &v))
                continue; // Zeile ist zwischen Sammel- und Renderdurchlauf verschwunden (EVICT)

            web_client.printf("<tr><td><a href=\"https://aprs.fi/?call=%s\" target=\"_blank\">%s</a></td>", urlEncode(v.call).c_str(), htmlEscape(String(v.call)).c_str());
            web_client.print("<td>1</td>");
            web_client.printf("<td>%s</td>", (v.flags & NBR_FLAG_GW) ? "Y" : "N");
            if (!(v.flags & NBR_FLAG_POS))
                web_client.print("<td>-</td>");
            else
                web_client.printf("<td>%s</td>", (v.flags & NBR_FLAG_MESH) ? "Y" : "N");
            web_client.print("<td>");
            webPrintFw(v.fw_ver, v.fw_sub);
            web_client.print("</td>");

            NbrEdgeView hm;
            if (nbrEdgeGet(nbrMatrix, 0, X, &hm) && hm.snr != NBR_SNR_UNKNOWN && nbrFresh(hm.last_min, now_min))
                web_client.printf("<td>%d</td>", (int)hm.snr);
            else
                web_client.print("<td>-</td>");

            // Covered by (wie 6.2, Regel 3 der alten Zeilentabelle): direkte
            // Nachbarn, die X ebenfalls frisch hoeren -- leer ist E_self,
            // "nur ich erreiche diesen Knoten".
            web_client.print("<td style=\"max-width:220px;overflow-wrap:anywhere;\">");
            {
                NbrMask covered = nbrMaskAnd(nbrHearersMask(nbrMatrix, X, now_min), directMask);
                bool first = true;
                for (int m = nbrMaskNext(covered, -1); m >= 0; m = nbrMaskNext(covered, m))
                {
                    if (!first)
                        web_client.print(", ");
                    nbrPrintCall((uint8_t)m);
                    first = false;
                }
                if (first)
                    web_client.print("only me");
            }
            web_client.print("</td>");

            int partner = -1;
            float reach = nbrReach(nbrMatrix, X, now_min, &partner);
            if (reach >= 0 && partner >= 0)
            {
                web_client.printf("<td>%.1f km @ ", (double)reach);
                nbrPrintCall((uint8_t)partner);
                web_client.print("</td>");
            }
            else
                web_client.print("<td>-</td>");

            web_client.printf("<td>%u</td></tr>\n", (unsigned)pr.age);
            continue;
        }

        // pr.kind == 2: Weg-Eintrag (2-Hop-Zeile oder Horizont).
        NbrRouteView r;
        if (!nbrRouteGet(nbrMatrix, (int)pr.idx, now_min, &r) || r.hops != pr.hops)
            continue; // Momentaufnahme hat sich zwischen den Durchlaeufen verschoben
                      // (Index zeigt auf einen anderen Eintrag -- nicht falsch einsortieren)

        bool hasRow = (r.row != 0xFF);
        NbrRowView rv;
        bool rowOk = hasRow && nbrRowGet(nbrMatrix, r.row, &rv);
        uint8_t rowFlags = rowOk ? rv.flags : 0;

        web_client.printf("<tr><td><a href=\"https://aprs.fi/?call=%s\" target=\"_blank\">%s</a></td>", urlEncode(r.call).c_str(), htmlEscape(String(r.call)).c_str());
        web_client.printf("<td>%u</td>", (unsigned)r.hops);
        web_client.printf("<td>%s</td>", hasRow ? ((rowFlags & NBR_FLAG_GW) ? "Y" : "N") : (r.gw ? "Y" : "N"));

        if (!hasRow || !(rowFlags & NBR_FLAG_POS))
            web_client.print("<td>-</td>"); // Horizont hat keine Zeile, oder keine Positions-Info
        else
            web_client.printf("<td>%s</td>", (rowFlags & NBR_FLAG_MESH) ? "Y" : "N");

        web_client.print("<td>");
        if (rowOk)
            webPrintFw(rv.fw_ver, rv.fw_sub);
        else
            web_client.print("-"); // Horizont (keine Zeile) oder Zeile zwischendurch verschwunden
        web_client.print("</td>");

        if (hasRow)
        {
            NbrEdgeView hm;
            if (nbrEdgeGet(nbrMatrix, 0, r.row, &hm) && hm.snr != NBR_SNR_UNKNOWN && nbrFresh(hm.last_min, now_min))
                web_client.printf("<td>%d</td>", (int)hm.snr);
            else
                web_client.print("<td>-</td>");
        }
        else
            web_client.print("<td>-</td>");

        // Via / Covered by: unveraenderte Via-Logik der alten Pfadseite.
        web_client.print("<td style=\"max-width:220px;overflow-wrap:anywhere;\">");
        {
            bool first = true;
            for (int a = nbrMaskNext(r.entry, -1); a >= 0; a = nbrMaskNext(r.entry, a))
            {
                NbrRowView av;
                const char *acall = nbrRowGet(nbrMatrix, a, &av) ? av.call : "?";

                if (r.is_row)
                { // 2-Hop-Zeile: entry IST schon die B-Menge (die direkten Nachbarn)
                    web_client.printf("%s%s", first ? "" : ", ", htmlEscape(String(acall)).c_str());
                    first = false;
                    continue;
                }

                // Horizont: entry sind die Eintrittszeilen A; wo billig, dazu
                // die B's, ueber die jedes A hereinkommt.
                NbrMask viaB = nbrMaskAnd(nbrHearersMask(nbrMatrix, a, now_min), directMask);
                if (nbrMaskEmpty(viaB))
                {
                    web_client.printf("%s%s", first ? "" : ", ", htmlEscape(String(acall)).c_str());
                    first = false;
                    continue;
                }
                for (int b = nbrMaskNext(viaB, -1); b >= 0; b = nbrMaskNext(viaB, b))
                {
                    NbrRowView bv;
                    const char *bcall = nbrRowGet(nbrMatrix, b, &bv) ? bv.call : "?";
                    web_client.printf("%s%s&gt;%s", first ? "" : ", ", htmlEscape(String(acall)).c_str(), htmlEscape(String(bcall)).c_str());
                    first = false;
                }
            }
        }
        web_client.print("</td>");

        if (hasRow)
        {
            int partner = -1;
            float reach = nbrReach(nbrMatrix, r.row, now_min, &partner);
            if (reach >= 0 && partner >= 0)
            {
                web_client.printf("<td>%.1f km @ ", (double)reach);
                nbrPrintCall((uint8_t)partner);
                web_client.print("</td>");
            }
            else
                web_client.print("<td>-</td>");
        }
        else
            web_client.print("<td>-</td>");

        web_client.printf("<td>%u</td></tr>\n", (unsigned)r.age_min);
    }
    free(rec);
    web_client.println("</table>");

    // Legende, wie bei sub_page_neighbours() unten: title= wirkt auf dem
    // Telefon nicht, deshalb stehen dieselben Erklaerungen hier als Text.
    web_client.print("<p style=\"font-size:var(--fs-s);color:var(--mcmute);\">"
                      "Hops: 0 = me, 1 = direct neighbour, 2+ = reached via other nodes."
                      " | Firmware: the version the station puts into its own frames, '-' until one arrives or beyond 2 hops."
                      " | Hears me: SNR at which that neighbour last reported hearing me, '-' if unknown or not a direct/2-hop row."
                      " | Via: the entry path this station was heard on (2-hop: the direct neighbour it is via; horizon: the entry row, and beyond it if cheap to show)."
                      " Covered by (direct neighbours only): other direct neighbours that also hear this one -- 'only me' means I am its only link."
                      " | Reach: the farthest station with a known position that is linked to this one (heard by it or hearing it).");
    web_client.println("</p>");

    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

/**
 * ###########################################################################################################################
 * delivers the neighbour-matrix page to be injected into the scaffold (NBR-W2, Konzept 4.5;
 * Stufe 2a, docs/nbr-wichtigkeit-konzept.md Abschnitt 6: Rollenspalten, Legende, Sortierung,
 * "Covered by" und der Block "My relay decision")
 *
 * W2c (Kantenpool, docs/meshcom5-campaign.md Welle 2, Konzept 4.5 in
 * docs/meshcom5-topologie/body/03-kern.html): NBR_MAX_ROWS kann jetzt 128
 * erreichen (S3/nRF52). Zwei Kostenpunkte, die die alte, dichte Matrix nicht
 * hatte, und die diese Fassung beide vermeidet:
 *  - RAM: vier zeilengrosse uint8_t-Felder teilen sich EINEN malloc()-Block
 *    (`scratch`, 4 * NBR_MAX_ROWS Byte, mit free() vor jedem Rueckkehrpunkt)
 *    statt permanent im BSS zu liegen (Orchestrator-Review 2026-09-25, zweite
 *    Runde: 1580 B `static` fuer eine selten geoeffnete Seite war noch immer
 *    zu viel gegen eine geplante Kampagnen-Ersparnis von ~300 B). malloc()
 *    schlaegt hier nicht wie printf() je Logzeile zu (siehe
 *    printf-malloc-starves-nimble.md), sondern hoechstens einmal pro
 *    Seitenaufruf -- ein Fehlschlag bricht mit einer Meldung ab, nie mit
 *    einem Crash. Kein Array eines struct-Typs (NbrRowView, NbrMask) liegt
 *    ueberhaupt im Speicher; ein einzelnes Exemplar auf dem Stack, direkt am
 *    Ort seiner Benutzung, kostet nichts, solange es keine Zeile im Array
 *    ist.
 *  - CPU: nbrEdgeGet() sucht in einem Kantenpool (bis zu NBR_MAX_EDGES = 4 *
 *    NBR_MAX_ROWS Eintraege) -- O(1) ist es NICHT. Jede Schleife hier fragt
 *    deshalb zuerst eine Maske (nbrDirectMask()/nbrHearersMask(), beide auf
 *    den mitgefuehrten Bitmasken der Matrix und damit billig) und ruft
 *    nbrEdgeGet() nur noch fuer ein Bit, das die Maske schon als gesetzt
 *    gemeldet hat -- dort, wo tatsaechlich ein cnt/snr-Wert fuer die Anzeige
 *    gebraucht wird.
 * Die Kreuztabelle "wer hoert wen" zeigt bei mehr als 64 sichtbaren Zeilen
 * nur einen 64-Spalten-Ausschnitt, ueber &x=<Spalte> weitergeblaettert --
 * alle ANDEREN Spalten der Kopfzeile (D/I, G, M, #N, #X, Cov, Role) bleiben
 * dabei fuer alle n Zeilen vollstaendig, nur das n*n-Gitter selbst wird
 * seitenweise gerendert.
 * W4c: die zweite Tabelle dieser Seite (Call/GW/Mesh/Hears me/Hearers/
 * Covered by/Reach/Age, eine Zeile je sichtbarer Nachbarschaftszeile) ist mit
 * der Path-Seite zusammengelegt -- dort steht jetzt jede Station in einer
 * einzigen, nach Hops sortierten Tabelle. Was diese Seite noch je Zeile
 * zeigt, ist auf die neue Cov-Spalte der Kreuztabelle geschrumpft (Covered by,
 * nur als Zahl+title); Details (Hears me/Reach/Via) gibt es nur noch auf der
 * Path-Seite.
 */
void sub_page_neighbours()
{
    // Vertragspunkt mit dem OnRxDone-Haken (lora_functions.cpp): dieselbe
    // Minuten-seit-Boot-Umrechnung, sonst laufen Web-Seite und Schreiber
    // gegen unterschiedliche Uhren.
    uint16_t now_min = uptimeMin16();

    _create_meshcom_subheader("Neighbours");
    web_client.println("<div id=\"content_inner\">");

    NbrRowView r0;
    if (!nbrRowGet(nbrMatrix, 0, &r0) || r0.call[0] == 0)
    { // noch kein Frame ausgewertet -- Zeile 0 ist unbelegt
        web_client.println("<p>No frames received yet.</p>");
        web_client.println("</div>");
        web_client.println(); // The HTTP response ends with another blank line
        return;
    }

    // W2c CONTRACT: ein einziger transienter Heap-Block statt vier einzelner
    // static uint8_t[NBR_MAX_ROWS]-Arrays (Orchestrator-Review 2026-09-25,
    // zweite Runde): die Seite wird selten geoeffnet, ~0.5 kB fuer die Dauer
    // EINES Renderaufrufs ist unproblematisch -- anders als der printf-Heap-
    // Churn je Logzeile (siehe printf-malloc-starves-nimble.md), der einmal
    // pro RX/TX zuschlaegt, nicht einmal pro Seitenaufruf. free() steht direkt
    // vor jedem Rueckkehrpunkt; die Funktion hat ab hier nur noch das
    // natuerliche Ende (kein weiteres return), das free() steht dort.
    // W4c: order[]/directList[]/indirectList[]/hearers[] sind mit der
    // Zeilentabelle weg (in die Path-Seite zusammengelegt) -- der Block ist
    // von acht auf vier Zeilenfelder geschrumpft.
    uint8_t *scratch = (uint8_t *)malloc(4 * (size_t)NBR_MAX_ROWS);
    if (scratch == NULL)
    {
        web_client.println("<p>Not enough memory to render the neighbour matrix.</p>");
        web_client.println("</div>");
        web_client.println(); // The HTTP response ends with another blank line
        return;
    }
    uint8_t *idx = scratch + 0 * NBR_MAX_ROWS;
    uint8_t *eself = scratch + 1 * NBR_MAX_ROWS;
    uint8_t *xCount = scratch + 2 * NBR_MAX_ROWS;
    uint8_t *nCount = scratch + 3 * NBR_MAX_ROWS;

    // Sichtbare Zeilen: Zeile 0 immer dabei, sonst USED (nbrRowGet() liefert
    // false fuer eine unbelegte Zeile != 0) und frisch (Konzept 4.5, Fenster
    // 12h). idx[i] ist die Matrix-Zeilennummer -- nur diese Nummer wird
    // gespeichert, keine Kopie der Zeile selbst (siehe Funktionskopf).
    uint8_t n = 0;
    idx[n++] = 0;
    for (uint8_t r = 1; r < NBR_MAX_ROWS; r++)
    {
        NbrRowView v;
        if (nbrRowGet(nbrMatrix, r, &v) && nbrFresh(v.last_min, now_min))
            idx[n++] = r;
    }

    // E_self (Konzept 4, 6.1 Zeilenfarbe / 6.2 "Covered by"): direkt gehoerte
    // Zeilen, die kein ANDERER direkter Nachbar frisch hoert -- ersetzt die
    // alte <verdict>-Faerbung (frueher ueber die 2-Hop-Funktion) vollstaendig.
    int neself = nbrExclusiveDirect(nbrMatrix, now_min, eself, NBR_MAX_ROWS);
    uint8_t neself_shown = (neself > 0) ? ((neself < (int)NBR_MAX_ROWS) ? (uint8_t)neself : (uint8_t)NBR_MAX_ROWS) : 0;

    web_client.printf("<p>Window: %u h, %u row(s) fresh. ", (unsigned)(NBR_WINDOW_MIN / 60), (unsigned)n);
    if (neself < 0)
    {
        web_client.println("Nothing heard directly yet.</p>");
    }
    else if (neself == 0)
    {
        web_client.println("No exclusive nodes. Mesh is redundant here.</p>");
    }
    else
    {
        web_client.print("Exclusive to me (only I hear them directly): ");
        for (uint8_t i = 0; i < neself_shown; i++)
        {
            if (i)
                web_client.print(", ");
            nbrPrintCall(eself[i]);
        }
        web_client.println(". Mesh needed.</p>");
    }

    // Direkt(X) (Konzept 4.3) EIN Mal geholt -- eine Bitmaske ueber
    // Zeilenindizes, nicht 128 einzelne Kantenabfragen. Bit 0 ist darin per
    // Vertrag nie gesetzt (nbrDirectMask() liefert nur X != 0), ein Test auf
    // Zeile 0 gibt also ohnehin "nicht direkt" zurueck -- die expliziten
    // "X == 0"-Zweige unten bleiben trotzdem, weil Zeile 0 andere Zellen
    // zeigt (";-" statt "Indirect").
    NbrMask directMaskGlobal = nbrDirectMask(nbrMatrix, now_min);

    // Vorpass fuer 6.1/6.2: xCount[i] (#X, nur wenn direkt -- die
    // Anteilsregel aus Konzept 4.3 steckt in nbrRowMeshNeedCount() selbst,
    // wird hier nicht nachgebaut) je sichtbarer Zeile.
    for (uint8_t i = 0; i < n; i++)
    {
        meshcom_wdt_feed(); // one feed per row; n <= NBR_MAX_ROWS keeps the loop bounded
        uint8_t X = idx[i];
        // -1 ("NA") ist moeglich, wenn der LORA-Task (nRF52) die Kante (X, 0)
        // zwischen nbrDirectMask() oben und diesem Aufruf freigibt -- als 0
        // zaehlen, nicht als 255 (Advisor Welle 2, Befund B).
        int xc = nbrMaskTest(directMaskGlobal, X) ? nbrRowMeshNeedCount(nbrMatrix, X, now_min) : 0;
        xCount[i] = (xc < 0) ? 0 : (uint8_t)xc;
    }

    // #N je ZEILENNUMMER (nicht Position -- siehe Render-Schleife unten, die
    // per idx[i] direkt hineinindiziert): "wie viele Zeilen hat X gehoert".
    // Das ist die SPALTE X der alten dichten Matrix (cell[frm][X] fuer alle
    // frm), keine der vorhandenen Masken liefert diese Richtung direkt (nur
    // nbrDirectMask()/nbrHeardMeMask() fuer Zeile 0 fest verdrahtet). Billig
    // trotzdem: fuer jede Zeile frm liefert nbrHearersMask(frm) die (kleine,
    // bitmaskenbasierte) Menge der Y, die frm gehoert haben -- steht X darin,
    // hat X frm gehoert, zaehlt also fuer nCount[X]. Zeile 0 bekommt ihren
    // Wert separat: nbrHearersMask() liefert nie Y == 0 (Vertrag), aber
    // nbrDirectMask() IST "die Menge der von mir gehoerten Zeilen" = #N(0).
    for (uint8_t r = 0; r < NBR_MAX_ROWS; r++)
        nCount[r] = 0;
    nCount[0] = (uint8_t)((nbrMaskCount(directMaskGlobal) > 255) ? 255 : nbrMaskCount(directMaskGlobal));
    for (uint8_t frm = 0; frm < NBR_MAX_ROWS; frm++)
    {
        meshcom_wdt_feed(); // one feed per row; frm < NBR_MAX_ROWS keeps the loop bounded
        NbrMask hm = nbrHearersMask(nbrMatrix, frm, now_min);
        for (int y = nbrMaskNext(hm, -1); y >= 0; y = nbrMaskNext(hm, y))
        {
            if (nCount[y] < 255)
                nCount[y]++;
        }
    }

    // Super-Node (Konzept 5.3/6.1): der direkte Nachbar mit dem groessten #X,
    // wenn #X >= 2 UND mindestens doppelt so gross wie der naechstbeste --
    // sonst kein Super-Node in Reichweite.
    int superI = -1;
    int superTop2 = 0;
    {
        int topVal = -1, top2Val = -1, topI = -1;
        for (uint8_t i = 0; i < n; i++)
        {
            if (!nbrMaskTest(directMaskGlobal, idx[i]))
                continue;
            int v = (int)xCount[i];
            if (v > topVal)
            {
                top2Val = topVal;
                topVal = v;
                topI = i;
            }
            else if (v > top2Val)
            {
                top2Val = v;
            }
        }
        int top2 = (top2Val < 0) ? 0 : top2Val;
        if (topI >= 0 && topVal >= 2 && topVal >= 2 * top2)
        {
            superI = topI;
            superTop2 = top2;
        }
    }

    // W2c: bei mehr als 64 sichtbaren Zeilen wird das n*n-Gitter (die
    // "wer hoert wen"-Spalten) seitenweise zu 64 Spalten gerendert, ueber
    // &x=<Startspalte> (0-basiert, auf 64 gerundet) weitergeblaettert --
    // ALLE anderen Spalten (Kopf D/I..Role) und Tabelle 2 unten bleiben
    // fuer alle n Zeilen vollstaendig, siehe Funktionskopf-Kommentar.
    // web_header traegt weiterhin die rohe Request-Zeile ("GET /?page=
    // neighbours&x=64 HTTP/1.1"); dieselbe indexOf()/substring()-Technik wie
    // send_message() (Zeile ~2973) fuer &tocall=/&message=.
    uint16_t colStart = 0;
    if (n > 64)
    {
        int xp = web_header.indexOf("&x=");
        if (xp >= 0)
        {
            long xv = web_header.substring(xp + 3).toInt();
            if (xv > 0)
                colStart = (uint16_t)(((unsigned long)xv / 64) * 64);
        }
        if (colStart >= n)
            colStart = (uint16_t)(((n - 1) / 64) * 64);
    }
    uint16_t colEnd = (n > 64) ? ((colStart + 64 < n) ? (uint16_t)(colStart + 64) : n) : n;

    if (n > 64)
    {
        web_client.printf("<p>Cross table columns %u-%u of %u. ", (unsigned)(colStart + 1), (unsigned)colEnd, (unsigned)n);
        if (colStart > 0)
            web_client.printf("<a href=\"?page=neighbours&x=%u\">&laquo; prev</a> ", (unsigned)((colStart >= 64) ? colStart - 64 : 0));
        if (colEnd < n)
            web_client.printf("<a href=\"?page=neighbours&x=%u\">next &raquo;</a>", (unsigned)(colStart + 64));
        web_client.println("</p>");
    }

    // Kreuztabelle: Spaltenkoepfe sind Anzeige-Nummern (1..n) mit dem
    // Rufzeichen darunter, senkrecht gesetzt (6.1, Regel 1) -- die Tabelle
    // waechst dadurch in der Hoehe, nicht in der Breite. Das Tabellen-CSS
    // des Scaffolds greift nur auf "#content_inner > table" (Zeile ~1096);
    // ein Wrapper-div fuer das seitliche Scrollen wuerde die Matrix aus dem
    // Selektor werfen (Bench 2026-09-20: Matrix ohne Rahmen). Deshalb
    // scrollt die Tabelle selbst als Block.
    // WEB-NBR-SCROLL-01: data-xscroll lets nbrFit() (mc.js) turn the sideways
    // scrolling off when the matrix fits; Safari with classic scroll bars drew a bar
    // under a small matrix.
    web_client.println("<table class=\"table\" data-xscroll style=\"display:inline-block;overflow-x:auto;width:auto;max-width:100%;\">");
    web_client.print("<thead><tr class=\"font-bold\">");
    web_client.print("<td></td>");
    web_client.print("<td title=\"Direct: heard by me over the air. Indirect: only via a neighbour.\">D/I</td>");
    web_client.print("<td title=\"Gateway: a HEY addressed to HG was seen from this node. 'no' means not observed.\">G</td>");
    web_client.print("<td title=\"Mesh: relays foreign frames, from its last position frame.\">M</td>");
    web_client.print("<td title=\"Neighbours: nodes this node hears, as far as this table can hold them.\">#N</td>");
    web_client.print("<td title=\"Exclusive: nodes that ONLY this neighbour hears. This is the value of a relay.\">#X</td>");
    web_client.print("<td title=\"Covered by: other direct neighbours that also hear it. 0 = only I reach it. Details on the Path page.\">Cov</td>");
    web_client.print("<td title=\"Super: largest exclusive share. Needed: has exclusive nodes. Redundant: everything it hears is heard by others.\">Role</td>");
    for (uint8_t j = colStart; j < colEnd; j++)
    {
        meshcom_wdt_feed(); // one feed per header column; colEnd - colStart <= 64 keeps the loop bounded
        web_client.printf("<td>%u<br><span style=\"writing-mode:vertical-rl;transform:rotate(180deg);white-space:nowrap;\">", (unsigned)(j + 1));
        nbrPrintCall(idx[j]);
        web_client.print("</span></td>");
    }
    web_client.println("</tr></thead>");

    for (uint8_t i = 0; i < n; i++)
    {
        meshcom_wdt_feed(); // one feed per row; n <= NBR_MAX_ROWS keeps the loop bounded
        uint8_t X = idx[i];
        bool rowESelf = false;
        for (uint8_t e = 0; e < neself_shown; e++)
        {
            if (eself[e] == X)
            {
                rowESelf = true;
                break;
            }
        }
        bool isDirect = nbrMaskTest(directMaskGlobal, X);

        // Hoerer von X (Konzept 4.3): EIN Mal je Zeile geholt (Bitmaske, kein
        // Kantenpool-Scan), zweifach genutzt -- fuer die D/I-Spalte (die erste
        // gesetzte Spalte ist "via") UND fuer jede Gitterzelle dieser Zeile
        // unten (nbrMaskTest statt eines eigenen nbrEdgeGet() je Zelle).
        NbrMask hm = nbrHearersMask(nbrMatrix, X, now_min);

        // Zeilenfarbe nach Rolle, nicht mehr nach <verdict> (6.1, Regel 2):
        // Zeile 0 blau, der Super-Node gruen, E_self weiterhin rot.
        if (X == 0)
            web_client.print("<tr class=\"nbr-me\">");
        else if ((int)i == superI)
            web_client.print("<tr class=\"nbr-super\">");
        else if (rowESelf)
            web_client.print("<tr class=\"nbr-eself\">");
        else
            web_client.print("<tr>");
        web_client.printf("<td class=\"font-bold\">%u ", (unsigned)(i + 1));
        nbrPrintCall(X);
        web_client.print("</td>");

        // D/I. Bei X==0 gibt es keine Kante nach 0 -- direkt "-". Sonst nur
        // fuer direkte Zeilen ein nbrEdgeGet() (fuer die SNR, die einzige
        // Kanteneigenschaft, die hier angezeigt wird); "via" oben aus hm.
        if (X == 0)
        {
            web_client.print("<td>-</td>");
        }
        else if (isDirect)
        {
            NbrEdgeView e0;
            if (nbrEdgeGet(nbrMatrix, X, 0, &e0) && e0.snr != NBR_SNR_UNKNOWN)
                web_client.printf("<td title=\"Heard directly, SNR %d dB\">D</td>", (int)e0.snr);
            else
                web_client.print("<td title=\"Heard directly, SNR unknown\">D</td>");
        }
        else
        {
            int via = nbrMaskNext(hm, -1);
            if (via >= 0)
            {
                web_client.print("<td title=\"Indirect, via ");
                nbrPrintCall((uint8_t)via);
                web_client.print("\">I</td>");
            }
            else
                web_client.print("<td title=\"Indirect\">I</td>");
        }

        // G/M brauchen die Flags dieser einen Zeile -- ein lokales
        // NbrRowView, kein Array (siehe Funktionskopf-Kommentar).
        NbrRowView rowV;
        uint8_t flags = nbrRowGet(nbrMatrix, X, &rowV) ? rowV.flags : 0;

        // G
        if (flags & NBR_FLAG_GW)
            web_client.print("<td title=\"Gateway HEY seen\">Y</td>");
        else
            web_client.print("<td title=\"No gateway HEY observed\">N</td>");

        // M
        if (!(flags & NBR_FLAG_POS))
            web_client.print("<td title=\"No position frame in window\">-</td>");
        else if (flags & NBR_FLAG_MESH)
            web_client.print("<td title=\"Mesh enabled\">Y</td>");
        else
            web_client.print("<td title=\"Mesh disabled\">N</td>");

        // #N -- ueber die Zeilennummer X indiziert (siehe Vorpass oben), nicht
        // ueber die Position i.
        web_client.printf("<td title=\"Hears %u node(s) (table holds %u rows)\">%u</td>",
                           (unsigned)nCount[X], (unsigned)NBR_MAX_ROWS, (unsigned)nCount[X]);

        // #X -- die title= nennt zugleich die beiden Zaehler, die #X
        // entschieden haben: wie viele Knoten X ueberhaupt hoert (nCount, das
        // Divisor der Anteilsregel) und wie viele davon niemand sonst deckt
        // (xCount, der Zaehler); ein Aufschluesseln je Kandidaten-Kante
        // braeuchte einen weiteren nbrEdgeGet()-Aufruf je Hoerer und ist das
        // hier nicht wert (Konzept 4.3 wird nicht nachgebaut, nur angezeigt).
        if (isDirect)
            web_client.printf("<td title=\"%u of %u heard by nobody else in my range\">%u</td>",
                               (unsigned)xCount[i], (unsigned)nCount[X], (unsigned)xCount[i]);
        else
            web_client.print("<td>-</td>");

        // Cov (W4c, ersetzt die "Covered by"-Spalte der geloeschten
        // Zeilentabelle): fuer eine direkte Zeile die anderen direkten
        // Nachbarn, die X ebenfalls frisch hoeren -- hm ist oben schon
        // geholt, also nur noch mit directMaskGlobal verunden, keine neue
        // Maskenberechnung.
        if (isDirect)
        {
            NbrMask covered = nbrMaskAnd(hm, directMaskGlobal);
            int covCount = nbrMaskCount(covered);
            web_client.print("<td title=\"Covered by: ");
            if (covCount == 0)
                web_client.print("nobody");
            else
            {
                bool firstCov = true;
                for (int m = nbrMaskNext(covered, -1); m >= 0; m = nbrMaskNext(covered, m))
                {
                    if (!firstCov)
                        web_client.print(", ");
                    nbrPrintCall((uint8_t)m);
                    firstCov = false;
                }
            }
            web_client.printf("\">%u</td>", (unsigned)covCount);
        }
        else
            web_client.print("<td>-</td>");

        // Role
        if (X == 0 || !isDirect)
        {
            web_client.print("<td>-</td>");
        }
        else if ((int)i == superI)
        {
            web_client.printf("<td title=\"Super node: %u exclusive, next best %u\">Super</td>", (unsigned)xCount[i], (unsigned)superTop2);
        }
        else if (xCount[i] >= 1)
        {
            web_client.printf("<td title=\"Needed: %u exclusive\">Needed</td>", (unsigned)xCount[i]);
        }
        else
        {
            web_client.print("<td title=\"Redundant: 0 exclusive, heard by others\">Redundant</td>");
        }

        // Gitterzeile: hm (oben, EIN Aufruf je Zeile) sagt per nbrMaskTest,
        // ob die Zelle ueberhaupt etwas zeigt -- nbrEdgeGet() (der teure
        // Kantenpool-Scan) laeuft nur noch fuer eine Zelle, die die Maske
        // schon als gesetzt gemeldet hat, und nur fuer cnt/snr zur Anzeige.
        for (uint8_t j = colStart; j < colEnd; j++)
        {
            uint8_t Y = idx[j];
            if (X == Y || !nbrMaskTest(hm, Y))
            {
                web_client.print((X == Y) ? "<td>-</td>" : "<td></td>");
                continue;
            }
            NbrEdgeView c;
            if (!nbrEdgeGet(nbrMatrix, X, Y, &c))
                web_client.print("<td></td>"); // Maske war gesetzt, Kante ist inzwischen weg (Sweep/EVICT lief dazwischen)
            else if (c.snr != NBR_SNR_UNKNOWN)
                web_client.printf("<td title=\"cnt:%u snr:%d\">%u</td>", (unsigned)c.cnt, (int)c.snr, (unsigned)c.cnt);
            else
                web_client.printf("<td title=\"cnt:%u snr:NA\">%u</td>", (unsigned)c.cnt, (unsigned)c.cnt);
        }
        web_client.println("</tr>");
    }
    web_client.println("</table>");

    if (n > 64)
    {
        web_client.printf("<p>Cross table columns %u-%u of %u. ", (unsigned)(colStart + 1), (unsigned)colEnd, (unsigned)n);
        if (colStart > 0)
            web_client.printf("<a href=\"?page=neighbours&x=%u\">&laquo; prev</a> ", (unsigned)((colStart >= 64) ? colStart - 64 : 0));
        if (colEnd < n)
            web_client.printf("<a href=\"?page=neighbours&x=%u\">next &raquo;</a>", (unsigned)(colStart + 64));
        web_client.println("</p>");
    }

    // Legende (6.1, Kopf): title= wirkt auf dem Telefon nicht, deshalb
    // stehen dieselben Erklaerungen hier zusaetzlich als Text (W4c: Cov dazu,
    // die "Covered by"-Spalte der geloeschten Zeilentabelle).
    web_client.print("<p style=\"font-size:var(--fs-s);color:var(--mcmute);\">"
                      "D/I: Direct: heard by me over the air. Indirect: only via a neighbour."
                      " | G: Gateway: a HEY addressed to HG was seen from this node. 'no' means not observed."
                      " | M: Mesh: relays foreign frames, from its last position frame."
                      " | #N: Neighbours: nodes this node hears, as far as this table can hold them."
                      " | #X: Exclusive: nodes that ONLY this neighbour hears. This is the value of a relay."
                      " | Cov: other direct neighbours that also hear it; 0 = only I reach it. Details on the Path page."
                      " | Role: Super: largest exclusive share. Needed: has exclusive nodes."
                      " Redundant: everything it hears is heard by others.");
    web_client.println("</p>");

    // 6.3: "My relay decision" -- drei Zeilen Text, keine Tabelle. Die
    // Zaehler kommen aus loop_functions.cpp (5.8 Punkt 3); solange
    // --nbrrelay off ist (Default), bleiben sie 0.
    web_client.println("<h4>My relay decision</h4>");
    web_client.print("<p>Exclusive to me: ");
    if (neself_shown == 0)
    {
        web_client.print("none");
    }
    else
    {
        for (uint8_t e = 0; e < neself_shown; e++)
        {
            if (e)
                web_client.print(", ");
            nbrPrintCall(eself[e]);
        }
    }
    web_client.println("</p>");

    web_client.print("<p>Super node in range: ");
    if (superI >= 0)
    {
        nbrPrintCall(idx[superI]);
        web_client.printf(" (%u exclusive)", (unsigned)xCount[superI]);
    }
    else
        web_client.print("none");
    web_client.println("</p>");

    web_client.printf("<p>Relay mode: %s -- relays A: %lu, B: %lu, cancelled: %lu, could have cancelled: %lu, refused (sole provider): %lu</p>",
                       (bNBRCANCEL ? "on" : (bNBRRELAY ? "count" : "off")),
                       (unsigned long)stat_nbr_relay_a, (unsigned long)stat_nbr_relay_b, (unsigned long)stat_nbr_cancel,
                       (unsigned long)stat_nbr_cancel_possible, (unsigned long)stat_nbr_refuse_alone);

    // Stufe 2 (--nbrsym): mirrors bNBRSYM, the flag the live relay decision
    // in lora_functions.cpp actually reads per frame -- this page never
    // calls nbrRelayNeed()/nbrCoverMask() itself, so there is no sym-aware
    // call to thread the flag through, only this status line.
    web_client.printf("<p>Symmetry: %s (SNR &gt;= %d dB)</p>", (bNBRSYM ? "on" : "off"), (int)NBR_SYM_MIN_SNR);

    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
    free(scratch);
}

/**
 * ###########################################################################################################################
 * delivers the message-page to be injected into the scaffold
 * Includes all messages received/stored so far. To update message while using the Message Page, there is another callback function
 * (sub_content_messages) that will only deliver the message block
 */
void sub_page_messages()
{
    _create_meshcom_subheader("Messages");
    web_client.println("<div id=\"content_inner\">");

    // tab bar filtering the panel below by data-dst; mcTab()/mcApplyTab() in
    // the scaffold do the actual filtering (sub-page <script> never runs)
    web_client.println("<div id=\"mctabs\">");
    web_client.println("<button class=\"mctab mctab-on\" data-tab=\"all\" onclick=\"mcTab(this)\">All</button>");
    web_client.println("<button class=\"mctab\" data-tab=\"*\" onclick=\"mcTab(this)\">*</button>");
    for (int i = 0; i < (int)sizeof(meshcom_settings.node_gcb) / (int)sizeof(meshcom_settings.node_gcb[0]); i++)
    {
        if (meshcom_settings.node_gcb[i] > 0 && meshcom_settings.node_gcb[i] < 100000)
        {
            web_client.printf("<button class=\"mctab\" data-tab=\"%i\" onclick=\"mcTab(this)\">%i</button>\n", meshcom_settings.node_gcb[i], meshcom_settings.node_gcb[i]);
        }
    }
    web_client.println("<button class=\"mctab\" data-tab=\"dm\" onclick=\"mcTab(this)\">DM</button>");
    web_client.println("</div>");

    // this is where the asynchronous received messages will be displayed
    web_client.println("<div id=\"messages_panel\" class=\"mw-600\">");
    sub_content_messages(); // deliver all known messages
    web_client.println("</div>");

    // the input panel for new messages
    web_client.println("<table class=\"mw-600\"><tbody><tr>");
    web_client.println("<td><label for=\"sendcall\" class=\"font-small font-bold\">DM Call (or empty):</label></td>");
    web_client.println("<td><input type=\"text\" id=\"sendcall\" name=\"sendcall\" maxlength=\"9\" size=\"9\" oninput=\"updateCharsLeft()\";></td>");
    web_client.println("</tr><tr>");
    web_client.println("<td><label for=\"messagetext\" class=\"font-small font-bold\">Message:</label><p class=\"font-small\"><span id=\"indicator_charsleft\">149</span> bytes left</p></td>");
    web_client.println("<td><textarea id=\"messagetext\" name=\"messagetext\" maxlength=\"149\" rows=\"5\" cols=\"40\" oninput=\"updateCharsLeft()\";></textarea></td>");
    web_client.println("</tr><tr>");
    web_client.println("<td><button onclick=\"updateMessages()\"><i class=\"btnrefresh\"></i>Update</button></td></td><td><button id=\"sendmessage\" onclick=\"sendMessage(); updateCharsLeft(); updateMessages();\"><i class=\"btncheckmark\"></i>Send</button></td>");
    web_client.println("</tr></tbody></table>");
    webGroupsCard();   // WEB-UI-02: group settings next to the group tabs
    web_client.println("</div>");

    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

__attribute__((unused)) static void _create_setup_led_mode_element(const char id[], const char labelText[], const char descriptionText[], int mode);   // WEB-LED-01, below
/**
 * ###########################################################################################################################
 * This will only deliver the preformatted messages to be loaded asyncronous into the WebUI scaffold
 */
// Die Seite liest den VERLAUF des Telefon-Rings, nicht die ungelesenen
// Frames: ein Frame bleibt nach dem Senden ans Telefon liegen, bis sein Platz
// gebraucht wird (byte_fifo.h, "oldest"). Vorher lief die Schleife ueber alle
// MAX_RING Schlitze ab toPhoneWrite -- dasselbe, nur dass der Verlauf jetzt
// so viele Frames haelt, wie in RING_BYTES_PHONE passen. Upstream origin
// 87c6c200.
void sub_content_messages()
{
    int rendered = 0;
    bf_iter_t it;
    bf_iter_begin(&phoneRing, &it);

    if (bDEBUG)
        Serial.printf("phoneRing frames:%u unread:%u\n", (unsigned)bf_frames(&phoneRing), (unsigned)bf_unread(&phoneRing));

    for (;;)
    {
        uint8_t frame[256];
        uint8_t blelen = bf_iter_next(&phoneRing, &it, frame, sizeof(frame));
        if (blelen == 0)
            break;

        if (bDEBUG)
            Serial.printf("frame len:%u [0]:%02X\n", blelen, frame[0]);

        uint8_t toPhoneBuff[MAX_MSG_LEN_PHONE] = {0}; // we need to insert the first byte text msg flag

        if (frame[0] == 0x91)
        { // Mheard
        }
        else if (frame[0] == 0x44)
        { // Data Message (JSON)
        }
        else if (blelen >= 4 && (size_t)(blelen - 4) <= sizeof(toPhoneBuff))
        { // Text Message and Position
            uint8_t tbuffer[5];
            unsigned long unix_time = 0;
            char timestamp[21];
            String ccheck = "";

            memcpy(toPhoneBuff, frame, blelen - 4);
            memcpy(tbuffer, frame + (blelen - 4), 4);
            unix_time = (tbuffer[0] << 24) | (tbuffer[1] << 16) | (tbuffer[2] << 8) | tbuffer[3];
            time_t unix_t = (time_t)(unix_time + (long)(meshcom_settings.node_utcoff * 60 * 60));
            struct tm oldt_buf;
            if (gmtime_r(&unix_t, &oldt_buf) == NULL)
                timestamp[0] = '\0';
            else
                strftime(timestamp, 20, "%Y-%m-%d %H:%M:%S", &oldt_buf);
            struct aprsMessage aprsmsg;
            uint8_t msg_type_b_lora = decodeAPRS(toPhoneBuff, blelen, aprsmsg); // print which message type we got

            // Textmessage
            if (msg_type_b_lora == 0x3A)
            {
                // {CET} time beacons sit in the ring for the phone app's clock
                // sync; they are not user traffic and would light the tab
                // badges on every beacon, so the web list skips them
                if (mcIndexOfStr(aprsmsg.msg_payload, ":ack") < 1 && !mcStartsWith(aprsmsg.msg_payload, "{CET}"))
                {
                    String msgtxt = aprsmsg.msg_payload;
                    if (bDEBUG)
                        Serial.printf("aprsmsg.msg_source_call:%s, aprsmsg.msg_gateway_call:%s, aprsmsg.msg_destination_call:%s, aprsmsg.msg_payload:%s\n", aprsmsg.msg_source_call, aprsmsg.msg_source_last, aprsmsg.msg_destination_call, aprsmsg.msg_payload);

                    // strip only the trailing "{NNN" ACK marker; a '{' inside the text stays (msg_body.h)
                    msgtxt = msgtxt.substring(0, msg_body_visible_len(msgtxt.c_str(), msgtxt.length()));

                    // WEB-03a: mesh-derived strings (payload, path, callsigns) are attacker-controlled -- escape before HTML output
                    String msgtxt_esc = htmlEscape(msgtxt);
                    String msg_source_path_esc = htmlEscape(aprsmsg.msg_source_path);
                    String msg_destination_path_esc = htmlEscape(aprsmsg.msg_destination_path);

                    // own messages (source == us): the browser's DM tab keys on the destination call
                    if (is_equ(meshcom_settings.node_call, aprsmsg.msg_source_call))
                    {
                        String dst_esc = htmlEscape(aprsmsg.msg_destination_call);

                        // The tick comes from the durable own-text status table first: own_msg_id is a
                        // 20-slot ring shared with every own frame (positions, acks, gateway forwards)
                        // and loses the status within the hour. checkOwnTx stays as the fallback for
                        // ids the table does not know (sent before boot of this image / not registered).
                        int tickst = ownMsgStatusGet(aprsmsg.msg_id);
                        if (tickst < 0)
                        {
                            int icheck = checkOwnTx(aprsmsg.msg_id);
                            if (icheck >= 0)
                                tickst = own_msg_id[icheck][4];
                        }

                        // 00...not heard, 01...heard, 02...ACK, 03...failed (retransmit gave up on a user-originated DM), 04...held (a store node holds this DM)
                        // The span is machine-readable (data-st) so the browser can keep a tick the server no longer knows (mcTickKeep).
                        if (tickst == 1)
                            ccheck = "<span class=\"mctick\" data-st=\"1\">&#x2713;&nbsp;</span>";
                        else if (tickst == 2)
                            ccheck = "<span class=\"mctick\" data-st=\"2\">&#x2611;&nbsp;</span>";
                        else if (tickst == 3)
                            ccheck = "<span class=\"mctick\" data-st=\"3\" title=\"delivery failed\">&#x2717;&nbsp;</span>";
                        else if (tickst == 4)
                        {
                            String holder = stoHolder(aprsmsg.msg_id);
                            String holdtitle = holder.length() > 0 ? ("held by " + htmlEscape(holder)) : "held by a store node";
                            ccheck = "<span class=\"mctick\" data-st=\"4\" title=\"" + holdtitle + "\">&#x2709;&nbsp;</span>";
                        }

                        web_client.printf("<div class=\"message message-send\" data-id=\"%u\" data-dst=\"%s\" data-ts=\"%lu\"><div>", aprsmsg.msg_id, dst_esc.c_str(), unix_time);

                        web_client.printf("<p class=\"font-small font-bold\">%s", ccheck.c_str());
                        web_client.printf("<a target=\"_blank\" href=\"https://aprs.fi/?call=%s\">%s</a>", msg_source_path_esc.c_str(), msg_source_path_esc.c_str());
                        web_client.printf("%s%s</p>", (char *)">", msg_destination_path_esc.c_str());

                        web_client.printf("<p class=\"font-small font-bold\">%s</p>", timestamp);
                        web_client.printf("<p class=\"font-normal\">%s</p>", msgtxt_esc.c_str());
                        web_client.printf("</div></div>");
                    }
                    // messages by others: "*" and group numbers key on the destination call as-is,
                    // a DM to us keys on the source call so the DM tab shows both directions
                    else
                    {
                        bool isGroupDst = is_equ(aprsmsg.msg_destination_call, "*");
                        if (!isGroupDst && strlen(aprsmsg.msg_destination_call) > 0)
                        {
                            isGroupDst = true;
                            for (unsigned int ci = 0; ci < strlen(aprsmsg.msg_destination_call); ci++)
                            {
                                if (!isDigit(aprsmsg.msg_destination_call[ci]))
                                {
                                    isGroupDst = false;
                                    break;
                                }
                            }
                        }
                        String dst_esc = htmlEscape(isGroupDst ? aprsmsg.msg_destination_call : aprsmsg.msg_source_call);

                        web_client.printf("<div class=\"message message-received\" data-id=\"%u\" data-dst=\"%s\" data-ts=\"%lu\"><div>", aprsmsg.msg_id, dst_esc.c_str(), unix_time);

                        // no delivery tick on received frames: a gateway keeps server-forwarded foreign frames in own_msg_id and they showed a false tick (Finding 2)
                        web_client.printf("<p class=\"font-small font-bold\">");
                        web_client.printf("<a target=\"_blank\" href=\"https://aprs.fi/?call=%s\">%s</a>", msg_source_path_esc.c_str(), msg_source_path_esc.c_str());
                        web_client.printf("%s%s</p>", (char *)">", msg_destination_path_esc.c_str());

                        web_client.printf("<p class=\"font-small font-bold\">%s</p>", timestamp);
                        web_client.printf("<p class=\"font-normal\">%s</p>", msgtxt_esc.c_str());
                        web_client.printf("</div></div>");
                    }

                    rendered++;
                }
            }
        }
    }

    if (rendered == 0)
    {
        web_client.printf("<p>No messages available.</p>");
    }

    web_client.println(); // The HTTP response ends with another blank line
}

/**
 * ###########################################################################################################################
 * delivers the ispectrumpage to be injected into the scaffold
 */
void sub_page_spectrum()
{
    _create_meshcom_subheader("Spectrum Scan");
    web_client.println("<div id=\"content_inner\">");
    // B8 (FORMAL-02 wave 8, operator 2026-11-27): opening the page shows the last result only; the sweep runs on
    // "Scan now" (/callfunction/?spectrumscan, guarded like every state-changing request) as one blocking run in
    // src/spectral_sweep.cpp, which also re-arms LoRa RX afterwards. The page reloads itself after every scan.
    if (spectralSweepSupported())
    {
        // SPECTRUM-AUTO-01: the button latches (specToggle() in mc.js): up to 10 scans back to back, a second click stops.
        web_client.println("<p><button id=\"spec_btn\" aria-pressed=\"false\" onclick=\"specToggle()\">Scan now</button> "
                           "LoRa is off the air while a scan runs. Opening this page starts up to 10 scans in a row; a click stops, another click starts again.</p>");
        const int8_t rc = spectralSweepLastRc();
        if (rc == SPS_BUSY)
            web_client.println("<p>The radio was busy with a packet. Try again.</p>");
        else if (rc == SPS_INIT)
            web_client.println("<p>unable to initialize spectrum scan</p>");
        else if (rc == SPS_TIMEOUT)
            web_client.println("<p>The scan timed out.</p>");
        else if (rc == SPS_NOMEM)
            web_client.println("<p>Not enough memory for the scan.</p>");
        else if (rc == SPS_REINIT)
            web_client.println("<p>The radio could not be restored after the scan (see the serial log). Reboot the node.</p>");
        else if (rc == SPS_NORADIO)
            web_client.println("<p>No radio.</p>");
    }
    spectralSweepRender(web_client);
    web_client.println("</div>");
}

/**
 * ###########################################################################################################################
 * Sends a valid HTTP header. Takes care of the status code.
 * The reason phrases are webStatusText() (web_io.h); the status line ends in CRLF like every other line (D14).
 */
void send_http_header(uint16_t http_status_code, uint8_t content_type, const char *extra_header)
{
    // Serial.println("STATUS_TEXT="+status_text);
    web_client.printf("HTTP/1.1 %u %s\r\n", (unsigned)http_status_code, webStatusText(http_status_code)); // D14: CRLF, no space before it
    if (content_type == RESPONSE_TYPE_JSON)
        web_client.println("Content-type:application/json");
    else
        web_client.println("Content-type:text/html; charset=utf-8");
    // No Access-Control-Allow-* headers: the GUI is same-origin and no cross-origin consumer is documented
    if (extra_header && extra_header[0])
        web_client.println(extra_header); // WEB-AUTH-01: Set-Cookie of the login / logout answers
    web_client.println("Transfer-Encoding: chunked");                         // WEB-TX-01: a cut page is visibly incomplete
    web_client.println("Connection: close");                                  // tell broser that the connection will be closed (in opposite to keep-alive)
    web_client.println("Cache-Control: no-cache, no-store, must-revalidate"); // set caching policy
    web_client.println("Pragma: no-cache");                                   // Disable caching or request/respinse
    web_client.println("Expires: 0");                                         // set cache expiring time to 0
    web_client.println();                                                     // two CR-LF marks the end of the header
    webTxBeginChunked(web_client);                                            // WEB-TX-01: every flush from here on is one chunk
}

/**
 * Creates the Sub-Header containing the Title and the Date/Time when that page was created
 */
void _create_meshcom_subheader(String title)
{
    // WEB-TD-01 item 6: mc.js advances the time every second (mcClockTick). data-epoch is the shown local date/time read as UTC seconds
    // (so JS needs no tz maths); without a valid node time no id/attribute is written and the text stays as rendered.
    uint32_t clkEpoch = 0;
    const bool clkOk = cetEpochFromFields(meshcom_settings.node_date_year, meshcom_settings.node_date_month, meshcom_settings.node_date_day,
                                          meshcom_settings.node_date_hour, meshcom_settings.node_date_minute, meshcom_settings.node_date_second, &clkEpoch);
    char clkAttr[48] = "";
    if (clkOk)
        snprintf(clkAttr, sizeof(clkAttr), " id=\"mc_clock\" data-epoch=\"%lu\"", (unsigned long)clkEpoch);
    web_client.printf("<div id=\"content_title\"><p class=\"font-small\"><span%s>%i-%02i-%02i&nbsp;%02i:%02i:%02i</span>&nbsp;%s&nbsp;[%s]</p><h1 class=\"font-bold\">%s</h1></div>", clkAttr, meshcom_settings.node_date_year, meshcom_settings.node_date_month, meshcom_settings.node_date_day, meshcom_settings.node_date_hour, meshcom_settings.node_date_minute, meshcom_settings.node_date_second, getTimeZone().c_str(), cTimeSource, title.c_str());
}

// WEB-UI-02 (BITV 4.1.2): the check-mark button has no text, so its name comes from the icon. uic_button() takes the caption as
// HTML and has no aria-label parameter (webUIComponents.cpp is not part of this change); an img-role icon names the button.
void _setup_check_caption(char *out, size_t outLen, const char *label)
{
    snprintf(out, outLen, "<i class=\"btncheckmark\" role=\"img\" aria-label=\"Save %s\"></i>", label);
}

/**
 * ###########################################################################################################################
 * Creates a common setup text-input elementsrc/web_functions/web_functions.cpp src/web_functions/web_setup.cpp including label and apply-button
 * Parameter inputValue is chosen to be String so conversions from integers, floats, etc is easier.
 *
 * @param id the DOM id of that element. Must be unique.
 * @param labelText the text in the label
 * @param inputValue the current value of that field
 * @param placeHolder the placeholder that is displayed if the textinput is empty
 * @param parameterName the name of the parameter wich is used to identify the parameter
 * @param maxlength the maximum allowed input length
 * @param isPassword if set to TRUE, the input will be a password-type input
 */
void _create_setup_textinput_element(const char id[], const char labelText[], String inputValue, const char placeHolder[], const char  parameterName[], uint8_t maxlength, bool isPassword, bool needConfirm){
    char onclick[100]; 
    char caption[200];
    snprintf(onclick, 100, "setvalue('%s', document.getElementById('%s').value,false)", parameterName, id);
    _setup_check_caption(caption, sizeof(caption), labelText);

    web_client.printf("<label for=\"%s\">%s:</label>\n", id, labelText);
    web_client.printf("<input type=\"%s\" name=\"%s\" id=\"%s\" value=\"%s\" maxlength=\"%i\" size=\"10\" placeholder=\"%s\">\n", isPassword ? "password" : "text", id, id, htmlEscape(inputValue).c_str(), maxlength, placeHolder); // RM W1b: escape at output (value= attribute)

    if(needConfirm) {
        char confirm[200];
        if (isPassword)   // the confirmation dialog never shows a typed password
            snprintf(confirm, sizeof(confirm), "Set the new &quot;%s&quot;? The node can lose its network connection.", labelText);
        else
            snprintf(confirm, sizeof(confirm), "Set &quot;%s&quot; to &quot;'+document.getElementById('%s').value+'&quot;? The node can lose its network connection.", labelText, id);
        uic_button(&web_client, onclick, caption, confirm);
    } else {
         uic_button(&web_client, onclick, caption);
    }
}


/**
 * ###########################################################################################################################
 * Creates a common setup switch-input element including label and description
 *
 * @param id the DOM id of that element. Must be unique.
 * @param labelText the text in the label
 * @param descriptionText the smaller text in brackets
 * @param checked TRUE, if the switch should be displayed as activated
 * @param warnText TRK-01: optionaler Warnhinweis-Text neben dem Switch; nullptr = kein Hinweis
 * @param warnVisible TRK-01: TRUE, wenn der Warnhinweis beim Seitenaufbau sichtbar sein soll
 */
void _create_setup_switch_element(const char id[], const char labelText[], const char descriptionText[], bool checked, const char warnText[], bool warnVisible, bool disabled)
{
    if (descriptionText && descriptionText[0])
        web_client.printf("<label for=\"%s\">%s <span class=\"font-small\">(%s)</span>", id, labelText, descriptionText);
    else   // WEB-UI-02: a self-explaining label ("Enable external UDP") gets no empty "()"
        web_client.printf("<label for=\"%s\">%s", id, labelText);
    if (warnText != nullptr)
    { // TRK-01: zweiter Span mit der id "<id>_warn", damit setvalue() ihn live umschalten kann
        web_client.printf("<span id=\"%s_warn\" class=\"font-small\" style=\"color:var(--mcred)%s\"> %s</span>", id, warnVisible ? "" : ";display:none", warnText);
    }
    web_client.println("</label>");
    web_client.printf("<input type=\"checkbox\" role=\"switch\" id=\"%s\" %s%s onchange=\"setvalue(this.id,this.checked?'on':'off',false)\"/>\n", id, checked ? "checked" : "", disabled ? " disabled" : "");
}

// WEB-LED-01: three-way LED mode (off / flash / steady) as aria-pressed buttons; posts setparam <id>=off|flash|steady
__attribute__((unused)) static void _create_setup_led_mode_element(const char id[], const char labelText[], const char descriptionText[], int mode)
{
    web_client.printf("<label id=\"%s_lbl\" for=\"%s_off\">%s <span class=\"font-small\">(%s)</span></label>\n", id, id, labelText, descriptionText);
    web_client.printf("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"%s_lbl\">\n", id);
    const char *names[3] = {"off", "flash", "steady"};
    for (int i = 0; i < 3; i++)
    {
        const bool on = (mode == i);
        web_client.printf("<button type=\"button\" class=\"mctab mcledbtn%s\" id=\"%s_%s\" aria-pressed=\"%s\" onclick=\"setvalue('%s','%s',true)\">%s</button>\n",
                          on ? " mctab-on" : "", id, names[i], on ? "true" : "false", id, names[i], names[i]);
    }
    web_client.println("</div>");
}


/**
 * ###########################################################################################################################
 * handles incoming sendmessage request
 * ToDo: this might be better located anywhere else - maybe nodefunctioncalls?
 * ToDo: switch response to JSON
 */
void send_message(const WebReq &wr)
{
    // FORMAL-02 web step 5c: tocall and message come from the parsed query (no header scan); the query ends where the
    // request line's " HTTP/1.1" starts, so no version or header text lands in the message (B3). Text ends at a raw NUL (strstr).
    const WebSpan q = webCutAtNul(wr.query);
    WebSpan tspan, mspan;
    bool have = false;
    const int first_tocall = webFindLit(q, "&tocall=");
    const int first_message = webFindLit(q, "&message=");
    if (first_tocall >= 0 && first_message >= 0)
    { // check if all neccessary parameters are there
        mspan.p = q.p + first_message + 9; // message = everything after the first "&message=" (webQueryTail)
        mspan.n = (uint16_t)(q.n - (size_t)first_message - 9);
        // tocall is read by its name (B11): the text after "&tocall=" up to the next "&message" after it, or to the end.
        // (Before B11 a "&message" BEFORE "&tocall=" made substring(a, b) swap its bounds, and the message went to the
        // garbage destination "&message=..&tocall=".)
        const size_t from = (size_t)first_tocall + 8;
        WebSpan rest;
        rest.p = q.p + from;
        rest.n = (uint16_t)(q.n - from);
        const int stop = webFindLit(rest, "&message");
        tspan.p = rest.p;
        tspan.n = stop >= 0 ? (uint16_t)stop : rest.n;
        have = true;
    }
    if (have)
    {
        // replace Percent-Coded Chars with its original Char (e.g.: replace %20 with SPACE)
        String tocall = webDecodeSpan(tspan);
        String message = webDecodeSpan(mspan);

        tocall.trim();
        message.trim();

        tocall.toUpperCase();

        // BP-09: default outcome string, overridden below by the actual
        // sendMessage() result. The page's own sendMessage() JS (further
        // below, search for "onreadystatechange") tests this response for
        // "sendmessage ok" and only clears the input fields on a match, so
        // a refused or dropped message leaves the operator's text on screen.
        // Answers: ok, refused, dropped, invalid, failed (parameters missing)
        // and expired (IDEE-08: firmware expired, nothing queued; the page shows
        // a dialog). Keep these strings and that test in sync.
        const char *bp_result_text = "sendmessage ok";

        if (message.length() > 0 && fwExpiryActive())
        {
            // IDEE-08: LoRa TX is blocked; what does not go on air goes to no other output (server, EXTUDP) either
            bp_result_text = "sendmessage expired";
        }
        else if (message.length() > 0)
        {
            if (tocall.length() > 0)
                message = ":{" + tocall + "}" + message;
            // snprintf(message_text, sizeof(message_text), ":{%s}%s", message_call.c_str(), message.c_str());
            else
                message = ":" + message;
            // snprintf(message_text, sizeof(message_text), ":%s", message.c_str());
            // force whole Message to have a maximum length of 150 chars including a destination callsign
            // #1173: cut on a UTF-8 character boundary, never inside a multi-byte sequence
            if (message.length() > 150)
                message = message.substring(0, charset_utf8_safe_truncate(message.c_str(), message.length(), 150));

            // We expect a char array instead of a String, so we need to convert the string to char array
            // ToDo: We might think about changing everything to String instead of Char Array later.
            // That might be easier to handle, we won't waste memory and we cannot forget the NULL-Char at the end.
            char message_text[200];
            strncpy(message_text, message.c_str(), sizeof(message_text)); // c_str() automagically adds a NULL-character to the end

            int iml = strlen(message_text);
            // new massage has to be different from previous message
            if (iml > 0)
            {
                // LIVE-HAZ-01 W7: the flag marks "text came from a phone" for sendMessage; restore it so a
                // pending AppLink text from this loop pass is not erased by the web send
                const bool prevMsgFromPhone = hasMsgFromPhone;
                hasMsgFromPhone = true;
                setMsgOrigin(ORIGIN_WEB);   // BP-01: notice goes back to the web GUI
                int bp_rc = sendMessage(message_text, iml);
                setMsgOrigin(ORIGIN_NONE);
                hasMsgFromPhone = prevMsgFromPhone;
                // Serial.print("Message send: ");
                // Serial.println(message_text);

                switch (bp_rc)
                {
                    case BP_SEND_REFUSED: bp_result_text = "sendmessage refused"; break;
                    case BP_SEND_DROPPED: bp_result_text = "sendmessage dropped"; break;
                    case BP_SEND_INVALID: bp_result_text = "sendmessage invalid"; break;
                    default:              bp_result_text = "sendmessage ok";      break;
                }
            }
        }

        rm_wipe_string(tocall); // WEB-WIPE-COPIES-01: the decoded text must not stay in freed heap
        rm_wipe_string(message);
        web_client.println(bp_result_text);
    }
    else
    {
        web_client.println("sendmessage failed");
    }
    web_client.println(); // The HTTP response ends with another blank line
}

#if defined(ESP32)
/**
 * ###########################################################################################################################
 * GET /austatus -- state of the firmware update for the Info page row (spec 5.1). Read-only.
 */
static void sub_au_status()
{
    char body[832];
    const size_t n = auWebStatusJson(body, sizeof(body));
    send_http_header(n ? 200 : 500, RESPONSE_TYPE_JSON);
    if (n)
        web_client.println(body);
    else
        web_client.println("{\"ok\":false}");
}

/**
 * GET /aprswxpreview -- the APRS-IS weather report as it would go out (WEBUI-EXT-APRSWX B.6). Read-only, behind the web login.
 * {"on":bool,"fields":"wind,gust,t:main,hum,b:qnh","line":"<upload line or empty>","text":"<plain text>",
 *  "missing":"<first refusal reason or empty>","last":{"t":"HH:MM or empty","result":"sent|skipped: ...|failed: ..."}}
 * The line is built by the same function as the send (aprsWxBuildLine), never the passcode, never the login line.
 * ArduinoJson escapes every string (JSN-01).
 */
static void sub_aprswx_preview()
{
    AprsWxPreview pv;
    aprsWxPreview(&pv);
    JsonDocument doc;
    doc["on"] = pv.on;
    doc["fields"] = pv.fields;
    doc["line"] = pv.line;
    doc["text"] = pv.text;
    doc["missing"] = pv.missing;
    doc["last"]["t"] = pv.last_t;
    doc["last"]["result"] = pv.last_result;
    send_http_header(200, RESPONSE_TYPE_JSON);
    serializeJson(doc, web_client);
    web_client.println();
}
#endif

/**
 * ###########################################################################################################################
 * Tries to execute a Web-API function call.
 * This will return a JSON containing the result of the function execution ("ok" or "failed")
 */
void call_function(const WebReq &wr, const String &full_header)
{
    (void)full_header;
    // full_header: no longer read (the X-MC gate of the update actions is gone, WEB-GUARD-OFF-01); name and parameter come
    // from the parsed query (FORMAL-02 web step 5c). The text is trimmed before the split; name = up to the first '=' when that is not the first
    // byte, the rest is the parameter (a further '=' or '&' stays); else the whole text is the name.
    WebSpan text = webParamText(wr, true, 10);
    while (text.n > 0 && isspace((unsigned char)text.p[0]))
    {
        text.p++;
        text.n--;
    }
    while (text.n > 0 && isspace((unsigned char)text.p[text.n - 1]))
        text.n--;
    funCallStruct functionData;

    WebSpan k, v;
    if (webQueryFirst(text, &k, &v) && k.n > 0)
    {
        functionData.functionName = webDecodeSpan(k);
        functionData.functionParameter = webDecodeSpan(v);
    }
    else
    {
        functionData.functionName = webDecodeSpan(text);
        functionData.functionParameter = "";
    }

    webFunctionCall(&functionData); // try to execute that command (the mailbox actions mboxpurge / mboxdeliver included)

    send_http_header(functionData.returnCode == WF_RETURNCODE_OKAY ? 200 : 422, RESPONSE_TYPE_JSON); // send header, either 200 if command was executed or 422 if not

    // JSN-01: functionName is percent-decoded, attacker-controlled query input
    // and used to land here unescaped via a raw %s -- a '"' or '\' in it broke
    // the response. Build through a JsonDocument instead: ArduinoJson escapes
    // both the key and the value on serialise.
    JsonDocument doc;
    doc[functionData.functionName] = (functionData.returnCode == WF_RETURNCODE_OKAY) ? "ok" : "failed"; // {"functionName":"ok|failed"}
    if (functionData.returnCode != WF_RETURNCODE_OKAY && functionData.why != nullptr && functionData.why[0] != '\0')
        doc["why"] = functionData.why; // OTA-BTN-01: {"otaupdate":"failed","why":"dio|nopart|bootset"}; no other function sets it
    serializeJson(doc, web_client);
    web_client.println();
    rm_wipe_string(functionData.functionParameter); // WEB-WIPE-COPIES-01: a parameter can be a secret
    rm_wipe_string(functionData.functionName);
}

/**
 * B7 (step 5b): may this decoded setparam value reach the setter? 0 = yes, else a refusal (1 too long, 2 "--", 3 leading
 * "&&"). A value over 200 bytes is refused for every name (the setters' own buffers may still cut a value near that
 * length; text rows then read back FAIL). Every name
 * except manualcommand: the value lands in a "--<cmd> %s" line that commandAction() splits on "--" only, so a "--" inside
 * the value would run a second command; the look-alike dash fold of commandAction (CMD-DASH-01) runs first, so the scan
 * sees the text after the same fold. A leading "&&" is the manualcommand spelling of "--" (webSetup_setParam) and refused
 * the same way, judged on the decoded value as is (no trim); "&&" further in is no splitter and stays allowed.
 */
static uint8_t webSetparamValueVerdict(const char *name, const char *value, size_t len)
{
    const size_t kMax = 200; // longest value accepted
    if (len > kMax)
        return 1;
    if (strcmp(name, "manualcommand") == 0)
        return 0;
    if (len >= 2 && value[0] == '&' && value[1] == '&')
        return 3;
    char buf[kMax + 1];
    memcpy(buf, value, len);
    buf[len] = 0;
    // the setters may trim (tz) or lower-case the value before they build the line: fold what they could
    // produce, so ASCII upper case is folded to lower case and every other blank String::trim() removes becomes a space
    // (a fold boundary)
    for (size_t i = 0; i < len; i++)
    {
        if (buf[i] >= 'A' && buf[i] <= 'Z')
            buf[i] = (char)(buf[i] - 'A' + 'a');
        else if (buf[i] == '\r' || buf[i] == '\n' || buf[i] == '\v' || buf[i] == '\f')
            buf[i] = ' ';
    }
    commandFoldDashes(buf);
    const bool dashes = strstr(buf, "--") != NULL;
    rm_wipe(buf, sizeof(buf)); // a setpwd value
    return dashes ? 2 : 0;
}

/**
 * ###########################################################################################################################
 * Set the Value of a parameter (if known)
 * This will return a JSON containing the result like {"parameterName":"parameterValue"} using a HTTP return code (e.g. 200 or 422)
 */
void setparam(const WebReq &wr, const String &full_header)
{
    // full_header: no longer read by the check below (WEB-GUARD-OFF-01); name and value come from the parsed query
    // name = up to the first '=', value = everything after it (a further '&' stays in the value); no '=': both are the whole query (D2)
    const WebSpan text = webParamText(wr, false);
    WebSpan nspan = text, vspan = text;
    WebSpan k, v;
    const bool hasEq = webQueryFirst(text, &k, &v);
    if (hasEq)
    {
        nspan = k;
        vspan = v;
    }
    String param_name = webDecodeSpan(nspan);
    String param_value = webDecodeSpan(vspan);
    param_name.toLowerCase();

    // GPIO-01: the GPIO master has one web path, the name gpioctl; a --gpiocontrol chained into any value is refused.
    // No X-MC gate any more (WEB-GUARD-OFF-01: update names, gpio<N>, gpioctl and chained update commands needed it).
    if (!webGuardSetparamAllowed(param_name.c_str(), param_value.c_str(), full_header.c_str(), full_header.length()))
    {
        if (bDEBUG)
            Serial.println("[WEB];guard;setparam_gpioctl_chain");
        web_cors_ok = false;
        send_http_header(403, RESPONSE_TYPE_JSON);
        web_client.println("{\"ok\":false,\"err\":\"forbidden\"}");
        rm_wipe_string(param_value); // WEB-WIPE-COPIES-01: a setpwd value must not stay in freed heap
        return;
    }

    // B4: a query without '=' (also "?" and no query) sets nothing; the guard above saw name = value = the query as before.
    // B7: so does a value the setter would split into a second command or cut (webSetparamValueVerdict); the guard 403 stays first
    if (!hasEq || webSetparamValueVerdict(param_name.c_str(), param_value.c_str(), param_value.length()) != 0)
    {
        send_http_header(422, RESPONSE_TYPE_JSON);
        JsonDocument refused;
        refused["returncode"] = WS_RETURNCODE_FAIL;
        refused[param_name] = "";
        serializeJson(refused, web_client);
        web_client.println();
        rm_wipe_string(param_value);
        return;
    }

    setupStruct setupData;
    setupData.paramName = param_name;
    setupData.paramValue = param_value;
    setupData.returnCode = 255;
    setupData.returnValue = "";

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
    if (param_name.equals("tdecktheme"))
    { // TD-THEME-01 W3: same path as the console --theme (store, save_settings, tdeck_theme_reapply); only auto|dark|light
        const int t = tdeck_theme_parse(param_value.c_str());
        if (t >= 0)
        {
            char message_text[32];
            snprintf(message_text, sizeof(message_text), "--theme %s", tdeck_theme_name((uint8_t)t));
            commandAction(message_text, isPhoneReady == 1);
            setupData.returnCode = (meshcom_settings.node_tdeck_theme == t) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        }
        else
            setupData.returnCode = WS_RETURNCODE_FAIL;
        setupData.returnValue = tdeck_theme_name(meshcom_settings.node_tdeck_theme);
    }
    else if (param_name.equals("tdchatfont"))
    { // WEB-TD-01: same path as the console --chatfont s|m|l
        const int f = tdeck_chatfont_parse(param_value.c_str());
        if (f >= 0)
        {
            char message_text[32];
            snprintf(message_text, sizeof(message_text), "--chatfont %s", tdeck_chatfont_name((uint8_t)f));
            commandAction(message_text, isPhoneReady == 1);
            setupData.returnCode = (meshcom_settings.node_tdeck_chatfont == f) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        }
        else
            setupData.returnCode = WS_RETURNCODE_FAIL;
        setupData.returnValue = tdeck_chatfont_name(meshcom_settings.node_tdeck_chatfont);
    }
    else if (param_name.equals("tdbldisp"))
    { // WEB-TD-01: display mode auto|light|dark = --bl mode auto|day|night; the answer is "<mode>:<active level>"
        const char *v = param_value.c_str();
        const char *cmd = strcmp(v, "auto") == 0 ? "auto" : strcmp(v, "light") == 0 ? "day" : strcmp(v, "dark") == 0 ? "night" : NULL;
        if (cmd != NULL)
        {
            char message_text[32];
            snprintf(message_text, sizeof(message_text), "--bl mode %s", cmd);
            commandAction(message_text, isPhoneReady == 1);
            setupData.returnCode = (brightnessMode() == brightness_mode_parse(cmd)) ? WS_RETURNCODE_OKAY : WS_RETURNCODE_FAIL;
        }
        else
            setupData.returnCode = WS_RETURNCODE_FAIL;
        static const char *const dispNames[3] = {"auto", "light", "dark"};
        setupData.returnValue = String(dispNames[brightness_mode_to_seg(brightnessMode())]) + ":" + String((int)brightnessActiveLevel());
    }
    else if (param_name.equals("tdblbright"))
    { // WEB-TD-01: level of the slot the display mode selects -- the device slider's own call (no console form edits "the active slot")
        char *end = NULL;
        const long lv = strtol(param_value.c_str(), &end, 10);
        if (end != param_value.c_str() && *end == 0 && lv >= 1 && lv <= BRIGHTNESS_STEPS)
        {
            brightnessSetActiveLevel((uint8_t)lv);
            tdeck_refresh_SET_view(); // the device's own setup slider shows the new level (loop task, like --bl mode / --chatfont)
            setupData.returnCode = WS_RETURNCODE_OKAY;
        }
        else
            setupData.returnCode = WS_RETURNCODE_FAIL;
        setupData.returnValue = String((int)brightnessActiveLevel());
    }
    else
#endif
    webSetup_setParam(&setupData);
    // a refused "AppLink on" says why (password missing, RAK with ext UDP) instead of "Value could not be set."
    if (setupData.returnCode == WS_RETURNCODE_FAIL && setupData.paramName == "applink" && param_value == "on")
    {
        const char *why = applinkOnRefusal();
        if (why != NULL)
            setupData.why = why;
    }

    //Serial.printf("pName: %s\n", setupData.paramName);
    //Serial.printf("pValue: %s\n", setupData.paramValue);
    //Serial.printf("retcode: %i\n", setupData.returnCode);
    //Serial.printf("retvalue: %s\n", setupData.returnValue);

    if (setupData.returnCode == WS_RETURNCODE_OKAY)
        send_http_header(200, RESPONSE_TYPE_JSON);
    else
        send_http_header(422, RESPONSE_TYPE_JSON);

    // JSN-01: paramName/returnValue are unescaped user input (SSID, password,
    // node_atxt free text, the static IP fields, ...) landing here via a raw
    // %s -- a '"' broke the response. Build via ArduinoJson so both key and
    // value are escaped on serialise. Example: {"returncode":1,"setcall":"AB1CDE-12"}
    JsonDocument doc;
    doc["returncode"] = setupData.returnCode;
    doc[setupData.paramName] = setupData.returnValue;
    if (setupData.why.length() > 0)
        doc["why"] = setupData.why;
    serializeJson(doc, web_client);
    web_client.println();
    // WEB-WIPE-COPIES-01: the decoded value (a setpwd password) and its copies must not stay in freed heap
    rm_wipe_string(param_value);
    rm_wipe_string(setupData.paramValue);
    rm_wipe_string(setupData.returnValue);
}

/**
 * ###########################################################################################################################
 * Get the Value of a parameter (if known)
 * This will return a JSON containing the result like {"parameterName":"parameterValue"} using a HTTP return code (e.g. 200 or 422)
 */
void getparam(const WebReq &wr)
{
    // CS-04, zwei Fehler in zwei Zeilen -- beide auf DK5EN-98 nachgestellt:
    //
    //  1. Gesucht wurde "/setparam/?" statt "/getparam/?". indexOf() liefert
    //     dann -1, und substring(-1+11 = 10, ...) schneidet den Namen aus der
    //     falschen Stelle des Headers: aus "GET /getparam/?gateway HTTP/1.1"
    //     wurde der Parametername "ram/?gateway" -> immer returncode 2.
    //  2. Bei vorhandenem "=" wurde substring(indexOf("=")) genommen, also der
    //     Teil AB dem Gleichheitszeichen. Der Kommentar sagt das Gegenteil
    //     ("We only do need the parameter Name"): "/getparam/?gateway=" ergab
    //     den Namen "=". Richtig ist substring(0, indexOf("=")).
    //
    // Damit war JEDES Lesen ueber die Web-API defekt, waehrend /setparam/
    // funktionierte -- die Web-GUI faellt es nicht auf, weil sie ihre Werte aus
    // den gerenderten Seiten nimmt, nicht ueber /getparam/.
    // FORMAL-02 web step 5a: the name comes from the parsed query (no header scan). Up to the first '=' when that is not
    // the first byte (maybe there is an unintended "=" or anything more. We only do need the parameter Name), else the
    // whole query (D2); trimmed like String::trim() before the decode.
    const WebSpan text = webParamText(wr, true);
    WebSpan nspan = text;
    WebSpan k, v;
    if (webQueryFirst(text, &k, &v) && k.n > 0)
        nspan = k;
    while (nspan.n > 0 && isspace((unsigned char)nspan.p[0]))
    {
        nspan.p++;
        nspan.n--;
    }
    while (nspan.n > 0 && isspace((unsigned char)nspan.p[nspan.n - 1]))
        nspan.n--;

    String param_name = webDecodeSpan(nspan);
    param_name.toLowerCase();

    setupStruct setupData;
    setupData.paramName = param_name;
    setupData.paramValue = "";
    setupData.returnCode = 255;
    setupData.returnValue = "";

    webSetup_getParam(&setupData);

    // Serial.printf("pName: %s\n", setupData.paramName);
    // Serial.printf("pValue: %s\n", setupData.paramValue);
    // Serial.printf("retcode: %i\n", setupData.returnCode);
    // Serial.printf("retvalue: %s\n", setupData.returnValue);

    if (setupData.returnCode == WS_RETURNCODE_OKAY)
        send_http_header(200, RESPONSE_TYPE_JSON);
    else
        send_http_header(422, RESPONSE_TYPE_JSON);

    // JSN-01: same fix as setparam() above -- build via ArduinoJson instead
    // of an unescaped %s. Example: {"returncode":1,"setcall":"AB1CDE-12"}
    JsonDocument doc;
    doc["returncode"] = setupData.returnCode;
    doc[setupData.paramName] = setupData.returnValue;
    serializeJson(doc, web_client);
    web_client.println();
}
#endif
