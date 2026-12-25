#include "aprs_is_client.h"
#include <mesh_log.h>

#if defined(ESP32)

#include <Arduino.h>
#include <string.h>
#include <stdio.h>
#include <errno.h>
#include <fcntl.h>

#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/dns.h"
#include "esp32/mc_dns.h"
#include "lwip/err.h"
#include "lwip/ip_addr.h"

#include <printfdeb_functions.h>
#include "configuration_global.h"
#include "meshcom_settings.h"
#include "loop_functions_extern.h"
#include "aprs_wx_format.h"
#include "aprs_is_format.h"
#include "aprs_is_buf.h"
#include "wx_avg.h"
#if defined(ENABLE_WIND)
#include "wind_counter.h"
#endif
#include "pos_precision.h"   // WEB-UI-02 D2
#include "pos_temp_slots.h"   // posTempReading (concept B.8)
#include "aprs_wx_fields.h"   // WEBUI-EXT-APRSWX B.5
#include "aprs_wx_refuse.h"   // WEBUI-EXT-APRSWX B.7
#include "wifi_start_gate.h"  // wifiAprsWxWantsStart()
#include "clock_valid.h"      // mcClockYearValid() for the "last attempt" time
#include "rtc_functions.h"    // rtcTimeValid()

// Whole cycle (DNS + connect + banner + login + send) must finish within this.
#define APRSIS_TOTAL_TIMEOUT_MS 15000UL
// Wait for the login reply at most this long, then send anyway (some servers stay silent).
#define APRSIS_LOGIN_WAIT_MS    3000UL
// First cycle after boot / re-arm waits for Wi-Fi + GPS to settle.
#define APRSIS_FIRST_DELAY_MS   60000UL
// Retry delay when a due cycle could not start (no IP / no position / no reading).
#define APRSIS_RETRY_MS         30000UL

enum AprsIsState : uint8_t
{
    AIS_IDLE = 0,
    AIS_DNS,
    AIS_CONNECT,
    AIS_BANNER,
    AIS_LOGIN_WAIT,
    AIS_SEND
};

wx_aprs_wind_t wx_aprs_wind = {{0.0f, 0}, {{0.0f, 0.0f, 0.0f}, 0, 0, 0.0f, false}};   // POS-CFG-01 wave 4

static AprsIsState s_state = AIS_IDLE;
static int s_fd = -1;
static uint32_t s_ip = 0;            // network byte order
static uint16_t s_port = 14580;
static uint32_t s_deadline_start = 0;
static uint32_t s_step_t0 = 0;
static AprsIsBuf *s_buf = NULL;      // line/login/rx: heap, only while a cycle runs (NULL = no cycle)

struct AprsDns
{
    volatile uint32_t ip;
    volatile bool done;
};
static AprsDns s_dns = {0, false};
static volatile uintptr_t s_dns_gen = 0;   // bumped per cycle; late callbacks of older cycles are ignored

static void aprsDnsCb(const char * /*name*/, const ip_addr_t *ipaddr, void *arg)
{
    if((uintptr_t)arg != s_dns_gen)
        return;   // stale callback from a previous (timed out) cycle
    s_dns.ip = (ipaddr != NULL) ? (uint32_t)ip_2_ip4(ipaddr)->addr : 0;
    s_dns.done = true;
}

static void aprsIsReset(void)
{
    if(s_fd >= 0)
    {
        close(s_fd);
        s_fd = -1;
    }
    aprsIsBufRelease(&s_buf);   // volatile wipe (login holds the passcode), free, NULL
    s_state = AIS_IDLE;
}

// WEBUI-EXT-APRSWX B.6: last attempt (local time HH:MM as the node shows it, plus the result), for /aprswxpreview
static char s_last_t[8] = {0};
static char s_last_result[40] = {0};

static void aprsWxNoteLast(const char *what, const char *detail)
{
    if(!bNTPDateTimeValid && !rtcTimeValid() && !gpsFixHasTime())
        s_last_t[0] = 0x00;
    else if(!mcClockYearValid(meshcom_settings.node_date_year, mcBuildYear(__DATE__)))
        s_last_t[0] = 0x00;
    else
        snprintf(s_last_t, sizeof(s_last_t), "%02i:%02i", meshcom_settings.node_date_hour, meshcom_settings.node_date_minute);
    if(detail != NULL && detail[0] != 0x00)
        snprintf(s_last_result, sizeof(s_last_result), "%s: %s", what, detail);
    else
        snprintf(s_last_result, sizeof(s_last_result), "%s", what);
}

static void aprsIsFail(const char *why)
{
    mlog('W', "ext.aprsis res=fail why=%s", why);
    aprsWxNoteLast("failed", why);
    aprsIsReset();
}

bool aprsIsBusy(void)
{
    return s_state != AIS_IDLE;
}

void aprsIsAbort(void)
{
    aprsIsReset();
}

// Non-blocking line reader: returns true once a full line is in s_buf->rx (terminated, CR/LF stripped).
// *closed is set when the peer closed or the socket errored.
static bool aprsIsReadLine(bool *closed)
{
    *closed = false;
    for(int i = 0; i < 64; i++)         // bounded work per step
    {
        char c;
        int n = recv(s_fd, &c, 1, MSG_DONTWAIT);
        if(n == 0)
        {
            *closed = true;
            return false;
        }
        if(n < 0)
        {
            if(errno != EWOULDBLOCK && errno != EAGAIN)
                *closed = true;
            return false;
        }
        if(c == '\n')
        {
            s_buf->rx[s_buf->rx_len] = 0x00;
            s_buf->rx_len = 0;
            return true;
        }
        if(c != '\r' && s_buf->rx_len + 1 < sizeof(s_buf->rx))
            s_buf->rx[s_buf->rx_len++] = c;
    }
    return false;
}

static bool aprsIsSendAll(const char *buf)
{
    size_t len = strlen(buf);
    int n = send(s_fd, buf, len, MSG_DONTWAIT);
    return n >= 0 && (size_t)n == len;
}

static void aprsIsStep(void)
{
    if(s_state == AIS_IDLE || s_buf == NULL)
        return;

    const uint32_t now = millis();
    if((uint32_t)(now - s_deadline_start) >= APRSIS_TOTAL_TIMEOUT_MS)
    {
        aprsIsFail("timeout");
        return;
    }

    switch(s_state)
    {
        case AIS_DNS:
            if(!s_dns.done)
                return;
            if(s_dns.ip == 0)
            {
                aprsIsFail("dns");
                return;
            }
            s_ip = s_dns.ip;
            s_fd = socket(AF_INET, SOCK_STREAM, 0);
            if(s_fd < 0)
            {
                aprsIsFail("connect");
                return;
            }
            fcntl(s_fd, F_SETFL, fcntl(s_fd, F_GETFL, 0) | O_NONBLOCK);
            {
                struct sockaddr_in sa;
                memset(&sa, 0, sizeof(sa));
                sa.sin_family = AF_INET;
                sa.sin_port = htons(s_port);
                sa.sin_addr.s_addr = s_ip;
                if(connect(s_fd, (struct sockaddr *)&sa, sizeof(sa)) < 0 && errno != EINPROGRESS)
                {
                    aprsIsFail("connect");
                    return;
                }
            }
            s_state = AIS_CONNECT;
            break;

        case AIS_CONNECT:
        {
            fd_set wfds;
            FD_ZERO(&wfds);
            FD_SET(s_fd, &wfds);
            struct timeval tv = {0, 0};
            if(select(s_fd + 1, NULL, &wfds, NULL, &tv) > 0)
            {
                int err = 0;
                socklen_t el = sizeof(err);
                if(getsockopt(s_fd, SOL_SOCKET, SO_ERROR, &err, &el) < 0 || err != 0)
                {
                    aprsIsFail("connect");
                    return;
                }
                s_buf->rx_len = 0;
                s_state = AIS_BANNER;
            }
            break;
        }

        case AIS_BANNER:
        {
            bool closed;
            if(aprsIsReadLine(&closed))
            {
                if(!aprsIsSendAll(s_buf->login))
                {
                    aprsIsFail("login");
                    return;
                }
                hmac_sha256_detail::wipe(s_buf->login, sizeof(s_buf->login));   // passcode no longer needed (volatile wipe)
                s_step_t0 = now;
                s_state = AIS_LOGIN_WAIT;
            }
            else if(closed)
                aprsIsFail("banner");
            break;
        }

        case AIS_LOGIN_WAIT:
        {
            bool closed;
            if(aprsIsReadLine(&closed))
            {
                if(strstr(s_buf->rx, "logresp") != NULL)
                {
                    if(strstr(s_buf->rx, "unverified") != NULL)
                    {
                        aprsIsFail("login");     // wrong passcode: the server would drop the packet
                        return;
                    }
                    s_state = AIS_SEND;
                }
            }
            else if(closed)
            {
                aprsIsFail("login");
                return;
            }
            if(s_state == AIS_LOGIN_WAIT && (uint32_t)(now - s_step_t0) >= APRSIS_LOGIN_WAIT_MS)
                s_state = AIS_SEND;
            break;
        }

        case AIS_SEND:
            if(!aprsIsSendAll(s_buf->line))
            {
                aprsIsFail("send");
                return;
            }
            mlog('W', "ext.aprsis res=ok");
            aprsWxNoteLast("sent", NULL);
            aprsIsReset();       // closes the socket after the single send
            break;

        default:
            aprsIsFail("timeout");
            break;
    }
}

// Reasons a cycle could not start.
enum AprsStart { APS_STARTED = 0, APS_NOIP, APS_NODATA, APS_BUSY, APS_NOCALL, APS_NOMEM };

// The inputs of the report as the node holds them now. consume = true takes (and resets) the wind window of
// the send; false only looks at it (preview), so the preview never costs the next report its wind values.
static void aprsWxGather(AprsWxInputs *in, bool consume)
{
    in->lat = posPrecisionRound(meshcom_settings.node_lat, meshcom_settings.node_pospre);
    in->lat_c = meshcom_settings.node_lat_c;
    in->lon = posPrecisionRound(meshcom_settings.node_lon, meshcom_settings.node_pospre);
    in->lon_c = meshcom_settings.node_lon_c;
    in->mask = aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld);

    // Concept B.8: 0.0 C is a reading once a driver stored it (node_temp_ok / node_temp2_ok); boot value, failed read -> NAN
    in->temp_main = posTempReading(node_temp_ok, meshcom_settings.node_temp);
    in->temp_second = posTempReading(node_temp2_ok, meshcom_settings.node_temp2);
    in->hum = meshcom_settings.node_hum;
    in->qnh = meshcom_settings.node_press_asl; // 0 = QNH unknown (no altitude): b omitted, no station fallback
    in->press_station = meshcom_settings.node_press;

    // POS-CFG-01 wave 4: wind from the reed anemometer (own window), "..." without a wind sensor
    in->mph_avg = -1;
    in->mph_gust = -1;
    #if defined(ENABLE_WIND)
    if(bWINDON && windActive())
    {
        float avg_kmh = 0.0f, gust_kmh = 0.0f;
        bool have;
        if(consume)
            have = wxAprsWindTake(&wx_aprs_wind, &avg_kmh, &gust_kmh);
        else
        {
            float g = 0.0f;
            have = wxMeanGet(&wx_aprs_wind.mean, &avg_kmh);
            gust_kmh = wxGustGet(&wx_aprs_wind.gust, &g) ? g : -1.0f;
        }
        if(have)
        {
            in->mph_avg = aprsWxKmhToMph(avg_kmh);
            in->mph_gust = aprsWxKmhToMph(gust_kmh);
        }
    }
    #endif
}

// ONE builder of the upload line "CALL>APRS,TCPIP*:!<body>" for the send and for the preview.
// Order as before: the WX call first (taken only after that check, so a missing WX call, retried every 30 s,
// does not discard the wind window), then the report.
static AprsStart aprsWxBuildLine(char *line, size_t line_n, char *call, size_t call_n, bool consume, AprsWxBuild *why)
{
    line[0] = 0x00;
    *why = AWX_OK;

    // Finding 2 (option B): the WX call must be set, valid and differ from the node call
    // (the MeshCom server already forwards the node position under the node call).
    if(!aprsIsWxCall(call, call_n, meshcom_settings.node_aprswxcall, meshcom_settings.node_call))
        return APS_NOCALL;

    AprsWxInputs in;
    aprsWxGather(&in, consume);

    char body[100];
    *why = aprsWxBuildBody(body, sizeof(body), in);
    if(*why != AWX_OK)
        return APS_NODATA;

    if(!aprsIsFormatWxLine(line, line_n, call, body))
        return APS_NODATA;
    return APS_STARTED;
}

static const char *aprsSkipText(AprsStart r, AprsWxBuild why)
{
    switch(r)
    {
        case APS_NOIP:   return "no IP";
        case APS_NODATA: return why == AWX_NOPOS ? "no position" : "no weather value";
        case APS_BUSY:   return "busy";
        case APS_NOCALL: return "no WX call";
        case APS_NOMEM:  return "no memory";
        default:         return "";
    }
}

static AprsWxBuild s_skip_why = AWX_OK;

static AprsStart aprsIsStartCycle(void)
{
    if(s_state != AIS_IDLE)
        return APS_BUSY;
    if(!meshcom_settings.node_hasIPaddress)
        return APS_NOIP;

    // Allocated BEFORE aprsWxBuildLine(consume=true): that call takes the wind window, so failing for lack of
    // memory afterwards would lose the accumulated values. Every early return below releases the block.
    if(!aprsIsBufAlloc(&s_buf))
        return APS_NOMEM;

    char call[16];
    char line[180];
    s_skip_why = AWX_OK;
    AprsStart built = aprsWxBuildLine(line, sizeof(line), call, sizeof(call), true, &s_skip_why);
    if(built != APS_STARTED)
    {
        aprsIsBufRelease(&s_buf);
        return built;
    }
    snprintf(s_buf->line, sizeof(s_buf->line), "%s\r\n", line);

    char ver[16];
    snprintf(ver, sizeof(ver), "%s%s", SOURCE_VERSION, SOURCE_VERSION_SUB);
    if(!aprsIsFormatLogin(s_buf->login, sizeof(s_buf->login), call, meshcom_settings.node_aprsispass, ver))
    {
        aprsIsBufRelease(&s_buf);
        return APS_NOCALL;
    }

    const char *host = meshcom_settings.node_aprsisserver;
    if(host[0] == 0x00 || host[0] == ' ')
        host = "euro.aprs2.net";
    int port = meshcom_settings.node_aprsisport;
    s_port = (port >= 1 && port <= 65535) ? (uint16_t)port : 14580;

    s_buf->rx_len = 0;
    s_deadline_start = millis();
    s_dns_gen++;
    s_dns.done = false;
    s_dns.ip = 0;
    s_state = AIS_DNS;

    ip4_addr_t lit;
    ip_addr_t addr;
    if(ip4addr_aton(host, &lit))
    {
        s_dns.ip = lit.addr;
        s_dns.done = true;
    }
    else
    {
        err_t err = mcDnsGethostbyname(host, &addr, aprsDnsCb, (void *)s_dns_gen);
        if(err == ERR_OK)
        {
            s_dns.ip = (uint32_t)ip_2_ip4(&addr)->addr;
            s_dns.done = true;
        }
        else if(err != ERR_INPROGRESS)
        {
            aprsIsFail("dns");
        }
    }
    return APS_STARTED;
}

static const char *aprsStartReason(AprsStart r)
{
    switch(r)
    {
        case APS_NOIP:   return "noip";
        case APS_NODATA: return "nopos-or-wx";
        case APS_BUSY:   return "busy";
        case APS_NOCALL: return "nocall";
        case APS_NOMEM:  return "nomem";
        default:         return "";
    }
}

static uint32_t s_timer_last = 0;
static bool s_timer_armed = false;
static AprsStart s_last_skip = APS_STARTED;

void aprsWxRearm(void)
{
    s_timer_armed = false;
    s_last_skip = APS_STARTED;
}

bool aprsWxSendNow(void)
{
    if(!bAPRSWX)
    {
        printfdeb("aprswx is off\n");
        return false;
    }
    AprsStart r = aprsIsStartCycle();
    if(r != APS_STARTED)
    {
        mlog('W', "ext.aprsis res=skip why=%s", aprsStartReason(r));
        aprsWxNoteLast("skipped", aprsSkipText(r, s_skip_why));
        return false;
    }
    s_timer_last = millis();
    return true;
}

// WEBUI-EXT-APRSWX B.7: first missing setting, NULL = go ahead. Used by --aprswx on, the web switch,
// --sendaprswx and the loop warning, so every path says the same thing.
const char *aprsWxRefuseNow(void)
{
    char wxc[16];
    AprsWxRefuseIn in;
    in.wxcall_ok = aprsIsWxCall(wxc, sizeof(wxc), meshcom_settings.node_aprswxcall, meshcom_settings.node_call);
    in.passcode_set = meshcom_settings.node_aprsispass[0] != 0x00;
    in.wifi_ok = wifiAprsWxWantsStart(true, bWIFIAP, meshcom_settings.node_ssid);
    in.fields_mask = aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld);
    return aprsWxRefuseWhy(in);
}

// WEBUI-EXT-APRSWX B.6: what GET /aprswxpreview shows. Never the passcode, never the login line.
void aprsWxPreview(AprsWxPreview *p)
{
    p->on = bAPRSWX;
    p->line[0] = 0x00;
    p->text[0] = 0x00;

    uint8_t mask = aprsWxFieldsMaskOrDefault(meshcom_settings.node_aprswxfld);
    aprsWxFieldsToString(mask, p->fields, sizeof(p->fields));

    AprsWxInputs in;
    aprsWxGather(&in, false);
    aprsWxPlainText(p->text, sizeof(p->text), in);

    char call[16];
    AprsWxBuild why;
    if(aprsWxBuildLine(p->line, sizeof(p->line), call, sizeof(call), false, &why) != APS_STARTED)
        p->line[0] = 0x00;

    const char *m = aprsWxRefuseNow();
    snprintf(p->missing, sizeof(p->missing), "%s", m != NULL ? m : "");
    snprintf(p->last_t, sizeof(p->last_t), "%s", s_last_t);
    snprintf(p->last_result, sizeof(p->last_result), "%s", s_last_result);
}

void aprsWxLoop(void)
{
    // "Bestand" (B.7): a node that has aprswx on and lacks a setting stays on; say so once per boot
    static bool s_warned = false;
    if(!s_warned)
    {
        s_warned = true;
        const char *w = aprsWxRefuseNow();
        if(w != NULL)
            mlog('W', "ext.aprsis res=warn why=\"%s\"", w);
    }

    aprsIsStep();

    const uint32_t now = millis();
    int interval = meshcom_settings.node_aprswxint;
    if(interval < 5)
        interval = 5;
    if(interval > 1440)
        interval = 1440;
    const uint32_t interval_ms = (uint32_t)interval * 60000UL;

    if(!s_timer_armed)
    {
        if(now < APRSIS_FIRST_DELAY_MS)
            return;
        s_timer_armed = true;
        s_timer_last = now - interval_ms;      // first cycle is due right away
    }

    if(s_state != AIS_IDLE || (uint32_t)(now - s_timer_last) < interval_ms)
        return;

    AprsStart r = aprsIsStartCycle();
    if(r == APS_STARTED)
    {
        s_timer_last = now;
        s_last_skip = APS_STARTED;
    }
    else
    {
        s_timer_last = now - interval_ms + APRSIS_RETRY_MS;   // retry soon
        aprsWxNoteLast("skipped", aprsSkipText(r, s_skip_why));
        if(r != s_last_skip)                                   // log each reason once
        {
            mlog('W', "ext.aprsis res=skip why=%s", aprsStartReason(r));
            s_last_skip = r;
        }
    }
}

#else /* !ESP32: nRF52 has no APRS-IS uplink */

void aprsWxLoop(void) {}
const char *aprsWxRefuseNow(void) { return NULL; }
void aprsWxPreview(AprsWxPreview *p) { memset(p, 0, sizeof(*p)); }
bool aprsWxSendNow(void) { return false; }
void aprsWxRearm(void) {}
void aprsIsAbort(void) {}
bool aprsIsBusy(void) { return false; }

#endif
