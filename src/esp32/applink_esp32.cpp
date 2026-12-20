// AppLink ESP32 platform glue: TCP server on port 8002 (raw lwIP sockets, nonblocking, loop task only)
// on top of the shared connection engine applink_conn.h. Modelled on kiss_functions.cpp.
// Contract: docs/applink-api-contract.md sections 5-8.
#include "applink.h"

#if defined(HAS_APPLINK) && defined(ESP32)

#include <Arduino.h>
#include <WiFi.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>   // TCP_NODELAY, TCP_KEEP*
#include <ESPmDNS.h>
#include <mdns.h>           // mdns_service_exists / mdns_service_remove
#include <stdio.h>
#include <string.h>
#include <sys/socket.h>
#include "hw_random.h"      // mcRandomFill (hardware TRNG)

#include <loop_functions.h>   // configuration_global.h before the extern header (MAX_RING, UDP_TX_BUF_SIZE)
#include <loop_functions_extern.h>
#include <net_console.h>   // Serial -> MSerial

#include "applink_auth.h"
#include "nbr_views.h"      // nbrHardwareName()
#include "applink_conn.h"
#include "applink_mdns.h"
#include "applink_log.h"   // --applinkdebug lines
#include "applink_ws.h"
#include "configuration_global.h"   // SOURCE_VERSION, MAX_MSG_LEN_PHONE
#include "meshcom_settings.h"
#include "phone_commands.h"
#include "ble_phone_drain.h"   // blePhoneCellToWire

#define AL_SLOTS 2

static int s_listen_fd = -1;
static int s_fd[AL_SLOTS] = {-1, -1};
static char s_ip[AL_SLOTS][16];
static uint32_t s_authedAt[AL_SLOTS];
static int s_sessionIdx = -1;   // slot holding the authenticated session, -1 none
// on demand with s_mem (memEnsure); outlives s_mem while it holds an entry (lockout must survive a network drop)
static AlLockout *s_lock = nullptr;
static char s_pw[15];
static bool s_inited = false;
static uint32_t s_retryAt = 0;
static uint32_t s_logAt = 0;
static uint32_t s_bootId = 0;       // random non-zero per boot, 0 = not drawn yet (retried at the next session)
static uint16_t s_rxLeft = 0;       // bytes of s_mem->rx held back while a phone text is pending (A1)
static uint8_t s_rxSlot = 0;        // slot of the held bytes
static uint8_t s_rxNext = 0;        // W8: slot the recv loop starts at; rotates, no slot always reads first
static bool s_keepaliveLogged = false;
static bool s_mdnsOwned = false;    // AppLink started mDNS itself (the web server did not)
extern bool bweb_server_running;    // web_functions.cpp
// Connection state and receive buffer (about 4 KB) live on the heap only while AppLink is wanted:
// memEnsure()/memRelease() in applinkLoop(), never in a function the engine can reach through a
// command (--applink off, --passwd none arrive inside alConnRx). T-Beam idle-heap gate 2026-11-21.
struct AlMem
{
    AlConn conn[AL_SLOTS];
    uint8_t rx[APPLINK_OUT_BUF];
    uint8_t cell[BLE_PHONE_SNAP_SIZE];   // ring cell scratch of the resume history callback
};
static AlMem *s_mem = nullptr;

// ---------------------------------------------------------------------------
static void alLog(const char *msg)
{
    uint32_t now = millis();
    if (s_logAt != 0 && (int32_t)(now - s_logAt) < 0)
        return;
    s_logAt = now + 2000;
    Serial.printf("[APPLINK] %s\n", msg);
}

static int ioWrite(void *ctx, const uint8_t *buf, size_t len)
{
    int i = (int)(intptr_t)ctx;
    if (i < 0 || i >= AL_SLOTS || s_fd[i] < 0)
        return -1;
    int r = ::send(s_fd[i], buf, len, MSG_DONTWAIT);
    if (r >= 0)
        return r;
    if (errno == EAGAIN || errno == EWOULDBLOCK)
        return 0;
    return -1;
}

static void ioClose(void *ctx)
{
    int i = (int)(intptr_t)ctx;
    if (i < 0 || i >= AL_SLOTS || s_fd[i] < 0)
        return;
    ::close(s_fd[i]);
    s_fd[i] = -1;
    if (s_rxLeft && s_rxSlot == i)
    {
        Serial.printf("[APPLINK];rx_held_dropped;bytes=%u\n", (unsigned)s_rxLeft);
        s_rxLeft = 0;
    }   // closing the slot drops its held remainder
}

static void ioOnFrame(void *ctx, uint8_t *frame, size_t len)
{
    (void)ctx;
    uint8_t buf[MAX_MSG_LEN_PHONE];
    memset(buf, 0, sizeof(buf));
    if (len > sizeof(buf))
        len = sizeof(buf);
    memcpy(buf, frame, len);
    readPhoneCommand(buf, len, PL_NET);   // len clamped to the buffer above
}

// A1: a text from the phone waits in the single textbuff_phone until the main loop sent it; do not hand over a second one
static bool ioRxHold(void *ctx)
{
    (void)ctx;
    return hasMsgFromPhone;
}

// --applinkdebug: Serial.printf directly (alLog is throttled to one line per 2 s and would drop events)
static AlRefuseLog s_refuse;

static void ioOnAuthEvent(void *ctx, AlAuthEvent ev, uint32_t arg)
{
    int i = (int)(intptr_t)ctx;
    if (!bAPPLINKDEBUG || i < 0 || i >= AL_SLOTS)
        return;
    char l[120];
    size_t n = 0;
    switch (ev)
    {
    case AL_EV_LOGIN_OK:         n = alLogLoginOk(l, sizeof(l), s_ip[i]); break;
    case AL_EV_LOGIN_FAIL:       n = alLogLoginFail(l, sizeof(l), s_ip[i]); break;
    case AL_EV_LOCKED_NOW:       n = alLogLockout(l, sizeof(l), s_ip[i], arg != 0); break;
    case AL_EV_REFUSED_LOCKED:   n = alLogRefusedLocked(l, sizeof(l), &s_refuse, s_ip[i], arg, millis()); break;
    case AL_EV_REFUSED_DISABLED: n = alLogRefusedDisabled(l, sizeof(l), s_ip[i]); break;
    }
    if (n)
        Serial.printf("%s\n", l);
}

static void ioOnAuthed(void *ctx)
{
    int i = (int)(intptr_t)ctx;
    if (i < 0 || i >= AL_SLOTS)
        return;
    // Close the old session FIRST: its onClosed ends the phone session
    // (phoneSessionEnded resets isPhoneReady and the config flags), so the new
    // client receives no frames before its own hello re-claims PL_NET.
    int old = s_sessionIdx;
    if (old >= 0 && old != i && s_fd[old] >= 0)
    {
        if (bAPPLINKDEBUG)
        {
            char l[120];
            alLogTakeover(l, sizeof(l), s_ip[old], s_ip[i]);
            Serial.printf("%s\n", l);
        }
        alConnCloseEx(&s_mem->conn[old], 4409, "takeover", 0, "lan", s_ip[i]);
    }
    s_sessionIdx = i;
    s_authedAt[i] = millis();
}

static void ioOnClosed(void *ctx, bool wasAuthed)
{
    int i = (int)(intptr_t)ctx;
    if (i < 0 || i >= AL_SLOTS)
        return;
    if (wasAuthed && bAPPLINKDEBUG && s_mem)
    {
        char l[120];
        alLogClosed(l, sizeof(l), s_ip[i], s_mem->conn[i].st.last_close);
        Serial.printf("%s\n", l);
    }
    s_fd[i] = -1;
    if (s_sessionIdx == i)
    {
        s_sessionIdx = -1;
        phoneSessionEnded(PL_NET);
    }
}

// Resume history (AppLink "resume"): the wire telegram of ring frame `seq`, built by the same
// helper as the live drain, so the replayed bytes equal the live bytes. The cell scratch lives in
// AlMem (on demand, nothing static); the wire frame is built straight into the engine's out buffer
// (APPLINK_MAX_OUT = 257 >= BLE_PHONE_WIRE_MIN). 0 = evicted / not appended / does not fit.
static uint16_t alIoHistory(void *, uint32_t seq, uint8_t *out, uint16_t outmax)
{
    if (!out || !s_mem)
        return 0;
    uint8_t n = bf_read_seq(&phoneRing, seq, s_mem->cell, sizeof(s_mem->cell));
    if (n == 0)
        return 0;
    return blePhoneCellToWire(s_mem->cell, n, out, outmax);
}

static void alIoHistBounds(void *, uint32_t *oldest, uint32_t *live)
{
    *oldest = bf_seq_oldest(&phoneRing);
    *live = bf_seq_tail(&phoneRing);
}

static void makeIo(int i, AlConnIo *io)
{
    memset(io, 0, sizeof(*io));
    io->write = ioWrite;
    io->close = ioClose;
    io->onFrame = ioOnFrame;
    io->onAuthed = ioOnAuthed;
    io->onClosed = ioOnClosed;
    io->onAuthEvent = ioOnAuthEvent;
    io->history = alIoHistory;
    io->histBounds = alIoHistBounds;
    io->rxHold = ioRxHold;
    io->ctx = (void *)(intptr_t)i;
}

static void slotsInit()
{
    if (s_inited)
        return;
    s_inited = true;
    for (int i = 0; i < AL_SLOTS; i++)
        s_fd[i] = -1;
}

// true when the connection memory is there (allocates it on first use)
static bool memEnsure()
{
    if (s_mem)
        return true;
    // lockout first; if s_mem then fails, the next alLockoutService() frees an empty block again
    s_mem = alLockoutEnsure(&s_lock) ? (AlMem *)calloc(1, sizeof(AlMem)) : nullptr;
    if (!s_mem)
    {
        alLog("no memory, retry");
        return false;
    }
    for (int i = 0; i < AL_SLOTS; i++)
    {
        AlConnIo io;
        makeIo(i, &io);
        alConnInit(&s_mem->conn[i], &io);
        s_fd[i] = -1;
    }
    s_sessionIdx = -1;
    return true;
}

// applinkLoop() only, after closeAll() and stopListener(): no connection is left that could use it
static void memRelease()
{
    if (!s_mem || s_listen_fd >= 0)
        return;
    for (int i = 0; i < AL_SLOTS; i++)
        if (s_fd[i] >= 0)
            return;
    free(s_mem);
    s_mem = nullptr;
    s_rxLeft = 0;
    s_sessionIdx = -1;
}

static void closeAll(uint16_t code, const char *reason)
{
    if (!s_mem)
        return;
    for (int i = 0; i < AL_SLOTS; i++)
        if (s_fd[i] >= 0)
            alConnClose(&s_mem->conn[i], code, reason);
}

static void stopListener()
{
    if (s_listen_fd >= 0)
    {
        ::close(s_listen_fd);
        s_listen_fd = -1;
    }
}

static bool networkUp()
{
    wifi_mode_t mode = WiFi.getMode();
    return meshcom_settings.node_hasIPaddress || WiFi.status() == WL_CONNECTED ||
           mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA;
}

static bool wanted()
{
    return bAPPLINK && s_pw[0] != 0;
}

static void startListener()
{
    uint32_t now = millis();
    if (s_retryAt != 0 && (int32_t)(now - s_retryAt) < 0)
        return;
    s_retryAt = now + 5000;

    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0)
    {
        alLog("socket() failed, retry in 5s");
        return;
    }
    int opt = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(APPLINK_PORT);
    addr.sin_addr.s_addr = INADDR_ANY;

    if (::bind(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0 || ::listen(fd, 2) < 0)
    {
        alLog("bind/listen failed, retry in 5s");
        ::close(fd);
        return;
    }
    int fl = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    s_listen_fd = fd;
    s_retryAt = 0;
    Serial.printf("[APPLINK] listening on :%d\n", APPLINK_PORT);
}

// ---------------------------------------------------------------------------
void applinkSetPassword(const char *pw)
{
    slotsInit();
    size_t n = 0;
    if (pw)
    {
        n = strnlen(pw, sizeof(s_pw) - 1);
        memcpy(s_pw, pw, n);
        while (n > 0 && s_pw[n - 1] == ' ')
            n--;
    }
    s_pw[n] = 0;
    if (n == 0)
    {
        closeAll(4403, "passwd");
        stopListener();
        applinkMdnsRefresh();
    }
}

void applinkApplySetting()
{
    slotsInit();
    if (!wanted() || !networkUp())
    {
        closeAll(1001, wanted() ? NULL : "off");   // network loss: no bye (the link is gone)
        stopListener();
        applinkMdnsRefresh();
        return;
    }
    if (s_listen_fd < 0)
    {
        s_retryAt = 0;
        startListener();
    }
    applinkMdnsRefresh();
}

static void acceptClients()
{
    for (int n = 0; n < 2; n++)
    {
        struct sockaddr_in cli;
        socklen_t clen = sizeof(cli);
        int fd = ::accept(s_listen_fd, (struct sockaddr *)&cli, &clen);
        if (fd < 0)
            return;
        int fl = fcntl(fd, F_GETFL, 0);
        fcntl(fd, F_SETFL, fl | O_NONBLOCK);
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        // dead peers (phone left the Wi-Fi) are noticed after about 10 + 3 * 5 s
        int ka = 1, idle = 10, intvl = 5, cnt = 3;
        if (setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &ka, sizeof(ka)) < 0 ||
            setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle)) < 0 ||
            setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl)) < 0 ||
            setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt)) < 0)
        {
            if (!s_keepaliveLogged)
            {
                s_keepaliveLogged = true;
                Serial.printf("[APPLINK] TCP keepalive setsockopt failed errno %d\n", errno);
            }
        }

        int slot = -1;
        for (int i = 0; i < AL_SLOTS; i++)
            if (s_fd[i] < 0)
            {
                slot = i;
                break;
            }
        if (slot < 0)
        {
            char rej[96];
            size_t rl = alHttpReject(503, rej, sizeof(rej));
            if (rl)
                ::send(fd, rej, rl, MSG_DONTWAIT);
            ::close(fd);
            alLog("third client refused");
            continue;
        }
        uint8_t nonce[16];
        if (!mcRandomFill(nonce, sizeof(nonce)))
        {
            Serial.printf("[APPLINK] TRNG failed, connection refused\n");
            ::close(fd);
            continue;
        }
        if (s_bootId == 0)
        {
            uint32_t b = 0;
            if (mcRandomFill((uint8_t *)&b, sizeof(b)) && b != 0)
                s_bootId = b;   // else retried at the next session, never 0 once drawn
        }
        s_fd[slot] = fd;
        uint32_t a = cli.sin_addr.s_addr;
        snprintf(s_ip[slot], sizeof(s_ip[slot]), "%u.%u.%u.%u", (unsigned)(a & 0xFF),
                 (unsigned)((a >> 8) & 0xFF), (unsigned)((a >> 16) & 0xFF),
                 (unsigned)((a >> 24) & 0xFF));
        AlConnIo io;
        makeIo(slot, &io);
        alConnInit(&s_mem->conn[slot], &io);   // reset state
        alConnOpen(&s_mem->conn[slot], nonce, millis());
        s_mem->conn[slot].peer_ip = a;   // network byte order as delivered; opaque to the engine
        memset(nonce, 0, sizeof(nonce));
    }
}

// #1398: the last applied mDNS plan; applinkLoop() refreshes when the current plan differs.
static bool s_mdnsPlanValid = false;                    // s_mdnsPlan was applied successfully
static AlMdnsPlan s_mdnsPlan = {false, AL_MDNS_DOWN};
static uint32_t s_mdnsRetryAt = 0;                      // after a failed apply: next try (APPLINK_MDNS_RETRY_MS)

static AlMdnsPlan currentMdnsPlan()
{
    return alMdnsPlan(bAPPLINK, s_pw[0] != 0, networkUp(), s_listen_fd >= 0);
}

void applinkLoop()
{
    slotsInit();
    alLockoutService(&s_lock, s_mem != nullptr, millis());   // A2: every pass, also while off or offline
    {   // advertise in every state with a network; only the plan is computed here, no AppLink memory
        AlMdnsPlan cur = currentMdnsPlan();
        if (alMdnsShouldRefresh(s_mdnsPlanValid, s_mdnsPlan, cur, millis(), s_mdnsRetryAt))
            applinkMdnsRefresh();
    }
    bool want = wanted();
    bool up = want && networkUp();
    if (!up)
    {
        if (s_listen_fd >= 0 || s_fd[0] >= 0 || s_fd[1] >= 0)
        {
            closeAll(1001, want ? NULL : "off");
            stopListener();
            applinkMdnsRefresh();
        }
        memRelease();
        return;
    }
    if (!memEnsure())
    {
        stopListener();   // no listener without the memory to serve it
        return;
    }
    if (s_listen_fd < 0)
    {
        startListener();
        if (s_listen_fd < 0)
            return;
        applinkMdnsRefresh();   // listener (re)started after the network came up
    }

    acceptClients();

    AlConnInfo info;
    char fw[16];
    char hw[24];
    snprintf(fw, sizeof(fw), "%s%s", SOURCE_VERSION, SOURCE_VERSION_SUB);
    alHwLabel(nbrHardwareName(BOARD_HARDWARE), BOARD_HARDWARE, hw, sizeof(hw));   // contract: name, else number
    info.call = meshcom_settings.node_call;
    info.fw = fw;
    info.hw = hw;
    info.password = s_pw;
    info.boot_id = s_bootId;

    uint32_t now = millis();
    // A1: bytes held back by rxHold go first; no recv on any slot while some are left
    if (s_rxLeft)
    {
        if (s_fd[s_rxSlot] < 0 || !alConnActive(&s_mem->conn[s_rxSlot]))
            s_rxLeft = 0;   // slot closed: the remainder is dropped
        else if (!hasMsgFromPhone)
        {
            size_t used = alConnRx(&s_mem->conn[s_rxSlot], s_mem->rx, s_rxLeft, &info, s_lock, now);
            if (used >= s_rxLeft)
            {
                s_rxLeft = 0;
                s_rxNext = (uint8_t)((s_rxSlot + 1) % AL_SLOTS);   // W8: the other slot reads first now
            }
            else
            {
                memmove(s_mem->rx, s_mem->rx + used, s_rxLeft - used);
                s_rxLeft = (uint16_t)(s_rxLeft - used);
            }
        }
    }
    // W8: the start slot rotates, so a busy client on slot 0 cannot starve the login on slot 1
    for (int n = 0; n < AL_SLOTS; n++)
    {
        int i = (s_rxNext + n) % AL_SLOTS;
        for (int k = 0; k < 2 && s_fd[i] >= 0 && !s_rxLeft && !hasMsgFromPhone; k++)
        {
            int r = ::recv(s_fd[i], s_mem->rx, sizeof(s_mem->rx), MSG_DONTWAIT);
            if (r > 0)
            {
                size_t used = alConnRx(&s_mem->conn[i], s_mem->rx, (size_t)r, &info, s_lock, now);
                if (used < (size_t)r)
                {
                    memmove(s_mem->rx, s_mem->rx + used, (size_t)r - used);
                    s_rxLeft = (uint16_t)((size_t)r - used);
                    s_rxSlot = (uint8_t)i;
                    break;
                }
                if (r < (int)sizeof(s_mem->rx))
                    break;
            }
            else if (r == 0)
            {
                alConnClose(&s_mem->conn[i], 1001, NULL);
            }
            else
            {
                if (errno != EAGAIN && errno != EWOULDBLOCK)
                    alConnClose(&s_mem->conn[i], 1006, NULL);
                break;
            }
        }
        if (s_fd[i] >= 0)
            alConnPoll(&s_mem->conn[i], now);
    }
    s_rxNext = (uint8_t)((s_rxNext + 1) % AL_SLOTS);
}

// The engine queues the bye and the close frame and flushes once (non-blocking) before io.close.
void applinkCloseEx(uint16_t code, const char *reason, uint16_t back_s, const char *by, const char *by_ip)
{
    if (s_mem && s_sessionIdx >= 0 && s_fd[s_sessionIdx] >= 0)
    {
        bool authed = alConnAuthed(&s_mem->conn[s_sessionIdx]);
        if (authed && bAPPLINKDEBUG && by && strcmp(by, "ble") == 0)   // the one place a BLE takeover is logged
        {
            char l[120];
            alLogTakeover(l, sizeof(l), s_ip[s_sessionIdx], NULL);
            Serial.printf("%s\n", l);
        }
        alConnCloseEx(&s_mem->conn[s_sessionIdx], code, reason, back_s, by, by_ip);
        // ioClose is a plain close(): lwIP sends the queued bye and close frame from its own task. Callers
        // restart or deep-sleep right afterwards (rebootAuto, --deepsleep), which would kill them in the TX
        // queue; 100 ms lets them leave. Only after a bye was possible (an authenticated session).
        if (authed)
            delay(100);
    }
}

void applinkClose(uint16_t code, const char *reason)
{
    applinkCloseEx(code, reason, 0, NULL, NULL);
}

// #1398: a failed mDNS apply is retried from applinkLoop() after APPLINK_MDNS_RETRY_MS.
static void mdnsApplyFailed(const char *what)
{
    alLog(what);
    s_mdnsPlanValid = false;
    s_mdnsRetryAt = millis() + APPLINK_MDNS_RETRY_MS;
}

// _meshcom._tcp on APPLINK_PORT whenever the node has a network, TXT "al" = App Link state (#1398). Idempotent;
// the web server's MDNS.begin()/end() drop every service, so web_functions.cpp calls this after both.
void applinkMdnsRefresh()
{
    AlMdnsPlan plan = currentMdnsPlan();
    char av[8];
    snprintf(av, sizeof(av), "%s", alMdnsStateText(plan.al));
    // Service already registered: only (re)write "al" in place, so browsers never see the service go away and
    // come back (bench 2026-12-10: --passwd and --applink off caused Rmv/Add with an unchanged "al"). If the web
    // server's MDNS.begin()/end() dropped the service, the update fails and the full path below re-registers it.
    if (s_mdnsPlanValid && s_mdnsPlan.advertise && plan.advertise &&
        mdns_service_txt_item_set("_meshcom", "_tcp", "al", av) == ESP_OK)
    {
        s_mdnsPlan = plan;
        return;
    }
    // Drop a registered service first (idempotent: never a duplicate). ESP_ERR_INVALID_STATE = mDNS is
    // not running (mdns_service_exists() would dereference a NULL server in that state).
    esp_err_t e = mdns_service_remove("_meshcom", "_tcp");
    bool up = e != ESP_ERR_INVALID_STATE;
    if (plan.advertise)
    {
        if (!up)
        {
            if (!MDNS.begin(meshcom_settings.node_call))
            {
                mdnsApplyFailed("mDNS start failed");
                return;
            }
            s_mdnsOwned = true;
        }
        char fw[16];
        char hw[24];
        snprintf(fw, sizeof(fw), "%s%s", SOURCE_VERSION, SOURCE_VERSION_SUB);
        alHwLabel(nbrHardwareName(BOARD_HARDWARE), BOARD_HARDWARE, hw, sizeof(hw));
        char svc[] = "meshcom", proto[] = "tcp";
        char kc[] = "call", kf[] = "fw", kh[] = "hw", ka[] = "al";
        if (!MDNS.addService(svc, proto, APPLINK_PORT))
        {
            mdnsApplyFailed("mDNS addService failed");
            return;
        }
        MDNS.addServiceTxt(svc, proto, kc, meshcom_settings.node_call);
        MDNS.addServiceTxt(svc, proto, kf, fw);
        MDNS.addServiceTxt(svc, proto, kh, hw);
        MDNS.addServiceTxt(svc, proto, ka, av);
        s_mdnsPlan = plan;
        s_mdnsPlanValid = true;
        return;
    }
    s_mdnsPlan = plan;
    s_mdnsPlanValid = true;
    if (s_mdnsOwned)
    {
        if (!bweb_server_running)
            MDNS.end();
        s_mdnsOwned = false;
    }
}

bool applinkSessionUp()
{
    return s_mem && s_sessionIdx >= 0 && s_fd[s_sessionIdx] >= 0 && alConnAuthed(&s_mem->conn[s_sessionIdx]);
}

BlePhoneSend applinkSendFrameSeq(const uint8_t *buf, uint16_t len, uint32_t seq)
{
    if (!applinkSessionUp())
        return BLE_SEND_DOWN;
    return alConnSendFrameSeq(&s_mem->conn[s_sessionIdx], buf, len, seq, millis());
}

BlePhoneSend applinkSendFrame(const uint8_t *buf, uint16_t len)
{
    return applinkSendFrameSeq(buf, len, 0);
}

size_t applinkStatus(char *out, size_t out_size)
{
    if (!out || out_size == 0)
        return 0;
    int n;
    if (!bAPPLINK)
        n = snprintf(out, out_size, "AppLink off");
    else if (s_pw[0] == 0)
        n = snprintf(out, out_size, "AppLink on, stopped: no password");
    else if (!networkUp() || s_listen_fd < 0)
        n = snprintf(out, out_size, s_mem || !networkUp() ? "AppLink on, waiting for network" : "AppLink on, no memory");
    else if (applinkSessionUp())
    {
        const AlConn *c = &s_mem->conn[s_sessionIdx];
        n = snprintf(out, out_size,
                     "AppLink on :%d session %s up %lus in %lu out %lu busy %lu authfail %lu",
                     APPLINK_PORT, s_ip[s_sessionIdx],
                     (unsigned long)((millis() - s_authedAt[s_sessionIdx]) / 1000),
                     (unsigned long)c->st.frames_in, (unsigned long)c->st.frames_out,
                     (unsigned long)c->st.busy, (unsigned long)c->st.auth_fail);
    }
    else
        n = snprintf(out, out_size, "AppLink on :%d no session", APPLINK_PORT);
    if (n < 0)
        n = 0;
    if ((size_t)n >= out_size)
        n = (int)out_size - 1;
    return (size_t)n;
}

#endif
