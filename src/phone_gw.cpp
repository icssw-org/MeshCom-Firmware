// phone_gw.cpp -- glue of the gateway over the phone: inputs for the state machine, the queue to the splitter, the
// one-frame Bluetooth slot and the way back into handleUdpFrame(). Logic: phone_gw_core.h.
#include "phone_gw.h"

#if HAS_PHONE_GW

#include <Arduino.h>
#include <stdlib.h>

#include <mesh_log.h>
#include <printfdeb_functions.h>

#include "byte_fifo.h"
#include "gw_link_status.h"
#include "gw_reg_runtime.h"
#include "gw_servers.h"
#include "hw_random.h"
#include "loop_functions.h"
#include "udp_drain.h"
#include "udp_frame_platform.h"   // handleUdpFrame()
#include "udp_functions.h"        // sendKEEP(), storTick()
#include "udp_hold.h"

extern bool g_ble_uart_is_connected;

#if PGW_HAS_OWN_WAY
#include "ntp_async.h"
extern NtpAsync timeClient;
#define PGW_NTP_PUMP_MS 15000u   // name lookup, request, two repeats
#endif
#if defined(NRF52_SERIES) && HAS_NRF_ETH
#error "the time server request of phoneGwLoop() has no SPI guard for the W5100S yet, and the RAK4631 has no flash for it"
#endif

static_assert(PGW_UP_MAX == UDP_UPLOAD_MAX, "the splitter must take the longest upload");
static_assert(PGW_DOWN_MAX == UDP_TX_BUF_SIZE, "handleUdpFrame() reads a slab of UDP_TX_BUF_SIZE");

#define PGW_CTRL_MAX (7 + PGW_NAME_MAX)

// Everything the feature holds, allocated when both switches are on for the first time and kept.
struct PhoneGw
{
    PgwState st;
    PgwSplitter up;
    PgwJoiner down;
    PgwRate rate;
    BlePhoneSlot slot;
    uint8_t ctrl[PGW_CTRL_MAX];   // OPEN or CLOSE waiting for the slot, ahead of UP
    uint8_t ctrlLen;
    char host[PGW_NAME_MAX + 1];
    bool wasUp;        // the relay had the way at the last pass
    bool resumed;      // the own way has it back, not yet seen by the gateway service
    uint32_t stateSeen;   // last STATE in the log
    uint32_t ntpPumpSince;   // 0 = no request running
};

static PhoneGw *s_gw = nullptr;
static int s_provenCode = 0;      // the code this session proved, 0 = none
static bool s_noMemLogged = false;

static bool provenNow()
{
    return s_provenCode != 0 && s_provenCode == meshcom_settings.bt_code;
}

static bool bleSession()
{
    return isPhoneReady == 1 && phoneLinkOwnedBy(&g_phoneLink, PL_BLE) && g_ble_uart_is_connected;
}

// Nothing of the old OPEN survives: parts on both sides, the frame in the slot.
static void discardParts()
{
    // a text of an unfinished datagram counts as sent in the outage hold: have it sent again
    if (pgwSplitBusy(&s_gw->up) || (s_gw->slot.len != 0 && s_gw->slot.buf[2] == PGW_OP_UP))
        udpHoldMarkUnsent();
    pgwSplitReset(&s_gw->up);
    pgwJoinReset(&s_gw->down);
    blePhoneSlotClear(&s_gw->slot);
    s_gw->ctrlLen = 0;
}

static bool splitterSend(uint8_t *frame, uint16_t len)
{
    if (!pgwSplitStart(&s_gw->up, frame, len, phoneBleMtu()))
        mlog('W', "gw.fail why=phone_split len=%u", (unsigned)len);
    return true;   // taken or unusable: one try, like a UDP send
}

static void splitterNever() {}
static void splitterFailed(uint16_t len) { (void)len; }

static const UdpDrainPort s_port = {nullptr, splitterSend, splitterNever, splitterFailed};

// Name and port of the server, chosen as for the own way but without an own address (the phone is on the internet).
static uint16_t resolveServer()
{
    static const uint8_t noIp[4] = {0, 0, 0, 0};
    GwTarget t;
    if (!gwResolveNode(meshcom_settings.node_gwsrv, (uint8_t)meshcom_settings.node_hamnet_only, noIp,
                       meshcom_settings.node_ownntp, true, &t, meshcom_settings.node_gwlab))
        return 0;
    if (t.srv_host != nullptr)
        snprintf(s_gw->host, sizeof(s_gw->host), "%s", t.srv_host);
    else
        snprintf(s_gw->host, sizeof(s_gw->host), "%u.%u.%u.%u", t.srv_ip[0], t.srv_ip[1], t.srv_ip[2], t.srv_ip[3]);
    return t.srv_port;
}

static bool ensure()
{
    if (s_gw != nullptr)
        return true;
    s_gw = (PhoneGw *)calloc(1, sizeof(PhoneGw));
    if (s_gw == nullptr)
    {
        if (!s_noMemLogged)
            mlog('E', "gw.fail why=phone_no_memory");
        s_noMemLogged = true;
        return false;
    }
    uint8_t seed = 0;
    if (!mcRandomFill(&seed, 1))
        seed = (uint8_t)micros();
    pgwInit(&s_gw->st, seed);
    blePhoneSlotInit(&s_gw->slot);
    pgwRateReset(&s_gw->rate, millis());
    return true;
}

// The hold compares one stamp: a change of the way changes the stamp, and that is no sign of life.
static void noteWay()
{
    const bool up = pgwMaySendUp(&s_gw->st);
    if (up == s_gw->wasUp)
        return;
    s_gw->wasUp = up;
    s_gw->resumed = !up;
    if (up)
    {
        udpHoldNoteSynthetic(gwLinkPhoneRxCount());
        udpHoldMarkUnsent();   // what the own way sent last may have gone nowhere; the server drops a repeat
    }
}

static void apply(const PgwOutputs &o)
{
    if (o.sendClose)
    {
        discardParts();
        s_gw->ctrlLen = (uint8_t)pgwEncodeClose(s_gw->ctrl, s_gw->st.session, o.closeReason);
        mlog('I', "gw.state way=phone op=close session=%u reason=%u", (unsigned)s_gw->st.session, (unsigned)o.closeReason);
    }
    if (o.flushQueue)
    {
        if (!bf_empty(&udpOutRing))
            udpHoldMarkUnsent();   // texts among them come from the outage hold
        bf_reset(&udpOutRing);   // no old position goes out late
    }
    if (o.sendOpen)
    {
        discardParts();
        const uint16_t port = resolveServer();
        s_gw->ctrlLen = port ? (uint8_t)pgwEncodeOpen(s_gw->ctrl, s_gw->st.session, port, s_gw->host) : 0;
        if (s_gw->ctrlLen == 0)
            mlog('W', "gw.fail why=phone_server");
        else
            mlog('I', "gw.state way=phone op=open session=%u host=%s:%u", (unsigned)s_gw->st.session, s_gw->host, (unsigned)port);
    }
#if PGW_HAS_OWN_WAY
    if (o.askNtp)
    {
#if defined(ESP32)
        wifiDnsRetryNtp();   // a lookup that failed at boot is not repeated by anybody else
#endif
        timeClient.requestNow();
        s_gw->ntpPumpSince = millis() | 1u;
    }
#endif
    if (o.sendKeep)
    {
        sendKEEP();
        storTick();
    }
}

static void fillSlot()
{
    if (s_gw->slot.len != 0 || !bleSession())
        return;
    if (s_gw->ctrlLen != 0)
    {
        blePhoneSlotPutGw(&s_gw->slot, s_gw->ctrl, s_gw->ctrlLen);
        s_gw->ctrlLen = 0;
        return;
    }
    if (!pgwMaySendUp(&s_gw->st))
        return;
    // the next datagram leaves udpOutRing only when the last one is with Bluetooth
    if (!pgwSplitBusy(&s_gw->up))
        udpDrainOne(s_port, false);
    uint8_t frame[PHONE_GW_MAX];
    const size_t n = pgwSplitFrame(&s_gw->up, s_gw->st.session, frame);
    if (n != 0 && blePhoneSlotPutGw(&s_gw->slot, frame, n))
        pgwSplitAdvance(&s_gw->up);
}

void phoneGwLoop()
{
    if (s_gw == nullptr && !(bGATEWAY && meshcom_settings.node_gwphone && ensure()))
        return;

    const uint32_t now = millis();
#if PGW_HAS_OWN_WAY
    if (s_gw->ntpPumpSince != 0)
    {
        // the loops pump the time client only while they need the time themselves
        timeClient.loop();
        if ((uint32_t)(now - s_gw->ntpPumpSince) >= PGW_NTP_PUMP_MS && !timeClient.isPending())
            s_gw->ntpPumpSince = 0;
    }
#else
    if (bGATEWAY)
        udpHoldEnsure(now);   // the gateway service does it on boards with an own way
#endif

    PgwInputs in;
    in.now = now;
    in.gwOn = bGATEWAY;
    in.swOn = meshcom_settings.node_gwphone;
    in.codeSet = meshcom_settings.bt_code > 0 && meshcom_settings.bt_code <= 999999;
    in.proven = provenNow();
    in.ble = bleSession();
    in.regBlocked = gwRegBlocked();
#if PGW_HAS_OWN_WAY
    in.ownAddr = meshcom_settings.node_hasIPaddress && !bWIFIAP;   // the own access point is no way out
#else
    in.ownAddr = false;
#endif
    in.mtu = in.ble ? phoneBleMtu() : 0;
    in.ownRx = gwLinkRxCount();
    in.relayRx = gwLinkPhoneRxCount();
#if PGW_HAS_OWN_WAY
    in.ntpRx = timeClient.replyCount();
#else
    in.ntpRx = 0;
#endif

    PgwOutputs o;
    pgwTick(&s_gw->st, in, &o);
    noteWay();
    apply(o);
    pgwJoinTick(&s_gw->down, now);
    gwLinkPhoneWay(pgwMaySendUp(&s_gw->st), s_gw->host);

    // Outage hold: while the relay runs, its frames are the sign of life (the own way does not tick then).
    if (!PGW_HAS_OWN_WAY || !pgwOwnMayKeep(&s_gw->st))
        udpHoldTick(gwLinkPhoneRxCount(), now, pgwMaySendUp(&s_gw->st));

    fillSlot();
}

bool phoneGwOpen() { return s_gw != nullptr && pgwMaySendUp(&s_gw->st); }
bool phoneGwOwnWay() { return s_gw == nullptr || pgwOwnMayKeep(&s_gw->st); }

bool phoneGwOwnWayResumed()
{
    if (s_gw == nullptr || !s_gw->resumed || !pgwOwnMayKeep(&s_gw->st))
        return false;
    s_gw->resumed = false;
    return true;
}

static void resetRelay(bool tellApp)
{
    if (s_gw == nullptr)
        return;
    const bool active = pgwActive(&s_gw->st);
    pgwReset(&s_gw->st);
    noteWay();
    discardParts();
    gwLinkPhoneWay(false, nullptr);
    if (active && tellApp)
        s_gw->ctrlLen = (uint8_t)pgwEncodeClose(s_gw->ctrl, s_gw->st.session, PGW_CLOSE_RESET);
}

void phoneGwSessionStart(int provenCode)
{
    s_provenCode = provenCode;
    resetRelay(true);
}

void phoneGwSessionEnd()
{
    s_provenCode = 0;
    resetRelay(false);
}

// The next tick closes a running relay; the proof comes back with the next login only.
void phoneGwCodeChanged() { s_provenCode = 0; }

void phoneGwFrameIn(const uint8_t *buf, size_t len, PhoneLinkOwner src)
{
    if (s_gw == nullptr || src != PL_BLE || !bleSession() || !provenNow())
        return;
    PgwIn in;
    if (!pgwDecode(buf, len, &in))
        return;
    switch (in.op)
    {
    case PGW_OP_HELLO:
        pgwOnHello(&s_gw->st);
        break;
    case PGW_OP_BYE:
        pgwOnBye(&s_gw->st);
        break;
    case PGW_OP_STATE:
        if (pgwOnState(&s_gw->st, in.session, in.state, millis()))
        {
            noteWay();
            gwLinkPhoneWay(pgwMaySendUp(&s_gw->st), s_gw->host);
            // log a change only: the app may send as many as it likes
            const uint32_t seen = 0x10000u | ((uint32_t)in.session << 8) | in.state;
            if (seen != s_gw->stateSeen)
                mlog('I', "gw.state way=phone op=state code=%u ip=%u.%u.%u.%u", (unsigned)in.state,
                     in.ip[0], in.ip[1], in.ip[2], in.ip[3]);
            s_gw->stateSeen = seen;
        }
        break;
    case PGW_OP_DOWN:
    {
        if (!pgwMaySendUp(&s_gw->st) || in.session != s_gw->st.session)
            return;
        const size_t n = pgwJoinFeed(&s_gw->down, in.number, in.part, in.data, in.dlen, millis());
        if (n == 0 || !pgwRateAllow(&s_gw->rate, millis()))
            return;
        // a rejected datagram is only dropped: nothing of the own network is reset (return value ignored)
        handleUdpFrame(s_gw->down.buf, (int)n, IPAddress(0, 0, 0, 0), true);
        break;
    }
    default:
        break;
    }
}

BlePhoneDrain phoneGwWindow(BlePhoneSinkFn sink, void *ctx, uint16_t mtu, bool ringHasFrame)
{
    if (s_gw == nullptr || !blePhoneSlotTurn(&s_gw->slot, ringHasFrame))
        return BLE_DRAIN_EMPTY;
    const bool isOpen = s_gw->slot.buf[2] == PGW_OP_OPEN;
    const BlePhoneDrain r = blePhoneSlotDrain(&s_gw->slot, sink, ctx, mtu);
    if (r == BLE_DRAIN_SENT && isOpen)
        pgwOpenTaken(&s_gw->st, millis());   // the 10 s for STATE start here
    return r;
}

void phoneGwRingSent()
{
    if (s_gw != nullptr)
        blePhoneSlotRingSent(&s_gw->slot);
}

void phoneGwRingRefused()
{
    if (s_gw != nullptr)
        blePhoneSlotRingRefused(&s_gw->slot);
}

bool phoneGwOutPending() { return s_gw != nullptr && s_gw->slot.len != 0; }

uint32_t phoneGwPaceMs(uint32_t normalMs)
{
    return (phoneGwOutPending() && s_gw->slot.lastOk) ? 0 : normalMs;
}

void phoneGwStatusText(char *out, size_t n)
{
    const char *sw = meshcom_settings.node_gwphone ? "on" : "off";
    if (s_gw == nullptr)
    {
        snprintf(out, n, "%s, relay closed", sw);
        return;
    }
    static const char *const phase[] = {"closed", "waiting for the app", "refused by the app", "open"};
    snprintf(out, n, "%s, relay %s, dropped down %lu rate %lu", sw, phase[s_gw->st.phase],
             (unsigned long)s_gw->down.dropped, (unsigned long)s_gw->rate.dropped);
}

#endif // HAS_PHONE_GW
