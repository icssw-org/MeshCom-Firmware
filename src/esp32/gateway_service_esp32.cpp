#include "loop_functions.h"
#include "mesh_log.h"
#include "loop_functions_extern.h"
#include "gateway_service.h"
#include "udp_functions.h"
#include "extudp_functions.h"
#include "printfdeb_functions.h"
#include "instrument.h"
#include "udp_hold.h"
#include "gw_port_rotate.h"
#include "gw_link_status.h"   // gwLinkRxCount()
#include "gw_reg_runtime.h"   // gwRegBlocked()
#include "test_inject.h"      // --inject portrot
#include "phone_gw.h"         // the relay over the phone replaces the own way while it runs
#include <WiFi.h>
#include <IPAddress.h>

// C4 carve-out of the gateway service block out of esp32_main.cpp; see
// gateway_service.h for why it is carved but not unified. Moved unchanged.

extern bool hb_warn_logged;
extern unsigned long last_upd_timer;
extern IPAddress node_hostip;   // udp_functions.cpp: the server address

void gatewayService_esp32(void)
{
////////////////////////////////////////////////
// WIFI Gateway functions
// Outage hold store: heap, attached on the first pass with the gateway on, also before the
// first IP address (msgstore_glue.cpp holds text on a gateway without one).
if(bGATEWAY)
    udpHoldEnsure(millis());

// NAT reconnect: 3 min without a server frame -> reopen the socket on a new local port. Runs
// on every pass, also without an IP address (eligible=false), so the timer starts again at
// link-up and does not depend on a first server reply (last_upd_timer > 0 below).
{
    static GwPortRotate s_rot = {};
    const bool linkUp = bGATEWAY && meshcom_settings.node_hasIPaddress;
    const bool eligible = linkUp && WiFi.status() == WL_CONNECTED && (uint32_t)node_hostip != 0 && !gwRegBlocked() && phoneGwOwnWay();
    const bool inj = linkUp && test_inject_portrot_take();
    if(gwPortRotateTick(s_rot, eligible, gwLinkRxCount(), millis()) || inj)
        udpReopenOnNewPort();
}

if(bGATEWAY && meshcom_settings.node_hasIPaddress && phoneGwOwnWay())
{
    // the hold saw the relay's stamp last: the own stamp is no sign of life just because it differs
    if(phoneGwOwnWayResumed())
    {
        // the server had no chance to answer here meanwhile: the watchdog below starts over
        if(last_upd_timer > 0)
            last_upd_timer = millis();
        hb_warn_logged = false;
        udpHoldNoteSynthetic((uint32_t)last_upd_timer);
    }

    { INSTR_SECTION("udp"); getMeshComUDP(); sendMeshComUDP(); }

    // Outage hold: a change of last_upd_timer is the server's sign of life. Read it
    // here, before the watchdog below rewrites it (those writes carry no server frame).
    udpHoldTick((uint32_t)last_upd_timer, millis());
    const unsigned long hold_timer_before = last_upd_timer;

    // heartbeat
    if ((uint32_t)(millis() - hb_timer) >= (HEARTBEAT_INTERVAL * 1000))
    {
        sendMeshComHeartbeat();
        hb_timer = millis();

        if (last_upd_timer > 0)
        {
            unsigned long hb_age = millis() - last_upd_timer;


            // Stage 1: diagnostic warning at 35s
            if (hb_age > (HB_WARN_TIME * 1000) && !hb_warn_logged)
            {
                bool wifi_ok = (WiFi.status() == WL_CONNECTED);
                mlog('W', "udp.fail why=server_silent age_s=%lu link=%s", (unsigned long)(hb_age / 1000), wifi_ok ? "CONNECTED" : "NOT_CONNECTED");
                hb_warn_logged = true;

                // WiFi actually down → reset immediately, don't wait
                if (!wifi_ok)
                {
                    mlog('W', "udp.fail why=no_wifi");
                    resetMeshComUDP();
                    last_upd_timer = millis();
                    hb_warn_logged = false;
                }
            }

            // Stage 2: timeout at 65s
            if (hb_age > (MAX_HB_RX_TIME * 1000))
            {
                bool wifi_ok = (WiFi.status() == WL_CONNECTED);

                if (!wifi_ok)
                {
                    mlog('W', "udp.fail why=no_wifi what=heartbeat age_s=%lu", (unsigned long)(hb_age / 1000));
                    resetMeshComUDP();
                }
                else
                {
                    mlog('W', "udp.fail why=server_silent link=up age_s=%lu", (unsigned long)(hb_age / 1000));
                    // QA-STAB-02: the server address may have changed (ESP32 only,
                    // nRF52 has no DNS resolver)
                    wifiDnsRefreshServer();
                }

                last_upd_timer = millis();
                hb_warn_logged = false;
            }
        }
    }

    if (last_upd_timer != hold_timer_before)
        udpHoldNoteSynthetic((uint32_t)last_upd_timer);   // watchdog rewrite, not a server frame

    meshcom_settings.node_last_upd_timer = hb_timer;

}
else if(meshcom_settings.node_hasIPaddress)
{
    // TM-45: bGATEWAY is off, so the block above never runs and never
    // reads the socket -- do only the NTP-reply harvest instead, not
    // the full gateway receive path (no double read: exactly one of
    // the two branches runs per loop pass).
    INSTR_SECTION("udp");
    if(bGATEWAY)
        getMeshComUDP();   // relay over the phone: the own way only listens
    else
        ntpHarvestUDP();
}
}
