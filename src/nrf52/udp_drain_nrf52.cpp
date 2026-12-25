#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // Ethernet only; host twins do not define NRF52_SERIES
#include <SPI.h>
#include <RAK13800_W5100S.h>
#include <Arduino.h>
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <debugconf.h>
#include <nrf_eth.h>
#include "udp_drain.h"
#include <mesh_log.h>

// nRF52 side of the UDP-out drain; the common part is udp_drain.cpp.

extern NrfETH neth;

static void logPending()
{
    if(bDisplayCont)
        mlog('D', "udp.state unread=%u busy=%i", (unsigned)bf_unread(&udpOutRing), neth.udp_is_busy);
}

static bool sendFrame(uint8_t *frame, uint16_t len)
{
    // DR-24: the one result NrfETH::sendUDP() gives (write + endPacket).
    return neth.sendUDP(frame, len);
}

static void sendFailed(uint16_t len)
{
    mlog('W', "udp.fail why=send len=%i", len);

    DEBUG_MSG("ERROR", "Sending UDP Packet failed!");
}

static void tooManyErrors()
{
    // avoid TX and UDP
    neth.hasIPaddress = false;

    mlog('W', "udp.fail what=dhcp why=tx_limit");

    neth.resetDHCP();
}

/**@brief UDP tx Routine
 */
void sendUDP()
{
    // DR-21: do not drain while the gateway server address is unresolved, the
    // counterpart of ESP32's node_hostip == 0. ESP32's other preconditions do
    // not port: hasIPaddress is the sole caller's gate and nRF52 has no AP mode.
    if((uint32_t)neth.udp_dest_addr == 0)
        return;

    static const UdpDrainPort port = { logPending, sendFrame, tooManyErrors, sendFailed };
    udpDrainOne(port, neth.udp_is_busy);
}
#endif
