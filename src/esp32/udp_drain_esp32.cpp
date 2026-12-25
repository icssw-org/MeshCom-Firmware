#include <Arduino.h>
#include <mesh_log.h>
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <udp_functions.h>
#include "udp_drain.h"

// ESP32 side of the UDP-out drain; the common part is udp_drain.cpp.

// State defined file-scope in udp_functions.cpp, not declared in a header; a
// native test TU provides its own definitions.
extern bool hasIPaddress;
extern IPAddress node_hostip;
extern bool udp_is_busy;

static bool sendFrame(uint8_t *frame, uint16_t len)
{
    udpBeginRaw_esp32();

    // DR-24: the real send result is udpEndRaw_esp32()'s (endPacket());
    // WiFiUDP::write() only buffers and cannot fail for a non-empty frame.
    udpWriteRaw_esp32(frame, len);

    bool tx_ok = udpEndRaw_esp32();
    udpCountTx(tx_ok);            // TM-31 instrument
    if(bUDPLOG)
        mlog('D', "udp.tx ip=%s port=%u len=%u ok=%d",
             node_hostip.toString().c_str(), (unsigned)udpGwDestPort(),
             (unsigned)len, tx_ok ? 1 : 0);
    return tx_ok;
}

static void sendFailed(uint16_t len)
{
    (void)len;
    if(bDisplayCont)
        mlog('W', "udp.fail why=send");
}

static void tooManyErrors()
{
    mlog('E', "udp.fail what=udp why=tx_limit n=%d", (int)MAX_ERR_UDP_TX);

    // avoid TX and UDP
    hasIPaddress = false;
    meshcom_settings.node_hasIPaddress = hasIPaddress;

    resetMeshComUDP();
}

/**@brief UDP tx Routine
 */
void sendMeshComUDP()
{
    if(bWIFIAP)
      return;

    if(!hasIPaddress)
      return;

    if((uint32_t)node_hostip == 0)   // F6: server address not resolved yet
      return;

    static const UdpDrainPort port = { nullptr, sendFrame, tooManyErrors, sendFailed };
    udpDrainOne(port, udp_is_busy);
}
