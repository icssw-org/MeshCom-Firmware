#pragma once

// UDP-out ring drain: sends one frame of udpOutRing to the server per call.
//
// The logic is in udp_drain.cpp, once. The platform files (esp32/
// udp_drain_esp32.cpp, nrf52/udp_drain_nrf52.cpp) keep their entry points,
// preconditions, socket calls and error reactions, and hand the last three in
// as a UdpDrainPort. Both compile on a host and are tested together by
// test_udp_send_twin.
// A third port is the gateway over the phone (src/phone_gw.cpp): its send() hands
// the datagram to the splitter, and it is drained only while that is idle.

#include <stdint.h>
#include "configuration_global.h"   // UDP_TX_BUF_SIZE

#define UDP_DATA_HDR_LEN 36   // "DATA" + id + call + version + rssi + snr + "03", see addNodeData()
#define UDP_UPLOAD_MAX (UDP_DATA_HDR_LEN + UDP_TX_BUF_SIZE)

struct UdpDrainPort
{
    // Called when a frame is waiting, before the busy check. May be nullptr.
    void (*pending)(void);
    // Puts the frame on the wire; false = the send failed.
    bool (*send)(uint8_t *frame, uint16_t len);
    // MAX_ERR_UDP_TX consecutive failures; the counter is already back at 0.
    void (*tooManyErrors)(void);
    // Log of one failed send.
    void (*sendFailed)(uint16_t len);
};

void udpDrainOne(const UdpDrainPort &port, bool busy);

void sendMeshComUDP(void);   // ESP32
void sendUDP(void);          // nRF52
