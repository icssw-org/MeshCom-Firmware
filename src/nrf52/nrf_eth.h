//RAK13800 Ethernet Shield
#pragma once
#include <configuration.h>
#include <string.h>
#include "meshcom_settings.h"

// Set per nRF52 env in variants/<env>/platformio.ini; an env that forgets it must not
// silently build without Ethernet.
#ifndef HAS_NRF_ETH
#error "HAS_NRF_ETH not set: add -D HAS_NRF_ETH=1 (RAK13800) or =0 to the env build_flags"
#endif

// ETH-05: the one definition of "static IP configured" (own IP, mask and gateway
// set). A static node stays static: no recovery path may fall back to DHCP.
inline bool ethIsStaticConfigured()
{
  return strlen(meshcom_settings.node_ownip) > 6 && strlen(meshcom_settings.node_ownms) > 6 && strlen(meshcom_settings.node_owngw) > 6;
}

#if !HAS_NRF_ETH
// HAS_NRF_ETH=0 (heltec_t114, t_echo): the W5100S stack, gateway service,
// web GUI and extudp are not built in. Only the two flags the main loop
// reads stay, both permanently false.
#define NRF52_NO_ETH
#define NRF52_NO_ETH_MSG "no ethernet in this build\n"

class NrfETH {
    public:
    bool hasIPaddress = false;
    bool hasETHHardware = false;
};

#else

// TM-35 / N-20 instrumentation (parity with the ESP32 [WIFI] markers, see
// udp_functions.cpp): every blocking W5100S call reports itself as
// [ETH];stall;<site>;ms;N;task;X above ETH_STALL_MS, link/IP changes as
// [ETH];event;..., a 60-s [ETH];link heartbeat, --ethstat, --ethdrop.
void ethLinkPoll();          // once per loop: link up/down edge -> [ETH];event;link
void ethLinkHeartbeat();     // [ETH];link every 60 s
void ethStat();              // --ethstat
void ethDrop(bool forceHwReset = false);   // --ethdrop [hw]: recovery path, timed; hw forces the W5100S reset path (ETH-06)

// The frame handler (handleUdpFrame(), src/udp_frame.cpp, declared in
// udp_frame_platform.h) is shared with ESP32; this class only calls it.

// C2 carve-out (DRY unification U2): the socket primitives of the datagram
// write, paired with udpWriteRaw_esp32()/udpEndRaw_esp32() in udp_functions.h.
bool udpBeginRaw_nrf52();
bool udpWriteRaw_nrf52(const uint8_t *buf, uint16_t len);
bool udpEndRaw_nrf52();

class NrfETH {

    public:

    String getNodeIP();
    
    void initETH_HW();

    int startETH();

    int checkDHCP();

    int checkUDP();

    void startUDP();

    void startFIXUDP();

    // NAT reconnect (gw_port_rotate.h): local port of the server socket and of the time client
    // (they share one socket). 1337 after every boot, the value NtpAsync always rebound it to.
    uint16_t local_port = 1337;

    // Reopen the shared UDP socket on `port` (caller holds bSPI_ETH_Active). Logs [GW];port;..
    void reopenUDP(uint16_t port);

    // ETH-05: static node -> startFIXUDP(), else startUDP()
    void startServerLink();

    void initethfixIP();

    void initethDHCP();

    String udpUpdateTimeClient();
    String udpGetTimeClient();
    String udpGetDateClient();

    bool hasIPaddress = false;

    bool hasETHHardware = true;

    IPAddress remoteIP;
    
    bool hasETHlink();

    bool sendUDP(uint8_t buffer [UDP_TX_BUF_SIZE], uint16_t rx_buf_size);

    int getUDP();

    // TM-45: harvest-only substitute for getUDP(), for a bGATEWAY-off node.
    // Call this instead when nothing else is draining the socket this loop
    // pass, so a non-gateway node's own NTP replies still get read.
    void harvestNTP();

    void fillUDP_RING_BUFFER(uint8_t buffer [UDP_TX_BUF_SIZE], uint16_t rx_buf_size);

    uint8_t lora_tx_buffer_eth [UDP_TX_BUF_SIZE];

    void getMyMac();

    uint32_t _GW_ID = 0x99999999; // ID of our Node

    String _longname = "SNIFFER"; // our longanme, can be up to 20 chars ending with 0x00

    String shortname = "XXXXX";     //our shortname

    uint32_t _lat = 0;
    uint32_t _lon = 0;
    uint32_t _alt = 0;

    uint32_t _MSG_ID = 0x00000000; // ID for next MSG

    bool updateNTP();

    String getNtpTime();
    unsigned long getNtpEpoch();

    void setFlashfromNtpTime();

    IPAddress udp_dest_addr;

    unsigned long last_upd_timer = 0; // last time we got a HB
    bool had_initial_udp_conn = false;  // indicator that we had already a udp connection

    //reset DHCP
    int resetDHCP();

    //flag indicates busy UDP RX or TX to avoid collisions
    bool udp_is_busy = false;
};

#endif // HAS_NRF_ETH
