#ifndef _UDP_FUNCTIONS_H_
#define _UDP_FUNCTIONS_H_

#include <loop_functions.h>
#include <loop_functions_extern.h>

// WIFI functions
bool startNetwork();
uint16_t udpGwDestPort();   // UDP destination port of the gateway server (1990, or the lab :port)
bool doWiFiConnect();
String udpUpdateTimeClient();
String udpGetTimeClient();
String udpGetDateClient();

// WIFI checks
bool checkWifiPing();

#if defined(ESP32)
// TM-34: event-driven bring-up, watchdog, DNS and instrumentation (udp_functions.cpp)
bool wifiHarvestGotIp();     // apply a driver-side got_ip (startMeshComUDP); true when UDP is ready
bool wifiTrulyOffline();     // 5-min path may cycle the radio only when this is true
void wifiRequestRestart();   // force the next 5-min evaluation to restart (resetMeshComUDP)
void wifiRadioOff();         // WIFI-OFF-01: radio off, bring-up state cleared (--wifi off)
void wifiDnsPoll();          // apply resolved server/NTP addresses
// ESP32 only: re-resolve the server name on heartbeat timeout (rate-limited, QA-STAB-02)
void wifiDnsRefreshServer();
void wifiDnsRetryNtp();      // look the time server up again if the last lookup failed
void wifiLinkHeartbeat();    // [WIFI];link every 60 s
void wifiStat();             // --wifistat
void wifiDrop();             // --wifidrop

// TM-31: UDP path instrument (fork-only)
extern bool bUDPLOG;         // --udplog on/off, one line per datagram
void udpPrintStat();         // --udpstat
void udpCountTx(bool ok);
#endif

// MeshCom UDP functions
void getMeshComUDP();
// The frame handler handleUdpFrame() (src/udp_frame.cpp) is declared in udp_frame_platform.h.
// DR-20: it returns 1 on a too-many-zeros datagram and resets nothing itself; its caller,
// getMeshComUDP(), resets the UDP socket on 1.
// C2 carve-out (DRY unification U2): the socket primitives of the UDP-out
// ring drain, paired with udpWriteRaw_nrf52()/udpEndRaw_nrf52() in
// nrf52/nrf_eth.h. Replaceable by a recording sink in a native test.
bool udpBeginRaw_esp32();
bool udpWriteRaw_esp32(const uint8_t *buf, uint16_t len);
bool udpEndRaw_esp32();

// sendMeshComUDP() moved to esp32/udp_drain_esp32.cpp (U2 carve)
#include "udp_drain.h"
void startMeshComUDP();
void sendMeshComHeartbeat();
void resetMeshComUDP();
void udpReopenOnNewPort();   // NAT reconnect: reopen the UDP socket on a new local port (gateway_service_esp32.cpp)

#if defined(ESP32)
// TM-45: getMeshComUDP() (and the NTP-reply harvest it does as a side
// effect) only runs from the bGATEWAY-on branch in esp32_main.cpp. Call
// this instead from the bGATEWAY-off branch, so a non-gateway node's own
// NTP replies still get read off the socket.
void ntpHarvestUDP();
#endif

void addNodeData(uint8_t msg_buffer[300], uint16_t size, int16_t rssi, int8_t snr);
void addUdpOutBuffer(uint8_t *buffer, uint16_t len); // function adds outgoing udp messages in the udp_out_ringbuffer
void sendKEEP();
void storTick();   // SNF-GW W3: STOR announce, no-op unless --stor on and gateway
void udpHoldEnsure(uint32_t now);   // gateway tick: lazy heap attach of the outage hold (no-op when UDP_HOLD_BYTES == 0)
void udpHoldBenchCommand(const char *args);   // --udphold (INSTRUMENT builds only; src/udp_hold_bench.cpp)

#endif
