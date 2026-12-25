#if HAS_NRF_ETH   // W5100S Ethernet; not built when HAS_NRF_ETH=0
/**
   @brief  Sets up a UDP client to transmit the buffers we receive from Lora
**/

#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include <SPI.h>
#include "instrument.h"   // INSTRUMENT_ENABLED for the --srvip bench hook below
#include <RAK13800_W5100S.h> // Click to install library: http://librarymanager/All#RAK13800_W5100S
#include <Arduino.h>
#include <nrf_eth.h>
#include "udp_frame_platform.h"   // handleUdpFrame()
#include <debugconf.h>
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include "dedup_functions.h"
#include "pn_retry.h"
#include <command_functions.h>
#include <time_functions.h>
#include <lora_setchip.h>
#include <lora_functions.h>
#include <extudp_functions.h>
#include "applink.h"   // ETH-06: applinkChipReset()

#include "ntp_async.h"
#include "eth_dns.h"   // RAK-ETH-DNS-01: own DNS on static IP
#include <time.h>

#include "printfdeb_functions.h"

#include "via_functions.h"
#include "regex_functions.h"
#include "conf_frame.h"
#include "setlog_lines.h"
#include "gw_link_status.h"
#include "gw_servers.h"      // central gateway server table
#include "eth_recovery.h"   // ETH-04: F1 reopen-UDP / F2 W5100S hw reset decision
#include "udp_hold.h"      // udpHoldNoteSynthetic()

EthernetUDP Udp;

NtpAsync timeClient(Udp);   // TM-35: non-blocking, reply harvested in getUDP()

bool btimeClient = false;

// TM-38 follow-up / TM-39: the ESP32 side's bUDPLOG (udp_functions.cpp,
// --udplog on/off there) is declared inside "#if defined(ESP32)" in both
// udp_functions.cpp and udp_functions.h, so it does not exist as a symbol
// in the nRF52 build at all -- a plain "extern bool bUDPLOG;" here fails to
// link. Same name, same default, own definition; see the report for the
// 4-line nRF52 command-table hook that would let an operator flip it (no
// such command exists yet -- command_functions.cpp is not in this file set).
bool bUDPLOG = false;

// byte macaddr[] = {0xDE, 0xAD, 0xBE, 0xEF, 0xFE, 0xEC}; // Set the MAC address, do not repeat in a network.
uint8_t macaddr[6] = {0};

unsigned char inc_udp_buffer[UDP_TX_BUF_SIZE+5]; // Buffer to hold incoming packet.

String s_node_ip;
String s_node_hostip;

#if INSTRUMENT_ENABLED
// One free function so command_functions.cpp can re-apply the override without
// pulling nrf_eth.h (and the whole RAK13800 driver) into a file that every
// platform compiles.
void nrfEthRestartUDP();

// TM-31 bench hook, nRF52 definition. The ESP32 copy in udp_functions.cpp sits
// inside that file's `#ifdef ESP32` block -- the file compiles for nRF52 but
// the symbol does not, so it has to be defined here or the link fails with
// "undefined reference to bench_srvip" from both command_functions.cpp and
// startUDP(). Exactly one definition per build either way.
IPAddress bench_srvip = IPAddress(0, 0, 0, 0);
#endif
String strSource_call;

// ---- TM-35 / N-20 instrumentation ------------------------------------------
#if !defined(ETH_STALL_MS)
  #define ETH_STALL_MS 50
#endif

struct EthStall
{
  const char *site;
  uint32_t t0;
  EthStall(const char *s) : site(s), t0(millis()) {}
  ~EthStall()
  {
    uint32_t d = (uint32_t)(millis() - t0);
    if(d >= ETH_STALL_MS)
      Serial.printf("[ETH];stall;%s;ms;%lu;task;%s\n", site, (unsigned long)d, pcTaskGetName(NULL));
  }
};

static int      s_ethLinkState = -1;      // -1 unknown, 0 down, 1 up
static uint32_t s_ethLinkSinceMs = 0;     // last link edge
static uint32_t s_ethLinkDowns = 0;
static uint32_t s_ethGotIpCount = 0;
static uint32_t s_ethLastGotIpMs = 0;
static uint32_t s_ethDhcpRenews = 0;
static uint32_t s_ethDhcpFails = 0;
static uint32_t s_ethResets = 0;          // resetDHCP()/--ethdrop
static uint32_t s_ethUdpRx = 0;
static uint32_t s_ethUdpTxFail = 0;
static uint32_t s_ethUdpRxMaxMs = 0;
static uint32_t s_ethUdpTxMaxMs = 0;
extern NrfETH neth;

#include "gw_reg_runtime.h"

// ETH-04: Zustand fuer eth_recovery::decide(). s_leaseHeld = aktuelle Adresse kommt
// aus einem erfolgreichen DHCP; s_lastMaintainRc = letzter Ethernet.maintain()-Code
// != 0. s_reopenArmed/s_rxAtReopen: ein ReopenUdp lief und s_ethUdpRx zu diesem
// Zeitpunkt; kam bis zum naechsten Trigger kein UDP-RX, eskaliert decide() zu DHCP.
static eth_recovery::State s_recov{};
static bool s_leaseHeld = false;
static int  s_lastMaintainRc = 0;
static bool s_reopenArmed = false;
static uint32_t s_rxAtReopen = 0;
// ETH-05: welcher Reopen hat s_reopenArmed gesetzt (true = statischer Reopen). Ein
// Stall zaehlt nur fuer dieselbe Variante, damit ein static<->DHCP-Wechsel kein
// fremdes, veraltetes Armed-Flag erbt.
static bool s_reopenArmedStatic = false;

// Link-Zustand aus dem W5100S-Register (ein SPI-Lesen). Kante -> Ereignis.
void ethLinkPoll()
{
  if(!neth.hasETHHardware)
    return;
  static uint32_t s_last = 0;
  if(s_last != 0 && (uint32_t)(millis() - s_last) < 1000)
    return;
  s_last = millis();

  EthernetLinkStatus st;
  { EthStall x("link"); st = Ethernet.linkStatus(); }
  int up = (st == LinkOFF) ? 0 : 1;   // Unknown zaehlt wie bisher (hasETHlink) als up
  if(up != s_ethLinkState)
  {
    if(s_ethLinkState != -1 && up == 0)
    {
      s_ethLinkDowns++;
      s_reopenArmed = false;   // ETH-04: Zeit ohne Link ist kein Reopen-Stall (sonst DISCOVER direkt nach dem Flap)
    }
    s_ethLinkState = up;
    s_ethLinkSinceMs = millis();
    Serial.printf("[ETH];event;link;%s;ip;%d;ms;%lu\n", up ? "up" : "down", neth.hasIPaddress ? 1 : 0, (unsigned long)millis());
  }
}

static void ethLinkLog(const char *tag)
{
  unsigned long now = millis();
  IPAddress ip = Ethernet.localIP();
  Serial.printf("[ETH];%s;%s;link;%d;link_age_s;%lu;ip;%d.%d.%d.%d;dest;%s;hb_age_s;%lu;got_ip_n;%lu;downs;%lu;renews;%lu;renew_fail;%lu;resets;%lu;rx_n;%lu;rx_max_ms;%lu;tx_fail;%lu;tx_max_ms;%lu;ms;%lu\n",
    tag, neth.hasIPaddress ? "up" : "down", s_ethLinkState,
    (unsigned long)(s_ethLinkSinceMs ? (now - s_ethLinkSinceMs) / 1000 : 0),
    ip[0], ip[1], ip[2], ip[3], s_node_hostip.c_str(),
    (unsigned long)(neth.last_upd_timer ? (now - neth.last_upd_timer) / 1000 : 0),
    (unsigned long)s_ethGotIpCount, (unsigned long)s_ethLinkDowns,
    (unsigned long)s_ethDhcpRenews, (unsigned long)s_ethDhcpFails, (unsigned long)s_ethResets,
    (unsigned long)s_ethUdpRx, (unsigned long)s_ethUdpRxMaxMs,
    (unsigned long)s_ethUdpTxFail, (unsigned long)s_ethUdpTxMaxMs, now);
}

void ethLinkHeartbeat()
{
  if(!neth.hasETHHardware)
    return;
  static uint32_t s_last = 0;
  if(s_last != 0 && (uint32_t)(millis() - s_last) < 60000)
    return;
  s_last = millis();
  ethLinkLog("link");
}

void ethStat()
{
  ethLinkLog("stat");
  Serial.printf("[ETH];stat;hw;%d;hasip;%d;busy;%d;last_got_ip_ms;%lu;stall_ms;%d\n",
    neth.hasETHHardware ? 1 : 0, neth.hasIPaddress ? 1 : 0, neth.udp_is_busy ? 1 : 0,
    (unsigned long)s_ethLastGotIpMs, (int)ETH_STALL_MS);
}

// ETH-03 measurement (2026-09-17, docs/BACKLOG.md sec 3.8at): the fault is a
// false hasIPaddress=false clear while the W5100S is demonstrably still up
// (answers ARP/ICMP) -- --info and [ETH] both say "no IP" at the same
// instant the chip disagrees. Four sites clear the flag (:169 below,
// :281/:294 in initethDHCP(), :567 in resetDHCP()); this is the raw,
// unconditional marker fired at each one, carrying both sides of that
// disagreement in a single line: the decision value that drove the clear
// (a DHCP/startETH() return code, or -1 for the one unconditional site) and
// the chip's own linkStatus()/localIP() read at that exact instant.
//
// Raw Serial.printf, not printfdeb/DEBUG_MSG: the node under test runs with
// --setlog and bDEBUG both off, so a gated line would never have appeared
// here -- which is exactly why this bug needed a measurement pass instead of
// a grep through the existing log. Left unconditional in shipping images
// too, matching every other [ETH];event;.../[ETH];drop;... line already in
// this file (ethDrop() below, ethLinkPoll(), resetDHCP(), checkDHCP()), all
// of which are already always-on -- one more raw line at these four sites
// does not change that policy, it is consistent with it.
//
// site: a fixed id (169/281/294/567), not a live line number -- these match
// the site names docs/BACKLOG.md sec 3.8at already published for this bug
// before this instrumentation existed, and adding these markers moves every
// later line in the file, so a live line number would drift out of sync
// with the doc on the next edit. rc: startETH()'s return code at 281/294/567
// (2 = no ETH hardware, 1 = DHCP no answer), or -1 at 169 where there is no
// decision value to report. linkst: Ethernet.linkStatus() at this instant,
// raw EthernetLinkStatus enum value (0 Unknown, 1 LinkON, 2 LinkOFF) --
// the library's own numbering, not remapped, so it can be checked against
// RAK13800_W5100S.h directly. ip: Ethernet.localIP() at this instant.
//
// Measurement only, per the brief: no control-flow change, no guard, no
// retry added here -- a fix applied before this measurement would destroy
// the evidence the next capture needs.
//
// Counters: NOT extended for this pass. The existing s_ethResets/
// s_ethLinkDowns/s_ethGotIpCount/s_ethDhcpFails feed the 60-s
// [ETH];link;... heartbeat, but none of them increments at 169/281/294/567
// today, and folding a new counter into that heartbeat's fixed field list
// risks breaking whatever already parses it. Each [ETH];clear;site;... line
// below is already its own countable, greppable event carrying the site
// number, so a shared counter would be redundant with what these four lines
// already give the next capture.
static void ethClearLog(int site, int rc)
{
  Serial.printf("[ETH];clear;site;%d;rc;%d;linkst;%d;ip;%d.%d.%d.%d;ms;%lu\n",
                site, rc, (int)Ethernet.linkStatus(),
                Ethernet.localIP()[0], Ethernet.localIP()[1],
                Ethernet.localIP()[2], Ethernet.localIP()[3],
                (unsigned long)millis());
}

// Bench-/Feldhaken: der Wiederherstellungspfad der Firmware (resetDHCP), mit
// Zeit. Seit ETH-04 laeuft die Recovery-Entscheidung: ein gesunder Knoten oeffnet
// nur den UDP-Socket neu; ein zweites --ethdrop ohne UDP-RX dazwischen macht volles
// DHCP (ein reiner Webserver-Knoten zaehlt nie UDP-RX, dort also immer). Kein
// Kabel-Ereignis -- das kann nur der Operator ausloesen (N-20-Soak).
void ethDrop(bool forceHwReset)
{
  if(!neth.hasETHHardware)
  {
    Serial.println("[ETH];drop;err;no ETH hardware");
    return;
  }
  if(forceHwReset)
  {
    // ETH-06 bench hook (--ethdrop hw, INSTRUMENT builds): the state DB0AIS was in on 2026-11-14 -- two failed
    // DHCP attempts, no lease held, no reset in the last 5 min -- so eth_recovery::decide() takes the production
    // HwResetThenDhcp path (initETH_HW() with the EXTUDP/AppLink socket drops, then DHCP).
    s_leaseHeld = false;
    s_recov.dhcp_fail_streak = eth_recovery::kHwResetAfterFails;
    s_recov.hw_reset_done = false;
    Serial.println("[ETH];drop;force_hw_reset");
  }
  uint32_t t0 = millis();
  Serial.printf("[ETH];drop;ms;%lu\n", (unsigned long)t0);
  ethClearLog(169, -1);   // -1: no decision value here, this clear is the unconditional
                          // operator trigger (--ethdrop), not a DHCP/init outcome
  neth.hasIPaddress = false;
  int rc = neth.resetDHCP();
  Serial.printf("[ETH];drop;done;rc;%d;took_ms;%lu;ip;%d;ms;%lu\n", rc, (unsigned long)(millis() - t0), neth.hasIPaddress ? 1 : 0, (unsigned long)millis());
}
// ------------------------------------------------------------------------------

String NrfETH::getNodeIP()
{
  return s_node_ip;
}

/**@brief init of ETH board with fix IP
 */
void NrfETH::initethfixIP()
{
  if(hasIPaddress)
    return;

  IPAddress ip(192, 168, 100, 100); // Set IP address,dependent on your local network.
  IPAddress dns(8, 8, 8, 8);
  IPAddress gw(192, 168, 100, 1);
  IPAddress subnet(255, 255, 255, 0);

  // händische IP Vergabe
  snprintf(meshcom_settings.node_ip, sizeof(meshcom_settings.node_ip), "%s", meshcom_settings.node_ownip);
  snprintf(meshcom_settings.node_gw, sizeof(meshcom_settings.node_gw), "%s", meshcom_settings.node_owngw);
  snprintf(meshcom_settings.node_dns, sizeof(meshcom_settings.node_dns), "%s", ethStaticDns(meshcom_settings.node_owndns, meshcom_settings.node_ownip));
  snprintf(meshcom_settings.node_subnet, sizeof(meshcom_settings.node_subnet), "%s", meshcom_settings.node_ownms);

  // Set your Static IP address
  ip.fromString(meshcom_settings.node_ip);
  // Set your Gateway IP address
  gw.fromString(meshcom_settings.node_gw);
  // Set your Gateway IP mask
  subnet.fromString(meshcom_settings.node_subnet);
  // set DNS
  dns.fromString(meshcom_settings.node_dns);

  // init Hardware
  initETH_HW();

  // get mac addr
  getMyMac();

  Ethernet.begin(macaddr, ip, dns, gw, subnet);

  int iWaitStatus=5;
  
  while (Ethernet.linkStatus() == LinkOFF)
  {
    if(iWaitStatus == 1)
      printfdeb("ERROR: Ethernet cable is not connected (%i).\n", iWaitStatus);
      
    delay(500);
    
    iWaitStatus--;
    
    if(iWaitStatus < 1)
      return;
  }

  // diese Meldungen gehen nicht zu TELNET-Console
  Serial.print("\nMy IP address: ");
  Serial.println(ip); // Print your local IP address.
  Serial.print("Default GW address: ");
  Serial.println(gw);
  Serial.print("DNS address: ");
  Serial.println(dns);
  Serial.print("SNM: ");
  Serial.println(subnet);
  Serial.println("");

  hasIPaddress = true;
  s_leaseHeld = false;   // ETH-04: statische IP, kein Lease

  last_upd_timer = millis();
  udpHoldNoteSynthetic((uint32_t)last_upd_timer);   // not a server frame: no sign of life for the outage hold

  // start the UDP service
  startFIXUDP();

  // update phone status
  if (isPhoneReady == 1)
  {
    commandAction((char *)"--wifiset", true);
  }
}


/**@brief init of ETH board with DHCP
 */
void NrfETH::initethDHCP()
{
  // init Hardware
  initETH_HW();

  // get mac addr
  getMyMac();

  if(!hasETHHardware)
  {
    printlndeb("no ETH hardware found");
    return;
  }

  // get DHCP IP config, returns 0 if success
  int retStart = startETH();
  eth_recovery::onDhcpResult(s_recov, retStart == 0, Ethernet.linkStatus() == LinkON);   // ETH-04

  if(retStart == 2)
  {
    // not ETH-hardware found
    ethClearLog(281, retStart);
    hasIPaddress = false;
    return;
  }
  else
  if(retStart == 0)
  {
    // start the UDP service
    startUDP();
  }
  else
  {
    printlndeb("ERROR: DHCP No Answer");
    printlndeb("ERROR: Set to fixed IP!");
    ethClearLog(294, retStart);
    hasIPaddress = false;
  }
}


// C2 carve-out (DRY unification U2): the three socket primitives of the
// datagram write, paired one for one with the _esp32 set in udp_functions.h,
// so a native test can replace them with a recording sink.
//
// Three and not one, for two independent reasons. The caller's error policy
// runs *between* them on ESP32: a failed write that trips MAX_ERR_UDP_TX
// resets the socket and returns without ever calling endPacket(). And the
// debug print here sits between beginPacket() and the write loop -- keeping
// begin and write apart preserves that order exactly, which matters because
// beginPacket() is an SPI transaction to the W5100S, not a local setup call.
//
// The write half returns true unconditionally, which is not an oversight in
// the carve but the behaviour as it stands: this path writes byte by byte and
// never looks at Udp.write()'s result, so the only failure nRF52 can report is
// endPacket()'s. ESP32 checks the write and can reset the socket on it. That
// asymmetry is D1 drift-matrix material; preserved here, not fixed.
// F1: destination port, 1990 unless the lab server (--gateway lab ip:port) says otherwise.
static uint16_t s_gwDestPort = UDP_PORT;

bool udpBeginRaw_nrf52()
{
  return Udp.beginPacket(neth.udp_dest_addr, s_gwDestPort) != 0;
}

bool udpWriteRaw_nrf52(const uint8_t *buf, uint16_t len)
{
  // gateway registration state: destination and time of the KEEP actually sent
  if (len >= 4 && memcmp(buf, "KEEP", 4) == 0)
    gwRegNoteKeep((uint32_t)neth.udp_dest_addr, millis());

  size_t written = 0;
  for (int i=0; i<len; i++)
  {
    written += Udp.write(buf[i]);
  }

  return written == len;
}

bool udpEndRaw_nrf52()
{
  return Udp.endPacket();
}

/**@brief Method to send UDP packets
 * returns true if packet was sent successful
 */
bool NrfETH::sendUDP(uint8_t buffer [UDP_TX_BUF_SIZE], uint16_t rx_buf_size)
{
  EthStall st("udp_tx");
  uint32_t t0 = millis();
  udpBeginRaw_nrf52();
  
  if(DBG_GEN)
  {
    printdeb("UDP Out Buff:");
    printBuffer(buffer, rx_buf_size);
  }

  bool wrote = udpWriteRaw_nrf52(buffer, rx_buf_size);

  bool ok = udpEndRaw_nrf52() && wrote;
  uint32_t d = (uint32_t)(millis() - t0);
  if(d > s_ethUdpTxMaxMs) s_ethUdpTxMaxMs = d;
  if(!ok) s_ethUdpTxFail++;

  // TM-38 follow-up: per-datagram parity marker, see getUDP() above.
  // nRF52's IPAddress (Adafruit core) has no toString() -- format by octet,
  // same pattern as startUDP()/getMyMac() elsewhere in this file.
  if(bUDPLOG)
    Serial.printf("[UDP];tx;ip;%d.%d.%d.%d;port;%u;len;%u;ok;%d;ms;%lu\n",
                   udp_dest_addr[0], udp_dest_addr[1], udp_dest_addr[2], udp_dest_addr[3],
                   (unsigned)s_gwDestPort, (unsigned)rx_buf_size,
                   ok ? 1 : 0, (unsigned long)millis());

  return ok;
}

/**@brief Method to check UDP packets
 */
int NrfETH::checkUDP()
{
  if(Udp.check() < 0)
  {
    printlndeb("[UDP ERROR] checkUDP");
    return -1;
  }

  return 0;

}

/**@brief TM-45: harvest-only substitute for getUDP(), for a bGATEWAY-off
 * node (nrf52_main.cpp only calls getUDP() from the bGATEWAY-on branch, so
 * without this the reply to timeClient's own sendRequest() never gets
 * read). Same socket, same NtpAsync instance -- but none of getUDP()'s
 * GATE/CONF/BEAT parsing or gateway bookkeeping (last_upd_timer, [GW];rx,
 * ...), since there is no gateway consumer for a non-NTP datagram here.
 */
void NrfETH::harvestNTP()
{
  if(!hasIPaddress)
    return;

  ntpHarvestReply(Udp, timeClient);
}


/**@brief Method to receive UDP packets
 */
int NrfETH::getUDP()
{
  udp_is_busy = true;   //setting the busy flag

  int packetSize;
  uint32_t t0 = millis();
  { EthStall st("udp_rx"); packetSize = Udp.parsePacket(); } // If there's data available, read a packet.

  // HEARTBEAT keine Ausgabe
  //if(packetSize != 22 && packetSize > 0 && bDEBUG)
  if(packetSize > 0 && DBG_GEN)
    printfdeb("[UDP_ETH] UDP Packet received with length: %i\n", packetSize);

  if (packetSize <= UDP_TX_BUF_SIZE && packetSize > 0)
  {
    IPAddress remote_ip = Udp.remoteIP();
    uint16_t remote_port = Udp.remotePort();

    // read the packet
    { EthStall st("udp_read"); Udp.read(inc_udp_buffer, UDP_TX_BUF_SIZE); } // Read the packet into packetBufffer.
    s_ethUdpRx++;

    // TM-38 follow-up: per-datagram parity marker with the ESP32/RAK-WiFi
    // [UDP];rx (udp_functions.cpp getMeshComUDP()). Gated by the same
    // bUDPLOG flag -- default false here too, but nRF52 has no --udplog
    // command yet (command_functions.cpp is not in this file set); see the
    // report for the 4-line command-table hook needed to toggle it.
    if(bUDPLOG)
      Serial.printf("[UDP];rx;ip;%d.%d.%d.%d;port;%u;len;%d;ms;%lu\n",
                     remote_ip[0], remote_ip[1], remote_ip[2], remote_ip[3],
                     (unsigned)remote_port, packetSize, (unsigned long)millis());
    { uint32_t d = (uint32_t)(millis() - t0); if(d > s_ethUdpRxMaxMs) s_ethUdpRxMaxMs = d; }

    // TM-35: the NTP reply shares this socket with the gateway traffic
    if(timeClient.tryConsume(remote_ip, remote_port, inc_udp_buffer, packetSize))
    {
      memset(inc_udp_buffer, 0, UDP_TX_BUF_SIZE);
      udp_is_busy = false;
      return 0;
    }

    if(handleUdpFrame(inc_udp_buffer, packetSize, remote_ip) == 0)
    {
      // zero out the inc buffer
      memset(inc_udp_buffer, 0, UDP_TX_BUF_SIZE);

      udp_is_busy = false;   //setting the busy flag
      return 0;
    }
    else
    {
      printfdeb("[ERROR] UDP Message has too much Zeros\n");
      resetDHCP();
    }
  }

  // zero out the inc buffer
  memset(inc_udp_buffer, 0, UDP_TX_BUF_SIZE);
  
  udp_is_busy = false;   //setting the busy flag
  return 1;
}

/**@brief Method to receive UDP packets
 */
void NrfETH::fillUDP_RING_BUFFER(uint8_t buffer [UDP_TX_BUF_SIZE], uint16_t rx_buf_size)
{
  // UDP messages send to LoRa TX: one producer path (addTxRingEntry(): free
  // slot choice, copy, priority and eviction under the nRF52 ring lock).
  // Status DONE (0xFF), label "udp_rx" like the other server -> LoRa enqueues
  // (addUdpRxRingEntry()), no retransmission.
  int slot = addTxRingEntry(buffer, rx_buf_size, RING_STATUS_DONE, "udp_rx", 0);
  (void)slot;   // DEBUG_MSG_VAL may compile away

  DEBUG_MSG_VAL("RADIO", slot, "fill LORA Send:");
}

/**@brief Method to check Link Status
 */
bool NrfETH::hasETHlink()
{
  EthStall st("link");
  if (Ethernet.linkStatus() == LinkON)
  {
    DEBUG_MSG("ETH", "Has Link UP");
    return 1;
  }
  if (Ethernet.linkStatus() == LinkOFF)
  {
    DEBUG_MSG("ETH", "Has no link!");
    return 0;
  }
  if (Ethernet.linkStatus() == Unknown)
  {
    DEBUG_MSG("ETH", "Unknown link status");
    return 1;
  }
  return 0;
}

/**@brief Method to get HW ID of nrf chip and use it as mac address and set GW_ID with last 4 bytes 
 */
void NrfETH::getMyMac()
{
  /*https://devzone.nordicsemi.com/f/nordic-q-a/22089/specific-unique-id-for-device-detection/86795#86795

   * NRF_FICR->DEVICEADDR[] is array of 32-bit words.
   * NRF_FICR->DEVICEADDR yields type (unit32_t*)
   * Cast: (uint64_t*) NRF_FICR->DEVICEADDR yields type (unit64_t*)
   * Dereferencing: *(uint64_t*) NRF_FICR->DEVICEADDR yields type uint64_t
   *
   * Nordic doc asserts upper two bytes read all ones.
   */

  uint64_t result = *(uint64_t *)NRF_FICR->DEVICEADDR;

  // Mask off upper bytes, to match over-the-air length of 6 bytes.
  result = result & MAX_DEVICE_ID;

  macaddr[0] = 0x00;  //we set the first byte fix, otherwise troubles with DHCP server

  memcpy(macaddr +1, &result, sizeof(result) -3);

  /*
  printdeb("MAC ADDR: ");

  for (int i = 0; i < 6; i++)
  {
    printfdeb("%02X:", macaddr[i]);
  }
  printlndeb("");
  */

  // setting now the GW-ID
  DEBUG_MSG("Radio", "Setting GW-ID");

  //memcpy makes little endian, so we need to shift bytes our self
  _GW_ID = macaddr[5] | (macaddr[4] << 8) | (macaddr[3] << 16) | (macaddr[2] << 24);

  DEBUG_MSG("Radio", "GW-ID: 0x%04X", _GW_ID);
}

// ETH-05: link wait of the static re-apply. 3 s like startETH() when the PHY was not
// touched; after an initETH_HW() hardware reset the PHY needs ~4 s to report LinkON
// (bench DK5EN-90: link up 4.1 s after the reset), so that caller waits up to 8 s.
static constexpr uint32_t kStaticLinkWaitMs        = 3000UL;
static constexpr uint32_t kStaticLinkWaitAfterHwMs = 8000UL;

/**@brief Static re-apply WITHOUT a W5100S hardware reset of its own (same parameters as
 * initethfixIP()). cfg = configured node_ownip; link_wait_ms = how long to wait for LinkON.
 * Returns true when the chip is on the link and holds cfg afterwards.
 */
static bool nrfStaticReapplyNoReset(const IPAddress &cfg, uint32_t link_wait_ms)
{
  snprintf(meshcom_settings.node_ip, sizeof(meshcom_settings.node_ip), "%s", meshcom_settings.node_ownip);
  snprintf(meshcom_settings.node_gw, sizeof(meshcom_settings.node_gw), "%s", meshcom_settings.node_owngw);
  snprintf(meshcom_settings.node_dns, sizeof(meshcom_settings.node_dns), "%s", ethStaticDns(meshcom_settings.node_owndns, meshcom_settings.node_ownip));
  snprintf(meshcom_settings.node_subnet, sizeof(meshcom_settings.node_subnet), "%s", meshcom_settings.node_ownms);

  IPAddress dns(8, 8, 8, 8);
  IPAddress gw(192, 168, 100, 1);
  IPAddress subnet(255, 255, 255, 0);
  gw.fromString(meshcom_settings.node_gw);
  subnet.fromString(meshcom_settings.node_subnet);
  dns.fromString(meshcom_settings.node_dns);

  neth.getMyMac();
  Ethernet.begin(macaddr, cfg, dns, gw, subnet);

  EthernetLinkStatus elink = Ethernet.linkStatus();
  uint32_t linkWait = millis();
  while (elink == LinkOFF && (uint32_t)(millis() - linkWait) < link_wait_ms)
  {
    delay(100);
    elink = Ethernet.linkStatus();
  }
  return elink != LinkOFF && Ethernet.localIP() == cfg;
}

/**@brief Method to renew/reset DHCP
 */
int NrfETH::resetDHCP()
{
  s_ethResets++;
  Serial.printf("[ETH];event;reset;ms;%lu\n", (unsigned long)millis());
  // stop UDP
  { EthStall st("udp_stop"); Udp.stop(); }

  //restart ETH HW Board
  //digitalWrite(WB_IO2, LOW); // disable power supply.
  //delay(500);
  //initETH_HW();

  // ETH-04: nicht jeder Recovery-Pfad braucht ein neues DISCOVER. Haelt der
  // Router den Lease noch (kein Renew/Rebind-Fehler, letzter Reopen brachte RX), bleibt die
  // Chip-IP und nur der UDP-Socket wird neu geoeffnet; Ethernet.begin() wuerde
  // die IP nullen und ein unicast-OFFER (MikroTik) vom W5100S verwerfen lassen.
  eth_recovery::Inputs in;
  in.fixed_ip = ethIsStaticConfigured();
  in.link_up = (Ethernet.linkStatus() == LinkON);
  in.lease_held = s_leaseHeld;
  in.reopen_stalled = s_reopenArmed && !s_reopenArmedStatic && s_ethUdpRx == s_rxAtReopen;
  in.last_maintain_rc = s_lastMaintainRc;
  eth_recovery::Action act = eth_recovery::decide(in, s_recov, millis());

  if(act == eth_recovery::Action::ReapplyStatic)
  {
    // ETH-05: a static node stays static -- no DHCP exchange. Static analogue of ETH-04 F1:
    // a hardware reset (initETH_HW, ~4 s PHY bring-up) only when the link
    // is down or a plain re-apply failed; otherwise reopen UDP / re-apply without it.
    IPAddress cfg(0, 0, 0, 0);
    cfg.fromString(meshcom_settings.node_ownip);
    eth_recovery::StaticInputs si;
    si.link_up = in.link_up;
    si.ip_matches = (cfg != IPAddress(0, 0, 0, 0)) && (Ethernet.localIP() == cfg);
    si.reopen_stalled = s_reopenArmed && s_reopenArmedStatic && s_ethUdpRx == s_rxAtReopen;
    si.hw_reset_allowed = eth_recovery::hwResetAllowed(s_recov, millis());   // same 5 min gap as the DHCP F2 path
    eth_recovery::StaticAction sa = eth_recovery::decideStatic(si);
    s_reopenArmed = false;   // jeder Zweig unten setzt die Stall-Pruefung neu (nur Reopen armt)

    if(sa == eth_recovery::StaticAction::Reopen)
    {
      startServerLink();
      hasIPaddress = true;
      s_reopenArmed = true;          // Eskalation, falls bis zum naechsten Trigger kein UDP-RX kommt
      s_reopenArmedStatic = true;
      s_rxAtReopen = s_ethUdpRx;
      Serial.printf("[ETH];event;reapply_static;mode;reopen;ip;%d;ms;%lu\n", hasIPaddress ? 1 : 0, (unsigned long)millis());
      return 0;
    }

    if(sa == eth_recovery::StaticAction::Reapply)
    {
      if(nrfStaticReapplyNoReset(cfg, kStaticLinkWaitMs))
      {
        hasIPaddress = true;
        s_leaseHeld = false;
        last_upd_timer = millis();
        udpHoldNoteSynthetic((uint32_t)last_upd_timer);   // not a server frame: no sign of life for the outage hold
        startServerLink();
        Serial.printf("[ETH];event;reapply_static;mode;begin;stalled;%d;gap;%d;ip;%d;ms;%lu\n", si.reopen_stalled ? 1 : 0, si.hw_reset_allowed ? 0 : 1, hasIPaddress ? 1 : 0, (unsigned long)millis());
        return 0;
      }
    }

    // link down, a stalled reopen with the right address (wedged sockets), or the
    // re-apply without reset failed: hardware reset, then the static re-apply -- at most once per
    // kHwResetMinGapMs (a long stall must not reset the chip on every trigger).
    // Not initethfixIP(): its link wait (~2.5 s) ends before the PHY is back after the reset
    // (~4 s, bench DK5EN-90), it then returns with hasIPaddress=false and no static-node path
    // retried. initethfixIP() stays as is for boot and the gateway watchdog.
    if(!si.hw_reset_allowed)
    {
      Serial.printf("[ETH];event;reapply_static;mode;begin;stalled;%d;gap;1;ip;0;ms;%lu\n", si.reopen_stalled ? 1 : 0, (unsigned long)millis());
      return 1;   // Reapply failed or the chip does not answer yet; the next trigger retries
    }
    eth_recovery::onHwReset(s_recov, millis());
    hasIPaddress = false;
    initETH_HW();
    if(nrfStaticReapplyNoReset(cfg, kStaticLinkWaitAfterHwMs))
    {
      hasIPaddress = true;
      s_leaseHeld = false;
      last_upd_timer = millis();
      udpHoldNoteSynthetic((uint32_t)last_upd_timer);   // not a server frame: no sign of life for the outage hold
      startServerLink();
    }
    Serial.printf("[ETH];event;reapply_static;mode;hw_reset;stalled;%d;ip;%d;ms;%lu\n", si.reopen_stalled ? 1 : 0, hasIPaddress ? 1 : 0, (unsigned long)millis());
    return hasIPaddress ? 0 : 1;
  }

  if(act == eth_recovery::Action::ReopenUdp)
  {
    IPAddress cur = Ethernet.localIP();
    if(cur != IPAddress(0, 0, 0, 0))
    {
      startUDP();
      hasIPaddress = true;
      s_reopenArmed = true;          // Eskalation, falls bis zum naechsten Trigger kein UDP-RX kommt
      s_reopenArmedStatic = false;
      s_rxAtReopen = s_ethUdpRx;
      Serial.printf("[ETH];event;reopen_udp;ip;%i.%i.%i.%i;ms;%lu\n", cur[0], cur[1], cur[2], cur[3], (unsigned long)millis());
      return 0;
    }
    act = eth_recovery::Action::FullDhcp;   // Chip hat keine IP -> doch volles DHCP
  }

  if(act == eth_recovery::Action::HwResetThenDhcp)
  {
    // F2: mehrere DHCP-Fehlschlaege bei Link up -> W5100S einmal hart zuruecksetzen.
    // startETH() wartet danach selbst bis 3 s auf LinkON (N-20).
    // W5100Class::init() hat einen statischen initialized-Guard: nach initETH_HW()
    // laeuft der Chip mit Reset-Defaults (gleiches 2-KB-Buffer-Layout), begin()
    // schreibt MAC/IP neu -- gewollt.
    Serial.printf("[ETH];event;hw_reset;reason;dhcp_fail;n;%u;ms;%lu\n", (unsigned)s_recov.dhcp_fail_streak, (unsigned long)millis());
    initETH_HW();
    eth_recovery::onHwReset(s_recov, millis());
  }

  // startETH() kehrt bei hasIPaddress == true sofort mit 0 zurueck (getUDP-Aufrufer):
  // hier erzwingen, dass das DHCP wirklich laeuft und das Ergebnis zaehlt.
  // Statische IP kommt hier nicht mehr an (ETH-05: ReapplyStatic oben).
  hasIPaddress = false;

  // renew DHCP config
  int retStart = startETH();
  eth_recovery::onDhcpResult(s_recov, retStart == 0, Ethernet.linkStatus() == LinkON);

  if(retStart == 2)
  {
    // not ETH-hardware found
    ethClearLog(567, retStart);
    hasIPaddress = false;
    return 1;
  }
  else
  if(retStart == 0)
  {
    // start UDP Service again
    startServerLink();
    DEBUG_MSG("ETH", "Renew DHCP successful!\n");
  }
  else
  {
    DEBUG_MSG("ERROR", "Renew DHCP failed!\n");
    return 1;
  }

  return 0;
}

/**@brief Initialises the ETH HW
 */
void NrfETH::initETH_HW()
{
  EthStall st("hw_init");
  // ETH-06: the reset below wipes every socket in the chip. Drop the EXTUDP socket first, or the next datagram
  // waits forever in socketSendUDP() (DB0AIS-12, 2026-11-14). No-op at boot (no socket open yet).
  externUdpChipReset();
  applinkChipReset();     // same for the AppLink listener/session socket (no-op without AppLink)
  pinMode(WB_IO2, OUTPUT);
  digitalWrite(WB_IO2, HIGH); // Enable power supply.

  pinMode(WB_IO3, OUTPUT);
  digitalWrite(WB_IO3, LOW); // Reset Time.
  delay(100);
  digitalWrite(WB_IO3, HIGH); // Reset Time.

  delay(100);

  Ethernet.init(ETH_CS);

}


/**@brief Initialises the ETH HW
 */
int NrfETH::startETH()
{
  if(hasIPaddress)
    return 0;

  printlndeb("\nInitialize Ethernet"); // start the Ethernet connection.

  // N-20: Ohne Link ist Ethernet.begin() ein blockierender DHCP-Versuch gegen
  // ein totes Kabel (10 s Timeout, in der W5100S-Bibliothek nichtdeterministisch
  // auch deutlich laenger) — und dieser Pfad laeuft nicht nur im Setup, sondern
  // periodisch aus nrf52loop() (initethDHCP/resetDHCP alle MAX_HB_RX_TIME).
  // Der Link-Status ist ein einzelnes SPI-Registerlesen: erst pruefen und nur
  // bei vorhandenem Link den blockierenden Teil starten.
  //
  // Wichtig: die Aufrufer laufen ueber initETH_HW(), das den W5100S per
  // Hardware-Reset neu startet — die PHY-Aushandlung braucht danach 1–3 s.
  // Deshalb begrenzt auf LinkON warten (max. 3 s in 100-ms-Schritten) statt
  // sofort abzubrechen; ein Sofort-Check meldet nach dem Reset immer LinkOFF
  // und wuerde die Wiederverbindung dauerhaft verhindern (auf Hardware
  // beobachtet). Nur das explizite LinkOFF bricht ab — Unknown (z.B. Modul
  // fehlt/liefert Muell) laeuft in den bestehenden Pfad samt
  // EthernetNoHardware-Erkennung.
  EthernetLinkStatus elink = Ethernet.linkStatus();
  uint32_t linkWait = millis();
  while (elink == LinkOFF && (uint32_t)(millis() - linkWait) < 3000)
  {
    delay(100);
    elink = Ethernet.linkStatus();
  }
  if (elink == LinkOFF)
  {
    printlndeb("Ethernet link OFF - skip DHCP");
    return 2;
  }

  int dhcp_rc;
  s_leaseHeld = false;   // ETH-04: Ethernet.begin() verwirft den alten Lease; wird bei Erfolg wieder gesetzt
  { EthStall st("dhcp_begin"); dhcp_rc = Ethernet.begin(macaddr, 10000UL); }
  if (dhcp_rc == 0)
  {
    printlndeb("Failed to configure Ethernet using FIX/DHCP");
    if (Ethernet.hardwareStatus() == EthernetNoHardware) // Check for Ethernet hardware present.
    {
      printlndeb("Ethernet shield was not found.\nGateway or WEBService can't run without ETH-hardware.");

      hasETHHardware=false;
      
      return 2;
    }
  }

  if(Ethernet.linkStatus() == LinkOFF)
  {
    return 2;
  }

  // IPAddress dezimal ausgeben — printlndeb(Ethernet.localIP()) lief ueber die
  // implizite uint32_t-Konvertierung in die int-Ueberladung und druckte den
  // Roh-Integer (z.B. "1145350336" statt "192.168.68.68").
  printfdeb("Ethernet.localIP(): %i.%i.%i.%i\n",
            Ethernet.localIP()[0], Ethernet.localIP()[1],
            Ethernet.localIP()[2], Ethernet.localIP()[3]);

  if (Ethernet.localIP() != IPAddress(0, 0, 0, 0))
  {
    // diese Meldungen gehen nicht zu TELNET-Console
    Serial.print("\nMy IP address: ");
    Serial.println(Ethernet.localIP()); // Print your local IP address.
    Serial.print("Default GW address: ");
    Serial.println(Ethernet.gatewayIP());
    Serial.print("DNS address: ");
    Serial.println(Ethernet.dnsServerIP());
    Serial.print("SNM: ");
    Serial.println(Ethernet.subnetMask());

    snprintf(meshcom_settings.node_ip, sizeof(meshcom_settings.node_ip), "%i.%i.%i.%i", Ethernet.localIP()[0], Ethernet.localIP()[1], Ethernet.localIP()[2], Ethernet.localIP()[3]);
    snprintf(meshcom_settings.node_gw, sizeof(meshcom_settings.node_gw), "%i.%i.%i.%i", Ethernet.gatewayIP()[0], Ethernet.gatewayIP()[1], Ethernet.gatewayIP()[2], Ethernet.gatewayIP()[3]);
    snprintf(meshcom_settings.node_dns, sizeof(meshcom_settings.node_dns), "%i.%i.%i.%i", Ethernet.dnsServerIP()[0], Ethernet.dnsServerIP()[1], Ethernet.dnsServerIP()[2], Ethernet.dnsServerIP()[3]);
    snprintf(meshcom_settings.node_subnet, sizeof(meshcom_settings.node_subnet), "%i.%i.%i.%i", Ethernet.subnetMask()[0], Ethernet.subnetMask()[1], Ethernet.subnetMask()[2], Ethernet.subnetMask()[3]);

    hasIPaddress = true;
    s_leaseHeld = true;        // ETH-04
    s_lastMaintainRc = 0;
    s_reopenArmed = false;
    s_ethGotIpCount++;
    s_ethLastGotIpMs = millis();
    Serial.printf("[ETH];event;got_ip;%s;ms;%lu\n", meshcom_settings.node_ip, (unsigned long)millis());

    // update phone status
    if (isPhoneReady == 1)
    {
      commandAction((char *)"--wifiset", true);
    }

    return 0;
  }
  else
  {
    DEBUG_MSG("ERROR", "ETH Config failed!");
  }
    return 1;
}

/**@brief Check DHCP Service
 */
int NrfETH::checkDHCP()
{
  int rc;
  { EthStall st("dhcp_maintain"); rc = Ethernet.maintain(); }
  if(rc == 2 || rc == 4) s_ethDhcpRenews++;
  else if(rc == 1 || rc == 3) s_ethDhcpFails++;
  if(rc != 0)
    s_lastMaintainRc = rc;   // ETH-04 (rc 4: neue IP, Lease bleibt gehalten)
  if(rc != 0)
    Serial.printf("[ETH];event;dhcp;rc;%d;ms;%lu\n", rc, (unsigned long)millis());

  switch (rc)
  {
      case 0:
      // DEBUG_MSG("DHCP", "DHCP lease no action needed");
      break;
      case 1: DEBUG_MSG("DHCP", "DHCP renew failed!"); break;
      case 2: DEBUG_MSG("DHCP", "DHCP_CHECK_RENEW_OK"); break;
      case 3: DEBUG_MSG("DHCP", "DHCP rebind failed!"); break;
      case 4: DEBUG_MSG("DHCP", "DHCP_CHECK_REBIND_OK. Got new IP Addr."); break;
      default: DEBUG_MSG("DHCP", "DHCP_CHECK_FAULT"); break;
  }
  return rc;
}

/**@brief Server selection through the central table (src/gw_servers). One
 * implementation for the DHCP (startUDP) and the static (startFIXUDP) path.
 * Sets the UDP destination and the NTP server, returns the path ("hamnet"|"inet").
 * mode: node_hamnet_only semantics (0 and 3 Internet, 1 Hamnet, 2 and other = auto by ownIp).
 * If the table cannot resolve (table error) the destination stays untouched and
 * the path is "inet".
 */
static const char *nrfApplyServerTarget(const uint8_t ownIp[4], uint8_t mode)
{
  GwTarget t;
  if(!gwResolveNode(meshcom_settings.node_gwsrv, mode, ownIp,
                    meshcom_settings.node_ownntp, false /* nRF52 has no DNS resolver */, &t,
                    meshcom_settings.node_gwlab))
  {
    printlndeb("[UDP-DEST] gwResolveNode failed - destination unchanged");
    return "inet";
  }
  s_gwDestPort = t.srv_port;
  if(t.lab_fallback)
  {
    printlndeb("[UDP-DEST] LB not usable, using OE:");
    printlndeb(t.lab_fallback);
  }

  neth.udp_dest_addr = IPAddress(t.srv_ip[0], t.srv_ip[1], t.srv_ip[2], t.srv_ip[3]);
  timeClient.setPoolServerIP(IPAddress(t.ntp_ip[0], t.ntp_ip[1], t.ntp_ip[2], t.ntp_ip[3]));

  char dbg[96];
  snprintf(dbg, sizeof(dbg), "[UDP-DEST] %s UDP-DEST %u.%u.%u.%u NTP-DEST %u.%u.%u.%u%s", t.path,
           t.srv_ip[0], t.srv_ip[1], t.srv_ip[2], t.srv_ip[3],
           t.ntp_ip[0], t.ntp_ip[1], t.ntp_ip[2], t.ntp_ip[3],
           t.ownntp_ignored ? " (own NTP ignored)" : "");
  printlndeb(dbg);
  return t.path;
}

/**@brief Shared tail of startUDP() and startFIXUDP(): bench `--srvip` hook, the
 * TM-39 [GW];srv line and the gateway link destination. srv_path comes from
 * nrfApplyServerTarget().
 */
static void nrfPublishServerLink(const char *srv_path)
{
  char sn[20];

#if INSTRUMENT_ENABLED
  // Bench hook, nRF52 half of the ESP32 `--srvip` override
  // (command_functions.cpp, applied there in wifiDnsPoll()). Unlike the
  // ESP32 path there is no DNS resolver here at all: every branch above
  // assigns a hardcoded literal, so without this the node can only ever
  // talk to a real MeshCom server and the UDP-1990 golden captures cannot
  // be driven against a local stub. RAM only, cleared by 0.0.0.0, applied
  // at the next startUDP()/startFIXUDP().
  {
      if((uint32_t)bench_srvip != 0)
      {
          neth.udp_dest_addr = bench_srvip;
          srv_path = "bench";
          Serial.printf("[SRVIP];%i.%i.%i.%i;applied\n",
                        neth.udp_dest_addr[0], neth.udp_dest_addr[1],
                        neth.udp_dest_addr[2], neth.udp_dest_addr[3]);
      }
  }
#endif

  snprintf(sn, sizeof(sn), "%i.%i.%i.%i", neth.udp_dest_addr[0], neth.udp_dest_addr[1], neth.udp_dest_addr[2], neth.udp_dest_addr[3]);
  s_node_hostip = sn;

  // TM-39: raw & unconditional, once per (re)connect. nRF52 has no DNS
  // resolver on this path -- host is always the literal dotted-quad IP,
  // never a hostname (unlike the ESP32 [GW];srv, which logs a hostname
  // for IT/DL and only falls back to a literal for the else-case).
  Serial.printf("[GW];srv;%.2s;host;%s;path;%s;ms;%lu\n",
                 meshcom_settings.node_gwsrv, s_node_hostip.c_str(), srv_path, (unsigned long)millis());
  gwLinkSetDest(srv_path, sn);   // sn = dotted-quad of udp_dest_addr, same host as the line above
}

/**@brief Start UDP Service
 */
void NrfETH::startUDP()
{
  // set our destination UDP Server address Hamnet / Internet
  IPAddress local_addr = Ethernet.localIP();
  
  char sn[20];
  snprintf(sn, sizeof(sn), "%i.%i.%i.%i", local_addr[0], local_addr[1], local_addr[2], local_addr[3]);
  s_node_ip=sn;

  if(local_addr[0] == 0)
  {
    // keine weiteren IP setzen
    btimeClient = false;
  }
  else
  {
    const uint8_t ownIp[4] = {local_addr[0], local_addr[1], local_addr[2], local_addr[3]};
    const char *srv_path = nrfApplyServerTarget(ownIp, (uint8_t)meshcom_settings.node_hamnet_only);   // TM-39: "hamnet" or "inet"

    nrfPublishServerLink(srv_path);

    Udp.begin(local_port); // Start UDP.

    DEBUG_MSG("UDP_ETH", "UDP init successful!");

    timeClient.begin(local_port);   // same port as the server socket (NAT reconnect)
    timeClient.setUpdateInterval(3600000);   // the 15-min caller drives it; this is the safety net

    btimeClient = true;
  }

  last_upd_timer = millis();
  udpHoldNoteSynthetic((uint32_t)last_upd_timer);   // not a server frame: no sign of life for the outage hold

}

String NrfETH::udpUpdateTimeClient()
{
  if(!btimeClient)
    return "none";

  // TM-35: ask for a refresh and return at once; the reply lands in getUDP()
  EthStall st("ntp");
  timeClient.requestNow();
  timeClient.loop();

  if(!timeClient.isTimeSet())
    return "none";

  if(bDisplayInfo)
  {
    printdeb("TimeClient now (UTC): ");
    printlndeb(timeClient.getFormattedTime());
  }

  return timeClient.getFormattedTime();
}

String NrfETH::udpGetTimeClient()
{
  if(!btimeClient)
    return "none";

  timeClient.loop();

  if(!timeClient.isTimeSet())
    return "none";

  return timeClient.getFormattedTime();
}

String NrfETH::udpGetDateClient()
{
  if(!btimeClient)
    return "none";

  if(!timeClient.isTimeSet())
    return "none";

  return getDateTime(timeClient.getEpochTime());
}

// NAT reconnect: new local port for the shared server/NTP socket. Udp.begin() closes the old
// socket first. A failed bind keeps the old port and falls back to the usual server link restart.
void NrfETH::reopenUDP(uint16_t port)
{
  { EthStall st("udp_stop"); Udp.stop(); }
  if(Udp.begin(port))
  {
    local_port = port;
    if(btimeClient)
      timeClient.begin(port);   // the time client shares the socket; do not let it rebind to 1337
    Serial.printf("[GW];port;%u;ms;%lu\n", (unsigned)port, (unsigned long)millis());
    return;
  }
  startServerLink();
}

void NrfETH::startServerLink()
{
  if(ethIsStaticConfigured())
    startFIXUDP();
  else
    startUDP();
}

void NrfETH::startFIXUDP()
{
  char sn[20];
  snprintf(sn, sizeof(sn), "%s", meshcom_settings.node_ownip);
  s_node_ip=sn;

  // ownIp: the configured static address (node_ip is a copy of node_ownip)
  IPAddress cfgIp(0, 0, 0, 0);
  cfgIp.fromString(meshcom_settings.node_ownip);
  const uint8_t ownIp[4] = {cfgIp[0], cfgIp[1], cfgIp[2], cfgIp[3]};
  // 0 = unset/legacy keeps the old static rule (44er -> Hamnet); 1 Hamnet, 2 auto, 3 Internet
  // (an explicit Internet choice now works on a 44er node, D2). docs/gw-servers-unification.md section 4.
  const uint8_t staticMode = gwEffectiveMode((uint8_t)meshcom_settings.node_hamnet_only, ownIp, true);
  const char *srv_path = nrfApplyServerTarget(ownIp, staticMode);

  nrfPublishServerLink(srv_path);

  Udp.begin(local_port); // Start UDP.

  printdeb("[UDP_ETH]...UDP init successful - Port:");
  printlndeb(local_port);

  timeClient.begin(local_port);   // same port as the server socket (NAT reconnect)
  timeClient.setUpdateInterval(3600000);   // the 15-min caller drives it; this is the safety net

  btimeClient = true;

}

#if INSTRUMENT_ENABLED
// Defined out of line, after NrfETH and the `neth` instance are both complete.
void nrfEthRestartUDP()
{
    extern NrfETH neth;
    neth.startServerLink();
}
#endif
#endif
