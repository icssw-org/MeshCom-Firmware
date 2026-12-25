// gw_link_status.h -- which MeshCom server the gateway talks to (Internet or
// Hamnet) and whether that server still answers.
//
// Shown as "Server: ..." on the web info page (Network block) and in --info.
// The existing timers cannot answer "is the server alive": node_last_upd_timer
// is the last heartbeat SENT, and last_upd_timer / neth.last_upd_timer are
// re-armed to millis() by the heartbeat watchdog on a timeout without any
// datagram. This module keeps its own receive stamp, set only where a real
// server frame (GATE message, CONF, BEAT) is parsed.
//
// Writers: the server-selection sites (udp_functions.cpp startMeshComUDP(),
// nrf_eth.cpp startUDP()/startFIXUDP()) and the server-frame parsers
// (udp_frame.cpp). Readers: web_functions.cpp,
// command_functions.cpp. Platform-neutral on purpose: compiled into the
// native suite; the caller passes millis().
#pragma once

#include <stdint.h>
#include <stddef.h>

#include "phone_gw_core.h"   // HAS_PHONE_GW

// Server chosen by the (re)connect: path is "hamnet" or "inet" (the TM-39
// [GW];srv values), host the DNS name or literal IP. Both are copied; NULL
// clears. A new destination forgets the previous receive stamp.
void gwLinkSetDest(const char *path, const char *host);

// A server frame was received at now_ms (millis()).
void gwLinkNoteRx(uint32_t now_ms);

// Number of server frames received since boot (counts every gwLinkNoteRx(), survives
// gwLinkSetDest()). The NAT-reconnect timer (gw_port_rotate.h) re-arms when it changes.
uint32_t gwLinkRxCount();

// Value text after the "Server: " label, NUL-terminated, truncated to len.
//   gateway off            -> "off"
//   no IP address          -> "<Path>, no IP address"   (or "no IP address" when no path yet)
//   no destination chosen  -> "not selected"
//   never answered         -> "<Path> <host>, no response yet"
//   last rx <= 65 s ago    -> "<Path> <host>, connected (last rx N s)"
//   older                  -> "<Path> <host>, no response for N s"
// <Path> is "Hamnet" or "Internet". The 65 s limit is MAX_HB_RX_TIME, the
// heartbeat watchdog's own timeout. Ages are wrap-safe (uint32_t subtraction).
// Returns the number of characters written (excluding the NUL).
size_t gwLinkFormat(char *buf, size_t len, bool gateway, bool hasIp, uint32_t now_ms);

// True iff the MeshCom server really answers: gateway && hasIp && a destination
// is chosen && a server frame was received <= 65 s ago (same age check as the
// "connected" text of gwLinkFormat; wrap-safe). hasIp alone only says the
// router is up, not the ISP (#1324): use this, not hasIp, to decide that the
// server has a frame (msg_server flag, phone "server reached" ACK).
bool gwLinkServerAlive(bool gateway, bool hasIp, uint32_t now_ms);

// GWUP-01 announcement (HEY "HG" vs "H"): true iff gateway && ANY server frame
// was received <= 65 s ago. Unlike gwLinkServerAlive() a reconnect
// (gwLinkSetDest(), e.g. WiFi reconnect, UDP restart, server switch) does not
// forget that stamp, and a lost IP address only counts once the frames stop:
// the announcement changes to "H" after 65 s of server silence, never on the
// reconnect itself (measured 17.12.2026: an immediate "H", held 5 min by the flap
// guard, while the server answered within milliseconds). The stamp is dropped
// once older than 65 s (millis() wrap) and while the gateway is off, so
// --gateway on announces "HG" only after a frame of the new connection.
bool gwLinkAnnounceAlive(bool gateway, uint32_t now_ms);

// Gateway over the phone: the relay keeps its own receive stamp. While the phone way is open
// (STATE 0), gwLinkServerAlive() answers from that stamp whatever hasIp says, and gwLinkFormat() names the phone. A frame
// over the relay counts for the announcement, but not for the own way (gwLinkRxCount(), "connected" of the own network).
// host must stay valid while the way is open (NULL = none); closing forgets the stamp.
#if HAS_PHONE_GW
void gwLinkPhoneWay(bool open, const char *host);
void gwLinkPhoneNoteRx(uint32_t now_ms);
// Server frames over the phone since boot.
uint32_t gwLinkPhoneRxCount();
#else
static inline void gwLinkPhoneWay(bool, const char *) {}
static inline void gwLinkPhoneNoteRx(uint32_t) {}
static inline uint32_t gwLinkPhoneRxCount() { return 0; }
#endif

#if defined(UNIT_TEST)
void gwLinkResetForTest();
#endif
