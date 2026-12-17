// txring_ttl.h -- Lebensdauer (TTL) je TX-Prioritaet (rein, ohne Arduino-Includes).
//
// TXP W1a (docs/campaign-tx-pool.md, D4). Rueckgabe 0 = keine TTL. Nur
// abschliessende Eintraege (RING_STATUS_DONE) altern (Ausnahme HEY, BP-03: jeder
// Status); READY/SENT (eigene,
// wiederholbare Texte: die Retry-Leiter regelt sie) und EXT_PENDING (gehoert der
// externen Funkbruecke, nie freigeben) haben keine TTL.
#pragma once

#include <stdint.h>
#include <string.h>
#include "configuration_global.h"

// ACK-Frames (W1a-Advisor, D4: nur ACKs bekommen die prio-1-TTL): binaerer
// ACK 0x41 oder ein APRS-Text-ACK, dessen Nutzlast "<CALL 9>:ackNNN" ist
// (SendAckMessage(), loop_functions.cpp) bzw. "ackNNNN" an WLNK-1. `frame` wie
// bei cetFindInFrame(): ringBuffer[slot] + 2, `len` = ringBuffer[slot][0].
// Andere eigene Einmal-Texte mit prio 1 ({ping}, RM1-Antwort, Mailbox) sind
// keine ACKs und altern nicht.
static inline bool txRingFrameIsAck(const uint8_t *frame, uint16_t len)
{
    if(frame == NULL || len < 1)
        return false;
    if(frame[0] == MSG_TYPE_ACK)
        return true;
    if(frame[0] != MSG_TYPE_TEXT)
        return false;
    for(uint16_t i = 6; i < len; i++)
    {
        if(frame[i] != ':')
            continue;
        const uint8_t *p = frame + i + 1;
        // Nutzlast endet am ersten 0x00 (danach folgen FCS/Version des Frames)
        uint16_t n = 0;
        while(n < (uint16_t)(len - i - 1) && p[n] != 0x00)
            n++;
        // WLNK-1: genau "ackNNNN"; sonst "<CALL 9>:ackNNN" (ein Text, der nur
        // mit "ack" beginnt, ist kein ACK)
        if(n == 7 && memcmp(p, "ack", 3) == 0)
            return p[3] >= '0' && p[3] <= '9' && p[6] >= '0' && p[6] <= '9';
        return n >= 16 && p[9] == ':' && memcmp(p + 10, "ack", 3) == 0 &&
               p[13] >= '0' && p[13] <= '9';
    }
    return false;
}

// LRF W1b / D2: the node's own beacons (position/WX, HEY) are enqueued by the
// caller with these source labels and classified prio 2 (MSG_PRIO_HIGH). The
// status byte cannot discriminate (own and relayed beacons are both stored
// DONE) and ringKind is RING_KIND_OTHER for relays unless --nbrrelay is on, so
// the label is the discriminator. "kiss_pos" is deliberately NOT included: it
// carries a KISS-injected position under another SSID's source, not this
// node's own beacon. "nbr_report" is the node's own '@' HN report;
// addTxRingEntryCore() overrides it to BACKGROUND (HN-RELAY-01, every node sends HN).
// The labels do not name their frames reliably: "user_hey" is sendAPPPosition()
// (a '!' position) and "auto_pos" is sendHey() (the '@' HEY). classifyFrame()
// keys on frame[0], so the set is all-or-nothing -- never narrow it by name.
static inline bool txRingSourceIsOwnBeacon(const char *source)
{
    if(source == NULL)
        return false;
    return strcmp(source, "user_pos") == 0 || strcmp(source, "user_wx") == 0 ||
           strcmp(source, "user_hey") == 0 || strcmp(source, "auto_pos") == 0 ||
           strcmp(source, "nbr_report") == 0;
}

// KISS-RATE-01 W2: labels of frames injected over KISS (sendMessage()/sendInjectedPosition()
// with a source override). They get the KISS class MSG_PRIO_KISS (an ACK stays prio 1).
static inline bool txRingSourceIsKiss(const char *source)
{
    if(source == NULL)
        return false;
    return strcmp(source, "kiss_msg") == 0 || strcmp(source, "kiss_pos") == 0;
}

// RELAY-ORDER-01 W2: the RF relay of a received frame ("rx_relay" only; not rx_ack_fwd, udp_rx).
static inline bool txRingSourceIsRxRelay(const char *source)
{
    return source != NULL && strcmp(source, "rx_relay") == 0;
}

// frame_type (frame[0], ringBuffer[slot][2]) is only needed for prio 2: an own
// beacon is prio 2 but keeps the TTL of its frame type (position 120 s, HEY
// 180 s); every other prio-2 entry (own text) has no TTL. 0 = unknown/not given.
static inline uint32_t txRingTtlMs(uint8_t prio, uint8_t status, bool is_ack,
                                   uint8_t frame_type = 0)
{
    if(status == RING_STATUS_EXT_PENDING)
        return 0;
    if(prio == MSG_PRIO_KISS)
        return RING_TTL_KISS_MS;            // KISS-RATE-01: every status
    if(prio == MSG_PRIO_HIGH)
    {
        if(frame_type == MSG_TYPE_HEY)
            return RING_BG_MAX_AGE_MS;      // BP-03: own HEY ages in every status
        if(frame_type == MSG_TYPE_POSITION && status == RING_STATUS_DONE)
            return RING_TTL_POS_MS;
        return 0;
    }
    // BP-03 bleibt unveraendert: HEY (prio 5) altert in jedem Status (eigene HEYs
    // sind READY, nicht DONE).
    if(prio == MSG_PRIO_BACKGROUND)
        return RING_BG_MAX_AGE_MS;
    if(status != RING_STATUS_DONE)
        return 0;
    switch(prio)
    {
        case MSG_PRIO_CRITICAL:   return is_ack ? RING_TTL_ACK_MS : 0;
        case MSG_PRIO_NORMAL:     return RING_TTL_RELAY_MS;
        case MSG_PRIO_LOW:        return RING_TTL_POS_MS;
        default:                  return 0;   // prio 2 und Unbekanntes
    }
}
