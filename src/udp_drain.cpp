#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // Ethernet only on nRF52; host twins do not define NRF52_SERIES
#include <Arduino.h>
#include <mesh_log.h>
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <lora_functions.h>
#include <printfdeb_functions.h>
#include <debugconf.h>
#include "udp_drain.h"
#include "udp_hold.h"

extern uint8_t err_cnt_udp_tx;   // udp_functions.cpp (ESP32), nrf52_main.cpp (nRF52)
// Re-decode scratch of the drain, its only user.
static uint8_t convBuffer[UDP_TX_BUF_SIZE + 50];
// DR-25: the outbound leak logger (lora_functions.cpp).
void logTxLeakUnconfigured(const char *call);

void udpDrainOne(const UdpDrainPort &port, bool busy)
{
    if(bf_empty(&udpOutRing))
        return;

    if(port.pending)
        port.pending();

    if(busy)
    {
        DEBUG_MSG("UDP", "UDP busy. Sending asap");
        return;
    }

    // CONC-16: work on a copy. addUdpOutBuffer() can evict this frame while the
    // (slow) send runs (on nRF52 from OnRxDone in the _lora_task, C-01).
    // Byte 0 holds the length, the payload starts at offset 1. Larger than a
    // frame and zero-filled, so the decode copy below is deterministic.
    static uint8_t udpSnapshot[UDP_TX_BUF_SIZE+64];
    memset(udpSnapshot, 0, sizeof(udpSnapshot));
    uint16_t myGen;
    // F2-5: generation and frame under ONE lock.
    uint16_t msg_len = bf_peek_gen(&udpOutRing, udpSnapshot + 1, sizeof(udpSnapshot) - 1, &myGen);
    udpSnapshot[0] = (uint8_t)msg_len;

    // Bench outage (--udphold outage on, INSTRUMENT builds): behave as if the
    // server were dead, the frame is consumed without being sent. The flag is
    // never set outside such a build (udp_hold.h).
    if(udpHoldBenchOutage())
    {
        bf_pop_if(&udpOutRing, myGen);
        return;
    }

    // DR-24: one send result, never a retry. A failed frame is still decoded,
    // logged (DR-22) and dropped.
    if(port.send(udpSnapshot + 1, msg_len))
    {
        err_cnt_udp_tx = 0;   // MAX_ERR_UDP_TX counts CONSECUTIVE failures
    }
    else
    {
        port.sendFailed(msg_len);

        err_cnt_udp_tx++;
        // if we have too much errors sending, reset UDP
        if (err_cnt_udp_tx >= MAX_ERR_UDP_TX)
        {
            err_cnt_udp_tx = 0;
            port.tooManyErrors();
        }
    }

    // The slot holds msg_len bytes: a 36 byte UDP DATA header, then the APRS
    // frame. The APRS length is therefore msg_len-36.
    uint16_t aprs_len = (msg_len > 36) ? (uint16_t)(msg_len - 36) : 0;
    memcpy(convBuffer, udpSnapshot + 1 + 36, aprs_len);

    if(aprs_len > 0 && (convBuffer[0] == 0x3A || convBuffer[0] == 0x21 || convBuffer[0] == 0x40))
    {
        struct aprsMessage aprsmsg;

        // print which message type we got
        decodeAPRS(convBuffer, aprs_len, aprsmsg);

        // RX-01, DR-25: the frame is already sent, so this cannot stop it. It
        // detects that the primary guard (OnRxDone) let an unconfigured source
        // into the ring, and counts it under its own marker, not the RX drop
        // counter (which means the opposite: a frame really was stopped).
        if(isUnconfiguredCall(aprsmsg.msg_source_call))
        {
            logTxLeakUnconfigured(aprsmsg.msg_source_call);
        }
        // DR-26: bDisplayInfo gates the print; bDisplayVia must never add a
        // line that --info off would have suppressed.
        else if(bDisplayInfo)
        {
            printBuffer_aprs(PKT_TX, "udp", aprsmsg);
        }
    }

    // CONC-16: take the frame out only if it is still the same one. If a writer
    // evicted it during the send, the generation differs and a plain pop would
    // drop the next frame (byte_fifo.h, tail_gen). F2-5: compare and pop under
    // one lock.
    bf_pop_if(&udpOutRing, myGen);
}
#endif
