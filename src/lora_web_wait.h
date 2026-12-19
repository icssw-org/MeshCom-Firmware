// lora_web_wait.h -- TDECK-LAG-01: keep LoRa TX serviced while the web server waits on a slow socket.
//
// During a web page send (web_txbuf), the request head read and the body read the loop task is
// blocked for up to seconds. loraWebWaitService() (esp32_main.cpp, nrf52_main.cpp) runs the TX half
// of the radio loop (CSMA timeout, TX gate, TX done) from that wait; RX stays parked
// (lora_rx_park.h) and is processed by the loop later, never inside the wait.
//
// The decision is a pure function (no Arduino, testable on a host): armed only around a web call,
// never re-entered, and at most once per minGapMs (wrap-safe on the 32-bit millis counter).
#ifndef LORA_WEB_WAIT_H
#define LORA_WEB_WAIT_H

#include <stdint.h>

#ifndef LORA_WEB_WAIT_MIN_GAP_MS
#define LORA_WEB_WAIT_MIN_GAP_MS 2
#endif

inline bool webWaitShouldService(bool armed, bool busy, uint32_t now, uint32_t last, uint32_t minGapMs)
{
    if (!armed || busy)
        return false;
    return (uint32_t)(now - last) >= minGapMs;
}

// Implemented where a local radio and the web server exist (esp32_main.cpp; nRF52 with HAS_NRF_ETH).
// Arm only around a web call of the loop task; disarm before the client is stopped. Both are cheap
// no-ops elsewhere.
void loraWebWaitArm(bool armed);
void loraWebWaitService(void);

// INSTRUMENT diagnostics of the armed span since the last arm(true): service runs, TX starts inside
// them, longest stretch between two runs. Filled by the implementations; read by web_txbuf.cpp.
struct LoraWebWaitStats
{
    uint32_t svc;
    uint32_t tx;
    uint32_t maxGapMs;
};
void loraWebWaitStats(LoraWebWaitStats *out);

#endif // LORA_WEB_WAIT_H
