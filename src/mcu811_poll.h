// SENS-06: non-blocking CCS811 ready probe (pure, host-testable). No delay(), no I/O.
#ifndef MCU811_POLL_H
#define MCU811_POLL_H

#include <stdint.h>

#define MCU811_READY_BUDGET_MS 5000UL

enum Mcu811Poll { MCU811_POLL_WAIT = 0, MCU811_POLL_READY = 1, MCU811_POLL_GIVE_UP = 2 };

// startMs: millis() when setup began the sensor; nowMs: current millis();
// available: ccs.available(). Unsigned subtraction survives millis() wrap.
inline Mcu811Poll mcu811PollReady(uint32_t startMs, uint32_t nowMs, bool available)
{
    if (available)
        return MCU811_POLL_READY;
    if ((uint32_t)(nowMs - startMs) > MCU811_READY_BUDGET_MS)
        return MCU811_POLL_GIVE_UP;
    return MCU811_POLL_WAIT;
}

#endif
