// D1-10 loop scheduler: nRF52 enabled() gates, heap monitor and battery bodies.
// The action bodies both platforms share are in src/loop_actions_common.cpp;
// see src/loop_scheduler.h for the audit trail.

#include <Arduino.h>
#include <configuration.h>
#include "loop_scheduler.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "batt_functions.h"
#include <printfdeb_functions.h>
#include <mesh_log.h>

// heapMonTimer body reads/writes these, un-static'd in nrf52_main.cpp for
// this reason (see the comment there).
extern uint32_t nrf52_getFreeHeap(void);
extern uint32_t nrf52_getMaxFreeBlock(void);
extern uint32_t nrf52_heapMinFree;
extern uint32_t nrf52_heapFree;

// ---- retransmit_timer -------------------------------------------------

bool loopEnabled_retransmit(void)
{
    // nrf52loop() runs this block unconditionally (no bRadio guard, unlike
    // ESP32 -- see loop_scheduler.h).
    return true;
}

// ---- heapMonTimer --------------------------------------------------------

bool loopEnabled_heapMon(void)
{
    bool on = !bDisplayLog;

    // Old code's zero-check was nested inside `if(!bDisplayLog)` on nRF52
    // (unlike ESP32, where it is unconditional -- see loop_scheduler.h), so
    // it must only run while `on` is true here too.
    if (on && heapMonTimer == 0)
        heapMonTimer = millis();

    return on;
}

void loopAction_heapMon(void)
{
    uint32_t freeHeap = nrf52_getFreeHeap();

    if(nrf52_heapFree != freeHeap)
    {
        nrf52_heapFree = freeHeap;

        if (freeHeap < nrf52_heapMinFree) nrf52_heapMinFree = freeHeap;

        mlog('I', "sys.heap free=%lu min=%lu max_alloc=%lu tag=mon",
            (unsigned long)freeHeap,
            (unsigned long)nrf52_heapMinFree,
            (unsigned long)nrf52_getMaxFreeBlock());
    }
}

// ---- MCU811TimeWait ----------------------------------------------------

#if defined(ENABLE_MC811)
bool loopEnabled_mcu811(void)
{
    bool on = bMCU811ON && mcu811_found;

    // nRF52-only seed (ESP32 never had this zero-check -- see
    // loop_scheduler.h), nested inside the same guard as the original.
    if (on && MCU811TimeWait == 0)
        MCU811TimeWait = millis() - 10000;

    return on;
}
#endif

// ---- INA226TimeWait ----------------------------------------------------

#if defined(ENABLE_INA226)
bool loopEnabled_ina226(void)
{
    // nRF52 has no `&& ina226_found` on this guard (unlike ESP32 -- see
    // loop_scheduler.h); pre-existing platform difference, kept as-is.
    bool on = bINA226ON;

    // Same seed as ESP32, nested the same way (see loop_actions_esp32.cpp).
    if (on && INA226TimeWait == 0)
        INA226TimeWait = millis() - 10000;

    return on;
}
#endif

// ---- BattTimeWait ----------------------------------------------------
// The scheduler entry is the 100 ms TICK of the battery sampler, not a 30 s
// read (loopInterval_battCheck, see src/loop_scheduler.h). enabled() carries
// the `tx_is_active == false && is_receiving == false` guard: a tick that
// falls into a TX/RX window is skipped, which is the battery concept's "no
// samples during TX". What is actually sampled, and how often, is decided by
// batt_pipeline.h battSchedTick() inside read_batt() (batt_function_old.cpp).

void loopAction_battCheck(void)
{
    // read_batt() returns the FILTERED mV, cached between its own samples.
    global_batt = read_batt();
    global_proz = mv_to_percent(global_batt);
}
