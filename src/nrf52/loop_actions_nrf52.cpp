// D1-10 loop scheduler: nRF52 action/enabled bodies, moved verbatim out of
// nrf52loop() (src/nrf52/nrf52_main.cpp). See src/loop_scheduler.h for the
// audit trail and why some of these are duplicated rather than shared with
// src/esp32/loop_actions_esp32.cpp.

#include <Arduino.h>
#include <configuration.h>
#include "loop_scheduler.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "batt_functions.h"
#include "lora_functions.h"
#define CET_AGE_WITH_CLOCK
#include "cet_age.h"
#include "txring_functions.h"
#include "command_functions.h"
#if defined(ENABLE_MSGSTORE)
#include "msgstore_api.h"
#endif
#include <printfdeb_functions.h>

#if defined(ENABLE_MCP23017)
#include "io_functions.h"
#endif
#if defined(ENABLE_BMP390)
#include "bmp390.h"
#include "gps_functions.h"
#include "alt_qnh.h"
#include "sens_valid.h"
#endif
#if defined(ENABLE_MC811)
#include "mcu811.h"
#endif
#if defined(ENABLE_INA226)
#include "ina226_functions.h"
#endif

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

void loopAction_retransmit(void)
{
    updateRetransmissionStatus();
#if defined(ENABLE_MSGSTORE)
    msgstoreLoop();   // S3: the main radio tick (advisor F1), not the EXTERNAL_RADIO one
#endif
    // BP-03 (DJ8MEH-RCA): age out stale BACKGROUND (HEY) ring entries
    // here, in the main-loop tick -- NOT in getNextTxSlot(), which also
    // runs on the nRF52 timer task itself (Advisor F1, the critical
    // finding this fix is named after).
    txRingAgeBackground(millis(), cetDeviceClock());
}

// ---- mcp_refresh_timer -------------------------------------------------

#if defined(ENABLE_MCP23017)
void loopAction_mcpRefresh(void)
{
    // get i/o state
    if(loopMCP23017())
    {
    }
}
#endif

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

        Serial.printf("%s;[HEAP];%lu;%lu;%lu;(mon)\n",
            getTimeString().c_str(),
            (unsigned long)freeHeap,
            (unsigned long)nrf52_heapMinFree,
            (unsigned long)nrf52_getMaxFreeBlock());
    }
}

// ---- BMP3TimeWait ----------------------------------------------------

#if defined(ENABLE_BMP390)
void loopAction_bmp3(void)
{
    if(loopBMP390())
    {
        // APP-SENS-01: a bad read never overwrites a quantity another good read stamped within the limit (sensMayWrite)
        const uint32_t now = (uint32_t)millis();
        const bool press_good = isfinite(getPress3()) && getPress3() > 0.0;   // a pressure of 0 is no reading
        if(sensMayWrite(SENSQ_PRES, press_good, now))
        {
            meshcom_settings.node_press = getPress3();
            if(press_good)
                sensStamp(SENSQ_PRES, now);
        }
        if(!aht20_found)
        {
            const bool temp_good = isfinite(getTemp3());
            if(sensMayWrite(SENSQ_TEMP, temp_good, now))
            {
                meshcom_settings.node_temp = getTemp3();
                node_temp_ok = temp_good;   // concept B.8: loopBMP390() delivered
                if(temp_good)
                    sensStamp(SENSQ_TEMP, now);
            }
        }
        // ALT-QNH wave 6b: one QNH formula (0.0 = unknown). /F= is the barometric altitude against the base
        // (bmp390BaseSet via baroBaseRelatch), the same meaning as on BMx280/BME680; 0 until a base exists.
        const float qnh_bmp3 = qnhFromQfe((float)getPress3(), (float)getTemp3(), nodeAltNow());
        if(sensMayWrite(SENSQ_QNH, press_good && isfinite(qnh_bmp3), now))
        {
            meshcom_settings.node_press_asl = isfinite(qnh_bmp3) ? qnh_bmp3 : 0.0f;
            if(press_good && isfinite(qnh_bmp3))
                sensStamp(SENSQ_QNH, now);
        }
        baroBaseEnsure();   // a stored altitude anchors the base before the altitude is read
        const int alt_bmp3 = getPressALT3();
        if(sensMayWrite(SENSQ_ALT, press_good && alt_bmp3 != 0, now))   // 0 = no base yet
        {
            meshcom_settings.node_press_alt = alt_bmp3;
            if(press_good && alt_bmp3 != 0)
                sensStamp(SENSQ_ALT, now);
        }
    }
}
#endif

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

void loopAction_mcu811(void)
{
    // read MCU-811 Sensor
    if(loopMCU811())
    {
        meshcom_settings.node_co2 = geteCO2();
        if(isfinite(geteCO2()))
            sensStamp(SENSQ_CO2, (uint32_t)millis());   // APP-SENS-01: loopMCU811() is true only for a good read

        if(wx_shot)
        {
            commandAction((char*)"--wx", isPhoneReady, true);
            wx_shot = false;
        }
    }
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

void loopAction_ina226(void)
{
    // read INA Sensor
    if(loopINA226())
    {
        // APP-SENS-01: after a bus error the library returns 0 for all four: that is no reading, it does not overwrite a
        // value read within the limit (sensMayWrite), and it never stamps
        const uint32_t now = (uint32_t)millis();
        const bool ina_good = ina226ReadOk();
        if(sensMayWrite(SENSQ_INA, ina_good, now))
        {
            meshcom_settings.node_vbus = getvBUS();
            meshcom_settings.node_vshunt = getvSHUNT();
            meshcom_settings.node_vcurrent = getvCURRENT();
            meshcom_settings.node_vpower = getvPOWER();
            if(ina_good)
                sensStamp(SENSQ_INA, now);
        }
    }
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
