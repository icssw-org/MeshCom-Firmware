// D1-10 loop scheduler: the action bodies that are the same on ESP32 and nRF52.
// What differs per platform (enabled() gates, heap monitor, battery) stays in
// src/esp32/loop_actions_esp32.cpp and src/nrf52/loop_actions_nrf52.cpp.

#include <Arduino.h>
#include <configuration.h>
#include "loop_scheduler.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "lora_functions.h"
#define CET_AGE_WITH_CLOCK
#include "cet_age.h"
#include "txring_functions.h"
#include "command_functions.h"
#if defined(ENABLE_MSGSTORE)
#include "msgstore_api.h"
#endif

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

// ---- retransmit_timer -------------------------------------------------

void loopAction_retransmit(void)
{
    updateRetransmissionStatus();
#if defined(ENABLE_MSGSTORE)
    msgstoreLoop();   // S3: the main radio tick (advisor F1), not the EXTERNAL_RADIO one
#endif
    // BP-03 (DJ8MEH-RCA): age out stale BACKGROUND (HEY) ring
    // entries here, in the main-loop tick -- NOT in getNextTxSlot(),
    // which also runs on the nRF52 timer task (Advisor F1).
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
// Third argument of commandAction(), rxFromPhone: true = the reply to --wx goes to
// the phone only, false = it is printed on the serial console as well.
#if defined(ESP32)
static constexpr bool MCU811_WX_RX_FROM_PHONE = false;
#else
static constexpr bool MCU811_WX_RX_FROM_PHONE = true;
#endif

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
            commandAction((char*)"--wx", isPhoneReady, MCU811_WX_RX_FROM_PHONE);
            wx_shot = false;
        }
    }
}
#endif

// ---- INA226TimeWait ----------------------------------------------------

#if defined(ENABLE_INA226)
void loopAction_ina226(void)
{
    // read INA226 Sensor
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
