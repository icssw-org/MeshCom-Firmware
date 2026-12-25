#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"

#include <Arduino.h>

#include <Wire.h>

#include <mcu811.h>
#include "mcu811_poll.h"

#define I2C_ADDRESS_A 0x5A
#define I2C_ADDRESS_B 0x5B

uint8_t mcu811_i2c_address = 0x00;

#include <Adafruit_SSD1306.h>
#include "Adafruit_CCS811.h"

Adafruit_CCS811 ccs;

unsigned long MCU811TimeWait = 0;

float fTVOC = 0.0;
float ftCO2 = 0.0;
float feCO2 = 0.0;

static uint32_t mcu811_cal_start = 0;
static bool mcu811_cal_pending = false;

// Calibrates once available() is true. Returns true when the sensor is calibrated,
// false while it is still warming up (mcu811_found stays true) or after give-up
// (mcu811_found=false, as the former blocking setup reported "not found").
static bool mcu811CalibrateIfReady()
{
    if(!mcu811_cal_pending)
        return true;

    switch(mcu811PollReady(mcu811_cal_start, (uint32_t)millis(), ccs.available()))
    {
        case MCU811_POLL_WAIT:
            return false;
        case MCU811_POLL_GIVE_UP:
            Serial.println("[INIT]...MCU-811 not found");
            mcu811_cal_pending=false;
            mcu811_found=false;
            return false;
        default:
            break;
    }

    float temp = ccs.calculateTemperature();
    ccs.setTempOffset(temp - 25.0);

    Serial.println("[INIT]...MCU-811 set");
    mcu811_cal_pending=false;
    return true;
}

bool setupMCU811()
{  
    mcu811_found=false;

    if(!bMCU811ON)
    {
        meshcom_settings.node_co2=0.0;
        return false;
    }

    if(!ccs.begin(0x5A))
    {
        Serial.println("[INIT]... Failed to start sensor MCU-811! Please check your wiring.");
        return false;
    }

    // SENS-06: no blocking wait. The sensor is started here; the temperature
    // calibration waits for available() in loopMCU811() (deadline MCU811_READY_BUDGET_MS).
    mcu811_cal_start=millis();
    mcu811_cal_pending=true;
    mcu811_found=true;

    mcu811CalibrateIfReady();

    return mcu811_found;
}


bool loopMCU811()
{
    if(!bMCU811ON || !mcu811_found)
    {
        meshcom_settings.node_co2=0.0;
        return false;
    }

	{
        // stray stop condition (no beginTransmission before it); a failure is logged once, polling goes on
        static bool bStopLogged = false;
        uint8_t stopErr = Wire.endTransmission(true);
        if(stopErr != 0 && !bStopLogged)
        {
            bStopLogged = true;
            Serial.printf("[LOOP]...MCU-811 bus stop error %u\n", (unsigned)stopErr);
        }
    }

    if(!mcu811CalibrateIfReady())
        return false;

    if(!ccs.available())
    {
        // keep the previous values, retry on the next interval (no sleeping)
        Serial.println("[LOOP]...MCU-811 not available");
        return false;
    }

    ftCO2 = ccs.calculateTemperature();
    
    uint8_t i = ccs.readData();

    if(DBG_WX)
        Serial.printf("ftCO2:%f retcod:%i\n", ftCO2, i);
    
    if(i == 0)   // the library returns 0 on success, the chip's error byte otherwise (APP-SENS-01)
    {
        if(DBG_WX)
        {
            Serial.print("CO2temp: ");
            Serial.print(ftCO2);
            Serial.print(" °C, eCO2: ");
        }

        feCO2 = ccs.geteCO2();

        if(DBG_WX)
        {
            Serial.print(feCO2);
            Serial.print(" ppm, TVOC: ");      
        }

        fTVOC = ccs.getTVOC();
        
        if(DBG_WX)
        {
            Serial.println(fTVOC);
        }
    }
    else
    {
        Serial.println("[LOOP]...ERROR readData from MCU-811!");
        return false;
    }

    return true;
}

float geteCO2()
{
	return feCO2;
}

float getGasTemp()
{
	return ftCO2;
}

float getTVOC()
{
	return fTVOC;
}
