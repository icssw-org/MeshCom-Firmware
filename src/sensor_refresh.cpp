// SENS-07: one rate-limited fresh sensor read when a weather view opens. See sensor_refresh.h.
// The read bodies below are the ones the main loops (esp32_main.cpp, nrf52_main.cpp) call on their own timers:
// loop and refresh share one implementation, there is no second copy.
#include <Arduino.h>
#include <mesh_log.h>

#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "loop_scheduler.h"
#include "command_functions.h"
#include "sensor_refresh.h"
#include "instrument.h"
#include "printfdeb_functions.h"
#include "gps_functions.h"   // nodeAltNow(), baroBaseEnsure()
#include "alt_qnh.h"
#include "sens_valid.h"
#include "bmx280.h"
#include "aht20.h"
#if defined(ENABLE_SHT21) && !defined(NRF52_SERIES)   // the nRF52 loop never read the SHT21: keep that
#define SENS_SHT21 1
#include "sht21.h"
#endif
#if defined(ENABLE_BMP390)
#include "bmp390.h"
#endif
#if defined(ENABLE_LTR390)
#include "ltr390.h"
#include "wx_avg.h"
#include "pos_uv_tag.h"
#endif
#if defined(ENABLE_INA226)
#include "ina226_functions.h"
#endif
#ifdef OneWire_GPIO
#include <onewire_functions.h>
#endif

// INSTRUMENT builds: an instr.sensor line per sensor read of a refresh, to tune SENSOR_REFRESH_MIN_GAP_MS.
#if INSTRUMENT_ENABLED
#define SENS_TIMED(name, stmt) do { const uint32_t t0_ = millis(); stmt; \
        mlog('D', "instr.sensor name=%s took_ms=%lu", name, (unsigned long)(millis() - t0_)); } while(0)
#else
#define SENS_TIMED(name, stmt) do { stmt; } while(0)
#endif

unsigned long uvTimeWait = 0;

// ---------------------------------------------------------------- shared read bodies

unsigned long sensorReadOneWire(void)
{
    unsigned long lreduction = 0;
#ifdef OneWire_GPIO
    if(one_found)
    {
        if(loop_onewire_ds18())
        {
            one_start = 0;
        }
        else
        {
            if(one_start > 0)
                lreduction = 29000;
        }
    }

    loop_onewire_dht();   // DHT-PROBE-01: gates itself (found or probe tries left)
#endif
    return lreduction;
}

void sensorReadUv(bool keep_on_miss)
{
#if defined(ENABLE_LTR390)
    uint32_t uvRaw = 0;
    float uvi = 0.0f;
    if(ltr390Read(&uvRaw, &uvi))
    {
        wx_uv_raw = uvRaw;
        wx_uv_last = uvi;
        posUvSampled(&wx_uv_state, (uint32_t)millis());   // POS-CFG-01 w3: /S= may go on air from this reading
        wxMeanAdd(&wx_uv_mean, uvi);
        if(isfinite(uvi) && uvRaw < 0xFFFFFu)   // APP-SENS-01: a good read; the full-scale raw value (20 bit) is a saturated sensor
            sensStamp(SENSQ_UVI, (uint32_t)millis());
    }
    else if(!keep_on_miss)
        posUvInvalidate(&wx_uv_state);   // a failed read keeps no old value alive for /S=
    // keep_on_miss (view refresh): ltr390Read() is false while the 500 ms measurement is not ready yet, so a refresh
    // shortly after the loop's read keeps the last value instead of wiping UV for the next 60 s.
#else
    (void)keep_on_miss;
#endif
}

bool sensorBmxGroupPresent(void)
{
#if defined(ENABLE_BMX280) || defined(ENABLE_AHT20) || defined(SENS_SHT21)
    if(((bBMPON || bBMEON) && bmx_found) || (bAHT20ON && aht20_found))
        return true;
    #if defined(SENS_SHT21)
    if(bSHT21ON && sht21_found)
        return true;
    #endif
#endif
    return false;
}

unsigned long sensorReadBmxGroup(void)
{
    unsigned long lreduction = 0;

    const uint32_t now = (uint32_t)millis();   // APP-SENS-01: sensMayWrite(): a bad read never overwrites a fresh good one
    (void)now;

#if defined(ENABLE_BMX280)
    if(loopBMX280())
    {
        // the driver writes a 0.0 fallback for a NaN read: the temperature says so (getTempOk), and it stands for all three
        const bool bmx_good = getTempOk();
        const bool press_good = bmx_good && getPress() > 0.0f;   // a pressure of 0 is no reading

        if(!aht20_found && !bmp3_found && sensMayWrite(SENSQ_TEMP, bmx_good, now))
        {
            meshcom_settings.node_temp = getTemp();
            node_temp_ok = bmx_good;   // concept B.8: a NaN read is the 0.0 fallback, not a reading
            if(bmx_good)
                sensStamp(SENSQ_TEMP, now);
        }

        // a BMP280 has no humidity: its 0 is never a good read, so it cannot replace the DHT's (the former dht_ok special case)
        if(!aht20_found && sensMayWrite(SENSQ_HUM, bmx_is_bme && bmx_good, now))
        {
            meshcom_settings.node_hum = getHum();
            if(bmx_is_bme && bmx_good)
                sensStamp(SENSQ_HUM, now);
        }

        if(!bmp3_found)
        {
            // ALT-QNH wave 6b: one QNH formula; 0.0 = unknown (no altitude). node_press_alt is the
            // barometric altitude against the base (bmxBaseSet, baroBaseEnsure) and stays 0 until a base exists.
            const float qnh_bmx = qnhFromQfe(getPress(), getTemp(), nodeAltNow());
            baroBaseEnsure();   // a stored altitude anchors the base before the altitude is read
            const int alt_bmx = getPressALT();
            if(sensMayWrite(SENSQ_PRES, press_good, now))
            {
                meshcom_settings.node_press = getPress();
                if(press_good)
                    sensStamp(SENSQ_PRES, now);
            }
            if(sensMayWrite(SENSQ_QNH, press_good && isfinite(qnh_bmx), now))
            {
                meshcom_settings.node_press_asl = isfinite(qnh_bmx) ? qnh_bmx : 0.0f;
                if(press_good && isfinite(qnh_bmx))
                    sensStamp(SENSQ_QNH, now);
            }
            if(sensMayWrite(SENSQ_ALT, press_good && alt_bmx != 0, now))   // 0 = no base yet
            {
                meshcom_settings.node_press_alt = alt_bmx;
                if(press_good && alt_bmx != 0)
                    sensStamp(SENSQ_ALT, now);
            }
        }

        bmx_start = 0;
    }
    else
    {
        if(bmx_start > 0)
            lreduction = 58000;
    }
#endif

#if defined(ENABLE_AHT20)
    if(loopAHT20())
    {
        const bool t_good = isfinite(getAHT20Temp()), h_good = isfinite(getAHT20Hum());
        if(sensMayWrite(SENSQ_TEMP, t_good, now))
        {
            meshcom_settings.node_temp = getAHT20Temp();
            node_temp_ok = t_good;   // concept B.8: loopAHT20() delivered
            if(t_good)
                sensStamp(SENSQ_TEMP, now);
        }
        if(sensMayWrite(SENSQ_HUM, h_good, now))
        {
            meshcom_settings.node_hum = getAHT20Hum();
            if(h_good)
                sensStamp(SENSQ_HUM, now);
        }
    }
    else if(bAHT20ON && aht20_found && sensMayWrite(SENSQ_TEMP, false, now))
        node_temp_ok = false;   // concept B.8: failed read and no other good temperature: the old value is no reading
#endif

#if defined(SENS_SHT21)
    if(loopSHT21())
    {
        const bool t_good = isfinite(getSHT21Temp()), h_good = isfinite(getSHT21Hum());
        if(sensMayWrite(SENSQ_TOUT, t_good, now))
        {
            meshcom_settings.node_temp2 = getSHT21Temp();
            node_temp2_ok = t_good;   // concept B.8: loopSHT21() delivered
            if(t_good)
                sensStamp(SENSQ_TOUT, now);
        }
        if(sensMayWrite(SENSQ_HUM, h_good, now))
        {
            meshcom_settings.node_hum = getSHT21Hum();
            if(h_good)
                sensStamp(SENSQ_HUM, now);
        }
    }
    else if(bSHT21ON && sht21_found && sensMayWrite(SENSQ_TOUT, false, now))
        node_temp2_ok = false;   // concept B.8: failed read and no other good outdoor temperature: the old value is no reading
#endif

    return lreduction;
}

// ---------------------------------------------------------------- the refresh

bool sensorRefreshNow(uint32_t now_ms)
{
    static uint32_t s_last_ms = 0;
    static bool s_ever = false;

    if(!sensorRefreshDue(now_ms, s_last_ms, s_ever, SENSOR_REFRESH_MIN_GAP_MS))
        return false;
    s_last_ms = now_ms;   // stamp first: a nested call (--wx hand-off below) is skipped by the gap
    s_ever = true;

    // Each read also restarts the loop's own timer of that sensor, so the loop does not read again right after.

#ifdef OneWire_GPIO
    #if defined(ESP32)
    if(bONEWIRE && tx_is_active == false && is_receiving == false)   // as the ESP32 loop: no 1-Wire timing while the PA is on
    #else
    if(bONEWIRE)
    #endif
    if(one_start == 0)   // a DS18B20 conversion in flight (<750 ms) must not be read early or aborted by ds.reset()
    {
        unsigned long lr = 0;
        SENS_TIMED("onewire", lr = sensorReadOneWire());
        onewireTimeWait = millis() - lr;
    }
#endif

#if defined(ENABLE_LTR390)
    if(bUVON && ltr390_found)
    {
        uvTimeWait = millis();
        SENS_TIMED("ltr390", sensorReadUv(true));
    }
#endif

    // wind is skipped (the 1 s accumulation window of the loop gives km/h; a forced read would corrupt mean and gust),
    // MCU811/CCS811 is skipped (calibration and availability window), BME680 is skipped (asynchronous: the loop
    // starts a measurement and reads it later, the last value stays).

    if(sensorBmxGroupPresent())
    {
        unsigned long lr = 0;
        SENS_TIMED("bmx_aht_sht", lr = sensorReadBmxGroup());
        BMXTimeWait = millis() - lr;
    }

#if defined(ENABLE_BMP390)
    if(loopEnabled_bmp3())
    {
        SENS_TIMED("bmp390", loopAction_bmp3());
        BMP3TimeWait = millis();
    }
#endif

#if defined(ENABLE_INA226)
    if(loopEnabled_ina226())
    {
        SENS_TIMED("ina226", loopAction_ina226());
        INA226TimeWait = millis();
    }
#endif

    // No wx_shot hand-off here: the refresh can run from inside commandAction("--wx"), and a nested "--wx" would send
    // the WX report twice. The loop's next sensor tick still hands a pending request on.
    return true;
}
