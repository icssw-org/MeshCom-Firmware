// APP-SENS-01: the expectation behind VOK / VBAD of the phone register "W" (rules in sens_valid.h).
// A quantity is EXPECTED when a switched-on sensor that is compiled into this build should deliver it, respecting
// what the sensor can (BMP280: no humidity) and which writer the loop really lets win (the same gates as the loop
// bodies in sensor_refresh.cpp, loop_actions_*.cpp, bme680.cpp, onewire_functions.cpp, nrf52_main.cpp getPRESSURE).
#include <Arduino.h>

#include "configuration.h"
#include "loop_functions_extern.h"
#include "alt_qnh.h"
#include "gps_functions.h"   // nodeAltNow()
#include "sens_valid.h"

void sensMasksNow(uint32_t now_ms, uint16_t *vok, uint16_t *vbad)
{
    uint16_t found = 0, missing = 0;
    // QNH needs a station altitude (no sensor fault otherwise: no row); ALT needs a base: it is expected only once it
    // was valid (node_press_alt is 0 until a base exists, a real 0 m is not told apart)
    const uint16_t qnh = altKnown(nodeAltNow()) ? SENS_BIT(SENSQ_QNH) : 0u;
    const uint16_t alt = sensStamps()[SENSQ_ALT] ? SENS_BIT(SENSQ_ALT) : 0u;
    const uint16_t press = (uint16_t)(SENS_BIT(SENSQ_PRES) | qnh | alt);
    (void)press;   // sensors compiled out (T114, T-Echo) leave it unused

    // sensors that put their temperature into TEMP take precedence in this order: AHT20, BMP390, BMx280 (loop gates)
#if defined(ENABLE_BMX280)
    if (bBMPON || bBMEON)
    {
        uint16_t q = 0;
        if (!aht20_found && !bmp3_found)
            q |= SENS_BIT(SENSQ_TEMP);
        if ((bmx_found ? bmx_is_bme : bBMEON) && !aht20_found)   // a BMP280 has no humidity
            q |= SENS_BIT(SENSQ_HUM);
        if (!bmp3_found)
            q |= press;
        (bmx_found ? found : missing) |= q;
    }
#endif
#if defined(ENABLE_BMP390)
    if (bBMP3ON)
        (bmp3_found ? found : missing) |= (uint16_t)(press | (aht20_found ? 0u : SENS_BIT(SENSQ_TEMP)));
#endif
#if defined(ENABLE_BMX680)
    if (bBME680ON)
        (bme680_found ? found : missing) |= (uint16_t)(SENS_BIT(SENSQ_TEMP) | SENS_BIT(SENSQ_HUM) | SENS_BIT(SENSQ_GAS) | press);
#endif
#if defined(ENABLE_AHT20)
    if (bAHT20ON)
        (aht20_found ? found : missing) |= (uint16_t)(SENS_BIT(SENSQ_TEMP) | SENS_BIT(SENSQ_HUM));
#endif
#if defined(ENABLE_SHT21) && !defined(NRF52_SERIES)
    if (bSHT21ON)
        (sht21_found ? found : missing) |= (uint16_t)(SENS_BIT(SENSQ_TOUT) | SENS_BIT(SENSQ_HUM));
#endif
#if defined(LPS33)
    if (bLPS33)   // no found flag: a chip that is not there simply never delivers (grace period, then bad)
        found |= (uint16_t)(SENS_BIT(SENSQ_TEMP) | SENS_BIT(SENSQ_PRES) | qnh);
#endif
#if defined(OneWire_GPIO)
    if (bONEWIRE)
    {
        // DHT (TEMP, HUM) once it delivered; otherwise the sensor on the pin is a DS18 (TOUT). A pin that never gave
        // either is taken for a DS18 (nothing on the wire tells the two apart), with the boot grace period.
        if (dht_found)
            found |= (uint16_t)(SENS_BIT(SENSQ_TEMP) | SENS_BIT(SENSQ_HUM));
        else if (one_found)
            found |= SENS_BIT(SENSQ_TOUT);
    }
#endif
#if defined(ENABLE_MC811)
    if (bMCU811ON)
        (mcu811_found ? found : missing) |= SENS_BIT(SENSQ_CO2);
#endif
#if defined(ENABLE_INA226)
    if (bINA226ON)
        (ina226_found ? found : missing) |= SENS_BIT(SENSQ_INA);
#endif
#if defined(ENABLE_LTR390)
    if (bUVON)   // valid by the stamp of sensorReadUv(): the telemetry empties the mean window, a failed read keeps it
        (ltr390_found ? found : missing) |= SENS_BIT(SENSQ_UVI);
#endif
#if defined(ENABLE_WIND)
    if (bWINDON)   // valid by the stamp of the 1 s tick in esp32_main.cpp; calm air is a real 0
        found |= SENS_BIT(SENSQ_WIND);
#endif
    sensMasks(now_ms, sensStamps(), found, missing, vok, vbad);
}
