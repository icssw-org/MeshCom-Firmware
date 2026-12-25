// a read can succeed on the bus and still deliver nonsense (reported: -138.8 C with 1540 hPa from a BMP280).
// Limits of the BMP280, BME280, BME680 and BMP390 data sheets; NaN is outside every range. Temperature as the sensor
// reports it, before node_tempi_off is added. A value outside is no reading, like a NaN: the caller's validity rules
// (sensMayWrite) keep it away from display, app, telemetry and APRS.
#pragma once

#define SENS_BOSCH_TEMP_MIN_C (-40.0f)
#define SENS_BOSCH_TEMP_MAX_C 85.0f
#define SENS_BOSCH_PRESS_MIN_HPA 300.0f
#define SENS_BMX_PRESS_MAX_HPA 1100.0f      // BMP280, BME280, BME680
#define SENS_BMP390_PRESS_MAX_HPA 1250.0f

static inline bool sensTempPlausible(float t_c)
{
    return t_c >= SENS_BOSCH_TEMP_MIN_C && t_c <= SENS_BOSCH_TEMP_MAX_C;
}

// The pressure is computed with the temperature of the same measurement: without a plausible one it means nothing.
static inline bool sensPressPlausible(float press_hpa, float t_c, float max_hpa)
{
    return sensTempPlausible(t_c) && press_hpa >= SENS_BOSCH_PRESS_MIN_HPA && press_hpa <= max_hpa;
}
