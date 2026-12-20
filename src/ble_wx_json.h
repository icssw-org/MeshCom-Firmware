#pragma once
// Fixed keys of the phone register "W" (weather).

#include <math.h>
#include <ArduinoJson.h>

// ArduinoJson writes NaN and Inf as null, and the app calls toFixed() on these values without a check.
static inline float jsonFinite(float v) { return isfinite(v) ? v : 0.0f; }
static inline double jsonFinite(double v) { return isfinite(v) ? v : 0.0; }

// The phone app reads every key below unconditionally; a missing key or a null crashes its Info
// page. So each key is always sent, 0 = no value (the app hides QNH at 0). S is s_meshcom_settings.
template <class S>
static inline void bleWxFixedKeys(JsonDocument &wdoc, const S &s)
{
    wdoc["TYP"] = "W";
    wdoc["TEMP"] = jsonFinite(s.node_temp);
    wdoc["TOFFI"] = jsonFinite(s.node_tempi_off);
    wdoc["TOUT"] = jsonFinite(s.node_temp2);
    wdoc["TOFFO"] = jsonFinite(s.node_tempo_off);
    wdoc["HUM"] = jsonFinite(s.node_hum);
    wdoc["PRES"] = jsonFinite(s.node_press);
    wdoc["QNH"] = jsonFinite(s.node_press_asl);
    wdoc["ALT"] = s.node_press_alt;
    wdoc["GAS"] = jsonFinite(s.node_gas_res);
    wdoc["CO2"] = jsonFinite(s.node_co2);
    wdoc["VBUS"] = jsonFinite(s.node_vbus);
    wdoc["VSHUNT"] = jsonFinite(s.node_vshunt);
    wdoc["VAMP"] = jsonFinite(s.node_vcurrent);
    wdoc["VPOW"] = jsonFinite(s.node_vpower);
}

// APP-SENS-01: validity of the quantities, directly after the fixed keys (so the 244 byte limit drops the optional keys
// below first). Both are integers, always sent. Bits (src/sens_valid.h): 0 TEMP, 1 TOUT, 2 HUM, 3 PRES, 4 QNH, 5 ALT,
// 6 GAS, 7 CO2, 8 INA226 (VBUS, VSHUNT, VAMP, VPOW), 9 UVI, 10 wind (WSPD, WGST).
//   VOK   quantities with a valid current reading (a real 0 included)
//   VBAD  quantities a switched-on sensor should deliver but does not (the app shows the row as "sensor not responding")
// A bit is never in both; neither = no sensor for it. The values above stay as they are.
static inline void bleWxValidKeys(JsonDocument &wdoc, uint16_t vok, uint16_t vbad)
{
    wdoc["VOK"] = (unsigned)vok;
    wdoc["VBAD"] = (unsigned)vbad;
}
