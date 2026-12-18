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
