#pragma once
// Phone registers "SE" and "S1" (sensor settings), built from plain flags so the host can serialise the real bytes
//. command_functions.cpp fills the structs from its globals, the key order and value types
// are the ones the app has always received. Header-only, no globals.

#include <ArduinoJson.h>

// SE: which sensors are switched on / found. Types are the JSON value types (bool, int).
struct BleSensSE
{
    bool bme = false, bmp = false, bmp3 = false, bmp3f = false, aht = false, ahtf = false, bmxf = false;
    bool b680 = false, f680 = false, b811 = false, f811 = false, ss = false, lps33 = false, ow = false;
    int owpin = 0;
    bool owf = false;
    int userpin = 0;
};

static inline void bleSensSE(JsonDocument &sensdoc, const BleSensSE &f)
{
    sensdoc["TYP"] = "SE";
    sensdoc["BME"] = f.bme;
    sensdoc["BMP"] = f.bmp;
    sensdoc["BMP3"] = f.bmp3;
    sensdoc["BMP3F"] = f.bmp3f;
    sensdoc["AHT"] = f.aht;
    sensdoc["AHTF"] = f.ahtf;
    sensdoc["BMXF"] = f.bmxf;
    sensdoc["680"] = f.b680;
    sensdoc["680F"] = f.f680;
    sensdoc["811"] = f.b811;
    sensdoc["811F"] = f.f811;
    sensdoc["SS"] = f.ss;
    sensdoc["LPS33"] = f.lps33;
    sensdoc["OW"] = f.ow;
    sensdoc["OWPIN"] = f.owpin;
    sensdoc["OWF"] = f.owf;
    sensdoc["USERPIN"] = f.userpin;
}

// S1: INA226 keys only when the build has the INA226 (has_ina226): the app shows its INA226 settings only if these
// keys are there. UV and wind keys only on ESP32 (has_uvwind). WX-01: they sit in S1, not SE: SE alone is 241 of the
// BLE_JSON_PAYLOAD_MAX 244 JSON bytes in the worst case, so +47..56 there would make bleJsonFrameFailSoft drop
// USERPIN. S1 with these keys: 199, 219 with WINDC (BLE-FB-01).
struct BleSensS1
{
    bool has_ina226 = false, has_uvwind = false;
    bool ina226_found = false, b226 = false, inatx = false, sht = false, shtf = false;
    float shunt = 0.0f, imax = 0.0f;
    int samp = 0;
    bool uv = false, uvf = false, wind = false;
    int wind_pin = 0;
    float wind_cal = 0.0f;
};

static inline void bleSensS1(JsonDocument &sensdoc1, const BleSensS1 &f)
{
    sensdoc1["TYP"] = "S1";
    if (f.has_ina226)
    {
        sensdoc1["INA226"] = f.ina226_found;
        sensdoc1["SHUNT"] = f.shunt;
        sensdoc1["IMAX"] = f.imax;
        sensdoc1["SAMP"] = f.samp;
    }
    sensdoc1["SHT"] = f.sht;
    sensdoc1["SHTF"] = f.shtf;
    if (f.has_ina226)
    {
        sensdoc1["226"] = f.b226;
        sensdoc1["226F"] = f.ina226_found;
        sensdoc1["226TX"] = f.inatx;   // EXTUDP-STATUS-01 D4: --ina226 tx
    }
    if (f.has_uvwind)
    {
        sensdoc1["UV"] = f.uv;
        sensdoc1["UVF"] = f.uvf;
        sensdoc1["WIND"] = f.wind;
        sensdoc1["WINDP"] = f.wind_pin;
        sensdoc1["WINDC"] = f.wind_cal;   // BLE-FB-01: --windcal km/h per Hz of reed pulses
    }
}
