#pragma once
// APRS weather position body (no callsign/path, no leading '!'). Pure C++, host-testable.

#include <stddef.h>
#include <stdint.h>
#include "aprs_wx_fields.h"

// Builds "DDMM.mmN/DDDMM.mmE_.../...g...tTTThHHbBBBBB".
//  - temp_c: degrees C, sent as 3-digit Fahrenheit ("t071", "t-05"); 0.0 is a reading ("t032"); NAN = no sensor -> "t..."
//  - hum: percent, <= 0 -> field omitted; 100 is encoded as "h00" (APRS convention)
//  - qnh_hpa: sea level pressure, tenths of hPa in 5 digits; <= 0 -> field omitted
// Returns false (out emptied) if the position is 0/0 or there is no reading at all.
bool aprsWxFormatBody(char *out, size_t out_len,
                      double lat, char lat_c, double lon, char lon_c,
                      float temp_c, float hum, float qnh_hpa);

// km/h -> integer mph for the APRS "SSS"/"GGG" fields; negative/NaN -> -1 (no value), clamped to 999.
int aprsWxKmhToMph(float kmh);

// Same, with wind: mph_avg / mph_gust < 0 -> "..." (no value). Direction is always "...".
bool aprsWxFormatBodyWind(char *out, size_t out_len,
                          double lat, char lat_c, double lon, char lon_c,
                          float temp_c, float hum, float qnh_hpa,
                          int mph_avg, int mph_gust);

// WEBUI-EXT-APRSWX B.5/B.6: the report as chosen by the field list (src/aprs_wx_fields.h). One builder for the
// APRS-IS send and the web preview.
struct AprsWxInputs
{
    double lat, lon;            // already rounded to the position precision
    char lat_c, lon_c;
    uint8_t mask;               // APRSWX_F_*
    float temp_main;            // C, NAN = no reading
    float temp_second;          // C, NAN = no reading
    float hum;                  // percent, <= 0 = none
    float qnh;                  // hPa, <= 0 = none
    float press_station;        // hPa, <= 0 = none
    int mph_avg, mph_gust;      // < 0 = none (reed anemometer window)
};

enum AprsWxBuild { AWX_OK = 0, AWX_NOPOS, AWX_NOVALUE };

// Builds the body. Unselected fields are masked out; with the default list the result is byte-identical to
// aprsWxFormatBodyWind() fed with node_temp, hum, QNH (station pressure if there is no QNH) and the wind window.
AprsWxBuild aprsWxBuildBody(char *out, size_t out_len, const AprsWxInputs &in);

// Plain text of the same selection ("-0.5 °C (main sensor) · 96 % · 994.0 hPa QNH · wind: no sensor"),
// or "No report possible: no position" / "... no weather value".
void aprsWxPlainText(char *out, size_t out_len, const AprsWxInputs &in);
