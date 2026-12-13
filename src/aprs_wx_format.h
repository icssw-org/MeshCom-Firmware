#pragma once
// APRS weather position body (no callsign/path, no leading '!'). Pure C++, host-testable.

#include <stddef.h>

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
