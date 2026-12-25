#ifndef UI_COMMON_GPS_PROTOCOL_H
#define UI_COMMON_GPS_PROTOCOL_H

#include <Arduino.h>

/*
 * GPS module setup for T-Deck Pro and T5 e-paper (caller: peri_gps.cpp):
 * setupGPS() speaks PCAS (L76K), GPS_Recovery() speaks UBX (u-blox m10q).
 * Port and pins are parameters, so this file needs no board header.
 */
bool gps_protocol_setupGPS(HardwareSerial &gpsSerial, int rxPin, int txPin);
bool gps_protocol_GPS_Recovery(HardwareSerial &gpsSerial);

#endif // UI_COMMON_GPS_PROTOCOL_H
