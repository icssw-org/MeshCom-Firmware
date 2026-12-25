#ifndef _GPS_FUNCTIONS_H_
#define _GPS_FUNCTIONS_H_

#include <Arduino.h>
#include <configuration.h>
#include "gps_power.h"

#ifdef ENABLE_GPS

#include <TinyGPSPlus.h>
#include <HardwareSerial.h>

struct GPSData {
    bool     valid;          // true wenn Fix vorhanden
    double   latitude;       // Breitengrad
    double   longitude;      // Laengengrad
    double   altitude;       // Hoehe in Metern
    uint32_t satellites;     // Anzahl Satelliten
    double   hdop;           // Horizontal Dilution of Precision
    uint8_t  hour, minute, second;
    uint16_t year;
    uint8_t  month, day;
    float    speed_kmh;      // Geschwindigkeit
    float    course;         // Kurs in Grad
    uint32_t age_ms;         // Alter des letzten Fix in ms
};

extern GPSData gpsData;
extern bool    gpsDetected;

void WZ_GPS_Init();
int WZ_GPS_Loop();
bool L76Kprobe();
unsigned long detectBaudrate();

//bool GPS_Init(int iGpsBaud);
//unsigned int GPS_Loop();     // Non-blocking! In jedem loop()-Durchlauf aufrufen
bool WZ_GPS_HasFix();
// CET-SCATTER-01: true while the GPS module delivers a valid, plausible date and time that is
// fresh (< 5 s), with or without a position fix. Only reads; sets no clock.
bool WZ_GPS_TimeLive();
String WZ_GPS_GetMaidenhead();  // Maidenhead-Locator (fuer Amateurfunk)

// GPS-01: drain the GPS UART into the parser. Call every loop pass; the
// evaluation stays in WZ_GPS_Loop() on its own timer.
void WZ_GPS_Feed();

// CET-RESTAMP-01: UTC ms now from the last GPS time sentence (stamped in WZ_GPS_Feed()), for the {CET}
// TX restamp. False without a fix or when the sentence is older than 3 s. Read-only.
bool gpsNowUtcMs(uint64_t *out);

// GPS-03: altitude filter access. --setalt seeds the estimate (x = alt, P = P0).
void WZ_GPS_AltSeed(float alt);
bool WZ_GPS_AltConverged();

#endif // ENABLE_GPS

// GPS-11: position filter control, independent of ENABLE_GPS (the setters of every board link against it).
// gpsPosFilterManualSet(): a manual position set (old -> new) resets the filter only when the
// position changed; --gpsfilter on|off (not saved) flips the switch.
void gpsPosFilterManualSet(double old_lat, char old_lat_c, double old_lon, char old_lon_c);
void gpsPosFilterSetEnabled(bool on);
bool gpsPosFilterEnabled(void);

// GPS-04: barometer reference altitude, independent of ENABLE_GPS.
// baroBaseRelatch() writes every existing base-altitude latch (BMx280, BME680);
// baroBaseLatchAllowed() is true when no GPS is active or the altitude filter
// has converged -- the sensors latch their first value only then.
void baroBaseRelatch(float alt);   // base altitude + base pressure reset + fusion reset, on every sensor
bool baroBaseLatchAllowed();
// ALT-QNH wave 6b rework: baroBaseEnsure() latches the base from nodeAltNow() when none exists yet and a latch is
// allowed (a stored altitude, no GPS needed); call it right before a barometric altitude is read.
// baroBaseKnown(): a base exists (else the barometric altitude is meaningless: show "--").
// baroBaseClear(): altitude "not set": forget the base on every sensor.
void baroBaseEnsure(void);
bool baroBaseKnown(void);
void baroBaseClear(void);

// ALT-QNH wave 6: meshcom_settings.node_alt is the STORED altitude only (typed or GPS-stored, ALT_UNSET = -1 =
// not set). The live GPS altitude is kept here, on every board (without ENABLE_GPS nodeAltNow() is node_alt).
// nodeAltNow(): the settled live GPS altitude (or the live TRACK fix altitude), else node_alt (may be ALT_UNSET).
// nodeAltLiveSet(): for GPS paths outside gps_functions.cpp; a live -1 is mapped to 0 so it never reads as ALT_UNSET.
int nodeAltNow(void);
void nodeAltLiveSet(int alt_m, bool settled);
// nodeAltEmaFeed(): averaged GPS paths without the Kalman filter (RAK tinyGPS, T-Deck Pro); settles after
// ALT_EMA_SETTLED_FIXES fixes. nodeAltLiveReset(): typed altitude: drop the live value and the average.
void nodeAltEmaFeed(int sample_m);
void nodeAltLiveReset(void);

// GPS power switching: generic, on every board. WZ_GPS_OffState() says what the last WZ_GPS_Deactivate() reached.
void WZ_GPS_Deactivate();
GpsOffState WZ_GPS_OffState();
void WZ_GPS_Reset();
void gpsBootApplyPower();   // once at boot: WZ_GPS_Deactivate() when GPS is off

#endif