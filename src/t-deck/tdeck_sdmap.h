#ifndef TDECK_SDMAP_H
#define TDECK_SDMAP_H

#include <Arduino.h>
#include <lvgl.h>

#define SDMAP_SET_COUNT 5
#define SDMAP_NAME_LEN  24
#define SDMAP_MIN_ZOOM  0
#define SDMAP_MAX_ZOOM  20   // grobe Obergrenze zur Absicherung, echte Grenze wird pro Set ermittelt
#define SDMAP_TILE_PX   256

// Muss einmalig aufgerufen werden, nachdem SD.begin() erfolgreich war
void sdmap_init();

// Aktuellen Zoomlevel abfragen / veraendern (innerhalb der Grenzen des aktiven Sets)
int  sdmap_get_zoom();        // the user's zoom (stored; the tile fallback never changes it)
int  sdmap_get_view_zoom();   // TD-38: zoom of the last composed image (lower when a tile was missing)
void sdmap_zoom_in();
void sdmap_zoom_out();

// Waehlt eines von mehreren Kartensets auf der SD-Karte aus (0..SDMAP_SET_COUNT-1)
void sdmap_set_active_set(int idx);
int  sdmap_get_set_count();
const char * sdmap_get_set_name(int idx);

// Laedt die passende Kachel fuer lat/lon beim aktuellen Zoom und zeigt sie in img an.
// `why` names the caller in the "Karte zusammengesetzt" log line (TD-14 attribution).
// TD-38: lat == lon == 0 is "no position": shows the empty-map label and returns false.
bool sdmap_refresh(lv_obj_t * img, double lat, double lon, const char * why = "?");

// Verschiebt lat/lon um (dxPx, dyPx) Bildschirmpixel beim aktuellen Zoom (TD-07 Pan).
void sdmap_pan_latlon(double * lat, double * lon, int dxPx, int dyPx);

// Liefert die Pixelposition (0..255) von lat/lon innerhalb der zuletzt geladenen Kachel.
void sdmap_project(double lat, double lon, int16_t * x, int16_t * y);

// Prueft, ob lat/lon in der aktuell geladenen Kachel liegt.
bool sdmap_in_current_tile(double lat, double lon);
void sdmap_project_view(double lat, double lon, int16_t * x, int16_t * y);
int  sdmap_view_w();
int  sdmap_view_h();

// TD-38: persisted map view (zoom + centre) in the NVS namespace "tdmap".
// Call after every zoom or pan step; the write happens from sdmap_view_tick()
// 5 s after the last change, or at once with force (map tab left). Only a
// changed value is written.
void sdmap_view_note_change(double lat, double lon);
void sdmap_view_tick(uint32_t now_ms, bool force);
// Saved view centre; false when nothing valid is stored.
bool sdmap_saved_centre(double * lat, double * lon);
// Keeps (lat, lon) when it is a real position, else replaces it by the saved
// view centre. false = neither (0/0 stays): the caller must not compose.
bool sdmap_centre_or_saved(double * lat, double * lon);

#endif