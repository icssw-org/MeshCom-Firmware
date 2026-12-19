#ifndef TDECK_MAPVIEW_H
#define TDECK_MAPVIEW_H

// Pure helpers for the T-Deck SD map default view (TD-38). No Arduino and no
// LVGL includes, so a host test can include this
// header directly.

#include <cstdint>
#include <cmath>

#define MAPVIEW_REC_VERSION 1

// Stored view: zoom and view centre. Kept in its own NVS namespace.
struct MapViewRecord
{
    uint8_t version;
    int32_t zoom;
    double  lat;
    double  lon;
};

static inline int mapviewClampZoom(int z, int min_zoom, int max_zoom)
{
    if (z < min_zoom) z = min_zoom;
    if (z > max_zoom) z = max_zoom;
    return z;
}

// Zoom whose screen width (view_px pixels) is closest to target_m metres at
// the given latitude: round(log2(156543.03 * cos(lat) * view_px / target_m)).
static inline int mapviewZoomForWidth(double lat_deg, int view_px, double target_m, int min_zoom, int max_zoom)
{
    double c = std::cos(lat_deg * M_PI / 180.0);
    if (!(c > 0.0) || view_px <= 0 || !(target_m > 0.0))
        return mapviewClampZoom(min_zoom, min_zoom, max_zoom);
    double z = std::log2(156543.03 * c * (double)view_px / target_m);
    return mapviewClampZoom((int)std::lround(z), min_zoom, max_zoom);
}

// Zoom to compose with when the tile under the centre is missing at user_zoom.
// Steps down from user_zoom to set_min_zoom (never below the set's own
// minimum). Returns the first zoom for which tile_exists() is true, or -1 when
// none exists. Never mutates anything: the caller keeps the user's zoom.
static inline int mapviewFallbackZoom(int user_zoom, int set_min_zoom,
                                      bool (*tile_exists)(int zoom, void *ctx), void *ctx)
{
    for (int z = user_zoom; z >= set_min_zoom; z--)
        if (tile_exists(z, ctx))
            return z;
    return -1;
}

// Boot centre chain: live GPS fix, then node position, then the saved view.
// false = no position at all (no 0/0 compose).
static inline bool mapviewPickCentre(bool gps_valid, double gps_lat, double gps_lon,
                                     bool node_valid, double node_lat, double node_lon,
                                     bool saved_valid, double saved_lat, double saved_lon,
                                     double *lat, double *lon)
{
    if (gps_valid)   { *lat = gps_lat;   *lon = gps_lon;   return true; }
    if (node_valid)  { *lat = node_lat;  *lon = node_lon;  return true; }
    if (saved_valid) { *lat = saved_lat; *lon = saved_lon; return true; }
    return false;
}

// Exactly 0/0 is the firmware's "no position known": never composed.
static inline bool mapviewNullPos(double lat, double lon)
{
    return lat == 0.0 && lon == 0.0;
}

// A stored view centre within about 100 m of 0/0 is a lost fix, not a place.
static inline bool mapviewNearNullPos(double lat, double lon)
{
    return std::fabs(lat) < 1e-3 && std::fabs(lon) < 1e-3;
}

// Zoom state of the SD map. user = the zoom the user chose (stored, never
// written by the tile fallback); view = the zoom of the last composed image
// (differs from user when the tile under the centre is missing); unset = no
// saved zoom yet, the 50 km default applies at the first real centre.
struct MapZoomState
{
    int  user;
    int  view;
    bool unset;
};

#define MAPVIEW_DEFAULT_WIDTH_M 50000.0

// One compose decision. Returns the zoom to compose at, or -1 when no tile
// exists at the centre (nothing to compose) or the centre is 0/0 (state left
// untouched). Applies the 50 km default while unset, then searches downwards
// from the user's zoom, clamped to the active set (the set's range limits
// only this compose, never the stored user zoom). Writes s->view; writes
// s->user only for the one-time default, never from the fallback.
static inline int mapviewCompose(MapZoomState *s, double lat, double lon, int view_px,
                                 int set_min, int set_max,
                                 bool (*exists)(int zoom, void *ctx), void *ctx)
{
    if (mapviewNullPos(lat, lon))
        return -1;
    if (s->unset)
    {
        s->user = mapviewZoomForWidth(lat, view_px, MAPVIEW_DEFAULT_WIDTH_M, set_min, set_max);
        s->unset = false;
    }
    int start = mapviewClampZoom(s->user, set_min, set_max);
    int z = mapviewFallbackZoom(start, set_min, exists, ctx);
    if (z >= 0)
        s->view = z;   // no tile at all: the shown zoom stays with the image still on screen
    return z;
}

// A zoom key press (dir > 0 in, otherwise out). Steps from the zoom the user
// sees: when a fallback shows a coarser view than the user zoom, the step
// starts there (an explicit key press may lower the user zoom), so a key is
// never dead. The result is clamped to the active set.
static inline void mapviewZoomStep(MapZoomState *s, int dir, int set_min, int set_max)
{
    int base = mapviewClampZoom(s->user, set_min, set_max);
    if (s->view < base)
        base = s->view;
    base += (dir > 0) ? 1 : -1;
    s->user = mapviewClampZoom(base, set_min, set_max);
    s->unset = false;
}

static inline bool mapviewRecordValid(const MapViewRecord &r)
{
    if (r.version != MAPVIEW_REC_VERSION) return false;
    if (r.zoom < 0 || r.zoom > 20) return false;
    if (std::isnan(r.lat) || std::isnan(r.lon)) return false;
    if (r.lat < -85.0 || r.lat > 85.0) return false;
    if (r.lon < -180.0 || r.lon > 180.0) return false;
    if (mapviewNearNullPos(r.lat, r.lon)) return false;   // "no position" must never be stored
    return true;
}

// Debounced write: only when the value changed since the last store (dirty),
// after quiet_ms without a further change, or at once when forced.
static inline bool mapviewShouldWrite(bool dirty, uint32_t now_ms, uint32_t last_change_ms,
                                      uint32_t quiet_ms, bool force)
{
    if (!dirty) return false;
    if (force) return true;
    return (uint32_t)(now_ms - last_change_ms) >= quiet_ms;
}

#endif
