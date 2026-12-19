#include "tdeck_sdmap.h"
#include <configuration.h>
#include <SD.h>
#include <math.h>
#include <loop_functions_extern.h>   // fuer bDEBUG
#include "tdeck_debug.h"             // TM-07: tdeck_dbg_spitrace_note_sd()
#include "lv_obj_functions_extern.h" // fuer map_no_data_label
#include "tile_cache.h"
#include "tdeck_mapview.h"
#include <Preferences.h>
#include "tdeck_extern.h"          // xSemaphore: SPI2 bus mutex (TFT, SD)
#include "instrument_heapmark.h"   // AU-33 heap marks, INSTRUMENT only (no-op otherwise)

// lodepng-Funktionen direkt deklarieren statt lodepng.h einzubinden
extern "C" {
    unsigned lodepng_decode32(unsigned char** out, unsigned* w, unsigned* h,
                               const unsigned char* in, size_t insize);
    const char* lodepng_error_text(unsigned code);
}

static char sdmap_dirs[SDMAP_SET_COUNT][40];
static char sdmap_names[SDMAP_SET_COUNT][SDMAP_NAME_LEN];
static int  sdmap_setCount  = 0;
static int  sdmap_activeSet = 0;
static int  sdmap_currentTileX = -1;
static int  sdmap_currentTileY = -1;
static int  sdmap_setMinZoom[SDMAP_SET_COUNT];
static int  sdmap_setMaxZoom[SDMAP_SET_COUNT];

// TD-38: user = the user's zoom (never overwritten by the tile fallback),
// view = zoom of the last composed image (differs when a tile was missing),
// unset = no saved zoom, the 50 km default is derived at the first compose.
static MapZoomState sdmap_zs = { 8, 8, true };
static bool     sdmap_nullLogged = false;   // the 0/0 refusal is logged once per occurrence
static uint8_t *sdmap_buf    = nullptr;
static size_t   sdmap_bufLen = 0;

static lv_img_dsc_t sdmap_dsc;

// TD-09: decoded-tile cache. SDMAP_CACHE_SLOTS RGBA32 tiles (256 KB each) in
// PSRAM, least-recently-used eviction. The 294x182 viewport spans up to 3x2
// tiles, so 12 slots (3 MB of the 8 MB) keep two zoom levels resident for a
// zoom-in/zoom-out pair. The set index is part of the key, so switching sets
// needs no invalidation (tiles on the SD card do not change at runtime). If any
// slot buffer cannot be allocated the whole cache is dropped and every load
// behaves as before (read + decode + free per tile).
#define SDMAP_CACHE_SLOTS     12
#define SDMAP_CACHE_TILE_BYTES ((size_t)SDMAP_TILE_PX * SDMAP_TILE_PX * 4)
static TileCache<SDMAP_CACHE_SLOTS> sdmap_cache;
static bool sdmap_cacheOn = false;

static double sdmap_lastLat = 0.0;
static double sdmap_lastLon = 0.0;

// TD-14: dedupe guard. A repeat sdmap_refresh() call with an identical view
// (bubbled VALUE_CHANGED duplicate from the tab bar, a beacon/boundary
// refresh, switching back to an unchanged map) is composed for nothing --
// every real change (set_map, zoom, pan) touches at least one of these keys,
// so this only ever absorbs true repeats.
static bool   sdmap_lastValid        = false;
static int    sdmap_lastComposedSet  = -1;
static int    sdmap_lastComposedZoom = -1;
static double sdmap_lastComposedLat  = 0.0;
static double sdmap_lastComposedLon  = 0.0;
static int    sdmap_lastComposedVw   = -1;
static int    sdmap_lastComposedVh   = -1;

static double sdmap_lon2xf(double lon, int zoom)
{
    return (lon + 180.0) / 360.0 * (double)(1 << zoom);
}

static double sdmap_lat2yf(double lat, int zoom)
{
    double latRad = lat * M_PI / 180.0;
    return (1.0 - asinh(tan(latRad)) / M_PI) / 2.0 * (double)(1 << zoom);
}

// Inverse of sdmap_lon2xf / sdmap_lat2yf (TD-07: needed to turn a pan step in
// screen pixels back into a virtual centre lat/lon for sdmap_refresh()).
static double sdmap_xf2lon(double xf, int zoom)
{
    return xf / (double)(1 << zoom) * 360.0 - 180.0;
}

static double sdmap_yf2lat(double yf, int zoom)
{
    double n = M_PI - 2.0 * M_PI * yf / (double)(1 << zoom);
    return 180.0 / M_PI * atan(sinh(n));
}

// Shifts (*lat, *lon) by (dxPx, dyPx) screen pixels at the current zoom level
// and writes the result back. Pure coordinate math, no SD/redraw.
void sdmap_pan_latlon(double * lat, double * lon, int dxPx, int dyPx)
{
    double gx = sdmap_lon2xf(*lon, sdmap_zs.view) * SDMAP_TILE_PX + dxPx;
    double gy = sdmap_lat2yf(*lat, sdmap_zs.view) * SDMAP_TILE_PX + dyPx;
    *lon = sdmap_xf2lon(gx / SDMAP_TILE_PX, sdmap_zs.view);
    *lat = sdmap_yf2lat(gy / SDMAP_TILE_PX, sdmap_zs.view);
}

bool sdmap_in_current_tile(double lat, double lon)
{
    int xt = (int)sdmap_lon2xf(lon, sdmap_zs.view);
    int yt = (int)sdmap_lat2yf(lat, sdmap_zs.view);
    return (xt == sdmap_currentTileX && yt == sdmap_currentTileY);
}

void sdmap_set_active_set(int idx)
{
    if (idx < 0) idx = 0;
    if (idx >= SDMAP_SET_COUNT) idx = SDMAP_SET_COUNT - 1;
    sdmap_activeSet = idx;
    sdmap_lastValid = false;   // TD-14: a different set invalidates the dedupe key

    // TD-38: the set's range limits the composed zoom only (mapviewCompose);
    // the user's zoom is one value for all sets and is not clamped here.
    sdmap_zs.view = mapviewClampZoom(sdmap_zs.user, sdmap_setMinZoom[idx], sdmap_setMaxZoom[idx]);
}

int sdmap_get_set_count()
{
    return sdmap_setCount;
}

const char * sdmap_get_set_name(int idx)
{
    if (idx < 0 || idx >= sdmap_setCount) return "";
    return sdmap_names[idx];
}

// LIVE-FU-03: SD shares SPI2 with the TFT (disp_flush() holds xSemaphore).
// Every SD access here takes the same mutex as esp32_audio.cpp (bounded wait,
// give on every path). None of the callers holds xSemaphore: disp_flush() and
// the tdeck_debug pushers only talk to the TFT.
// Failed takes since sdmap_refresh() started: a tile skipped for a busy bus is not
// a missing tile, so the composed view must not be remembered as valid (see sdmap_refresh).
static uint32_t sdmap_busFails = 0;
#include "tdeck_helpers.h"   // tdeck_sd_bus_take/give (LIVE-FU-03: SD shares SPI2 with the TFT)
static bool sdmap_bus_take()
{
    if (tdeck_sd_bus_take("SDMAP tile access"))
        return true;
    sdmap_busFails++;
    return false;
}
static void sdmap_bus_give() { tdeck_sd_bus_give(); }

static void sdmap_view_load();   // TD-38, defined below

void sdmap_init()
{
    memset(&sdmap_dsc, 0, sizeof(sdmap_dsc));
    sdmap_view_load();

    sdmap_setCount = 0;

    if (!sdmap_bus_take()) return;
    File root = SD.open("/maps");
    if (!root || !root.isDirectory())
    {
        Serial.println("[ SDMAP ]...Ordner /maps nicht gefunden!");
        sdmap_bus_give();
        return;
    }

    // TD-09: allocate the tile cache once (sdmap_init() may be called again);
    // forget every tile on each rescan, the set indices may have changed.
    sdmap_cache.invalidate_all();
    if (!sdmap_cacheOn)
    {
        instrument_heapmark("sdmap:cache-pre");
        int got = 0;
        for (; got < SDMAP_CACHE_SLOTS; got++)
        {
            sdmap_cache.slot[got].buf = ps_malloc(SDMAP_CACHE_TILE_BYTES);
            if (sdmap_cache.slot[got].buf == nullptr) break;
        }
        if (got == SDMAP_CACHE_SLOTS)
        {
            sdmap_cacheOn = true;
        }
        else
        {
            for (int i = 0; i < got; i++)
            {
                free(sdmap_cache.slot[i].buf);
                sdmap_cache.slot[i].buf = nullptr;
            }
            Serial.println("[ SDMAP ]...ps_malloc fuer Kachel-Cache fehlgeschlagen, laufe ohne Cache");
        }
        instrument_heapmark("sdmap:cache-post");
    }

    File entry = root.openNextFile();
    while (entry && sdmap_setCount < SDMAP_SET_COUNT)
    {
        if (entry.isDirectory())
        {
            const char * nm = entry.name();
            const char * base = strrchr(nm, '/');
            base = base ? base + 1 : nm;

            strncpy(sdmap_names[sdmap_setCount], base, SDMAP_NAME_LEN - 1);
            sdmap_names[sdmap_setCount][SDMAP_NAME_LEN - 1] = '\0';

            snprintf(sdmap_dirs[sdmap_setCount], sizeof(sdmap_dirs[sdmap_setCount]), "/maps/%s", base);

            int minZ = 999, maxZ = -1;
            File zoomRoot = SD.open(sdmap_dirs[sdmap_setCount]);
            if (zoomRoot && zoomRoot.isDirectory())
            {
                File zoomEntry = zoomRoot.openNextFile();
                while (zoomEntry)
                {
                    if (zoomEntry.isDirectory())
                    {
                        const char * zn = zoomEntry.name();
                        const char * zbase = strrchr(zn, '/');
                        zbase = zbase ? zbase + 1 : zn;

                        int z = atoi(zbase);
                        if (z >= 0 && z <= SDMAP_MAX_ZOOM)
                        {
                            if (z < minZ) minZ = z;
                            if (z > maxZ) maxZ = z;
                        }
                    }
                    zoomEntry = zoomRoot.openNextFile();
                }
                zoomRoot.close();
            }

            if (maxZ < 0)
            {
                minZ = SDMAP_MIN_ZOOM;
                maxZ = SDMAP_MAX_ZOOM;
            }

            sdmap_setMinZoom[sdmap_setCount] = minZ;
            sdmap_setMaxZoom[sdmap_setCount] = maxZ;

            Serial.printf("[ SDMAP ]...Kartenset %d gefunden: %s (Zoom %d-%d)\n",
                          sdmap_setCount + 1, sdmap_dirs[sdmap_setCount], minZ, maxZ);

            sdmap_setCount++;
        }
        entry = root.openNextFile();
    }
    root.close();
    sdmap_bus_give();
}

int sdmap_get_zoom()
{
    return sdmap_zs.user;
}

int sdmap_get_view_zoom()
{
    return sdmap_zs.view;
}

void sdmap_zoom_in()
{
    mapviewZoomStep(&sdmap_zs, +1, sdmap_setMinZoom[sdmap_activeSet], sdmap_setMaxZoom[sdmap_activeSet]);
}

void sdmap_zoom_out()
{
    mapviewZoomStep(&sdmap_zs, -1, sdmap_setMinZoom[sdmap_activeSet], sdmap_setMaxZoom[sdmap_activeSet]);
}

// ---------------------------------------------------------------------------
// TD-38: persisted view (zoom + view centre). Own NVS namespace on its own
// static Preferences instance, the pattern of "Counters" in esp32_flash.cpp;
// deliberately not in the shared settings schema. Writes are debounced
// (5 s after the last zoom/pan step, or forced when the map tab is left) and
// happen only when the value differs from what was stored last.
// ---------------------------------------------------------------------------
#define SDMAP_NVS_NS        "tdmap"
#define SDMAP_NVS_QUIET_MS  5000

static Preferences sdmap_prefs;
static MapViewRecord sdmap_stored = {0, 0, 0.0, 0.0};   // last value loaded or written
static bool     sdmap_storedValid = false;
static bool     sdmap_touched     = false;
static uint32_t sdmap_touchedMs   = 0;
static double   sdmap_noteLat     = 0.0;
static double   sdmap_noteLon     = 0.0;

static void sdmap_view_load()
{
    sdmap_storedValid = false;
    if (!sdmap_prefs.begin(SDMAP_NVS_NS, true))
    {
        // read-only open fails while the namespace does not exist yet: nothing saved
        Serial.printf("[ SDMAP ]...kein gespeicherter Kartenzustand (NVS %s)\n", SDMAP_NVS_NS);
        return;
    }
    MapViewRecord r;
    r.version = sdmap_prefs.getUChar("ver", 0);
    r.zoom    = sdmap_prefs.getInt("zoom", -1);
    r.lat     = sdmap_prefs.getDouble("lat", NAN);
    r.lon     = sdmap_prefs.getDouble("lon", NAN);
    sdmap_prefs.end();
    if (!mapviewRecordValid(r))
    {
        Serial.printf("[ SDMAP ]...gespeicherter Kartenzustand ungueltig, verworfen\n");
        return;
    }
    sdmap_stored = r;
    sdmap_storedValid = true;
    sdmap_zs.user = r.zoom;       // clamped per compose, not here (one user zoom for all sets)
    sdmap_zs.view = r.zoom;
    sdmap_zs.unset = false;
    Serial.printf("[ SDMAP ]...Kartenzustand geladen: zoom %d\n", (int)r.zoom);
}

bool sdmap_saved_centre(double * lat, double * lon)
{
    if (!sdmap_storedValid)
        return false;
    *lat = sdmap_stored.lat;
    *lon = sdmap_stored.lon;
    return true;
}

bool sdmap_centre_or_saved(double * lat, double * lon)
{
    double sLat = 0.0, sLon = 0.0;
    bool bSaved = sdmap_saved_centre(&sLat, &sLon);
    double cLat = 0.0, cLon = 0.0;
    if (!mapviewPickCentre(!mapviewNullPos(*lat, *lon), *lat, *lon, false, 0.0, 0.0,
                           bSaved, sLat, sLon, &cLat, &cLon))
        return false;
    *lat = cLat;
    *lon = cLon;
    return true;
}

void sdmap_view_note_change(double lat, double lon)
{
    sdmap_noteLat = lat;
    sdmap_noteLon = lon;
    sdmap_touched = true;
    sdmap_touchedMs = millis();
}

void sdmap_view_tick(uint32_t now_ms, bool force)
{
    if (!sdmap_touched)
        return;
    MapViewRecord r = { MAPVIEW_REC_VERSION, sdmap_zs.user, sdmap_noteLat, sdmap_noteLon };
    // mapviewRecordValid() also refuses a (near) 0/0 centre: "no position" is never stored.
    bool valid = mapviewRecordValid(r);
    bool changed = valid && (!sdmap_storedValid || r.zoom != sdmap_stored.zoom ||
                             fabs(r.lat - sdmap_stored.lat) > 1e-5 || fabs(r.lon - sdmap_stored.lon) > 1e-5);
    if (!changed)
    {
        sdmap_touched = false;
        return;
    }
    if (!mapviewShouldWrite(true, now_ms, sdmap_touchedMs, SDMAP_NVS_QUIET_MS, force))
        return;
    if (!sdmap_prefs.begin(SDMAP_NVS_NS, false))
    {
        Serial.printf("[ SDMAP ]...NVS %s: Oeffnen zum Schreiben fehlgeschlagen\n", SDMAP_NVS_NS);
        sdmap_touched = false;   // do not retry every loop pass; the next zoom/pan step does
        return;
    }
    size_t n = sdmap_prefs.putUChar("ver", r.version) + sdmap_prefs.putInt("zoom", r.zoom) +
               sdmap_prefs.putDouble("lat", r.lat) + sdmap_prefs.putDouble("lon", r.lon);
    sdmap_prefs.end();
    sdmap_touched = false;
    if (n == 0)
    {
        Serial.printf("[ SDMAP ]...NVS %s: Schreiben fehlgeschlagen\n", SDMAP_NVS_NS);
        return;
    }
    sdmap_stored = r;
    sdmap_storedValid = true;
}

// Viewport geometry of the composed map image (set by sdmap_refresh).
static int    sdmap_viewW   = 294;
static int    sdmap_viewH   = 182;
static double sdmap_originX = 0.0;   // global pixel coordinate of the composed image's top-left
static double sdmap_originY = 0.0;

int sdmap_view_w() { return sdmap_viewW; }
int sdmap_view_h() { return sdmap_viewH; }

// Load one tile PNG from the active set and decode it to RGBA32. Returns NULL if the
// tile does not exist or cannot be decoded. Buffer ownership (TD-09): *cached true =
// the buffer belongs to the tile cache, the caller must NOT free it and must not
// use it after the next sdmap_load_tile_rgba() call; *cached false = the caller frees it.
static uint32_t sdmap_tReadMs = 0, sdmap_tDecodeMs = 0, sdmap_bytesRead = 0;   // per compose, for the log line

static unsigned char * sdmap_load_tile_rgba(int zoom, int tx, int ty, unsigned * w, unsigned * h, bool * cached)
{
    *cached = false;
    const TileKey key = { sdmap_activeSet, zoom, tx, ty };
    if (sdmap_cacheOn)
    {
        int hit = sdmap_cache.find(key);
        if (hit >= 0)
        {
            *w = sdmap_cache.slot[hit].w;
            *h = sdmap_cache.slot[hit].h;
            *cached = true;
            return (unsigned char *)sdmap_cache.slot[hit].buf;
        }
    }
    char path[64];
    snprintf(path, sizeof(path), "%s/%d/%d/%d.png", sdmap_dirs[sdmap_activeSet], zoom, tx, ty);
    // TM-07: direct S count -- SD.exists() below already touches the shared
    // SPI2 bus, and the CS-edge poll misses these bursts (tdeck_debug.h).
    tdeck_dbg_spitrace_note_sd();
    if (!sdmap_bus_take())
        return nullptr;
    if (!SD.exists(path))
    {
        sdmap_bus_give();
        return nullptr;
    }
    File f = SD.open(path, FILE_READ);
    if (!f)
    {
        sdmap_bus_give();
        Serial.printf("[ SDMAP ]...Kachel konnte nicht geoeffnet werden: %s\n", path);
        return nullptr;
    }
    size_t fsize = f.size();
    uint8_t * pngRaw = (uint8_t *)malloc(fsize);
    if (pngRaw == nullptr)
    {
        f.close();
        sdmap_bus_give();
        Serial.println("[ SDMAP ]...malloc fuer PNG-Rohdaten fehlgeschlagen");
        return nullptr;
    }
    uint32_t tr = millis();
    size_t readLen = f.read(pngRaw, fsize);
    f.close();
    sdmap_bus_give();
    sdmap_tReadMs += millis() - tr;
    sdmap_bytesRead += fsize;
    if (readLen != fsize)
    {
        Serial.println("[ SDMAP ]...Lesefehler beim Kachel-Import");
        free(pngRaw);
        return nullptr;
    }
    unsigned char * rgba32 = nullptr;
    uint32_t td = millis();
    unsigned err = lodepng_decode32(&rgba32, w, h, pngRaw, fsize);
    sdmap_tDecodeMs += millis() - td;
    free(pngRaw);
    if (err)
    {
        Serial.printf("[ SDMAP ]...PNG-Dekodierfehler %u: %s (%s)\n", err, lodepng_error_text(err), path);
        if (rgba32 != nullptr)
            free(rgba32);
        return nullptr;
    }
    // TD-09: park the decoded tile in a cache slot (only a full-size tile fits);
    // lodepng's own buffer is freed, the slot buffer stays owned by the cache.
    if (sdmap_cacheOn && (size_t)(*w) * (*h) * 4 <= SDMAP_CACHE_TILE_BYTES)
    {
        int s = sdmap_cache.claim(key);
        memcpy(sdmap_cache.slot[s].buf, rgba32, (size_t)(*w) * (*h) * 4);
        sdmap_cache.slot[s].w = *w;
        sdmap_cache.slot[s].h = *h;
        free(rgba32);
        *cached = true;
        return (unsigned char *)sdmap_cache.slot[s].buf;
    }
    return rgba32;
}

struct SdmapFallbackCtx { double lat; double lon; bool busFail; };

// Callback for mapviewFallbackZoom(): does the tile under the centre exist at
// this zoom? On a busy bus it sets busFail and returns true to stop the search.
static bool sdmap_fallback_tile_exists(int zoom, void * vctx)
{
    SdmapFallbackCtx * c = (SdmapFallbackCtx *)vctx;
    char path[64];
    snprintf(path, sizeof(path), "%s/%d/%d/%d.png", sdmap_dirs[sdmap_activeSet], zoom,
             (int)sdmap_lon2xf(c->lon, zoom), (int)sdmap_lat2yf(c->lat, zoom));
    if (!sdmap_bus_take())
    {
        c->busFail = true;
        return true;
    }
    bool there = SD.exists(path);
    sdmap_bus_give();
    return there;
}

// Compose the visible map: a viewport-sized image built from every tile that
// intersects the viewport, with (lat, lon) at the centre. The viewport is smaller
// than one tile, so at most 2x2 tiles are read. Missing tiles stay grey.
bool sdmap_refresh(lv_obj_t * img, double lat, double lon, const char * why)
{
    // TD-38: exactly 0/0 is "no position known". Never compose the Gulf of
    // Guinea: show the empty-map label and refuse, whoever the caller is.
    if (mapviewNullPos(lat, lon))
    {
        if (!sdmap_nullLogged)
            Serial.printf("[ SDMAP ]...keine Position (0/0), Karte nicht aufgebaut from=%s\n", why);
        sdmap_nullLogged = true;
        if (map_no_data_label != NULL)
            lv_obj_clear_flag(map_no_data_label, LV_OBJ_FLAG_HIDDEN);
        sdmap_lastValid = false;
        return false;
    }
    sdmap_nullLogged = false;

    uint32_t t0 = millis();
    instrument_heapmark("sdmap:compose-pre");
    sdmap_tReadMs = 0; sdmap_tDecodeMs = 0; sdmap_bytesRead = 0;
    sdmap_busFails = 0;
    sdmap_lastLat = lat;
    sdmap_lastLon = lon;

    // Viewport size = content area of the image's parent (the map tab). Measured
    // first: the default zoom below is derived from the viewport width.
    lv_obj_t * vp = (img != NULL) ? lv_obj_get_parent(img) : NULL;
    if (vp != NULL)
    {
        lv_obj_update_layout(vp);
        int vw = lv_obj_get_content_width(vp);
        int vh = lv_obj_get_content_height(vp);
        if (vw > 16 && vh > 16) { sdmap_viewW = vw; sdmap_viewH = vh; }
    }
    const int vw = sdmap_viewW, vh = sdmap_viewH;

    // TD-38: one compose decision (tdeck_mapview.h): no saved zoom -> default
    // view of about 50 km around the centre; the missing-tile fallback zoom is
    // for this compose only (the user's zoom is never written) and stops at the
    // active set's own minimum. Worked on a copy: a busy bus aborts the refresh
    // without touching the state.
    SdmapFallbackCtx fctx = { lat, lon, false };
    MapZoomState zs = sdmap_zs;
    int useZoom = mapviewCompose(&zs, lat, lon, vw, sdmap_setMinZoom[sdmap_activeSet], sdmap_setMaxZoom[sdmap_activeSet],
                                 sdmap_fallback_tile_exists, &fctx);
    // A busy bus is not a missing tile: abort the refresh, do not lower the zoom for it.
    if (fctx.busFail)
    {
        sdmap_lastValid = false;   // nothing was composed, the next call must retry
        return false;
    }
    sdmap_zs = zs;
    int xtile = 0, ytile = 0;
    if (useZoom < 0)
    {
        Serial.printf("[ SDMAP ]...Keine Kachel fuer diese Position in %s gefunden (Zoom %d bis %d geprueft)\n",
                      sdmap_dirs[sdmap_activeSet], sdmap_zs.view, sdmap_setMinZoom[sdmap_activeSet]);
        if (map_no_data_label != NULL)
            lv_obj_clear_flag(map_no_data_label, LV_OBJ_FLAG_HIDDEN);
        sdmap_lastValid = false;   // TD-14: nothing was composed, next call must not be skipped
        return false;
    }
    if (useZoom != sdmap_zs.user && useZoom != sdmap_lastComposedZoom)   // log once per shown-zoom change, not per pan step
        Serial.printf("[ SDMAP ]...Zoom fuer diese Karte: %d (Benutzerzoom %d bleibt, Kachel fehlt oder Set-Grenze)\n", useZoom, sdmap_zs.user);
    xtile = (int)sdmap_lon2xf(lon, useZoom);
    ytile = (int)sdmap_lat2yf(lat, useZoom);
    sdmap_currentTileX = xtile;
    sdmap_currentTileY = ytile;

    // TD-14: skip the compose when the view is identical to the last one --
    // this absorbs the bubbled VALUE_CHANGED duplicate from the tab bar
    // (see tabview_event_cb()) and any other same-view repeat call. A real
    // change always moves at least one key: set_map() bumps sdmap_activeSet,
    // zoom in/out bumps sdmap_zs.view, and a pan or a new fix changes lat/lon.
    if (sdmap_buf != nullptr && sdmap_lastValid &&
        sdmap_activeSet == sdmap_lastComposedSet &&
        sdmap_zs.view == sdmap_lastComposedZoom &&
        lat == sdmap_lastComposedLat && lon == sdmap_lastComposedLon &&
        vw == sdmap_lastComposedVw && vh == sdmap_lastComposedVh)
    {
        Serial.printf("[ SDMAP ]...Karte unveraendert, Aufbau uebersprungen from=%s\n", why);
        return true;
    }

    // Global pixel coordinates (tile index * 256 + pixel in tile) of the own position.
    double gx = sdmap_lon2xf(lon, sdmap_zs.view) * SDMAP_TILE_PX;
    double gy = sdmap_lat2yf(lat, sdmap_zs.view) * SDMAP_TILE_PX;
    sdmap_originX = gx - vw / 2;
    sdmap_originY = gy - vh / 2;

    size_t nativeSize = (size_t)vw * vh * sizeof(lv_color_t);
    if (sdmap_buf == nullptr || sdmap_bufLen != nativeSize)
    {
        lv_img_cache_invalidate_src(&sdmap_dsc);
        if (sdmap_buf != nullptr)
            free(sdmap_buf);
        sdmap_buf = (uint8_t *)ps_malloc(nativeSize);
        instrument_heapmark("sdmap:buf-alloc");
        sdmap_bufLen = (sdmap_buf != nullptr) ? nativeSize : 0;
        if (sdmap_buf == nullptr)
        {
            Serial.println("[ SDMAP ]...ps_malloc fuer Kartenbild fehlgeschlagen");
            if (map_no_data_label != NULL)
                lv_obj_clear_flag(map_no_data_label, LV_OBJ_FLAG_HIDDEN);
            sdmap_lastValid = false;   // TD-14: nothing was composed, next call must not be skipped
            return false;
        }
    }
    lv_color_t * dst = (lv_color_t *)sdmap_buf;
    const lv_color_t grey = lv_color_make(0xC8, 0xC8, 0xC8);
    for (size_t i = 0; i < (size_t)vw * vh; i++)
        dst[i] = grey;

    // Tiles intersecting the viewport.
    int tx0 = (int)floor(sdmap_originX / SDMAP_TILE_PX);
    int ty0 = (int)floor(sdmap_originY / SDMAP_TILE_PX);
    int tx1 = (int)floor((sdmap_originX + vw - 1) / SDMAP_TILE_PX);
    int ty1 = (int)floor((sdmap_originY + vh - 1) / SDMAP_TILE_PX);
    int nTiles = 0, nMissing = 0;
    for (int ty = ty0; ty <= ty1; ty++)
    {
        for (int tx = tx0; tx <= tx1; tx++)
        {
            nTiles++;
            unsigned pngW = 0, pngH = 0;
            bool tileCached = false;
            unsigned char * rgba = sdmap_load_tile_rgba(sdmap_zs.view, tx, ty, &pngW, &pngH, &tileCached);
            if (rgba == nullptr) { nMissing++; continue; }
            // Blit the intersecting region.
            int tileLeft = (int)(tx * SDMAP_TILE_PX - sdmap_originX);   // tile origin in viewport px
            int tileTop  = (int)(ty * SDMAP_TILE_PX - sdmap_originY);
            for (int py = 0; py < (int)pngH; py++)
            {
                int vy = tileTop + py;
                if (vy < 0 || vy >= vh) continue;
                for (int px = 0; px < (int)pngW; px++)
                {
                    int vx = tileLeft + px;
                    if (vx < 0 || vx >= vw) continue;
                    const unsigned char * s = rgba + ((size_t)py * pngW + px) * 4;
                    dst[(size_t)vy * vw + vx] = lv_color_make(s[0], s[1], s[2]);
                }
            }
            if (!tileCached)   // TD-09: a cached tile belongs to the tile cache
                free(rgba);
        }
    }

    lv_img_cache_invalidate_src(&sdmap_dsc);
    sdmap_dsc.header.always_zero = 0;
    sdmap_dsc.header.cf = LV_IMG_CF_TRUE_COLOR;
    sdmap_dsc.header.w  = (lv_coord_t)vw;
    sdmap_dsc.header.h  = (lv_coord_t)vh;
    sdmap_dsc.data      = sdmap_buf;
    sdmap_dsc.data_size = sdmap_bufLen;
    if (img != NULL)
    {
        lv_img_set_src(img, &sdmap_dsc);
        lv_obj_set_align(img, LV_ALIGN_TOP_LEFT);
        lv_obj_set_pos(img, 0, 0);
        lv_obj_set_size(img, vw, vh);
        lv_obj_invalidate(img);
    }
    if (map_no_data_label != NULL)
    {
        if (nMissing == nTiles) lv_obj_clear_flag(map_no_data_label, LV_OBJ_FLAG_HIDDEN);
        else                    lv_obj_add_flag(map_no_data_label, LV_OBJ_FLAG_HIDDEN);
    }
    instrument_heapmark("sdmap:compose-post");
    if (sdmap_busFails > 0)
        Serial.printf("[ SDMAP ]...%lu Kachel(n) wegen belegtem SPI-Bus uebersprungen, Ansicht wird beim naechsten Aufruf neu gebaut\n",
                      (unsigned long)sdmap_busFails);
    Serial.printf("[ SDMAP ]...Karte zusammengesetzt: zoom %d, Kacheln %d (fehlend %d), %dx%d px, %lu ms (read %lu ms / %lu KB, decode %lu ms, cache %lu/%lu) from=%s\n",
                  sdmap_zs.view, nTiles, nMissing, vw, vh, (unsigned long)(millis() - t0),
                  (unsigned long)sdmap_tReadMs, (unsigned long)(sdmap_bytesRead / 1024), (unsigned long)sdmap_tDecodeMs,
                  (unsigned long)sdmap_cache.hits(), (unsigned long)sdmap_cache.misses(), why);

    // TD-14: remember the key of the view just composed for the guard above.
    sdmap_lastComposedSet  = sdmap_activeSet;
    sdmap_lastComposedZoom = sdmap_zs.view;
    sdmap_lastComposedLat  = lat;
    sdmap_lastComposedLon  = lon;
    sdmap_lastComposedVw   = vw;
    sdmap_lastComposedVh   = vh;
    sdmap_lastValid        = (sdmap_busFails == 0);   // a skipped tile (busy bus) must not pin the grey tile
    return true;
}

// Position of (lat, lon) in pixels of the composed map image (may lie outside it).
void sdmap_project_view(double lat, double lon, int16_t * x, int16_t * y)
{
    double gx = sdmap_lon2xf(lon, sdmap_zs.view) * SDMAP_TILE_PX;
    double gy = sdmap_lat2yf(lat, sdmap_zs.view) * SDMAP_TILE_PX;
    double vx = gx - sdmap_originX, vy = gy - sdmap_originY;
    if (vx < -30000) vx = -30000;
    if (vx >  30000) vx =  30000;
    if (vy < -30000) vy = -30000;
    if (vy >  30000) vy =  30000;
    *x = (int16_t)vx;
    *y = (int16_t)vy;
}

void sdmap_project(double lat, double lon, int16_t * x, int16_t * y)
{
    double xf = sdmap_lon2xf(lon, sdmap_zs.view);
    double yf = sdmap_lat2yf(lat, sdmap_zs.view);

    *x = (int16_t)((xf - floor(xf)) * SDMAP_TILE_PX);
    *y = (int16_t)((yf - floor(yf)) * SDMAP_TILE_PX);
}