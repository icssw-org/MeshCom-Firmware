// Heltec T114: weather page. See t114_wx_page.h.

#if defined(BOARD_HELTEC_T114)

#include <Arduino.h>

#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>

#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "t114_wx_page.h"
#include "t114_theme.h"
#include "sensor_refresh.h"   // SENS-07
#include "pos_temp_slots.h"   // TEMP-DISP-01: tempReadingText

#define PAL (t114Palette(bDisplayDark))

extern Adafruit_ST7789 tft1;   // nrf52_main.cpp
extern bool bSetDisplay;       // loop_functions.cpp, not in a header

#define WX_ROWS_MAX 5          // the 135 px TFT holds five rows of text size 2 below the header
#define WX_ROW_LEN  21         // 20 characters of 12 px + NUL

static bool     g_active = false;
static uint32_t g_hash = 0;    // of the drawn rows, to redraw only when a value changed

// An environment sensor (BME/BMP/AHT/SHT/DHT...) is switched on. The DS18B20 is judged on its own (one_found)
// because it reports as TOUT; --onewire off clears one_found, so a stale value never keeps the page alive.
static bool envSensorOn()
{
    return bBMEON || bBMPON || bBMP3ON || bAHT20ON || bSHT21ON || bBME680ON || bMCU811ON || dht_found;
}

// Fills the rows of the switched-on sensors (temperature "--" without a reading), in a fixed priority, at most WX_ROWS_MAX. Returns their number.
static int buildRows(char rows[WX_ROWS_MAX][WX_ROW_LEN])
{
    int n = 0;
    const bool env = envSensorOn();

    // TEMP-DISP-01: the row stays while the sensor is on; "--" after a failed read, 0.0 C is a reading (concept B.8)
    char ct[12];
    if(env && n < WX_ROWS_MAX)
        snprintf(rows[n++], WX_ROW_LEN, "TEMP : %s C", tempReadingText(ct, sizeof(ct), node_temp_ok, meshcom_settings.node_temp));

    if(one_found && n < WX_ROWS_MAX)
        snprintf(rows[n++], WX_ROW_LEN, "TOUT : %s C", tempReadingText(ct, sizeof(ct), node_temp2_ok, meshcom_settings.node_temp2));

    if(env && meshcom_settings.node_hum > 0.0f && n < WX_ROWS_MAX)
        snprintf(rows[n++], WX_ROW_LEN, "HUM  : %.1f %%", meshcom_settings.node_hum);

    if(env && meshcom_settings.node_press > 0.0f && n < WX_ROWS_MAX)
        snprintf(rows[n++], WX_ROW_LEN, "QFE  : %.1f hPa", meshcom_settings.node_press);

    if(env && n < WX_ROWS_MAX)
    {
        if(meshcom_settings.node_press_asl > 0.0f)
            snprintf(rows[n++], WX_ROW_LEN, "QNH  : %.1f hPa", meshcom_settings.node_press_asl);
        else
            snprintf(rows[n++], WX_ROW_LEN, "QNH  : -- hPa"); // 0 = unknown (no altitude)
    }

    if(bBME680ON && meshcom_settings.node_gas_res > 0.0f && n < WX_ROWS_MAX)
        snprintf(rows[n++], WX_ROW_LEN, "GAS  : %.1f kOhm", meshcom_settings.node_gas_res);

    if((bBME680ON || bMCU811ON) && meshcom_settings.node_co2 > 0.0f && n < WX_ROWS_MAX)
        snprintf(rows[n++], WX_ROW_LEN, "eCO2 : %.0f ppm", meshcom_settings.node_co2);

    return n;
}

static uint32_t hashRows(char rows[WX_ROWS_MAX][WX_ROW_LEN], int n)
{
    uint32_t h = 2166136261u;   // FNV-1a
    for(int i = 0; i < n; i++)
        for(const char *p = rows[i]; *p; p++)
            h = (h ^ (uint8_t)*p) * 16777619u;
    return h ^ (uint32_t)n;
}

bool t114WxAvailable()
{
    char rows[WX_ROWS_MAX][WX_ROW_LEN];
    return buildRows(rows) > 0;
}

// ------------------------------------------------------------------ drawing

// opaque text, so the old text needs no clearing
static void putText(int16_t x, int16_t y, uint8_t size, uint16_t fg, uint16_t bg, const char *text)
{
    tft1.setTextSize(size);
    tft1.setTextColor(fg, bg);
    tft1.setCursor(x, y);
    tft1.print(text);
}

static void drawHeader()
{
    tft1.fillRect(0, 0, tft1.width(), 30, PAL.header);
    putText(4, 6, 2, PAL.headerText, PAL.header, "WX");
}

static void drawBody()
{
    char rows[WX_ROWS_MAX][WX_ROW_LEN];
    int n = buildRows(rows);
    char buf[WX_ROW_LEN + 4];

    for(int i = 0; i < WX_ROWS_MAX; i++)
    {
        const int16_t y = 36 + 20 * i;
        if(i < n)
        {
            snprintf(buf, sizeof(buf), "%-20s", rows[i]);
            putText(4, y, 2, PAL.bodyText, PAL.body, buf);
        }
        else
            tft1.fillRect(0, y, tft1.width(), 20, PAL.body);   // a row that is gone
    }

    g_hash = hashRows(rows, n);
}

// ------------------------------------------------------------------ page control

bool t114WxPageActive()
{
    return g_active;
}

void t114WxPageRedraw()
{
    bSetDisplay = true;
    tft1.fillScreen(PAL.body);
    drawHeader();
    drawBody();
    bSetDisplay = false;
}

void t114WxPageOpen()
{
    sensorRefreshNow(millis());   // SENS-07: fresh values for the first draw (rate-limited)
    if(!t114WxAvailable())
        return;

    g_active = true;
    iDisplayType = 0;   // sendDisplayTime() leaves the header of this page alone
    pageHold = 60;      // seconds, then the normal page logic takes over again
    t114WxPageRedraw();
}

void t114WxPageClose()
{
    g_active = false;
}

void t114WxPageUpdate()
{
    if(!g_active || bDisplayIsOff || bSetDisplay)
        return;

    char rows[WX_ROWS_MAX][WX_ROW_LEN];
    int n = buildRows(rows);
    if(hashRows(rows, n) == g_hash)
        return;   // nothing changed

    bSetDisplay = true;
    drawBody();   // header stays
    bSetDisplay = false;
}

#endif
