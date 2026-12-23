// Display sleep and wake-up, see display_sleep.h.
// Each board only provides setBacklight() and setPanelSleep(), the logic is shared.

#include <Arduino.h>
#include <configuration.h>

#include "display_sleep.h"

#if defined(BOARD_TRACKER) && defined(HAS_TFT)   // Heltec Wireless Tracker: ST7735S, TFT_eSPI

#include <TFT_eSPI.h>
#include "tft_display_functions.h"   // tftBacklight()

extern TFT_eSPI tft;   // tft_display_functions.cpp

// ST7735S commands 10.1.11 SLPIN and 10.1.12 SLPOUT. TFT_eSPI defines no common name for them.
static const uint8_t ST7735_CMD_SLPIN  = 0x10;
static const uint8_t ST7735_CMD_SLPOUT = 0x11;

static void setBacklight(bool on)
{
    if(on)
    {
        tftBacklight();   // node_contrast, or 0 while bDisplayIsOff (#1182)
    }
    else
    {
        // Same duty 0 as tftBacklight() uses for "off", but without depending on bDisplayIsOff:
        // the backlight must be dark before the panel is put to sleep.
        pinMode(TFT_BL, OUTPUT);
        analogWrite(TFT_BL, 0);
    }
}

static void setPanelSleep(bool sleep)
{
    tft.writecommand(sleep ? ST7735_CMD_SLPIN : ST7735_CMD_SLPOUT);
    delay(120);   // loop task, once per sleep/wake edge. Also covers the 120 ms sleep-out -> sleep-in minimum.
}

#elif defined(BOARD_HELTEC_T114)   // ST7789, Adafruit library

#include <Adafruit_ST7789.h>
#include "nrf52/t114_backlight.h"

extern Adafruit_ST7789 tft1;   // nrf52_main.cpp

static void setBacklight(bool on)
{
    // While the display is dimmed, HwPWM3 drives the pin (t114_backlight.cpp). Release it
    // before writing the off level; no-op if nothing is dimmed. Not done for "on": a redraw
    // during the dimmed phase must not end the dimming (the tick does that when the timer is reset).
    if(!on)
        t114BacklightRelease(false);

    digitalWrite(PIN_TFT_LEDA_CTL, on ? LOW : HIGH);   // active low
}

static void setPanelSleep(bool sleep)
{
    tft1.enableSleep(sleep);   // sleep-in (0x10) / sleep-out (0x11)
    delay(5);
}

#elif defined(HAS_TFT_CONNECT)   // T-Connect Pro: ST7796S, Arduino_GFX

#include <Arduino_GFX_Library.h>
#include "pin_config.h"

extern Arduino_GFX *gfx;   // esp32_main.cpp

static void setBacklight(bool on)
{
    ledcAttachPin(SCREEN_BL, on ? 1 : 0);
}

static void setPanelSleep(bool sleep)
{
    // Arduino_GFX 1.6.0, Arduino_ST7796: displayOff() sends SLPIN (0x10), displayOn() sends
    // SLPOUT (0x11), each followed by delay(120). Loop task, once per sleep/wake edge.
    // The 120 ms after sleep-out also covers the 120 ms sleep-out -> sleep-in minimum.
    if(sleep)
        gfx->displayOff();
    else
        gfx->displayOn();
}

#else

static void setBacklight(bool) {}
static void setPanelSleep(bool) {}

#endif

static bool s_asleep = false;

void displaySleep()
{
    setBacklight(false);
    if(!s_asleep)
    {
        setPanelSleep(true);
        s_asleep = true;
    }
}

void displayWake()
{
    if(s_asleep)
    {
        setPanelSleep(false);
        s_asleep = false;
    }
    setBacklight(true);
}
