// Display sleep and wake-up, see display_sleep.h.
// Each board only provides setBacklight() and setPanelSleep(), the logic is shared.

#include <Arduino.h>
#include <configuration.h>

#include "display_sleep.h"

#if defined(BOARD_HELTEC_T114)   // ST7789, Adafruit library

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

#elif defined(HAS_TFT_CONNECT)   // T-Connect Pro: backlight only

#include "pin_config.h"

static void setBacklight(bool on)
{
    ledcAttachPin(SCREEN_BL, on ? 1 : 0);
}

static void setPanelSleep(bool) {}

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
