// Display sleep and wake-up, see display_sleep.h.
// Each board only provides setBacklight() and setPanelSleep(), the logic is shared.
// setPanelSleep() returns false if there is nothing it could switch; the state then stays.

#include <Arduino.h>
#include <configuration.h>

#include "display_sleep.h"
#include "instrument.h"   // INSTRUMENT_ENABLED

extern bool bDisplayOff;               // loop_functions.cpp: the stored setting
extern bool bDisplayIsOff;             // loop_functions.cpp
extern unsigned long DisplayOffWait;   // loop_functions.cpp

#if defined(BOARD_TRACKER) && defined(HAS_TFT)   // Heltec Wireless Tracker: ST7735S, TFT_eSPI

#include <TFT_eSPI.h>
#include "tft_display_functions.h"   // tftBacklight(), tftSprite*()
#include "esp32/fw_update_net.h"     // fwNetGetStatus()

extern TFT_eSPI tft;   // tft_display_functions.cpp

// ST7735S commands 10.1.11 SLPIN and 10.1.12 SLPOUT. TFT_eSPI defines no common name for them.
static const uint8_t ST7735_CMD_SLPIN  = 0x10;
static const uint8_t ST7735_CMD_SLPOUT = 0x11;

static void setBacklight(bool on)
{
    if(on)
    {
        // Without the drawing buffer nothing is drawn: leave the backlight as it is (dark after a
        // sleep; lit while the update screen is up).
        if(tftSpriteActive())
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

static bool setPanelSleep(bool sleep)
{
    tft.writecommand(sleep ? ST7735_CMD_SLPIN : ST7735_CMD_SLPOUT);
    delay(120);   // loop task, once per sleep/wake edge. Also covers the 120 ms sleep-out -> sleep-in minimum.

    // The drawing buffer lives only while the panel is awake. No allocation while an update job
    // runs (TLS needs the heap).
    if(sleep)
        tftSpriteRelease();
    else
    {
        FwNetStatus st;
        fwNetGetStatus(st);
        if(st.state != FWS_BUSY)
            tftSpriteAcquire();
    }
    return true;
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

static bool setPanelSleep(bool sleep)
{
    tft1.enableSleep(sleep);   // sleep-in (0x10) / sleep-out (0x11)
    delay(5);
    return true;
}

#elif defined(HAS_TFT_CONNECT)   // T-Connect Pro: ST7796S, Arduino_GFX

#include <Arduino_GFX_Library.h>
#include "pin_config.h"

extern Arduino_GFX *gfx;   // esp32_main.cpp

static void setBacklight(bool on)
{
    ledcAttachPin(SCREEN_BL, on ? 1 : 0);
}

static bool setPanelSleep(bool sleep)
{
    // Arduino_GFX 1.6.0, Arduino_ST7796: displayOff() sends SLPIN (0x10), displayOn() sends
    // SLPOUT (0x11), each followed by delay(120). Loop task, once per sleep/wake edge.
    // The 120 ms after sleep-out also covers the 120 ms sleep-out -> sleep-in minimum.
    if(sleep)
        gfx->displayOff();
    else
        gfx->displayOn();
    return true;
}

#elif defined(BOARD_T5_EPAPER)   // the panel holds its image unpowered, only the front light is switched

extern void t5DisplayLight(bool on);   // t5-epaper/t5epaper_main.h

static void setBacklight(bool) {}

static bool setPanelSleep(bool sleep)
{
    t5DisplayLight(!sleep);
    return true;
}

#elif defined(BOARD_T_DECK_PRO)

extern void deckproDisplayLight(bool on);   // t-deck-pro/tdeck_pro.h

static void setBacklight(bool) {}

static bool setPanelSleep(bool sleep)
{
    deckproDisplayLight(!sleep);
    return true;
}

#elif MC_HAS_U8G2   // SSD1306 / SH1106

#include <U8g2lib.h>
#if INSTRUMENT_ENABLED
#include <Wire.h>
#endif

extern U8G2 *u8g2;
void oledInvalidate();   // loop_functions.cpp: the next frame is sent even if unchanged

static void setBacklight(bool) {}

static bool setPanelSleep(bool sleep)
{
    if(u8g2 == NULL)
        return false;

    u8g2->setPowerSave(sleep ? 1 : 0);
    if(!sleep)
        oledInvalidate();

#if INSTRUMENT_ENABLED
    // Bench check without a meter: bit 6 of the controller status byte, 1 = display off.
    TwoWire *bus = &Wire;
    #if defined(U8X8_HAVE_2ND_HW_I2C)
    if(u8g2->getU8x8()->byte_cb == u8x8_byte_arduino_2nd_hw_i2c)
        bus = &Wire1;
    #endif
    if(bus->requestFrom((uint8_t)(u8g2->getU8x8()->i2c_address >> 1), (uint8_t)1) == 1)
        Serial.printf("[DISPSLEEP];off;%d;status;%02X\n", sleep ? 1 : 0, (unsigned)bus->read());
#endif
    return true;
}

#else

static void setBacklight(bool) {}
static bool setPanelSleep(bool) { return false; }

#endif

static bool s_asleep = false;

void displaySleep()
{
    setBacklight(false);
    if(!s_asleep)
        s_asleep = setPanelSleep(true);
}

void displayWake()
{
    if(s_asleep)
        s_asleep = !setPanelSleep(false);
    setBacklight(true);
}

void displayBlankAndSleep()
{
    displayBlankFrame();
    displaySleep();
}

void displayOffTick()
{
    if(DisplayOffWait == 0)
        return;

    INSTR_SECTION("display_off");
    if((int32_t)(millis() - DisplayOffWait) <= 0)
        return;

    DisplayOffWait = 0;
    if(bDisplayOff)
    {
        bDisplayIsOff = true;
        displayBlankAndSleep();   // T114: also ends the dimmed phase of the backlight
    }
}

void displayWakeFor(uint32_t ms)
{
    bDisplayIsOff = false;
    DisplayOffWait = millis() + ms;
    if(DisplayOffWait == 0)
        DisplayOffWait = 1;   // 0 means "no timer"
    displayWake();
}

bool displayButtonWake(bool storedOff)
{
    const bool woke = bDisplayIsOff;
    if(storedOff)
        displayWakeFor(DISPLAY_WAKE_MS);
    else if(woke)
    {
        bDisplayIsOff = false;
        displayWake();
    }
    return woke;
}
