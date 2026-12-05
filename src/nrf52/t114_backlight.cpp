// Heltec T114: backlight dimming before the display goes off. See t114_backlight.h.

#if defined(BOARD_HELTEC_T114)

#include <Arduino.h>
#include "HardwarePWM.h"

#include "configuration.h"
#include "loop_functions_extern.h"
#include "t114_backlight.h"

#define DIM_TOKEN   0x54424C44u   // owner token of the PWM module ("TBLD")
#define DIM_LEVEL   64            // of 255: 25 % on-time (the pin is active low)
#define DIM_AT_MS   15000         // dim when this much of the off timer is left ...
#define DIM_MIN_MS  4000          // ... or half of a timer shorter than 30 s; a timer below this is not dimmed

static bool          g_dim = false;
static unsigned long g_armedWait = 0;   // the DisplayOffWait value the dim point below was taken for
static int32_t       g_dimAtMs = 0;     // dim when this much of that timer is left, 0 = never

static void dimOn()
{
    if(g_dim)
        return;

    if(!HwPWM3.takeOwnership(DIM_TOKEN))
        return;   // module busy: no dimming, the display just goes off as before

    HwPWM3.setResolution(8);
    HwPWM3.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_64);   // 16 MHz / 64 / 256 = about 1 kHz
    HwPWM3.addPin(PIN_TFT_LEDA_CTL);
    HwPWM3.writePin(PIN_TFT_LEDA_CTL, DIM_LEVEL, true);   // inverted: the value is the low (= lit) time
    g_dim = true;
}

void t114BacklightRelease(bool restoreFull)
{
    if(!g_dim)
        return;

    HwPWM3.removePin(PIN_TFT_LEDA_CTL);
    HwPWM3.stop();
    HwPWM3.releaseOwnership(DIM_TOKEN);

    pinMode(PIN_TFT_LEDA_CTL, OUTPUT);
    if(restoreFull)
        digitalWrite(PIN_TFT_LEDA_CTL, LOW);   // TFT ON, full brightness

    g_dim = false;
}

void t114BacklightTick()
{
    bool want = false;

    if(DisplayOffWait > 0 && bDisplayOff && !bDisplayIsOff)
    {
        int32_t left = (int32_t)(DisplayOffWait - millis());

        // DisplayOffWait is not always 30 s: a ping/pong frame in Track mode sets it to node_pingtime. A new
        // value is seen in the first pass after it was set, so "left" is the length of that timer: dim when
        // DIM_AT_MS is left, but at most in the second half of a short timer, never right away.
        if(DisplayOffWait != g_armedWait)
        {
            g_armedWait = DisplayOffWait;
            g_dimAtMs = (left >= DIM_MIN_MS) ? ((left / 2 < DIM_AT_MS) ? left / 2 : DIM_AT_MS) : 0;
        }

        want = (g_dimAtMs > 0 && left > 0 && left <= g_dimAtMs);
    }

    if(want)
        dimOn();
    else if(g_dim)
        t114BacklightRelease(!bDisplayIsOff);
}

#endif
