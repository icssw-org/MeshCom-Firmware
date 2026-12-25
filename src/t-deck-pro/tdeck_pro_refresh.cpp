// T-Deck Pro: deferred e-paper refresh after LVGL has rendered, and the display-off switch.
// Separate from tdeck_pro.cpp so that the host rig can run it.

#include <Arduino.h>
#include <GxEPD2_BW.h>
#include "lvgl.h"
#include "utilities.h"
#include "display_sleep.h"

extern bool bDisplayOff;   // loop_functions.cpp: the stored setting

extern GxEPD2_BW<GxEPD2_310_GDEQ031T10, GxEPD2_310_GDEQ031T10::HEIGHT> display;   // tdeck_pro.cpp
extern uint8_t *decodebuffer;                                                     // filled by disp_flush()

static lv_timer_t *flush_timer = NULL;
static bool s_full_refresh = false;
static bool s_display_off = false;
static int s_key_light = LOW;

static void flush_timer_cb(lv_timer_t *t)
{
    if(s_display_off)
    {
        lv_timer_pause(flush_timer);
        return;
    }

    lv_disp_t *disp = lv_disp_get_default();
    if(disp->rendering_in_progress == false)
    {
        lv_coord_t w = LV_HOR_RES;
        lv_coord_t h = LV_VER_RES;

        if(s_full_refresh)
            display.setFullWindow();
        else
            display.setPartialWindow(0, 0, w, h);

        display.firstPage();
        do {
            display.drawInvertedBitmap(0, 0, decodebuffer, w, h - 3, GxEPD_BLACK);
        }
        while (display.nextPage());
        display.hibernate();

        s_full_refresh = false;
        lv_timer_pause(flush_timer);
    }
}

void disp_render_start_cb(struct _lv_disp_drv_t * disp_drv)
{
    if(flush_timer == NULL)
    {
        flush_timer = lv_timer_create(flush_timer_cb, 3000, NULL);
    }
    else
    {
        lv_timer_resume(flush_timer);
    }
}

void disp_full_refr(void)
{
    s_full_refresh = true;
}

void deckproDisplayLight(bool on)
{
    if(on != s_display_off)
        return;
    s_display_off = !on;

    if(!on)
    {
        s_key_light = digitalRead(BOARD_KEYBOARD_LED);
        digitalWrite(BOARD_KEYBOARD_LED, LOW);
        return;
    }

    digitalWrite(BOARD_KEYBOARD_LED, s_key_light);
    disp_full_refr();
    if(flush_timer != NULL)
    {
        lv_timer_reset(flush_timer);   // one refresh, after what is drawn now has been rendered
        lv_timer_resume(flush_timer);
    }
}

void deckproKeyLight(bool on)
{
    if(s_display_off)
        s_key_light = on ? HIGH : LOW;
    else
        digitalWrite(BOARD_KEYBOARD_LED, on ? HIGH : LOW);
}

bool deckproTouchSwallowed(bool touched)
{
    static bool s_touched = false;
    static bool s_swallow = false;
    if(touched && !s_touched)
        s_swallow = displayButtonWake(bDisplayOff);   // also restarts the 30 s while "off" is stored
    s_touched = touched;
    return touched && s_swallow;
}
