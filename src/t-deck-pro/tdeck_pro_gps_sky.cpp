// GPS-SKY W4: sky plot view for the T-Deck Pro GPS screen, see tdeck_pro_gps_sky.h.
#include "tdeck_pro_gps_sky.h"

#if defined(BOARD_T_DECK_PRO)

#include <Arduino.h>
#include <TinyGPS++.h>
#include "ui_deckpro.h"        // DECKPRO_COLOR_BG / _FG
#include "ui_deckpro_port.h"   // ui_gps_get_fix
#include "gps_skyplot.h"
#include "../ui_common/ui_sky.h"

LV_FONT_DECLARE(Font_Mono_Bold_14);

extern TinyGPSPlus gps;

// 240 x 320 panel; back button / counter sit in the top 36 px
static const int kContW = 240, kContH = 222, kContY = 36;

static lv_obj_t *s_cont = NULL;
static lv_obj_t *s_text_view = NULL;
static lv_obj_t *s_btn = NULL;
static UiSky s_sky;

static bool sky_visible()
{
    return s_cont != NULL && !lv_obj_has_flag(s_cont, LV_OBJ_FLAG_HIDDEN);
}

static void btn_event_cb(lv_event_t *e)
{
    if(lv_event_get_code(e) != LV_EVENT_VALUE_CHANGED || s_cont == NULL || s_text_view == NULL)
        return;
    const bool text = lv_obj_has_state(s_btn, LV_STATE_CHECKED);   // checked = text view shown
    lv_obj_t *lbl = lv_obj_get_child(s_btn, 0);
    if(text)
    {
        lv_obj_add_flag(s_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_sky.info, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_text_view, LV_OBJ_FLAG_HIDDEN);
        if(lbl != NULL)
            lv_label_set_text(lbl, "SKY");
    }
    else
    {
        lv_obj_clear_flag(s_cont, LV_OBJ_FLAG_HIDDEN);
        lv_obj_clear_flag(s_sky.info, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_text_view, LV_OBJ_FLAG_HIDDEN);
        if(lbl != NULL)
            lv_label_set_text(lbl, "TEXT");
        s_sky.hash_valid = false;   // force a redraw on the way back
        s_sky.info_txt[0] = '\0';
    }
    tdeckProGpsSkyRefresh();
}

// Shape encodes the SNR level (no colour on the e-paper).
// returns the size it set: lv_obj_get_width() is stale until the next layout pass
static int style_dot(lv_obj_t *d, int snr)
{
    int size;
    bool filled;
    if(snr <= 0)
    {
        size = 4;
        filled = false;
    }
    else
    {
        switch(gpsSkySnrLevel(snr))
        {
            case GPS_SKY_SNR_HIGH: size = 10; filled = true;  break;
            case GPS_SKY_SNR_MID:  size = 6;  filled = true;  break;
            default:               size = 8;  filled = false; break;
        }
    }
    lv_obj_set_size(d, size, size);
    lv_obj_set_style_bg_opa(d, filled ? LV_OPA_COVER : LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(d, filled ? 0 : 1, LV_PART_MAIN);
    return size;
}

static void label_style(lv_obj_t *l)
{
    lv_obj_set_style_text_color(l, DECKPRO_COLOR_FG, LV_PART_MAIN);
}

static void dot_init(lv_obj_t *d)
{
    lv_obj_set_style_bg_color(d, DECKPRO_COLOR_FG, LV_PART_MAIN);
    lv_obj_set_style_border_color(d, DECKPRO_COLOR_FG, LV_PART_MAIN);
    lv_obj_set_style_border_opa(d, LV_OPA_COVER, LV_PART_MAIN);
    style_dot(d, 0);
}

static const UiSkyConfig kSkyCfg = {
    120, 112, 88, 10, 10, 10,   // centre, outer radius, letter distances
    &Font_Mono_Bold_14, label_style, dot_init, style_dot
};

void tdeckProGpsSkyCreate(lv_obj_t *screen, lv_obj_t *text_view)
{
    if(screen == NULL || text_view == NULL)
        return;
    s_text_view = text_view;

    s_cont = lv_obj_create(screen);
    lv_obj_remove_style_all(s_cont);
    lv_obj_set_style_bg_color(s_cont, DECKPRO_COLOR_BG, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_cont, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_clear_flag(s_cont, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
    lv_obj_set_size(s_cont, kContW, kContH);
    lv_obj_set_pos(s_cont, 0, kContY);

    uiSkyCreate(s_sky, kSkyCfg, s_cont);   // scr_mgr rebuilds screen 3 on every entry
    for(int i = 0; i < 3; i++)
        lv_obj_set_style_border_color(s_sky.ring[i], DECKPRO_COLOR_FG, LV_PART_MAIN);
    uiSkyCreateInfo(s_sky, screen, 12, 272);

    s_btn = lv_btn_create(screen);
    lv_obj_remove_style_all(s_btn);
    lv_obj_set_size(s_btn, 80, 34);
    lv_obj_set_pos(s_btn, 150, 270);
    lv_obj_add_flag(s_btn, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_set_style_bg_color(s_btn, DECKPRO_COLOR_BG, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_btn, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_border_width(s_btn, 2, LV_PART_MAIN);
    lv_obj_set_style_border_color(s_btn, DECKPRO_COLOR_FG, LV_PART_MAIN);
    lv_obj_set_style_radius(s_btn, 5, LV_PART_MAIN);
    lv_obj_add_event_cb(s_btn, btn_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_t *bl = lv_label_create(s_btn);
    lv_obj_set_style_text_font(bl, &Font_Mono_Bold_14, LV_PART_MAIN);
    lv_obj_set_style_text_color(bl, DECKPRO_COLOR_FG, LV_PART_MAIN);
    lv_label_set_text(bl, "TEXT");   // label = the view a press switches to; boot view is the sky plot
    lv_obj_center(bl);

    lv_obj_add_flag(text_view, LV_OBJ_FLAG_HIDDEN);   // default view: sky plot
}

void tdeckProGpsSkyRefresh()
{
    if(!sky_visible())
        return;

    const uint32_t now = millis();

    uint8_t fix = 0;
    ui_gps_get_fix(&fix);
    const uint32_t age_ms = gps.location.isValid() ? gps.location.age() : UINT32_MAX;
    uiSkyRefresh(s_sky, fix != 0, age_ms, now, false);
}

#endif
