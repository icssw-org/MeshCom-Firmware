// GPS sky view drawing, see ui_sky.h.
#include "ui_sky.h"

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)

#include <stdio.h>
#include <string.h>

static GpsSkySat s_sats[GPS_SKY_MAX_SATS];   // static: 480 B, not on the stack

static lv_obj_t *make_circle(lv_obj_t *parent)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_clear_flag(o, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
    lv_obj_set_style_radius(o, LV_RADIUS_CIRCLE, LV_PART_MAIN);
    return o;
}

static lv_obj_t *make_ring(lv_obj_t *parent, const UiSkyConfig &cfg, int radius)
{
    lv_obj_t *o = make_circle(parent);
    lv_obj_set_size(o, radius * 2, radius * 2);
    lv_obj_set_pos(o, cfg.cx - radius, cfg.cy - radius);
    lv_obj_set_style_bg_opa(o, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(o, 1, LV_PART_MAIN);
    lv_obj_set_style_border_opa(o, LV_OPA_COVER, LV_PART_MAIN);
    return o;
}

static lv_obj_t *make_label(lv_obj_t *parent, const UiSkyConfig &cfg)
{
    lv_obj_t *l = lv_label_create(parent);
    cfg.label_style(l);
    lv_obj_set_style_text_font(l, cfg.font, LV_PART_MAIN);
    return l;
}

static void make_letter(lv_obj_t *parent, const UiSkyConfig &cfg, const char *txt, int cx, int cy)
{
    lv_obj_t *l = make_label(parent, cfg);
    lv_label_set_text(l, txt);
    lv_obj_update_layout(l);
    lv_obj_set_pos(l, cx - lv_obj_get_width(l) / 2, cy - lv_obj_get_height(l) / 2);
}

void uiSkyCreate(UiSky &sky, const UiSkyConfig &cfg, lv_obj_t *card)
{
    // a screen may be rebuilt: forget what the old objects showed
    sky.cfg = &cfg;
    sky.info = NULL;
    sky.hash_valid = false;
    sky.info_txt[0] = '\0';

    sky.ring[0] = make_ring(card, cfg, cfg.r);              // horizon (elev 0)
    sky.ring[1] = make_ring(card, cfg, cfg.r * 2 / 3);      // 30 deg
    sky.ring[2] = make_ring(card, cfg, cfg.r / 3);          // 60 deg

    make_letter(card, cfg, "N", cfg.cx, cfg.cy - cfg.r - cfg.off_n);
    make_letter(card, cfg, "S", cfg.cx, cfg.cy + cfg.r + cfg.off_s);
    make_letter(card, cfg, "W", cfg.cx - cfg.r - cfg.off_we, cfg.cy);
    make_letter(card, cfg, "E", cfg.cx + cfg.r + cfg.off_we, cfg.cy);

    for(int i = 0; i < GPS_SKY_MAX_SATS; i++)
    {
        lv_obj_t *d = make_circle(card);
        cfg.dot_init(d);
        lv_obj_add_flag(d, LV_OBJ_FLAG_HIDDEN);
        sky.dot[i] = d;
    }
}

lv_obj_t *uiSkyCreateInfo(UiSky &sky, lv_obj_t *parent, int x, int y)
{
    sky.info = make_label(parent, *sky.cfg);
    lv_obj_set_pos(sky.info, x, y);
    lv_label_set_text(sky.info, "");
    return sky.info;
}

void uiSkyRefresh(UiSky &sky, bool fix_valid, uint32_t age_ms, uint32_t now_ms, bool hold_info)
{
    char age[24];
    gpsSkyFormatAge(age, sizeof(age), fix_valid, age_ms);
    char info[40];
    snprintf(info, sizeof(info), "SAT %d\n%s", gpsSkySatsInView(now_ms), age);
    if(!hold_info && strcmp(info, sky.info_txt) != 0)
    {
        strncpy(sky.info_txt, info, sizeof(sky.info_txt) - 1);
        sky.info_txt[sizeof(sky.info_txt) - 1] = '\0';
        if(sky.info != NULL)
            lv_label_set_text(sky.info, sky.info_txt);
    }

    const int n = gpsSkyCopy(s_sats, GPS_SKY_MAX_SATS, now_ms);

    const uint32_t h = gpsSkyHash(s_sats, n);
    if(sky.hash_valid && h == sky.hash)
        return;
    sky.hash = h;
    sky.hash_valid = true;

    const UiSkyConfig &cfg = *sky.cfg;
    int used = 0;
    for(int i = 0; i < n && used < GPS_SKY_MAX_SATS; i++)
    {
        const GpsSkySat &s = s_sats[i];
        if(s.elev < 0 || s.az < 0)
            continue;
        int x = 0, y = 0;
        gpsSkyProject(s.elev, s.az, cfg.cx, cfg.cy, cfg.r, &x, &y);
        lv_obj_t *d = sky.dot[used++];
        const int sz = cfg.dot_style(d, s.snr);
        lv_obj_set_pos(d, x - sz / 2, y - sz / 2);
        lv_obj_clear_flag(d, LV_OBJ_FLAG_HIDDEN);
    }
    for(int i = used; i < GPS_SKY_MAX_SATS; i++)
        lv_obj_add_flag(sky.dot[i], LV_OBJ_FLAG_HIDDEN);
}

#endif
