// GPS sky view drawing shared by the T-Deck (colour) and the T-Deck Pro (e-paper): rings, compass letters,
// satellite dots, info text and the redraw check. The maths is in src/gps_skyplot.h.
#pragma once

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)

#include <lvgl.h>
#include <stdint.h>
#include "gps_skyplot.h"

struct UiSkyConfig
{
    int cx, cy, r;                  // plot centre and outer (horizon) radius inside the card
    int off_n, off_s, off_we;       // distance of the compass letters from the outer ring
    const lv_font_t *font;          // compass letters and info text
    void (*label_style)(lv_obj_t *);        // colour of those labels
    void (*dot_init)(lv_obj_t *);           // once per dot
    int (*dot_style)(lv_obj_t *, int snr);  // on every redraw; returns the dot size
};

struct UiSky
{
    const UiSkyConfig *cfg;
    lv_obj_t *ring[3];
    lv_obj_t *dot[GPS_SKY_MAX_SATS];
    lv_obj_t *info;
    uint32_t hash;
    bool hash_valid;                // false: the next refresh places the dots again
    char info_txt[40];              // text shown in info; empty: written again on the next refresh
};

// rings (horizon, 30, 60 deg), compass letters and hidden dots inside card
void uiSkyCreate(UiSky &sky, const UiSkyConfig &cfg, lv_obj_t *card);
// the "SAT n / AGE" label; needs uiSkyCreate() before
lv_obj_t *uiSkyCreateInfo(UiSky &sky, lv_obj_t *parent, int x, int y);
// info text (unless a notice holds the label) and dots; only the changes are drawn
void uiSkyRefresh(UiSky &sky, bool fix_valid, uint32_t age_ms, uint32_t now_ms, bool hold_info);

#endif
