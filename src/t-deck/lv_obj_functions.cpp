/**
 * @file        lv_obj_functions.cpp
 * @brief       object functions for lvgl
 * @author      Ing. Jakob Gurnhofer (OE3GJC)
 * @author      Ing. Kurt Baumann (OE1KBC)
 * @author      Ralph Weich (DD5RW)
 * @license     MIT
 * @copyright   Copyright (c) 2025 ICSSW.org
 * @date        2025-12-03
 */

#include "lv_obj_functions.h"
#include "posinfo_next.h"   // POSINFO-NEXT-01: clamped NEXT countdown
#include "clock_valid.h"   // LIVE-HAZ-01: build-year clock validity
#include "batt_label.h"   // TDECK-VOLT-01: shared battery label formatter
#include "uptime_min.h"   // wrap-safe 16-bit uptime minutes (NBR stamps)
#include <configuration.h>
#include <aprs_structures.h>
#include <debugconf.h>
#include <loop_functions.h>
#include "tdeck_main.h"
#include "fw_expiry_runtime.h"   // IDEE-08 firmware-age banner
#include "tdeck_extern.h"
#include "lv_obj_functions_extern.h"
#include "tdeck_helpers.h"
#include "instrument.h"     // TEMPORARY -- measurement scaffolding, see src/instrument.h
#include <loop_functions_extern.h>
#include "display_clock_gate.h"   // dispMsgWakes (T114-DARK-01)
#include <math.h>
#include <cstring>
#include "msg_input_budget.h"   // TD-25 byte budget of the message input
#include <cctype>
#include <vector>
#include <SD.h>
#include <SPI.h>
#include "tdeck_sdmap.h"
#include "tdeck_theme.h"   // TD-THEME-01
#include "tdeck_gps_sky.h"   // GPS-SKY
#include "tdeck_gps_sky_layout.h"   // GPS-SKY: Position tab geometry
LV_IMG_DECLARE(mc_lock_img);
LV_IMG_DECLARE(mc_logo_img);
#include "tdeck_text_cover.h"
#include "pos_persist.h"
#include "msg_persist_policy.h"
#include "msg_tab_policy.h"
#include <esp_heap_caps.h>
#include "event_functions.h"
#include "dm_prefill.h"
#include <lora_setchip.h>
#include <WiFi.h>
#include <Preferences.h>
#include <TFT_eSPI.h>
#include <gps_functions.h>
#include "node_position.h"   // DRY-01: nodeSignedLat/Lon
#include "nbr_views.h"       // MeshCom-5-Topologie Welle 4: Quelle fuer tdeck_refresh_mh_view()/_path_view()
#include "time_functions.h"  // convertUNIXtoString()


extern TFT_eSPI tft;

#include <esp32/esp32_flash.h>

#ifdef T_DECK_SPIFFS
#include <SPIFFS.h>
#endif

#include <msg_body.h>

#if defined(ENABLE_AUDIO)
#include <esp32/esp32_audio.h>
#endif
#include <esp32/esp32_main.h>   // TD-30: esp32SetBleEnabled / esp32SetWifiEnabled
#include "instrument_heapmark.h"   // AU-33 heap marks, INSTRUMENT only (no-op otherwise)

int         iKeyBoardType=1;

double sdmap_lastKnownLat = 0.0;
double sdmap_lastKnownLon = 0.0;

lv_obj_t    *btnlabelup;

lv_indev_t  *kb_indev = NULL;
lv_indev_t  *mouse_indev = NULL;
lv_indev_t  *touch_indev = NULL;

lv_obj_t    *setup_callsign;
lv_obj_t    *setup_lat;
lv_obj_t    *setup_lon;
lv_obj_t    *setup_lat_c;
lv_obj_t    *setup_lon_c;
lv_obj_t    *setup_alt;
lv_obj_t    *setup_aprsgroup;
lv_obj_t    *setup_aprssymbol;
lv_obj_t    *setup_stone;
lv_obj_t    *setup_mtone;
lv_obj_t    *setup_name;
lv_obj_t    *setup_comment;
lv_obj_t    *setup_wifissid;
lv_obj_t    *setup_wifipassword;
lv_obj_t    *setup_grc0;
lv_obj_t    *setup_grc1;
lv_obj_t    *setup_grc2;
lv_obj_t    *setup_grc3;
lv_obj_t    *setup_grc4;
lv_obj_t    *setup_grc5;
lv_obj_t    *setup_utc;
lv_obj_t    *setup_txpower;

lv_obj_t    *setup_id_label;
lv_obj_t    *setup_locator_label;

lv_obj_t    *msg_list = NULL;
lv_obj_t    *track_ta;

static lv_obj_t *msg_list_hint_label = NULL;

static lv_style_t msg_style_incoming;
static lv_style_t msg_style_outgoing;
static lv_style_t msg_style_system;
static bool msg_styles_ready = false;
lv_obj_t    *btn_time_label;
lv_obj_t    *btn_time_label1;
lv_obj_t    *btn_time_label2;
lv_obj_t    *btn_time_label4;
lv_obj_t    *btn_batt_label;
lv_obj_t    *btn_batt_label1;
lv_obj_t    *btn_batt_label2;
lv_obj_t    *btn_batt_label4;
lv_obj_t    *text_input;
lv_obj_t    *position_ta;
lv_obj_t    *map_ta; 
lv_obj_t    * map_no_data_label = NULL;
lv_obj_t    *mh_ta;
lv_obj_t    *path_ta;
lv_obj_t    *tv;
lv_obj_t    *dm_callsign;
lv_obj_t    *msg_controls;
lv_obj_t    *dropdown_aprs;
lv_obj_t    *dropdown_country;
lv_obj_t    *dropdown_mapselect;
lv_obj_t    *btn_clear_messages;
lv_obj_t    *btn_clear_mh;
lv_obj_t    *btn_clear_nodes;
lv_obj_t    *btn_gps;
lv_obj_t    *btn_mesh;
lv_obj_t    *btn_noallmsg;
lv_obj_t    *btn_persist_immediate;
lv_obj_t    *btn_persist_to_flash;
lv_obj_t    *btn_persist_to_SD;
lv_obj_t    *btn_soundon;
lv_obj_t    *btn_track;
lv_obj_t    *btn_webserver;
lv_obj_t    *btn_wifi;
lv_obj_t    *btn_wifiap;
// lv_obj_t    *immediate_save_sw;

lv_obj_t    *tab_menu_header;
lv_obj_t    *tab_menu_button;
lv_obj_t    *tab_menu_icon_label;

lv_obj_t    *tab_kbl_button;
lv_obj_t    *tab_kbl_icon_label;

lv_obj_t    *tab_standby_button;
lv_obj_t    *tab_standby_icon_label;

lv_obj_t    *header_time_label;
lv_obj_t    *header_sat_icon;
lv_obj_t    *header_sat_label;
lv_obj_t    *header_batt_icon;
lv_obj_t    *header_batt_label;
lv_obj_t    *header_wifi_icon;
lv_obj_t    *header_bt_icon;
// lv_obj_t    *header_locator_label;

static bool tab_menu_visible = false;

enum class MsgBubbleType
{
    Incoming,
    Outgoing,
    System
};

struct MsgBubble
{
    MsgBubbleType type;
    String header;
    String timestamp;
    String body;
    String gps;
    bool sd;
    bool wlan;
    // TD-11: send/delivery status of an own message. RAM only, never written to
    // messages.json (after a reboot both are 0 = unknown, no glyph).
    uint32_t msg_id = 0;   // 0 = unknown / not an own message
    uint8_t status = 0;    // own_msg_id[][4]: 0 pending, 1 heard, 2 ACK, 3 failed, 4 held
};

struct MsgTabEntry
{
    String group;
    lv_obj_t *button;
    std::vector<MsgBubble> bubbles;
    uint32_t last_activity = 0; // monotonic counter stamp (msg_tab_stamp), not millis
};

static std::vector<MsgTabEntry> msg_tab_entries;
static lv_obj_t *msg_tab_bar = NULL;
static lv_obj_t *msg_tab_hint_label = NULL;
static int msg_active_tab_index = -1;
static uint32_t msg_tab_activity_counter = 0;
static uint32_t msg_tab_stamp(void) { return ++msg_tab_activity_counter; }
static const size_t MSG_TAB_MAX_MESSAGES = 50;

// Persistence for recent messages (keeps insertion order, excludes System messages)
// TD-20: RAM-only staging for /messages.json; without T_DECK_SPIFFS nothing reads it,
// so msg_persist_stage() leaves it empty (it used to cost ~220 B internal heap per message).
static std::vector<std::pair<String, MsgBubble>> persisted_msgs;
static bool loading_messages_from_file = false;
static const size_t PERSISTED_MSG_LIMIT = 1000;
#ifdef T_DECK_SPIFFS
static const char *PERSISTED_MSG_FILE = "/messages.json";
#endif
static int unsaved_msgs_count = 0;
static const int FLUSH_THRESHOLD = 10;
static unsigned long last_flush_millis = 0;
// Temporarily shorten flush interval for testing: 20 seconds
// Default flush interval: 5 minutes. For longer tests we also immediately
// flush each incoming message so persisted state is always on flash.
static const unsigned long FLUSH_INTERVAL_MS = 5UL * 60UL * 1000UL; // 5 minutes

#if INSTRUMENT_ENABLED
/* TEMPORARY -- measurement accessors, see src/instrument.h. These live here
 * because msg_list, msg_tab_entries and persisted_msgs are file-local to this
 * translation unit. Removed together with the rest of the scaffolding. */
uint32_t instrument_msg_list_children(void)
{
    return (msg_list != NULL) ? (uint32_t)lv_obj_get_child_cnt(msg_list) : 0u;
}

uint32_t instrument_persisted_msg_count(void)
{
    return (uint32_t)persisted_msgs.size();
}

uint32_t instrument_tab_count(void)
{
    return (uint32_t)msg_tab_entries.size();
}

uint32_t instrument_tab_msg_total(void)
{
    uint32_t n = 0;
    for (size_t i = 0; i < msg_tab_entries.size(); i++)
        n += (uint32_t)msg_tab_entries[i].bubbles.size();
    return n;
}

uint32_t instrument_active_tab_bubble_count(void)
{
    if (msg_active_tab_index < 0 || (size_t)msg_active_tab_index >= msg_tab_entries.size())
        return 0u;

    return (uint32_t)msg_tab_entries[(size_t)msg_active_tab_index].bubbles.size();
}
#endif

static void msg_flush_timer_cb(lv_timer_t *t);
static lv_timer_t *msg_flush_timer = NULL;
static lv_timer_t *track_clear_timer = NULL;

#ifdef T_DECK_SPIFFS
static String unescape_json(const String &s);
#endif

static void save_persisted_messages(void);
static void load_persisted_messages(void);

static void tab_menu_button_event_cb(lv_event_t * e);
static void tdeck_set_tab_menu_visible(bool show);
static void update_header_sat_indicator(void);
static void update_header_batt_indicator(float batt, int proz);
static void update_header_wifi_indicator(void);
static void update_header_bt_indicator(void);
static void header_theme_cb(void);
static lv_obj_t *header_lock_icon = NULL;   // keyboard-lock glyph (mc_lock_img)
static int8_t save_node_keyboardlock = -1;  // -1 = not yet applied
// static void update_header_locator_label(void);
static bool compute_locator_from_settings(char *buffer, size_t len);
static bool compute_maidenhead_locator(double lat, double lon, char *buffer, size_t len);
static int clamp_int(int value, int min_val, int max_val);
static void apply_tab_bar_styles(void);

// TD-NAV-01: index of the GPS tab (t6 in setDisplayLayout()). Its tab-bar button is hidden;
// the page is reached through the header satellite icon (header_sat_icon_event_cb).
#define TDECK_TAB_GPS 4
static const char DEFAULT_LOCATOR_TEXT[] = "JJ00AAAA";
static void init_msg_tab_bar(lv_obj_t *parent);
static void msg_tab_button_event_cb(lv_event_t * e);
static void msg_tabs_update_hint(void);
static void msg_tabs_select_index(int index);
static void msg_tabs_trim_history(std::vector<MsgBubble> &bubbles);
static MsgTabEntry *msg_tabs_find_entry(const String &group, int *index_out);
static MsgTabEntry *msg_tabs_get_or_create_entry(const String &group, int *index_out);
static void msg_tabs_add_message(const String &group, const MsgBubble &bubble);
static void msg_tabs_clear_all(void);
static void msg_render_active_tab(void);
static void msg_list_show_hint(const char *text);
static void boot_logo_sync(bool show);
static void msg_list_append_bubble(const MsgBubble &bubble);
static void msg_list_trim_view(size_t target = MSG_TAB_MAX_MESSAGES);

struct HeaderEventData
{
    String header;
    bool is_sender;
};

struct DeleteEventData
{
    String group;
    String timestamp;
    String header;
    String body;
};

struct ReplyEventData
{
    String header;
};

// Value the compose prefill wrote last; "" once an explicit writer (header
// tap, reply button, clear) has set the field, so the prefill leaves it alone.
static String s_dm_last_auto = "";

void tdeck_dm_callsign_set_explicit(const char *text)
{
    if(dm_callsign == NULL)
        return;
    lv_textarea_set_text(dm_callsign, text != NULL ? text : "");
    s_dm_last_auto = "";
}

// Called when the compose tab (1) becomes active: prefill "To" from the
// active conversation tab unless the user or an explicit writer set it.
void tdeck_dm_callsign_prefill(void)
{
    if(dm_callsign == NULL)
        return;
    String group = "";
    if(msg_active_tab_index >= 0 && msg_active_tab_index < (int)msg_tab_entries.size())
        group = msg_tab_entries[msg_active_tab_index].group;

    DmPrefill d = dmPrefillDecide(lv_textarea_get_text(dm_callsign), s_dm_last_auto.c_str(),
                                  group.c_str(), meshcom_settings.node_call);
    if(!d.write)
        return;
    lv_textarea_set_text(dm_callsign, d.value.c_str());
    s_dm_last_auto = d.value.c_str();
}

static void header_label_event_cb(lv_event_t * e);
static void bubble_reply_event_cb(lv_event_t * e);
static void bubble_delete_event_cb(lv_event_t * e);
static void ensure_msg_styles(void);
static String build_timestamp_string(void);
static bool is_numeric_string(const String &value);
static void msg_focus_and_alert(bool bWithAudio);
// static void update_header_locator_label(void);
static bool compute_locator_from_settings(char *buffer, size_t len);
static bool compute_maidenhead_locator(double lat, double lon, char *buffer, size_t len);

static lv_obj_t *get_tab_bar()
{
    if(tv == NULL)
        return NULL;

    return lv_tabview_get_tab_btns(tv);
}

// TD-THEME-01: the colours that cannot be shared styles. The three header icons take their colour from a state
// (menu open, keyboard backlight lock, backlight lock); the setup/table styles are file-local lv_style_t.
// theme_recolor_cb (one of this file's two tdeck_theme_on_change slots) re-colours both after every theme apply.
static lv_style_t *s_th_ta = NULL, *s_th_tr = NULL, *s_th_input = NULL, *s_th_cursor = NULL;
static lv_style_t *s_th_cell = NULL, *s_th_cell1 = NULL, *s_th_cell2 = NULL, *s_th_bg = NULL;

static void tab_icons_recolor(void)
{
    const TdeckPalette &p = tdeck_theme_pal();
    if(tab_menu_icon_label != NULL)
        lv_obj_set_style_text_color(tab_menu_icon_label, lv_color_hex(tab_menu_visible ? p.hdr_on : p.hdr_off), LV_PART_MAIN);
    if(tab_kbl_icon_label != NULL)
        lv_obj_set_style_text_color(tab_kbl_icon_label, lv_color_hex(meshcom_settings.node_kbllightlock ? p.hdr_on : p.hdr_off), LV_PART_MAIN);
    if(header_lock_icon != NULL)   // TD-LOCK-01: the lock stands in for the keyboard symbol, same colour rule
        lv_obj_set_style_img_recolor(header_lock_icon, lv_color_hex(meshcom_settings.node_kbllightlock ? p.hdr_on : p.hdr_off), LV_PART_MAIN);
    if(tab_standby_icon_label != NULL)
        lv_obj_set_style_text_color(tab_standby_icon_label, lv_color_hex(meshcom_settings.node_backlightlock ? p.hdr_on : p.hdr_off), LV_PART_MAIN);
}

static void theme_fill_static_styles(void)
{
    const TdeckPalette &p = tdeck_theme_pal();
    const lv_color_t text = lv_color_hex(p.text), surf = lv_color_hex(p.surface), brd = lv_color_hex(p.border);
    if(s_th_bg)
        lv_style_set_text_color(s_th_bg, text);
    if(s_th_ta)
    {
        lv_style_set_text_color(s_th_ta, text);
        lv_style_set_bg_color(s_th_ta, surf);
        lv_style_set_border_color(s_th_ta, brd);
    }
    if(s_th_tr)
    {
        lv_style_set_text_color(s_th_tr, text);
        lv_style_set_bg_color(s_th_tr, surf);
        lv_style_set_border_color(s_th_tr, brd);
    }
    if(s_th_input)
    {
        lv_style_set_text_color(s_th_input, text);
        lv_style_set_bg_color(s_th_input, surf);
    }
    if(s_th_cursor)
        lv_style_set_bg_color(s_th_cursor, text);
    if(s_th_cell)
        lv_style_set_bg_color(s_th_cell, surf);
    lv_style_t *cells[2] = {s_th_cell1, s_th_cell2};
    for(lv_style_t *c : cells)
        if(c)
        {
            lv_style_set_bg_color(c, surf);
            lv_style_set_text_color(c, text);
            lv_style_set_border_color(c, brd);
        }
}

// First tdeck_theme_on_change slot of this file (the second, header_theme_cb, re-colours the header indicators).
static void theme_recolor_cb(void)
{
    tab_icons_recolor();
    theme_fill_static_styles();
    lv_style_t *all[] = {s_th_bg, s_th_ta, s_th_tr, s_th_input, s_th_cursor, s_th_cell, s_th_cell1, s_th_cell2};
    for(lv_style_t *st : all)
        if(st)
            lv_obj_report_style_change(st);
}

static void update_tab_button_state(bool show)
{
    if(tab_menu_button != NULL)
    {
        if(show)
            lv_obj_add_state(tab_menu_button, LV_STATE_CHECKED);
        else
            lv_obj_clear_state(tab_menu_button, LV_STATE_CHECKED);
    }

    if(tab_menu_icon_label != NULL)
    {
        tab_icons_recolor();   // reads tab_menu_visible, which tdeck_set_tab_menu_visible() sets before calling here
    }
}

static void tdeck_set_tab_menu_visible(bool show)
{
    lv_obj_t *tab_bar = get_tab_bar();

    if(tab_bar == NULL)
        return;

    if(show)
    {
        lv_obj_clear_flag(tab_bar, LV_OBJ_FLAG_HIDDEN);
        tab_menu_visible = true;
    }
    else
    {
        lv_obj_add_flag(tab_bar, LV_OBJ_FLAG_HIDDEN);
        tab_menu_visible = false;
    }

    update_tab_button_state(show);
}

void tdeck_show_pos_tab()
{
    if(tv != NULL)
    {
        // Index 2 is "POS" tab
        lv_tabview_set_act(tv, 2, LV_ANIM_OFF);
    }
}

void tdeck_show_tab_menu(void)
{
    tdeck_set_tab_menu_visible(true);
}

void tdeck_toggle_tab_menu(void)
{
    tdeck_set_tab_menu_visible(!tab_menu_visible);
}

bool tdeck_tab_menu_is_visible(void)
{
    return tab_menu_visible;
}

static void tab_standby_button_event_cb(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...standby_button_event - pressed");

        meshcom_settings.node_backlightlock = !meshcom_settings.node_backlightlock;

        if (meshcom_settings.node_backlightlock)
        {
            meshcom_settings.node_modus = meshcom_settings.node_modus | 0x02;

        }
        else
        {
            meshcom_settings.node_modus = meshcom_settings.node_modus & 0xFD;
        }
        tab_icons_recolor();

        save_settings();
    }
}

static void tab_kbl_button_event_cb(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...kbl_button_event - pressed");

        meshcom_settings.node_kbllightlock = !meshcom_settings.node_kbllightlock;

        if (meshcom_settings.node_kbllightlock)
        {
            meshcom_settings.node_modus = meshcom_settings.node_modus | 0x01;

            if (bDEBUG)
                Serial.println("[TDECK]...tab_kbl: turn on keyboard backlight");
            setKeyboardBacklight(150);
        }
        else
        {
            meshcom_settings.node_modus = meshcom_settings.node_modus & 0xFE;

            if (bDEBUG)
                Serial.println("[TDECK]...tab_kbl: turn off keyboard backlight");
                
            setKeyboardBacklight(0);
        }
        tab_icons_recolor();

        save_settings();
    }
}

static void tab_menu_button_event_cb(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        tdeck_toggle_tab_menu();
    }
}

//////////////////////////////////////////////


double map_lat_min[MAX_MAP]={0};
double map_lat_max[MAX_MAP]={0};
double map_lon_min[MAX_MAP]={0};
double map_lon_max[MAX_MAP]={0};

int map_x[MAX_MAP] = {0};
int map_y[MAX_MAP] = {0};

//////////////////////////////////////////////
// MAP points
lv_obj_t * map_point[MAX_POINTS];lv_obj_t * map_point_label[MAX_POINTS];

String map_point_call[MAX_POINTS];
double map_point_lat[MAX_POINTS];
double map_point_lon[MAX_POINTS];
int map_point_count = 0;

//
//////////////////////////////////////////////

String map_pos_call[MAX_POINTS];
double map_pos_lat[MAX_POINTS];
double map_pos_lon[MAX_POINTS];
int map_pos_count = 0;

String getCountryDropbox();

/**
 * SET view new line
 */
static lv_obj_t *setup_brightness_slider = NULL;
static lv_obj_t *setup_theme_seg = NULL;
static lv_obj_t *setup_chatfont_seg = NULL;
static lv_obj_t *setup_display_seg = NULL;

static void setup_brightness_slider_cb(lv_event_t *e)
{
    // no commandAction: each call would write flash; brightnessSetActiveLevel debounces the save
    brightnessSetActiveLevel((uint8_t)lv_slider_get_value(lv_event_get_target(e)));
}

// SYM+B (cycleBrightness) -> move the slider
static void setup_brightness_changed_cb(uint8_t level)
{
    if(setup_brightness_slider != NULL)
        lv_slider_set_value(setup_brightness_slider, level, LV_ANIM_OFF);
}

// Segmented control: one lv_btnmatrix, checkable, exactly one segment checked, theme styles
// (checked = tdeck_style_btn_on, else tdeck_style_btn_off). Selector 'sel' is a map of 3 labels.
static lv_obj_t * setup_segment_create(lv_obj_t * parent, const char ** map, lv_event_cb_t cb)
{
    lv_obj_t * m = lv_btnmatrix_create(parent);
    lv_btnmatrix_set_map(m, map);
    // CLICK_TRIG: commit on release, so a scroll that starts on a segment or a finger sliding across
    // segments neither saves nor leaves the shown and stored value apart (LVGL 8.3 fires on press otherwise)
    lv_btnmatrix_set_btn_ctrl_all(m, (lv_btnmatrix_ctrl_t)(LV_BTNMATRIX_CTRL_CHECKABLE | LV_BTNMATRIX_CTRL_CLICK_TRIG));
    lv_btnmatrix_set_one_checked(m, true);
    lv_obj_set_size(m, 210, 30);
    lv_obj_align(m, LV_ALIGN_LEFT_MID, 77, 0);
    lv_obj_set_style_pad_all(m, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_gap(m, 4, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(m, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(m, 0, LV_PART_MAIN);
    lv_obj_add_style(m, &tdeck_style_btn_off, LV_PART_ITEMS | LV_STATE_DEFAULT);
    lv_obj_add_style(m, &tdeck_style_btn_on, LV_PART_ITEMS | LV_STATE_CHECKED);
    lv_obj_add_event_cb(m, cb, LV_EVENT_VALUE_CHANGED, NULL);
    return m;
}

static void setup_segment_select(lv_obj_t * m, uint32_t idx)
{
    if(m != NULL)
        lv_btnmatrix_set_btn_ctrl(m, (uint16_t)idx, LV_BTNMATRIX_CTRL_CHECKED);
}

static void setup_sync_segments()
{
    setup_segment_select(setup_chatfont_seg, meshcom_settings.node_tdeck_chatfont <= 2 ? meshcom_settings.node_tdeck_chatfont : 0);
    setup_segment_select(setup_theme_seg, tdeck_theme_setting_to_seg(meshcom_settings.node_tdeck_theme));
    setup_segment_select(setup_display_seg, brightness_mode_to_seg(brightnessMode()));
}

static void setup_theme_seg_cb(lv_event_t *e)
{
    const uint8_t setting = tdeck_theme_seg_to_setting(lv_btnmatrix_get_selected_btn(lv_event_get_target(e)));
    if(meshcom_settings.node_tdeck_theme == setting)
        return;
    meshcom_settings.node_tdeck_theme = setting;
    save_settings();
    tdeck_theme_reapply();
}

static void setup_chatfont_seg_cb(lv_event_t *e)
{
    const uint16_t sel = lv_btnmatrix_get_selected_btn(lv_event_get_target(e));
    if(sel > 2 || meshcom_settings.node_tdeck_chatfont == sel)
        return;
    meshcom_settings.node_tdeck_chatfont = (uint8_t)sel;
    save_settings();
    tdeck_chatfont_apply();
}

// Display: Auto = day/night switching, Light = fixed day level, Dark = fixed night level.
// The slider then edits that slot and the new active level is applied at once (same path as --bl mode).
static void setup_display_seg_cb(lv_event_t *e)
{
    const int mode = brightness_mode_from_seg(lv_btnmatrix_get_selected_btn(lv_event_get_target(e)));
    if(brightnessMode() == mode)
        return;
    brightness_mode_flags(mode, &meshcom_settings.node_bl_auto, &meshcom_settings.node_bl_fnight);
    save_settings();
    brightnessTick(true);
    if(setup_brightness_slider != NULL)
        lv_slider_set_value(setup_brightness_slider, brightnessActiveLevel(), LV_ANIM_OFF);
}

lv_obj_t * SET_new_line(lv_obj_t * parent, lv_obj_t * last_line, lv_coord_t distance)
{
    lv_obj_t * new_line = lv_obj_create(parent);
    if (last_line != NULL)
    {
        lv_obj_align_to(new_line, last_line, LV_ALIGN_OUT_BOTTOM_LEFT, 0, distance);
    } 
    else 
    {
        lv_obj_align(new_line, LV_ALIGN_TOP_LEFT, 0, 0);
    }
    lv_obj_set_width(new_line, LV_PCT(100));
    lv_obj_set_height(new_line, 35);
    lv_obj_set_scrollbar_mode(new_line, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_pad_all(new_line, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(new_line, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(new_line, 0, LV_PART_MAIN);

    return new_line;
}

/**
 * defines GUI layout
 */
// TD-25: the input caps bytes (UTF-8), not characters. Clamp text_input to the budget of the
// current DM callsign on a code-point boundary and show the remaining bytes.
static lv_obj_t *msg_budget_label = NULL;
static bool msg_budget_busy = false;

static void msg_input_budget_cb(lv_event_t *e)
{
    (void)e;
    if(msg_budget_busy || text_input == NULL || dm_callsign == NULL)
        return;

    msg_budget_busy = true;  // set_text re-fires VALUE_CHANGED

    const char *dm = lv_textarea_get_text(dm_callsign);
    size_t budget = msg_input_budget(dm);
    const char *txt = lv_textarea_get_text(text_input);
    size_t len = strlen(txt);
    size_t keep = msg_input_clamp(txt, len, budget);

    if(keep < len)
    {
        String cut = String(txt).substring(0, keep);
        lv_textarea_set_text(text_input, cut.c_str());
        lv_textarea_set_cursor_pos(text_input, LV_TEXTAREA_CURSOR_LAST);
        len = keep;
    }

    if(msg_budget_label != NULL)
        lv_label_set_text_fmt(msg_budget_label, "%u bytes left", (unsigned)(budget - len));

    msg_budget_busy = false;
}

// TD-28: a one-line textarea whose content (line + padding + border) is taller
// than the widget scrolls vertically with the cursor. Centre the line with
// symmetric padding that fits, drop the scrollbar and forbid vertical scroll.
// Call after the style is attached (the font is resolved from the style chain).
static void tdeck_ta_oneline_fit(lv_obj_t *ta)
{
    if(ta == NULL)
        return;

    lv_obj_update_layout(ta);   // sizes are applied lazily in LVGL 8; get the real height
    const lv_font_t *font = lv_obj_get_style_text_font(ta, LV_PART_MAIN);
    lv_coord_t bw = lv_obj_get_style_border_width(ta, LV_PART_MAIN);
    lv_coord_t room = lv_obj_get_height(ta) - 2 * bw - lv_font_get_line_height(font);
    lv_coord_t pad = room > 0 ? room / 2 : 0;

    lv_obj_set_style_pad_top(ta, pad, LV_PART_MAIN);
    lv_obj_set_style_pad_bottom(ta, pad, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(ta, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scroll_dir(ta, LV_DIR_HOR);
}

// TD-27: table cell with TEXT_CROP, so a long text is clipped instead of
// wrapping into a second row (single-row tables only).
static void tdeck_tbl_set(lv_obj_t *table, uint16_t row, uint16_t col, const char *txt)
{
    // ctrl first: lv_table_add_cell_ctrl() does not recompute the row height,
    // lv_table_set_cell_value() does and keeps the ctrl byte (LVGL 8.3).
    lv_table_add_cell_ctrl(table, row, col, LV_TABLE_CELL_CTRL_TEXT_CROP);
    lv_table_set_cell_value(table, row, col, txt);
}

// TD-30: a tap on a header icon toggles the radio live and persists the choice
void tdeck_wifi_set(bool wifi_want);   // event_functions.cpp (TD-32)

static void header_wifi_icon_event_cb(lv_event_t *e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;
    if(bWIFIAP)
        return;   // TD-30: AP mode owns the radio; WIFI_OFF would kill the AP and leave bWIFIAP stale
    tdeck_wifi_set(!meshcom_settings.node_wifion);   // TD-32: same sequence as the setup checkbox
}

static void header_sat_icon_event_cb(lv_event_t *e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;
    if(tv != NULL)
        lv_tabview_set_act(tv, TDECK_TAB_GPS, LV_ANIM_OFF);   // TD-NAV-01: VALUE_CHANGED/refresh runs via tabview_event_cb
}

static void header_bt_icon_event_cb(lv_event_t *e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;
    meshcom_settings.node_bleon = !meshcom_settings.node_bleon;
    save_settings();
    esp32SetBleEnabled(meshcom_settings.node_bleon);
    tdeck_update_header_bt();
}

void setDisplayLayout(lv_obj_t *parent)
{
    static lv_style_t lable_style;
    lv_style_init(&lable_style);   // unused; colour dropped (TD-THEME-01)

    static lv_style_t bg_style;
    lv_style_init(&bg_style);
    lv_style_set_text_font(&bg_style, &mc_font_latin_16);
    //lv_style_set_bg_img_src(&bg_style, &image);
    lv_style_set_bg_opa(&bg_style, LV_OPA_100);

    const lv_coord_t screen_w = lv_disp_get_hor_res(NULL);
    const lv_coord_t screen_h = lv_disp_get_ver_res(NULL);
    const lv_coord_t header_height = 32;

    tab_menu_header = lv_obj_create(parent);
    lv_obj_set_size(tab_menu_header, screen_w, header_height);
    lv_obj_add_style(tab_menu_header, &tdeck_style_header, LV_PART_MAIN);   // bg + opa + text colour from the theme
    lv_obj_set_style_border_width(tab_menu_header, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(tab_menu_header, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(tab_menu_header, 4, LV_PART_MAIN);
    lv_obj_clear_flag(tab_menu_header, LV_OBJ_FLAG_SCROLLABLE);

    tab_menu_button = lv_btn_create(tab_menu_header);
    lv_obj_set_size(tab_menu_button, 32, header_height - 4);
    lv_obj_align(tab_menu_button, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_add_event_cb(tab_menu_button, tab_menu_button_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_style(tab_menu_button, &tdeck_style_header, LV_PART_MAIN);
    lv_obj_add_style(tab_menu_button, &tdeck_style_header, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_set_style_border_width(tab_menu_button, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(tab_menu_button, 4, LV_PART_MAIN);

    tab_menu_icon_label = lv_label_create(tab_menu_button);
    lv_label_set_text(tab_menu_icon_label, LV_SYMBOL_BARS);
    lv_obj_set_style_text_font(tab_menu_icon_label, &mc_font_latin_18, LV_PART_MAIN);
    lv_obj_center(tab_menu_icon_label);

    tab_kbl_button = lv_btn_create(tab_menu_header);
    lv_obj_set_size(tab_kbl_button, 32, header_height - 4);
    lv_obj_align_to(tab_kbl_button, tab_menu_button, LV_ALIGN_OUT_RIGHT_TOP, 0, 0);
    lv_obj_add_event_cb(tab_kbl_button, tab_kbl_button_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_style(tab_kbl_button, &tdeck_style_header, LV_PART_MAIN);
    lv_obj_add_style(tab_kbl_button, &tdeck_style_header, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_set_style_border_width(tab_kbl_button, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(tab_kbl_button, 4, LV_PART_MAIN);

    tab_kbl_icon_label = lv_label_create(tab_kbl_button);
    lv_label_set_text(tab_kbl_icon_label, LV_SYMBOL_KEYBOARD);
    lv_obj_set_style_text_font(tab_kbl_icon_label, &mc_font_latin_18, LV_PART_MAIN);
    lv_obj_center(tab_kbl_icon_label);

    tab_standby_button = lv_btn_create(tab_menu_header);
    lv_obj_set_size(tab_standby_button, 32, header_height - 4);
    lv_obj_align_to(tab_standby_button, tab_kbl_button, LV_ALIGN_OUT_RIGHT_TOP, 0, 0);
    lv_obj_add_event_cb(tab_standby_button, tab_standby_button_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_add_style(tab_standby_button, &tdeck_style_header, LV_PART_MAIN);
    lv_obj_add_style(tab_standby_button, &tdeck_style_header, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_set_style_border_width(tab_standby_button, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(tab_standby_button, 4, LV_PART_MAIN);

    tab_standby_icon_label = lv_label_create(tab_standby_button);
    lv_label_set_text(tab_standby_icon_label, LV_SYMBOL_EYE_OPEN);
    lv_obj_set_style_text_font(tab_standby_icon_label, &mc_font_latin_18, LV_PART_MAIN);
    lv_obj_center(tab_standby_icon_label);
    tab_icons_recolor();   // initial state colours of the three header icons

    // TD-LOCK-01: keyboard-lock glyph (14x16) inside the keyboard button, shown instead of the keyboard symbol while
    // the keys are locked. The header has no free slot right of the three buttons: the BT icon starts at x~106.
    header_lock_icon = lv_img_create(tab_kbl_button);
    lv_img_set_src(header_lock_icon, &mc_lock_img);
    lv_obj_center(header_lock_icon);
    lv_obj_add_flag(header_lock_icon, LV_OBJ_FLAG_HIDDEN);
    save_node_keyboardlock = -1;
    tdeck_update_header_standby();   // applies colour and visibility

    header_time_label = lv_label_create(tab_menu_header);
    lv_label_set_text(header_time_label, "--:--");
    lv_obj_set_style_text_font(header_time_label, &mc_font_latin_18, LV_PART_MAIN);
    lv_label_set_long_mode(header_time_label, LV_LABEL_LONG_CLIP);
    lv_obj_add_style(header_time_label, &tdeck_style_header_text, LV_PART_MAIN);
    lv_obj_align(header_time_label, LV_ALIGN_RIGHT_MID, 0, 0);

    header_batt_label = lv_label_create(tab_menu_header);
    lv_label_set_text(header_batt_label, "0%");
    lv_obj_set_style_text_font(header_batt_label, &mc_font_latin_14, LV_PART_MAIN);
    lv_label_set_long_mode(header_batt_label, LV_LABEL_LONG_CLIP);
    lv_obj_add_style(header_batt_label, &tdeck_style_header_text, LV_PART_MAIN);
    lv_obj_align_to(header_batt_label, header_time_label, LV_ALIGN_OUT_LEFT_MID, -35, 0);

    header_batt_icon = lv_label_create(tab_menu_header);
    lv_label_set_text(header_batt_icon, LV_SYMBOL_BATTERY_EMPTY);
    lv_obj_set_style_text_font(header_batt_icon, &mc_font_latin_18, LV_PART_MAIN);
    lv_obj_align_to(header_batt_icon, header_batt_label, LV_ALIGN_OUT_LEFT_MID, -4, 0);

    header_sat_label = lv_label_create(tab_menu_header);
    lv_label_set_text(header_sat_label, "0");
    lv_obj_set_style_text_font(header_sat_label, &mc_font_latin_14, LV_PART_MAIN);
    lv_label_set_long_mode(header_sat_label, LV_LABEL_LONG_CLIP);
    lv_obj_add_style(header_sat_label, &tdeck_style_header_text, LV_PART_MAIN);
    lv_obj_align_to(header_sat_label, header_batt_icon, LV_ALIGN_OUT_LEFT_MID, -6, 0);

    header_sat_icon = lv_label_create(tab_menu_header);
    lv_label_set_text(header_sat_icon, LV_SYMBOL_GPS); // Symbol stammt von WpZoom (CC BY-SA 3.0, siehe README)
    lv_obj_set_style_text_font(header_sat_icon, &mc_font_latin_18, LV_PART_MAIN);
    lv_obj_align_to(header_sat_icon, header_sat_label, LV_ALIGN_OUT_LEFT_MID, -6, 0);
    lv_obj_add_flag(header_sat_icon, LV_OBJ_FLAG_CLICKABLE);   // TD-NAV-01
    lv_obj_set_ext_click_area(header_sat_icon, 8);
    lv_obj_add_event_cb(header_sat_icon, header_sat_icon_event_cb, LV_EVENT_CLICKED, NULL);
    
    /* wifi + bluetooth icons (left of battery) */
    header_wifi_icon = lv_label_create(tab_menu_header);
    lv_label_set_text(header_wifi_icon, LV_SYMBOL_WIFI);
    lv_obj_set_style_text_font(header_wifi_icon, &mc_font_latin_18, LV_PART_MAIN);
    // Slightly increase left offset so wifi icon sits closer to battery icon
    lv_obj_align_to(header_wifi_icon, header_sat_icon, LV_ALIGN_OUT_LEFT_MID, -9, 0);
    lv_obj_add_flag(header_wifi_icon, LV_OBJ_FLAG_CLICKABLE);   // TD-30
    lv_obj_set_ext_click_area(header_wifi_icon, 8);
    lv_obj_add_event_cb(header_wifi_icon, header_wifi_icon_event_cb, LV_EVENT_CLICKED, NULL);

    header_bt_icon = lv_label_create(tab_menu_header);
    lv_label_set_text(header_bt_icon, LV_SYMBOL_BLUETOOTH);
    lv_obj_set_style_text_font(header_bt_icon, &mc_font_latin_18, LV_PART_MAIN);
    // Match spacing with wifi icon (leave a comfortable gap)
    lv_obj_align_to(header_bt_icon, header_wifi_icon, LV_ALIGN_OUT_LEFT_MID, -7, 0);
    lv_obj_add_flag(header_bt_icon, LV_OBJ_FLAG_CLICKABLE);   // TD-30
    lv_obj_set_ext_click_area(header_bt_icon, 8);
    lv_obj_add_event_cb(header_bt_icon, header_bt_icon_event_cb, LV_EVENT_CLICKED, NULL);

    /*header_locator_label = lv_label_create(tab_menu_header);
    lv_label_set_text(header_locator_label, "JJ00AAAA");
    lv_label_set_long_mode(header_locator_label, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_color(header_locator_label, lv_color_white(), LV_PART_MAIN);
    lv_obj_align(header_locator_label, LV_ALIGN_CENTER, -18, 0);*/

    update_header_batt_indicator(global_batt > 0.0f ? global_batt / 1000.0f : 0.0f, global_proz);
    update_header_sat_indicator();
    update_header_wifi_indicator();
    update_header_bt_indicator();
    //update_header_locator_label();

    tv = lv_tabview_create(parent, LV_DIR_TOP, 42);
    lv_obj_set_size(tv, screen_w, LV_MAX(0, screen_h - header_height));
    lv_obj_set_pos(tv, 0, header_height);
    lv_obj_add_style(tv, &bg_style, LV_PART_MAIN);
    lv_obj_add_event_cb(tv, tv_event_cb, LV_EVENT_ALL, NULL);

    lv_obj_t *tab_content = lv_tabview_get_content(tv);
    if(tab_content != NULL)
    {
        lv_obj_set_scroll_dir(tab_content, LV_DIR_NONE);
    }

    instrument_heapmark("ui:tabview-pre");
    lv_obj_t *t2 = lv_tabview_add_tab(tv, LV_SYMBOL_ENVELOPE);
    lv_obj_t *t5 = lv_tabview_add_tab(tv, LV_SYMBOL_KEYBOARD);
    lv_obj_t *t3 = lv_tabview_add_tab(tv, "\uF052");
    lv_obj_t *t7 = lv_tabview_add_tab(tv, LV_SYMBOL_IMAGE);
    lv_obj_t *t6 = lv_tabview_add_tab(tv, LV_SYMBOL_GPS);
    lv_obj_t *t4 = lv_tabview_add_tab(tv, LV_SYMBOL_LIST);
    lv_obj_t *t8 = lv_tabview_add_tab(tv, "\uF0C9");
    lv_obj_t *t1 = lv_tabview_add_tab(tv, LV_SYMBOL_SETTINGS);
    instrument_heapmark("ui:tabs-added");

    lv_obj_add_style(t2, &tdeck_style_chat_bg, LV_PART_MAIN);   // t2 is the page around msg_list and the group bar
    lv_obj_set_scroll_dir(t2, LV_DIR_VER);
    lv_obj_set_scroll_dir(t5, LV_DIR_VER);
    lv_obj_set_scroll_dir(t3, LV_DIR_VER);
    lv_obj_set_scroll_dir(t7, LV_DIR_VER);
    lv_obj_set_scroll_dir(t6, LV_DIR_VER);
    lv_obj_set_scroll_dir(t4, LV_DIR_VER);
    lv_obj_set_scroll_dir(t8, LV_DIR_VER);
    lv_obj_set_scroll_dir(t1, LV_DIR_VER);

    lv_obj_add_event_cb(tv, tabview_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
    {
        // TD-NAV-01: hide the GPS tab button (the page and all indices stay). A hidden LVGL 8
        // button still reserves its width unit, so give the others the maximum (15) and the
        // hidden one the minimum (1): the visible 7 share ~99% of the bar. Swipe cannot land on
        // the page: tab_content has LV_DIR_NONE scroll (set above).
        lv_obj_t *tab_btns = lv_tabview_get_tab_btns(tv);
        if(tab_btns != NULL)
        {
            for(uint16_t b = 0; b < 8; b++)
                lv_btnmatrix_set_btn_width(tab_btns, b, (b == TDECK_TAB_GPS) ? 1 : 15);
            lv_btnmatrix_set_btn_ctrl(tab_btns, TDECK_TAB_GPS, LV_BTNMATRIX_CTRL_HIDDEN);
        }
    }
    tdeck_hide_tab_menu();
    apply_tab_bar_styles();

    static lv_style_t ta_style;
    lv_style_init(&ta_style);
    lv_style_set_bg_opa(&ta_style, LV_OPA_100);
    lv_style_set_line_width(&ta_style, 4);

    static lv_style_t tr_style;
    lv_style_init(&tr_style);
    lv_style_set_text_font(&tr_style, &mc_font_latin_12); // TD-29: same font as the table pages
    lv_style_set_bg_opa(&tr_style, LV_OPA_100);
    lv_style_set_line_width(&tr_style, 4);

    static lv_style_t ta_input_style;
    lv_style_init(&ta_input_style);
    lv_style_set_text_font(&ta_input_style, &mc_font_latin_12);
    lv_style_set_bg_opa(&ta_input_style, LV_OPA_100);

    static lv_style_t ta_input_cursor;
    lv_style_init(&ta_input_cursor);
    lv_style_set_bg_opa(&ta_input_cursor, LV_OPA_80);
    lv_style_set_border_width(&ta_input_cursor, 1);

    static lv_style_t cell_style;
    static lv_style_t cell_style1;
    static lv_style_t cell_style2;

    lv_style_init(&cell_style);
    lv_style_set_pad_top(&cell_style, 0);
    lv_style_set_pad_bottom(&cell_style, 0);
    lv_style_set_pad_left(&cell_style, 0);
    lv_style_set_pad_right(&cell_style, 0);

    lv_style_init(&cell_style1);
    lv_style_set_pad_top(&cell_style1, 1);
    lv_style_set_pad_bottom(&cell_style1, 1);
    lv_style_set_pad_left(&cell_style1, 2);
    lv_style_set_pad_right(&cell_style1, 2);
    lv_style_set_text_font(&cell_style1, &mc_font_latin_12);
    lv_style_set_border_width(&cell_style1, 1);
    lv_style_set_border_side(&cell_style1, LV_BORDER_SIDE_FULL);

    lv_style_init(&cell_style2);
    lv_style_set_pad_top(&cell_style2, 1);
    lv_style_set_pad_bottom(&cell_style2, 1);
    lv_style_set_pad_left(&cell_style2, 2);
    lv_style_set_pad_right(&cell_style2, 2);
    lv_style_set_text_font(&cell_style2, &mc_font_latin_12);
    lv_style_set_border_width(&cell_style2, 1);
    lv_style_set_border_side(&cell_style2, LV_BORDER_SIDE_FULL);

    // TD-THEME-01: the colours of the styles above come from the palette and follow a live theme switch.
    s_th_bg = &bg_style;  s_th_ta = &ta_style;  s_th_tr = &tr_style;  s_th_input = &ta_input_style;
    s_th_cursor = &ta_input_cursor;  s_th_cell = &cell_style;  s_th_cell1 = &cell_style1;  s_th_cell2 = &cell_style2;
    theme_fill_static_styles();
    tdeck_theme_on_change(theme_recolor_cb);
    tdeck_theme_on_change(header_theme_cb);


    ////////////////////////////////////////////////////////////////////////////
    // LAYOUT START HERE
    ////////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////////////////////////////////////////////
    // SETUP

    lv_obj_set_scrollbar_mode(t1, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_pad_left(t1, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_right(t1, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_top(t1, 5, LV_PART_MAIN);
    lv_obj_set_style_text_font(t1, &mc_font_latin_14, LV_PART_MAIN);

    // Line Info
    lv_obj_t * setup_line_info = SET_new_line(t1, NULL, 0);

    // Version
    lv_obj_t * setup_version_label = lv_label_create(setup_line_info);
    lv_obj_align(setup_version_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_version_label, 100);
    lv_obj_set_style_text_align(setup_version_label, LV_TEXT_ALIGN_LEFT, LV_PART_MAIN);
    char sv[50];
    snprintf(sv, sizeof(sv), "MC %s%s", SOURCE_VERSION, SOURCE_VERSION_SUB);
    lv_label_set_text(setup_version_label, sv);

    // Locator
    setup_locator_label = lv_label_create(setup_line_info);
    lv_obj_align(setup_locator_label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_width(setup_locator_label, 75);
    lv_obj_set_style_text_align(setup_locator_label, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_label_set_text(setup_locator_label, "LOCATOR");

    // ID
    setup_id_label = lv_label_create(setup_line_info);
    lv_obj_align(setup_id_label, LV_ALIGN_RIGHT_MID, -10, 0);
    lv_obj_set_width(setup_id_label, 75);
    lv_obj_set_style_text_align(setup_id_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    lv_label_set_text(setup_id_label, "");

    // Line Callsign
    lv_obj_t * setup_line_callsign = SET_new_line(t1, setup_line_info, 0);

    // Callsign
    lv_obj_t * setup_callsign_label = lv_label_create(setup_line_callsign);
    lv_obj_align(setup_callsign_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_callsign_label, 65);
    lv_label_set_text(setup_callsign_label, "Callsign ");
    lv_obj_set_style_text_align(setup_callsign_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_callsign = lv_textarea_create(setup_line_callsign);
    lv_textarea_set_one_line(setup_callsign, true);
    lv_textarea_set_text_selection(setup_callsign, false);
    lv_obj_align(setup_callsign, LV_ALIGN_LEFT_MID, 65, 0);
    lv_obj_set_width(setup_callsign, 100);
    lv_obj_set_height(setup_callsign, 35);
    lv_obj_set_style_pad_all(setup_callsign, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_callsign, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_callsign, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_callsign, "");
    lv_textarea_set_max_length(setup_callsign, 9);
    lv_obj_add_style(setup_callsign, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_callsign, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_callsign, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-");
    
    // USER BUTTONS - WIFI, GPS, MUTE 

    // WIFI ON/OFF (overall Wi-Fi enable/disable)
    btn_wifi = lv_btn_create(setup_line_callsign);
    lv_obj_align_to(btn_wifi, setup_callsign, LV_ALIGN_OUT_RIGHT_TOP, 2, 2);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_wifi, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_wifi, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_wifi, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_wifi, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_wifi_label = lv_label_create(btn_wifi);
    lv_label_set_text(btn_wifi_label, LV_SYMBOL_WIFI);
    lv_obj_center(btn_wifi_label);

    // GPS ON/OFF (overall Wi-Fi enable/disable)
    btn_gps = lv_btn_create(setup_line_callsign);
    lv_obj_align_to(btn_gps, btn_wifi, LV_ALIGN_OUT_RIGHT_TOP, 4, 0);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_gps, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_gps, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_gps, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_gps, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_gps_label = lv_label_create(btn_gps);
    lv_label_set_text(btn_gps_label, LV_SYMBOL_GPS);
    lv_obj_center(btn_gps_label);

    // MUTE
    btn_soundon = lv_btn_create(setup_line_callsign);
    lv_obj_align_to(btn_soundon, btn_gps, LV_ALIGN_OUT_RIGHT_TOP, 4, 0);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_soundon, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_soundon, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_soundon, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_soundon, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_soundon_label = lv_label_create(btn_soundon);
    lv_label_set_text(btn_soundon_label, LV_SYMBOL_VOLUME_MAX);
    lv_obj_center(btn_soundon_label);

    // Line APRS
    lv_obj_t * setup_line_aprs = SET_new_line(t1, setup_line_callsign, 5);

    // APRS Symbol
    dropdown_aprs = lv_dropdown_create(setup_line_aprs);
    lv_dropdown_set_text(dropdown_aprs, (char*)"APRS");
    lv_obj_align(dropdown_aprs, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_size(dropdown_aprs, 75, 35);
    lv_dropdown_set_options(dropdown_aprs, (char*)"Runner\nCar\nCycle\nBike\nWX\nPhone\nBulli\nHouse\nNode");
    lv_obj_add_event_cb(dropdown_aprs, btn_event_handler_aprs, LV_EVENT_ALL, NULL);
    lv_dropdown_close(dropdown_aprs);

    // APRS Name
    lv_obj_t * setup_name_label = lv_label_create(setup_line_aprs);
    lv_obj_align_to(setup_name_label, dropdown_aprs, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_width(setup_name_label, 50);
    lv_label_set_text(setup_name_label, "Name ");
    lv_obj_set_style_text_align(setup_name_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_name = lv_textarea_create(setup_line_aprs);
    lv_textarea_set_one_line(setup_name, true);
    lv_textarea_set_text_selection(setup_name, false);
    lv_obj_align_to(setup_name, setup_name_label, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_size(setup_name, 160, 35);
    lv_obj_set_style_pad_all(setup_name, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_name, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_name, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_name, "");
    lv_textarea_set_max_length(setup_name, 20);
    lv_obj_add_style(setup_name, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_name, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);


    // Line APRS2
    lv_obj_t * setup_line_aprs2 = SET_new_line(t1, setup_line_aprs, 0);

    // APRS Comment
    lv_obj_t * setup_comment_label = lv_label_create(setup_line_aprs2);
    lv_obj_align(setup_comment_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_comment_label, 75);
    lv_label_set_text(setup_comment_label, "APRS-Txt ");
    lv_obj_set_style_text_align(setup_comment_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_comment = lv_textarea_create(setup_line_aprs2);
    lv_textarea_set_one_line(setup_comment, true);
    lv_textarea_set_text_selection(setup_comment, false);
    lv_obj_align(setup_comment, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_size(setup_comment, 210, 35);
    lv_obj_set_style_pad_all(setup_comment, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_comment, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_comment, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_comment, "");
    lv_textarea_set_max_length(setup_comment, 40);
    lv_obj_add_style(setup_comment, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_comment, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);


    // Line Location
    lv_obj_t * setup_line_location = SET_new_line(t1, setup_line_aprs2, 5);

    // LAT
    lv_obj_t * setup_lat_label = lv_label_create(setup_line_location);
    lv_obj_align(setup_lat_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_lat_label, 75);
    lv_label_set_text(setup_lat_label, "Lat ");
    lv_obj_set_style_text_align(setup_lat_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_lat = lv_textarea_create(setup_line_location);
    lv_textarea_set_one_line(setup_lat, true);
    lv_textarea_set_text_selection(setup_lat, false);
    lv_obj_align(setup_lat, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_size(setup_lat, 75, 35);
    lv_obj_set_style_pad_all(setup_lat, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_lat, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_lat, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_lat, "");
    lv_textarea_set_max_length(setup_lat, 9);
    lv_obj_add_style(setup_lat, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_lat, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_lat, "0123456789.");

    setup_lat_c = lv_textarea_create(setup_line_location);
    lv_textarea_set_one_line(setup_lat_c, true);
    lv_textarea_set_text_selection(setup_lat_c, false);
    lv_obj_align_to(setup_lat_c, setup_lat, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_size(setup_lat_c, 40, 35);
    lv_obj_set_style_pad_all(setup_lat_c, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_lat_c, 8, LV_PART_MAIN);
    lv_textarea_set_text(setup_lat_c, "");
    lv_textarea_set_max_length(setup_lat_c, 1);
    lv_obj_add_style(setup_lat_c, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_lat_c, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_lat_c, "NS");

    // ALT
    lv_obj_t * setup_alt_label = lv_label_create(setup_line_location);
    lv_obj_align_to(setup_alt_label, setup_lat_c, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_width(setup_alt_label, 30);
    lv_label_set_text(setup_alt_label, "Alt ");
    lv_obj_set_style_text_align(setup_alt_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_alt = lv_textarea_create(setup_line_location);
    lv_textarea_set_one_line(setup_alt, true);
    lv_textarea_set_text_selection(setup_alt, false);
    lv_obj_align_to(setup_alt, setup_alt_label, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_size(setup_alt, 60, 35);
    lv_textarea_set_text(setup_alt, "");
    lv_textarea_set_max_length(setup_alt, 4);
    lv_obj_add_style(setup_alt, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_alt, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_alt, "01234567890");


    // Line Location2
    lv_obj_t * setup_line_location2 = SET_new_line(t1, setup_line_location, 0);

    // LON
    lv_obj_t * setup_lon_label = lv_label_create(setup_line_location2);
    lv_obj_align(setup_lon_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_lon_label, 75);
    lv_label_set_text(setup_lon_label, "Long ");
    lv_obj_set_style_text_align(setup_lon_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_lon = lv_textarea_create(setup_line_location2);
    lv_textarea_set_one_line(setup_lon, true);
    lv_textarea_set_text_selection(setup_lon, false);
    lv_obj_align(setup_lon, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_size(setup_lon, 75, 35);
    lv_obj_set_style_pad_all(setup_lon, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_lon, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_lon, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_lon, "");
    lv_textarea_set_max_length(setup_lon, 9);
    lv_obj_add_style(setup_lon, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_lon, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_lon, "0123456789.");

    setup_lon_c = lv_textarea_create(setup_line_location2);
    lv_textarea_set_one_line(setup_lon_c, true);
    lv_textarea_set_text_selection(setup_lon_c, false);
    lv_obj_align_to(setup_lon_c, setup_lon, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_size(setup_lon_c, 40, 35);
    lv_obj_set_style_pad_all(setup_lon_c, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_lon_c, 8, LV_PART_MAIN);
    lv_textarea_set_text(setup_lon_c, "");
    lv_textarea_set_max_length(setup_lon_c, 1);
    lv_obj_add_style(setup_lon_c, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_lon_c, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_lon_c, "EW");

    // TRACK
    btn_track = lv_btn_create(setup_line_location2);
    lv_obj_align_to(btn_track, setup_lon_c, LV_ALIGN_OUT_RIGHT_TOP, 2, 2);
    lv_obj_set_width(btn_track, 90);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_track, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_track, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_track, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_track, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_track_label = lv_label_create(btn_track);
    lv_label_set_text(btn_track_label, "TRACK");
    lv_obj_center(btn_track_label);


    // Line Wifi
    lv_obj_t * setup_line_wifi = SET_new_line(t1, setup_line_location2, 5);

    // WIFI SSID
    lv_obj_t * setup_wifissid_label = lv_label_create(setup_line_wifi);
    lv_obj_align(setup_wifissid_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_wifissid_label, 75);
    lv_label_set_text(setup_wifissid_label, "WIFI SSID ");
    lv_obj_set_style_text_align(setup_wifissid_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_wifissid = lv_textarea_create(setup_line_wifi);
    lv_textarea_set_one_line(setup_wifissid, true);
    lv_textarea_set_text_selection(setup_wifissid, false);
    lv_obj_align(setup_wifissid, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_width(setup_wifissid, 155);
    lv_obj_set_height(setup_wifissid, 35);
    lv_obj_set_style_pad_all(setup_wifissid, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_wifissid, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_wifissid, LV_SCROLLBAR_MODE_AUTO);
    lv_textarea_set_text(setup_wifissid, "");
    lv_textarea_set_max_length(setup_wifissid, 33);
    lv_obj_add_style(setup_wifissid, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_wifissid, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);

    // Webserver
    btn_webserver = lv_btn_create(setup_line_wifi);
    lv_obj_align(btn_webserver, LV_ALIGN_RIGHT_MID, -15, 0);
    lv_obj_set_width(btn_webserver, 60);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_webserver, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_webserver, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_webserver, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_webserver, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_webserver_label = lv_label_create(btn_webserver);
    lv_label_set_text(btn_webserver_label, "Web");
    lv_obj_center(btn_webserver_label);


    // Line Wifi2
    lv_obj_t * setup_line_wifi2 = SET_new_line(t1, setup_line_wifi, 0);

    // WIFI Password
    lv_obj_t * setup_wifipassword_label = lv_label_create(setup_line_wifi2);
    lv_obj_align(setup_wifipassword_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_wifipassword_label, 75);
    lv_label_set_text(setup_wifipassword_label, "Password ");
    lv_obj_set_style_text_align(setup_wifipassword_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_wifipassword = lv_textarea_create(setup_line_wifi2);
    lv_textarea_set_one_line(setup_wifipassword, true);
    lv_textarea_set_text_selection(setup_wifipassword, false);
    lv_obj_align(setup_wifipassword, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_width(setup_wifipassword, 155);
    lv_obj_set_height(setup_wifipassword, 35);
    lv_obj_set_style_pad_all(setup_wifipassword, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_wifipassword, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_wifipassword, LV_SCROLLBAR_MODE_AUTO);
    lv_textarea_set_text(setup_wifipassword, "");
    lv_textarea_set_max_length(setup_wifipassword, 64);
    lv_obj_add_style(setup_wifipassword, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_wifipassword, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    
    // WIFIAP
    btn_wifiap = lv_btn_create(setup_line_wifi2);
    lv_obj_align(btn_wifiap, LV_ALIGN_RIGHT_MID, -15, 0);
    lv_obj_set_width(btn_wifiap, 60);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_wifiap, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_wifiap, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_wifiap, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_wifiap, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_wifiap_label = lv_label_create(btn_wifiap);
    lv_label_set_text(btn_wifiap_label, "AP");
    lv_obj_center(btn_wifiap_label);

    // Fixed IP Settings
    // Ext. UDP Interface


    // Line Groups
    lv_obj_t * setup_line_groups = SET_new_line(t1, setup_line_wifi2, 5);

    // GRUPPEN
    lv_obj_t * setup_groups_label = lv_label_create(setup_line_groups);
    lv_obj_align(setup_groups_label, LV_ALIGN_TOP_LEFT, 0, 10);
    lv_obj_set_width(setup_groups_label, 50);
    lv_label_set_text(setup_groups_label, "GRP ");
    lv_obj_set_style_text_align(setup_groups_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_grc0 = lv_textarea_create(setup_line_groups);
    lv_textarea_set_one_line(setup_grc0, true);
    lv_textarea_set_text_selection(setup_grc0, false);
    lv_obj_align(setup_grc0, LV_ALIGN_TOP_LEFT, 55, 0);
    lv_obj_set_size(setup_grc0, 80, 35);
    lv_obj_set_style_pad_all(setup_grc0, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_grc0, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_grc0, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_grc0, "");
    lv_textarea_set_max_length(setup_grc0, 5);
    lv_obj_add_style(setup_grc0, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_grc0, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_grc0, "0123456789");

    setup_grc1 = lv_textarea_create(setup_line_groups);
    lv_textarea_set_one_line(setup_grc1, true);
    lv_textarea_set_text_selection(setup_grc1, false);
    lv_obj_align(setup_grc1, LV_ALIGN_TOP_LEFT, 135, 0);
    lv_obj_set_size(setup_grc1, 80, 35);
    lv_obj_set_style_pad_all(setup_grc1, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_grc1, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_grc1, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_grc1, "");
    lv_textarea_set_max_length(setup_grc1, 5);
    lv_obj_add_style(setup_grc1, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_grc1, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_grc1, "0123456789");

    setup_grc2 = lv_textarea_create(setup_line_groups);
    lv_textarea_set_one_line(setup_grc2, true);
    lv_textarea_set_text_selection(setup_grc2, false);
    lv_obj_align(setup_grc2, LV_ALIGN_TOP_LEFT, 215, 0);
    lv_obj_set_size(setup_grc2, 80, 35);
    lv_obj_set_style_pad_all(setup_grc2, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_grc2, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_grc2, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_grc2, "");
    lv_textarea_set_max_length(setup_grc2, 5);
    lv_obj_add_style(setup_grc2, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_grc2, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_grc2, "0123456789");

    // Line Groups2
    lv_obj_t * setup_line_groups2 = SET_new_line(t1, setup_line_groups, 0);
    
    setup_grc3 = lv_textarea_create(setup_line_groups2);
    lv_textarea_set_one_line(setup_grc3, true);
    lv_textarea_set_text_selection(setup_grc3, false);
    lv_obj_align(setup_grc3, LV_ALIGN_TOP_LEFT, 55, 0);
    lv_obj_set_size(setup_grc3, 80, 35);
    lv_obj_set_style_pad_all(setup_grc3, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_grc3, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_grc3, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_grc3, "");
    lv_textarea_set_max_length(setup_grc3, 5);
    lv_obj_add_style(setup_grc3, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_grc3, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_grc3, "0123456789");

    setup_grc4 = lv_textarea_create(setup_line_groups2);
    lv_textarea_set_one_line(setup_grc4, true);
    lv_textarea_set_text_selection(setup_grc4, false);
    lv_obj_align(setup_grc4, LV_ALIGN_TOP_LEFT, 135, 0);
    lv_obj_set_size(setup_grc4, 80, 35);
    lv_obj_set_style_pad_all(setup_grc4, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_grc4, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_grc4, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_grc4, "");
    lv_textarea_set_max_length(setup_grc4, 5);
    lv_obj_add_style(setup_grc4, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_grc4, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_grc4, "0123456789");
    
    setup_grc5 = lv_textarea_create(setup_line_groups2);
    lv_textarea_set_one_line(setup_grc5, true);
    lv_textarea_set_text_selection(setup_grc5, false);
    lv_obj_align(setup_grc5, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_align(setup_grc5, LV_ALIGN_TOP_LEFT, 215, 0);
    lv_obj_set_size(setup_grc5, 80, 35);
    lv_obj_set_style_pad_all(setup_grc5, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_grc5, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_grc5, LV_SCROLLBAR_MODE_OFF);
    lv_textarea_set_text(setup_grc5, "");
    lv_textarea_set_max_length(setup_grc5, 5);
    lv_obj_add_style(setup_grc5, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_grc5, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_grc5, "0123456789");


    // line time and lora settings
    lv_obj_t * setup_line_timelora = SET_new_line(t1, setup_line_groups2, 5);

    // UTC
    lv_obj_t * setup_utc_label = lv_label_create(setup_line_timelora);
    lv_obj_align(setup_utc_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_utc_label, 50);
    lv_label_set_text(setup_utc_label, "UTC: ");
    lv_obj_set_style_text_align(setup_utc_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_utc = lv_textarea_create(setup_line_timelora);
    lv_textarea_set_one_line(setup_utc, true);
    lv_textarea_set_text_selection(setup_utc, false);
    lv_obj_align_to(setup_utc, setup_utc_label, LV_ALIGN_OUT_RIGHT_MID, 5, 0);
    lv_obj_set_width(setup_utc, 40);
    lv_obj_set_height(setup_utc, 35);
    lv_obj_set_style_pad_all(setup_utc, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_utc, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_utc, LV_SCROLLBAR_MODE_AUTO);
    lv_textarea_set_text(setup_utc, "");
    lv_textarea_set_max_length(setup_utc, 8);
    lv_obj_add_style(setup_utc, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_utc, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_utc, "01234567890.-");

    // COUNTRY
    dropdown_country = lv_dropdown_create(setup_line_timelora);
    lv_dropdown_set_text(dropdown_country, (char*)"CTRY");
    lv_obj_align_to(dropdown_country, setup_utc, LV_ALIGN_OUT_RIGHT_TOP, 2, 0);
    lv_obj_set_size(dropdown_country, 80, 35);
    lv_dropdown_set_options(dropdown_country, getCountryDropbox().c_str());
    lv_obj_add_event_cb(dropdown_country, btn_event_handler_dropdown_country, LV_EVENT_ALL, NULL);
    lv_dropdown_close(dropdown_country);

    // TX POWER
    lv_obj_t * setup_txpower_label = lv_label_create(setup_line_timelora);
    lv_obj_align_to(setup_txpower_label, dropdown_country, LV_ALIGN_OUT_RIGHT_MID, 2, 0);
    lv_obj_set_width(setup_txpower_label, 60);
    lv_label_set_text(setup_txpower_label, "TXPwr: ");
    lv_obj_set_style_text_align(setup_txpower_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_txpower = lv_textarea_create(setup_line_timelora);
    lv_textarea_set_one_line(setup_txpower, true);
    lv_textarea_set_text_selection(setup_txpower, false);
    lv_obj_align_to(setup_txpower, setup_txpower_label, LV_ALIGN_OUT_RIGHT_MID, 0, 0);
    lv_obj_set_size(setup_txpower, 55, 35);
    lv_obj_set_style_pad_all(setup_txpower, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_txpower, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_txpower, LV_SCROLLBAR_MODE_AUTO);
    lv_textarea_set_text(setup_txpower, "");
    lv_textarea_set_max_length(setup_txpower, 2);
    lv_obj_add_style(setup_txpower, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_txpower, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(setup_txpower, "0123456789");

    // Gateway
    /*lv_obj_t * setup_gateway = lv_obj_create(t1);
    lv_obj_align_to(setup_gateway, setup_timelora, LV_ALIGN_OUT_BOTTOM_LEFT, 0, 2);
    lv_obj_set_width(setup_gateway, LV_PCT(100));
    lv_obj_set_height(setup_gateway, 80);
    lv_obj_set_scrollbar_mode(setup_gateway, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_style_pad_all(setup_gateway, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(setup_gateway, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(setup_gateway, 0, LV_PART_MAIN);*/

    // Gateway Btn,  Gateway Server (Austria-OE, Germany-DL)


    // Line User Buttons
    lv_obj_t * setup_line_buttons = SET_new_line(t1, setup_line_timelora, 5);

    // MESH
    btn_mesh = lv_btn_create(setup_line_buttons);
    lv_obj_align(btn_mesh, LV_ALIGN_TOP_LEFT, 2, 0);
    lv_obj_set_width(btn_mesh, 70);
    lv_obj_set_height(btn_mesh, 35);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_mesh, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_mesh, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_mesh, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_mesh, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_mesh_label = lv_label_create(btn_mesh);
    lv_label_set_text(btn_mesh_label, "MESH");
    lv_obj_center(btn_mesh_label);

    // NOALL
    btn_noallmsg = lv_btn_create(setup_line_buttons);
    lv_obj_align_to(btn_noallmsg, btn_mesh, LV_ALIGN_OUT_RIGHT_TOP, 5, 0);
    lv_obj_set_width(btn_noallmsg, 100);
    lv_obj_set_height(btn_noallmsg, 35);

    /* Make the button checkable (like a toggle) */
    lv_obj_add_flag(btn_noallmsg, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_noallmsg, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_noallmsg, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_noallmsg, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_noallmsg_label = lv_label_create(btn_noallmsg);
    lv_label_set_text(btn_noallmsg_label, "No * MSG");
    lv_obj_center(btn_noallmsg_label);

    // MAP-SELECT TAB
    dropdown_mapselect = lv_dropdown_create(setup_line_buttons);
    lv_dropdown_set_text(dropdown_mapselect, (char*)"MAPS");
    lv_obj_align_to(dropdown_mapselect, btn_noallmsg, LV_ALIGN_OUT_RIGHT_TOP, 5, 0);
    lv_obj_set_size(dropdown_mapselect, 110, 35);
    lv_dropdown_set_options(dropdown_mapselect, getMapDropbox().c_str());
    lv_obj_add_event_cb(dropdown_mapselect, btn_event_handler_dropdown_mapselect, LV_EVENT_ALL, NULL);
    lv_dropdown_close(dropdown_mapselect);

    // Font size (S/M/L: chat bubbles and the message input), Theme, Display (backlight mode), Bright.
    // Segmented controls on one 75 px label column; every segment set re-syncs in tdeck_refresh_SET_view.
    static const char * seg_font_map[] = {"S", "M", "L", ""};
    static const char * seg_theme_map[] = {"Auto", "Light", "Dark", ""};
    static const char * seg_display_map[] = {"Auto", "Light", "Dark", ""};

    lv_obj_t * setup_line_chatfont = SET_new_line(t1, setup_line_buttons, 5);

    lv_obj_t * setup_cf_label = lv_label_create(setup_line_chatfont);
    lv_obj_align(setup_cf_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_cf_label, 75);
    lv_label_set_text(setup_cf_label, "Font size ");
    lv_obj_set_style_text_align(setup_cf_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_chatfont_seg = setup_segment_create(setup_line_chatfont, seg_font_map, setup_chatfont_seg_cb);

    lv_obj_t * setup_line_theme = SET_new_line(t1, setup_line_chatfont, 5);

    lv_obj_t * setup_th_label = lv_label_create(setup_line_theme);
    lv_obj_align(setup_th_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_th_label, 75);
    lv_label_set_text(setup_th_label, "Theme ");
    lv_obj_set_style_text_align(setup_th_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_theme_seg = setup_segment_create(setup_line_theme, seg_theme_map, setup_theme_seg_cb);

    lv_obj_t * setup_line_backlight = SET_new_line(t1, setup_line_theme, 5);

    lv_obj_t * setup_bl_label = lv_label_create(setup_line_backlight);
    lv_obj_align(setup_bl_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_bl_label, 75);
    lv_label_set_text(setup_bl_label, "Display ");
    lv_obj_set_style_text_align(setup_bl_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_display_seg = setup_segment_create(setup_line_backlight, seg_display_map, setup_display_seg_cb);

    // Brightness slider: edits the slot of the Display segment (Light day, Dark night, Auto the active period)
    lv_obj_t * setup_line_brightness = SET_new_line(t1, setup_line_backlight, 5);

    lv_obj_t * setup_br_label = lv_label_create(setup_line_brightness);
    lv_obj_align(setup_br_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_br_label, 75);
    lv_label_set_text(setup_br_label, "Bright ");
    lv_obj_set_style_text_align(setup_br_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    setup_brightness_slider = lv_slider_create(setup_line_brightness);
    lv_slider_set_range(setup_brightness_slider, 1, BRIGHTNESS_STEPS);
    lv_slider_set_value(setup_brightness_slider, brightnessActiveLevel(), LV_ANIM_OFF);
    lv_obj_set_width(setup_brightness_slider, 200);
    lv_obj_align(setup_brightness_slider, LV_ALIGN_LEFT_MID, 90, 0);
    lv_obj_add_event_cb(setup_brightness_slider, setup_brightness_slider_cb, LV_EVENT_VALUE_CHANGED, NULL);
    brightnessSetChangeCallback(setup_brightness_changed_cb);

    setup_sync_segments();

    // StartupTone
    lv_obj_t * setup_line_starttone = SET_new_line(t1, setup_line_brightness, 5);

    // StartupTone
    lv_obj_t * setup_stone_label = lv_label_create(setup_line_starttone);
    lv_obj_align(setup_stone_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_stone_label, 75);
    lv_label_set_text(setup_stone_label, "Starttone ");
    lv_obj_set_style_text_align(setup_stone_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_stone = lv_textarea_create(setup_line_starttone);
    lv_textarea_set_one_line(setup_stone, true);
    lv_textarea_set_text_selection(setup_stone, false);
    lv_obj_align(setup_stone, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_size(setup_stone, 220, 35);
    lv_obj_set_style_pad_all(setup_stone, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_stone, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_stone, LV_SCROLLBAR_MODE_AUTO);
    lv_textarea_set_text(setup_stone, "");
    lv_textarea_set_max_length(setup_stone, 100);
    lv_obj_add_style(setup_stone, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_stone, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);

    // MessageTones
    lv_obj_t * setup_line_messagetone = SET_new_line(t1, setup_line_starttone, 0);

    // Message Tone
    lv_obj_t * setup_mtone_label = lv_label_create(setup_line_messagetone);
    lv_obj_align(setup_mtone_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_mtone_label, 75);
    lv_label_set_text(setup_mtone_label, "Msg.Tone ");
    lv_obj_set_style_text_align(setup_mtone_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    
    setup_mtone = lv_textarea_create(setup_line_messagetone);
    lv_textarea_set_one_line(setup_mtone, true);
    lv_textarea_set_text_selection(setup_mtone, false);
    lv_obj_align(setup_mtone, LV_ALIGN_LEFT_MID, 75, 0);
    lv_obj_set_size(setup_mtone, 220, 35);
    lv_obj_set_style_pad_all(setup_mtone, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(setup_mtone, 8, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(setup_mtone, LV_SCROLLBAR_MODE_AUTO);
    lv_textarea_set_text(setup_mtone, "");
    lv_textarea_set_max_length(setup_mtone, 100);
    lv_obj_add_style(setup_mtone, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(setup_mtone, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);

    // TD-28: every one-line setup field: padding fitted to the height, no vertical scroll
    {
        lv_obj_t *oneline[] = {setup_callsign, setup_name, setup_comment, setup_lat, setup_lat_c,
                               setup_alt, setup_lon, setup_lon_c, setup_wifissid, setup_wifipassword,
                               setup_grc0, setup_grc1, setup_grc2, setup_grc3, setup_grc4, setup_grc5,
                               setup_utc, setup_txpower, setup_stone, setup_mtone};
        for(lv_obj_t *o : oneline)
            tdeck_ta_oneline_fit(o);
    }

    // Line Persist
    lv_obj_t * setup_line_persist = SET_new_line(t1, setup_line_messagetone, 5);

    lv_obj_t * setup_save_label = lv_label_create(setup_line_persist);
    lv_obj_align(setup_save_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_save_label, 50);
    lv_label_set_text(setup_save_label, "Save ... ");
    lv_obj_set_style_text_align(setup_save_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    // to Flash
    btn_persist_to_flash = lv_btn_create(setup_line_persist);
    lv_obj_align_to(btn_persist_to_flash, setup_save_label, LV_ALIGN_OUT_RIGHT_TOP, 5, -2);
    lv_obj_set_size(btn_persist_to_flash, 75, 35);

    // Make the button checkable (like a toggle) 
    lv_obj_add_flag(btn_persist_to_flash, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_persist_to_flash, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_persist_to_flash, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_persist_to_flash, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_persist_to_flash_label = lv_label_create(btn_persist_to_flash);
    lv_label_set_text(btn_persist_to_flash_label, "to Flash");
    lv_obj_center(btn_persist_to_flash_label);

    // to SD
    btn_persist_to_SD = lv_btn_create(setup_line_persist);
    lv_obj_align_to(btn_persist_to_SD, btn_persist_to_flash, LV_ALIGN_OUT_RIGHT_TOP, 5, 0);
    lv_obj_set_size(btn_persist_to_SD, 75, 35);

    // Make the button checkable (like a toggle)
    lv_obj_add_flag(btn_persist_to_SD, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_persist_to_SD, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_persist_to_SD, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_persist_to_SD, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_persist_to_SD_label = lv_label_create(btn_persist_to_SD);
    lv_label_set_text(btn_persist_to_SD_label, "to SD");
    lv_obj_center(btn_persist_to_SD_label);

    // IMMEDIATE
    btn_persist_immediate = lv_btn_create(setup_line_persist);
    lv_obj_align_to(btn_persist_immediate, btn_persist_to_SD, LV_ALIGN_OUT_RIGHT_TOP, 5, 0);
    lv_obj_set_size(btn_persist_immediate, 75, 35);

    // Make the button checkable (like a toggle)
    lv_obj_add_flag(btn_persist_immediate, LV_OBJ_FLAG_CHECKABLE);
    lv_obj_add_style(btn_persist_immediate, &tdeck_style_btn_off, LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_add_style(btn_persist_immediate, &tdeck_style_btn_on, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_add_event_cb(btn_persist_immediate, btn_event_handler_setup_btn, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_persist_immediate_label = lv_label_create(btn_persist_immediate);
    lv_label_set_text(btn_persist_immediate_label, "instant");
    lv_obj_center(btn_persist_immediate_label);


    // Line Clear
    /*lv_obj_t * setup_line_clear = SET_new_line(t1, setup_line_persist, 5);

    lv_obj_t * setup_clear_label = lv_label_create(setup_line_clear);
    lv_obj_align(setup_clear_label, LV_ALIGN_LEFT_MID, 0, 0);
    lv_obj_set_width(setup_clear_label, 50);
    lv_label_set_text(setup_clear_label, "Clear ... ");
    lv_obj_set_style_text_align(setup_clear_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);

    // Received Nodes
    btn_clear_nodes = lv_btn_create(setup_line_clear);
    lv_obj_align_to(btn_clear_nodes, setup_clear_label, LV_ALIGN_OUT_RIGHT_TOP, 5, -10);
    lv_obj_set_size(btn_clear_nodes, 75, 35);
    lv_obj_add_event_cb(btn_clear_nodes, btn_event_handler_clear_nodes, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_clear_nodes_label = lv_label_create(btn_clear_nodes);
    lv_label_set_text(btn_clear_nodes_label, "Rec.Nodes");
    lv_obj_center(btn_clear_nodes_label);

    // Messages
    btn_clear_messages = lv_btn_create(setup_line_clear);
    lv_obj_align_to(btn_clear_messages, btn_clear_nodes, LV_ALIGN_OUT_RIGHT_TOP, 5, -10);
    lv_obj_set_size(btn_clear_messages, 75, 35);
    lv_obj_add_event_cb(btn_clear_messages, btn_event_handler_clear_messages, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_clear_messages_label = lv_label_create(btn_clear_messages);
    lv_label_set_text(btn_clear_messages_label, "Messages");
    lv_obj_center(btn_clear_messages_label);

    // MHeards
    btn_clear_mheards = lv_btn_create(setup_line_clear);
    lv_obj_align_to(btn_clear_mheards, btn_clear_messages, LV_ALIGN_OUT_RIGHT_TOP, 5, -10);
    lv_obj_set_size(btn_clear_mheards, 75, 35);
    lv_obj_add_event_cb(btn_clear_mheards, btn_event_handler_clear_mheards, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn_clear_mheards_label = lv_label_create(btn_clear_mheards);
    lv_label_set_text(btn_clear_mheards_label, "MHeards");
    lv_obj_center(btn_clear_mheards_label);*/


    // Save / REBOOT
    // lv_obj_t * setup_line_save = SET_new_line(t1, setup_line_clear, 5);
    lv_obj_t * setup_line_save = SET_new_line(t1, setup_line_persist, 5);

    // BTN SETUP
    lv_obj_t * btnsetup = lv_btn_create(setup_line_save);
    lv_obj_align(btnsetup, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_obj_set_size(btnsetup, 140, 35);
    lv_obj_add_event_cb(btnsetup, btn_event_handler_setup, LV_EVENT_ALL, NULL);

    lv_obj_t * btnlabel_setup = lv_label_create(btnsetup);
    lv_label_set_text(btnlabel_setup, "Save Setting");
    lv_obj_center(btnlabel_setup);

    // BTN Reboot
    lv_obj_t * btnreboot = lv_btn_create(setup_line_save);
    lv_obj_align(btnreboot, LV_ALIGN_TOP_RIGHT, -10, 0);
    lv_obj_set_size(btnreboot, 140, 35);
    lv_obj_add_event_cb(btnreboot, btn_event_handler_reboot, LV_EVENT_CLICKED, NULL);

    lv_obj_t * btnreboot_setup = lv_label_create(btnreboot);
    lv_label_set_text(btnreboot_setup, "Reboot");
    lv_obj_center(btnreboot_setup);

    ////////////////////////////////////////////////////////////////////////////
    // TEXT OUTPUT
    instrument_heapmark("ui:settings-done");
    msg_list = lv_obj_create(t2);
    lv_obj_add_style(msg_list, &cell_style, LV_PART_MAIN|LV_STATE_DEFAULT);
    lv_obj_add_style(msg_list, &cell_style1, LV_PART_MAIN|LV_STATE_DEFAULT);
    lv_obj_set_size(msg_list, 300, LV_VER_RES * 0.6);
    lv_obj_align(msg_list, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_add_style(msg_list, &tdeck_style_chat_bg, LV_PART_MAIN);   // chat area colour via the theme (live switch)
    lv_obj_set_style_border_width(msg_list, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(msg_list, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_row(msg_list, 0, LV_PART_MAIN);
    lv_obj_set_scroll_dir(msg_list, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(msg_list, LV_SCROLLBAR_MODE_AUTO);
    lv_obj_set_flex_flow(msg_list, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(msg_list, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER);
    lv_obj_add_flag(msg_list, LV_OBJ_FLAG_SCROLLABLE);
    msg_list_show_hint("No messages yet");

    init_msg_tab_bar(t2);
    instrument_heapmark("ui:msg-tab");

    ////////////////////////////////////////////////////////////////////////////
    // POSITION
    position_ta = lv_table_create(t3);
    lv_obj_add_style(position_ta, &cell_style, LV_PART_MAIN|LV_STATE_DEFAULT);
    lv_obj_add_style(position_ta, &cell_style1, LV_PART_ITEMS|LV_STATE_DEFAULT);
    lv_obj_set_pos(position_ta, 0, 0);
    lv_obj_set_style_radius(position_ta, 10, 0);
    lv_obj_set_style_clip_corner(position_ta, true, 0);
    lv_obj_set_width(position_ta, 302);
    lv_obj_set_height(position_ta, LV_SIZE_CONTENT); // Allow height to grow with content

    lv_table_set_row_cnt(position_ta, 1);
    lv_table_set_col_cnt(position_ta, 3);

    lv_table_set_col_width(position_ta, 0, 84); // call, TD-27: 80 px text >= 73 px, cells cropped
    lv_table_set_col_width(position_ta, 1, 40); // time
    lv_table_set_col_width(position_ta, 2, 174); // postxt

    lv_obj_add_event_cb(position_ta, position_ta_draw_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

    // lv_obj_set_height(position_ta, LV_VER_RES * 0.6);

    ////////////////////////////////////////////////////////////////////////////
    // MAP
    instrument_heapmark("ui:pos-done");
    map_ta = lv_img_create(t7);

    map_no_data_label = lv_label_create(t7);
    lv_label_set_text(map_no_data_label, "No card selected\nor present!");
    lv_obj_add_style(map_no_data_label, &tdeck_style_text, 0);
    lv_obj_set_style_text_align(map_no_data_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_long_mode(map_no_data_label, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(map_no_data_label, 200);
    lv_obj_align(map_no_data_label, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(map_no_data_label, LV_OBJ_FLAG_HIDDEN);
    // Kontrast erhöhen
    lv_obj_set_style_img_recolor(map_ta, lv_color_black(), 0);
    lv_obj_set_style_img_recolor_opa(map_ta, LV_OPA_40, 0);   // 0 = kein Effekt, 255 = komplett schwarz
    
    lv_obj_align(map_ta, LV_ALIGN_CENTER, 0, 0);
    lv_obj_set_size(map_ta, 300, LV_VER_RES * 0.72);

    // MAP in das Fenster einpassen dann passen aber die positioen nicht mehr
    //lv_img_set_zoom(map_ta, LV_HOR_RES);
    

    lv_obj_t * btzoomout = lv_btn_create(t7);
    lv_obj_set_pos(btzoomout, -11, 165);
    lv_obj_set_size(btzoomout, 28, 28);
    lv_obj_add_event_cb(btzoomout, btn_event_handler_zoomout, LV_EVENT_ALL, NULL);

    lv_obj_t * btnlabelzoomout = lv_label_create(btzoomout);
    lv_label_set_text(btnlabelzoomout, "-");
    lv_obj_center(btnlabelzoomout);

    lv_obj_t * btzoomin = lv_btn_create(t7);
    lv_obj_set_pos(btzoomin, -11, 135);
    lv_obj_set_size(btzoomin, 28, 28);
    lv_obj_add_event_cb(btzoomin, btn_event_handler_zoomin, LV_EVENT_ALL, NULL);

    lv_obj_t * btnlabelzoomin = lv_label_create(btzoomin);
    lv_label_set_text(btnlabelzoomin, "+");
    lv_obj_center(btnlabelzoomin);
    
    ////////////////////////////////////////////////////////////////////////////
    // TRACK POSITION
    track_ta = lv_textarea_create(t6);
    lv_textarea_set_cursor_click_pos(track_ta, false);
    lv_textarea_set_text_selection(track_ta, false);
    lv_textarea_set_cursor_pos(track_ta, 0);
    // TD-29: page without padding/scroll (166 px high); 9 lines x 17 px = 153 px
    // + 2x2 pad + 2x2 border = 161 px; SEND POS sits right of the text, not below
    lv_obj_set_style_pad_all(t6, 0, LV_PART_MAIN);
    lv_obj_set_scroll_dir(t6, LV_DIR_NONE);
    lv_obj_set_scrollbar_mode(t6, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_size(track_ta, skylayout::kCard.w, skylayout::kCard.h);   // same frame as the sky card
    lv_obj_set_pos(track_ta, skylayout::kCard.x, skylayout::kCard.y);
    lv_textarea_set_text(track_ta, "");
    lv_textarea_set_max_length(track_ta, 1000);
    lv_obj_add_style(track_ta, &tr_style, LV_PART_MAIN);
    lv_obj_set_style_radius(track_ta, 0, LV_PART_MAIN);   // square like the sky card, so the tab nose lines up
    lv_obj_set_style_pad_hor(track_ta, 4, LV_PART_MAIN);
    lv_obj_set_style_pad_ver(track_ta, 2, LV_PART_MAIN);
    lv_obj_set_scrollbar_mode(track_ta, LV_SCROLLBAR_MODE_OFF);
    lv_obj_set_scroll_dir(track_ta, LV_DIR_NONE);

    lv_obj_t * btsendpos = lv_btn_create(t6);
    lv_obj_set_pos(btsendpos, skylayout::kSendPos.x, skylayout::kSendPos.y);
    lv_obj_set_size(btsendpos, skylayout::kSendPos.w, skylayout::kSendPos.h);
    lv_obj_add_event_cb(btsendpos, btn_event_handler_sendpos, LV_EVENT_ALL, NULL);

    lv_obj_t * btnlabelsendpos = lv_label_create(btsendpos);
    lv_label_set_text(btnlabelsendpos, "SEND\nPOS");   // two lines: the 64 px side column cuts "SEND POS"
    lv_obj_set_style_text_align(btnlabelsendpos, LV_TEXT_ALIGN_CENTER, LV_PART_MAIN);
    lv_obj_center(btnlabelsendpos);

    instrument_heapmark("ui:map-done");
    tdeckGpsSkyCreate(t6, track_ta);   // GPS-SKY: sky plot over the text view + SKY/TEXT toggle

    ////////////////////////////////////////////////////////////////////////////
    // TEXT MHEARD (Quelle seit Welle 4: nbr_views, siehe tdeck_refresh_mh_view())
    instrument_heapmark("ui:track-done");
    mh_ta = lv_table_create(t4);
    lv_obj_add_style(mh_ta, &cell_style, LV_PART_MAIN|LV_STATE_DEFAULT);
    lv_obj_add_style(mh_ta, &cell_style1, LV_PART_ITEMS|LV_STATE_DEFAULT);
    lv_obj_set_pos(mh_ta, 0, 0);
    lv_obj_set_width(mh_ta, 302);
    lv_obj_set_height(mh_ta, LV_SIZE_CONTENT); // Allow height to grow with content
    lv_obj_set_style_radius(mh_ta, 10, 0);
    lv_obj_set_style_clip_corner(mh_ta, true, 0);

    lv_table_set_row_cnt(mh_ta, 1);
    lv_table_set_col_cnt(mh_ta, 7);

    lv_table_set_col_width(mh_ta, 0, 84); // TD-27: 80 px text >= 73 px DL4MFH-55
    lv_table_set_col_width(mh_ta, 1, 40);
    lv_table_set_col_width(mh_ta, 2, 35);
    lv_table_set_col_width(mh_ta, 3, 54); // HW, clipped (TD-27)
    lv_table_set_col_width(mh_ta, 4, 30);
    lv_table_set_col_width(mh_ta, 5, 30);
    lv_table_set_col_width(mh_ta, 6, 25);

    tdeck_tbl_set(mh_ta, 0, 0, "Call");
    tdeck_tbl_set(mh_ta, 0, 1, "Time");
    tdeck_tbl_set(mh_ta, 0, 2, "Typ");
    tdeck_tbl_set(mh_ta, 0, 3, "HW");
    tdeck_tbl_set(mh_ta, 0, 4, "SSI");
    tdeck_tbl_set(mh_ta, 0, 5, "SNR");
    tdeck_tbl_set(mh_ta, 0, 6, "NC");

    // lv_obj_set_height(mh_ta, LV_VER_RES * 0.6);

    lv_obj_add_event_cb(mh_ta, mh_ta_draw_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

    ////////////////////////////////////////////////////////////////////////////
    // TEXT PATH
    path_ta = lv_table_create(t8);
    lv_obj_add_style(path_ta, &cell_style, LV_PART_MAIN|LV_STATE_DEFAULT);
    lv_obj_add_style(path_ta, &cell_style1, LV_PART_ITEMS|LV_STATE_DEFAULT);
    lv_obj_set_pos(path_ta, 0, 0);
    lv_obj_set_width(path_ta, 302);
    lv_obj_set_height(path_ta, LV_SIZE_CONTENT); // Allow height to grow with content
    lv_obj_set_style_radius(path_ta, 10, 0);
    lv_obj_set_style_clip_corner(path_ta, true, 0);

    lv_table_set_row_cnt(path_ta, 1);
    lv_table_set_col_cnt(path_ta, 3);

    lv_table_set_col_width(path_ta, 0, 84); // TD-27
    lv_table_set_col_width(path_ta, 1, 40);
    lv_table_set_col_width(path_ta, 2, 174);

    tdeck_tbl_set(path_ta, 0, 0, "Call");
    tdeck_tbl_set(path_ta, 0, 1, "Time");
    tdeck_tbl_set(path_ta, 0, 2, "Path");

    // lv_obj_set_height(path_ta, LV_VER_RES * 0.6);

    lv_obj_add_event_cb(path_ta, path_ta_draw_event, LV_EVENT_DRAW_PART_BEGIN, NULL);

    ////////////////////////////////////////////////////////////////////////////
    // TEXT INPUT
    text_input = lv_textarea_create(t5);
    lv_textarea_set_cursor_click_pos(text_input, false);
    lv_textarea_set_cursor_pos(text_input, 0);
    lv_textarea_set_text_selection(text_input, false);
    lv_obj_set_size(text_input, 300, LV_VER_RES * 0.5);
    lv_textarea_set_text(text_input, "");
    lv_textarea_set_max_length(text_input, 300);  // TD-25: LVGL cap stays above the byte budget; msg_input_budget_cb() clamps
    lv_obj_align(text_input, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_add_style(text_input, &ta_input_style, LV_PART_MAIN);
    lv_obj_add_style(text_input, &tdeck_style_chat_body, LV_PART_MAIN);   // S/M/L font size, live via tdeck_chatfont_apply
    lv_obj_add_style(text_input, &ta_input_cursor, LV_PART_SELECTED | LV_PART_CURSOR);

    lv_textarea_set_placeholder_text(text_input, "Type Message");
    lv_obj_add_event_cb(text_input, msg_input_budget_cb, LV_EVENT_VALUE_CHANGED, NULL);

    msg_budget_label = lv_label_create(t5);
    lv_label_set_text(msg_budget_label, "149 bytes left");
    lv_obj_add_style(msg_budget_label, &tdeck_style_muted, LV_PART_MAIN);
    lv_obj_align_to(msg_budget_label, text_input, LV_ALIGN_OUT_BOTTOM_RIGHT, 0, 2);

    msg_controls = lv_obj_create(t5);
    lv_obj_set_size(msg_controls, screen_w, 40);
    /* restore original alignment for the controls container */
    lv_obj_align(msg_controls, LV_ALIGN_BOTTOM_MID, 0, -4);
    /* make sure the container itself doesn't draw a visible frame */
    lv_obj_set_style_bg_opa(msg_controls, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(msg_controls, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(msg_controls, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(msg_controls, 0, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(msg_controls, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_clear_flag(msg_controls, LV_OBJ_FLAG_SCROLLABLE);

    if(lv_tabview_get_tab_act(tv) != 1)
        lv_obj_add_flag(msg_controls, LV_OBJ_FLAG_HIDDEN);

    dm_callsign = lv_textarea_create(msg_controls);
    lv_textarea_set_one_line(dm_callsign, true);
    lv_textarea_set_text_selection(dm_callsign, false);
    lv_obj_set_pos(dm_callsign, 6, 4);
    lv_obj_set_size(dm_callsign, 165, 32); // TD-28: 22 line + 2x3 pad + 2x2 border = 32
    lv_textarea_set_text(dm_callsign, "");
    lv_textarea_set_max_length(dm_callsign, 9);
    lv_obj_add_style(dm_callsign, &ta_style, LV_PART_MAIN);
    lv_obj_add_style(dm_callsign, &ta_input_cursor, LV_PART_CURSOR | LV_STATE_FOCUSED);
    lv_textarea_set_accepted_chars(dm_callsign, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-");
    lv_textarea_set_placeholder_text(dm_callsign, "To Call or Group");
    lv_obj_clear_flag(dm_callsign, LV_OBJ_FLAG_SCROLLABLE);
    tdeck_ta_oneline_fit(dm_callsign);
    lv_obj_add_event_cb(dm_callsign, msg_input_budget_cb, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t * btn = lv_btn_create(msg_controls);
    lv_obj_set_pos(btn, 180, 5);
    lv_obj_set_size(btn, 50, 30);
    lv_obj_add_event_cb(btn, btn_event_handler_send, LV_EVENT_ALL, NULL);

    lv_obj_t * btnlabel = lv_label_create(btn);
    lv_label_set_text(btnlabel, LV_SYMBOL_RIGHT);
    lv_obj_center(btnlabel);

    lv_obj_t * btnup = lv_btn_create(msg_controls);
    lv_obj_set_pos(btnup, 235, 5);
    lv_obj_set_size(btnup, 35, 30);
    lv_obj_add_event_cb(btnup, btn_event_handler_up, LV_EVENT_ALL, NULL);

    btnlabelup = lv_label_create(btnup);
    lv_label_set_text(btnlabelup, "abc");
    lv_obj_center(btnlabelup);

    lv_obj_t * btnc = lv_btn_create(msg_controls);
    lv_obj_set_pos(btnc, 275, 5);
    lv_obj_set_size(btnc, 35, 30);
    lv_obj_add_event_cb(btnc, btn_event_handler_clear, LV_EVENT_ALL, NULL);

    lv_obj_t * btnlabelc = lv_label_create(btnc);
    lv_label_set_text(btnlabelc, LV_SYMBOL_TRASH);
    lv_obj_center(btnlabelc);
    instrument_heapmark("ui:layout-end");
}

/**
 * TODO
 */
String getMap(int iMap)
{
    if(iMap < 0 || iMap >= MAX_MAP)
    {
        return "none";
    }

    return strMaps[iMap];
}

/**
 * TODO
 */
int getMapID(String strMap)
{
    for(int ic = 0; ic < MAX_MAP; ic++)
    {
        if(strMaps[ic].compareTo(strMap) == 0)
            return ic;
    }

    return -1;
}

/**
 * TODO
 */
String getMapDropbox()
{
    String strRet = "";

    for(int ic = 0; ic < MAX_MAP; ic++)
    {
        int icc = strMaps[ic].compareTo("none");

        if(icc != 0)
        {
            if(!strRet.isEmpty())
                strRet.concat("\n");

            strRet.concat(strMaps[ic]);
        }
    }

    return strRet;
}

/**
 * TODO
 */
String getCountryDropbox()
{
    String strRet = "";

    for(int ic = 0; ic < max_country; ic++)
    {
        // R3-06: strCountry ist jetzt const char* const[] statt String[]
        // (RAM-Zeile der Welle 2), deshalb strcmp statt String::compareTo.
        int icc = strcmp(strCountry[ic], "none");

        if(icc != 0)
        {
            if(!strRet.isEmpty())
                strRet.concat("\n");

            strRet.concat(strCountry[ic]);
        }
    }

    return strRet;
}


/**
 * TODO
 */
int getMapDropboxID(String strMap)
{
    for(int ic = 0;ic <= MAX_MAP; ic++)
    {
        if(strMaps[ic].compareTo(strMap) == 0)
            return ic;
    }

    return -1;
}

/*
 *
 * map functions
 * 
 */

/**
 * add a point to the map
 */
void add_map_point(String callsign, double dlat, double dlon, bool bHome)
{
    if(bDEBUG)
        Serial.printf("[ MAP ]...check add call: %s\n", callsign.c_str());
 
    int ipoint = 0;
 
    bool bFound = false;

    for(int ip = 0; ip < MAX_POINTS; ip++)
    {
        if(map_point_call[ip] == callsign)
        {
            // G01: the slot must not keep a pointer to a deleted object -- the
            // off-screen early return below leaves the slot as it is, and the next
            // refresh would delete it again (use-after-free, reboot on zoom).
            if(map_point[ip] != NULL)
            {
                lv_obj_del(map_point[ip]);
                map_point[ip] = NULL;
            }

            if(map_point_label[ip] != NULL)
            {
                lv_obj_del(map_point_label[ip]);
                map_point_label[ip] = NULL;
            }

            ipoint = ip;

            bFound = true;

            break;
        }
    }

    lv_coord_t x = 0;
    lv_coord_t y = 0;

    int16_t sx = 0, sy = 0;
    sdmap_project_view(dlat, dlon, &sx, &sy);
    if (sx < -10 || sy < -10 || sx > sdmap_view_w() + 10 || sy > sdmap_view_h() + 10)
    {
        // Station liegt ausserhalb des sichtbaren Kartenausschnitts - keinen Punkt zeichnen
        return;
    }
    x = (lv_coord_t)sx;
    y = (lv_coord_t)sy;

    if(!bFound)
        ipoint = map_point_count;
    
    map_point_call[ipoint] = callsign;
    map_point_lat[ipoint] = dlat;
    map_point_lon[ipoint] = dlon;

    if(!bFound)
    {
        map_point_count++;
        if(map_point_count >= MAX_POINTS)
            map_point_count = 0;

        if(map_point[map_point_count] != NULL)
        {
            // UP-02: no delay here -- this runs on the LoRa RX path
            // (OnRxDone -> tdeck_add_pos_point) and 30x inside refresh_map();
            // the lost-flush symptom it papered over is covered by the
            // NULL-immediately fix (G01) and the bus mitigation.
            lv_obj_del(map_point[map_point_count]);
        }

        if(map_point_label[map_point_count] != NULL)
        {
            lv_obj_del(map_point_label[map_point_count]);
        }

        map_point_call[map_point_count] = ""; // wieder frei machen;
        map_point[map_point_count] = NULL;
        map_point_label[map_point_count] = NULL;
        map_point_lat[map_point_count] = 0.0;
        map_point_lon[map_point_count] = 0.0;
    }

    if (bDEBUG)
         Serial.printf("\n[ MAP ]...%-10.10s point:%2i node_lat:%.4lf node_lon:%.4lf <%3i/%3i)\n", callsign.c_str(), ipoint, dlat, dlon, x, y);

   
    map_point[ipoint] = lv_obj_create(map_ta);
    lv_obj_set_size(map_point[ipoint],10, 10);
    lv_obj_set_pos(map_point[ipoint], x - 5, y - 5);      // dot centred on the position
    if(bHome)
        lv_obj_set_style_bg_color(map_point[ipoint] , (lv_color_t)LV_COLOR_MAKE(0, 0, 255), 0);
    else
        lv_obj_set_style_bg_color(map_point[ipoint] , (lv_color_t)LV_COLOR_MAKE(255, 0, 0), 0);

    lv_obj_set_style_radius(map_point[ipoint] , LV_RADIUS_CIRCLE, 0);

    // Rufzeichen als kleine Beschriftung unter dem Punkt
    map_point_label[ipoint] = lv_label_create(map_ta);
    lv_label_set_text(map_point_label[ipoint], callsign.c_str());
    lv_obj_set_style_text_font(map_point_label[ipoint], &mc_font_latin_12, 0);
    lv_obj_set_style_text_color(map_point_label[ipoint], lv_color_black(), 0);
    lv_obj_set_pos(map_point_label[ipoint], x - 5, y + 6);

    // The composed map image (sdmap_refresh) has the own position at its centre by
    // construction; report the residual so the harness can verify it.
    if(bHome)
    {
        int vw = sdmap_view_w(), vh = sdmap_view_h();
        // TD-38: zoom = the user's zoom; view_zoom (appended, parsers match up to center_err) = the composed one.
        Serial.printf("[MAP];zoom;%d;home_px;%d;%d;view;%d;%d;map_pos;%d;%d;center_err;%d;%d;view_zoom;%d\n",
                      sdmap_get_zoom(), (int)x, (int)y, vw, vh,
                      (int)lv_obj_get_x(map_ta), (int)lv_obj_get_y(map_ta),
                      (int)(x - vw / 2), (int)(y - vh / 2), sdmap_get_view_zoom());
    }

    // MAP screen
    /*
    lv_tabview_set_act(tv, 3, LV_ANIM_OFF);

    lv_obj_align(map_ta, LV_ALIGN_CENTER, 1, 0);
    lv_obj_align(map_ta, LV_ALIGN_CENTER, 0, 0);
    */
}

/**
 * initializes the default maps
 */
void init_map()
{
    for(int im=0; im<MAX_POINTS; im++)
    {
        map_point[im] = NULL; map_point_label[im] = NULL;
        
        map_point_call[im] = "";
        
        map_pos_call[im] = "";
    }

    map_point_count = 0;

}

// TD-07: pan state. While s_map_user_panned is set, the four auto-recentre
// call sites (tab switch to MAP, set_map(), tdeck_add_pos_point() on an own-
// position beacon, the 30 s tile-boundary poll in esp32_main.cpp) must not
// override the view centre the user panned to. sdmap_lastKnownLat/Lon keep
// tracking the real GPS/own position throughout -- that is what the own-
// position marker (add_map_point / refresh_map) draws from, so panning never
// moves the GPS marker itself, only the viewport around it.
static bool   s_map_user_panned = false;
static double s_map_pan_lat = 0.0;
static double s_map_pan_lon = 0.0;

bool tdeck_map_user_panned()
{
    return s_map_user_panned;
}

/**
 * current SD map view centre: the panned point while the user has panned;
 * otherwise the tracked own position (GPS fix, else node position), else the
 * saved view (TD-38). The saved view is only a view centre: it is never
 * written into sdmap_lastKnownLat/Lon (the own position), so the first GPS fix
 * and a recenter still win. 0/0 when there is no centre at all (the caller's
 * sdmap_refresh then shows the empty-map label instead of composing 0/0).
 * Used by every call site that redraws the viewport so a pan survives them.
 */
static void tdeck_map_view_center(double * lat, double * lon)
{
    if (s_map_user_panned)
    {
        *lat = s_map_pan_lat;
        *lon = s_map_pan_lon;
        return;
    }
    *lat = sdmap_lastKnownLat;
    *lon = sdmap_lastKnownLon;
    if (*lat == 0.0 && *lon == 0.0)
    {
        *lat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
        *lon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);
    }
    sdmap_centre_or_saved(lat, lon);
}

/**
 * zoom the SD map in (dir > 0) or out (dir < 0) around the view centre (the
 * own position, or the panned point while panned).
 * Single implementation for the keyboard, the touch buttons and --mapzoom.
 */
void tdeck_map_zoom(int dir)
{
    if (gpsData.latitude != 0.0 || gpsData.longitude != 0.0)
    {
        sdmap_lastKnownLat = gpsData.latitude;
        sdmap_lastKnownLon = gpsData.longitude;
    }
    if (sdmap_lastKnownLat == 0.0 && sdmap_lastKnownLon == 0.0)
    {
        sdmap_lastKnownLat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
        sdmap_lastKnownLon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);
    }
    double cLat, cLon;
    tdeck_map_view_center(&cLat, &cLon);
    // TD-38: nothing to look at without any position; a key press here must
    // not replace the 50 km default that the first real centre will pick.
    if (cLat == 0.0 && cLon == 0.0)
        return;
    if (dir > 0) sdmap_zoom_in();
    else         sdmap_zoom_out();
    sdmap_refresh(map_ta, cLat, cLon, "zoom");   // refuses 0/0
    sdmap_view_note_change(cLat, cLon);   // TD-38 (a 0/0 centre is never stored)
    refresh_map(meshcom_settings.node_map);
    add_map_point(meshcom_settings.node_call, sdmap_lastKnownLat, sdmap_lastKnownLon, true);
}

/**
 * pans the SD map by (dxPx, dyPx) screen pixels at the current zoom, keeping
 * the pan centred wherever the user left it until tdeck_map_recenter() is
 * called. Single implementation for the keyboard i/j/k/l keys.
 */
void tdeck_map_pan(int dxPx, int dyPx)
{
    double lat, lon;
    tdeck_map_view_center(&lat, &lon);
    // TD-38: no centre at all -> nothing to pan from; never persist a pan centre near 0/0.
    if (lat == 0.0 && lon == 0.0)
        return;
    sdmap_pan_latlon(&lat, &lon, dxPx, dyPx);
    s_map_pan_lat = lat;
    s_map_pan_lon = lon;
    s_map_user_panned = true;

    // PERF (TD-07, tile cache filed separately): sdmap_refresh() has no
    // decoded-tile cache -- every call here re-reads and re-decodes every
    // intersecting SD tile from scratch. Measured 0.33-0.79 s per recompose
    // at 20 MHz SD clock (docs/tdeck-findings-20260828.md SS5), PNG decode
    // dominating at ~170 ms/tile. Each pan keypress pays this cost; a held
    // key repeats it per repeat event, so it is discrete-step usable but not
    // smooth. Accepted for v1 per operator decision.
    sdmap_refresh(map_ta, s_map_pan_lat, s_map_pan_lon, "pan");
    sdmap_view_note_change(s_map_pan_lat, s_map_pan_lon);   // TD-38
    refresh_map(meshcom_settings.node_map);
    // The GPS/own-position marker always tracks the real position, never the
    // pan point (TD-07 requirement: pan must not fight the marker draw).
    add_map_point(meshcom_settings.node_call, sdmap_lastKnownLat, sdmap_lastKnownLon, true);
}

/**
 * clears the pan and recentres the SD map on the own position, like the
 * automatic recentre paths used to do unconditionally.
 */
void tdeck_map_recenter()
{
    s_map_user_panned = false;

    if (gpsData.latitude != 0.0 || gpsData.longitude != 0.0)
    {
        sdmap_lastKnownLat = gpsData.latitude;
        sdmap_lastKnownLon = gpsData.longitude;
    }
    if (sdmap_lastKnownLat == 0.0 && sdmap_lastKnownLon == 0.0)
    {
        sdmap_lastKnownLat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
        sdmap_lastKnownLon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);
    }
    double cLat, cLon;
    tdeck_map_view_center(&cLat, &cLon);
    sdmap_refresh(map_ta, cLat, cLon, "recenter");   // refuses 0/0
    sdmap_view_note_change(cLat, cLon);   // TD-38: the recentred view is the one to restore
    refresh_map(meshcom_settings.node_map);
    add_map_point(meshcom_settings.node_call, sdmap_lastKnownLat, sdmap_lastKnownLon, true);
}

/**
 * redraws the map
 */
void refresh_map(int iMap)
{
    instrument_heapmark("ui:map-open-pre");
    if(bDEBUG)
        Serial.printf("[ MAP ]...set to %i - %s\n", iMap, getMap(iMap).c_str());

    for(int im = 0; im < MAX_POINTS; im++)
    {
        if(map_pos_call[im].length() > 0)
        {
            bool bHome=false;
            if(map_pos_call[im].compareTo(meshcom_settings.node_call) == 0)
                bHome=true;

            if (bHome)
            {
                add_map_point(map_pos_call[im], sdmap_lastKnownLat, sdmap_lastKnownLon, bHome);
            }
            else
            {
                add_map_point(map_pos_call[im], map_pos_lat[im], map_pos_lon[im], bHome);
            }
        }
    }
    instrument_heapmark("ui:map-open-post");
}

/**
 * sets a map as active
 */
void set_map(int iMap)
{
    // strMaps[max_map] = {"Europe", "Germany", "Austria", "OE3"};

    if(bDEBUG)
        Serial.printf("[ MAP ]...set to %i - %s\n", iMap, getMap(iMap).c_str());

    switch (iMap)
    {
        case 0:
        case 1:
        case 2:
        case 3:
        case 4:
        {
            sdmap_set_active_set(iMap);

            // TD-38: centre chain GPS fix -> node position -> saved view. The first
            // two are the own position (sdmap_lastKnown*); the saved view is only
            // the view centre (tdeck_map_view_center) and never becomes the own
            // position. With none of them sdmap_refresh shows the empty map.
            if (gpsData.latitude != 0.0 || gpsData.longitude != 0.0)
            {
                sdmap_lastKnownLat = gpsData.latitude;
                sdmap_lastKnownLon = gpsData.longitude;
            }
            else if (sdmap_lastKnownLat == 0.0 && sdmap_lastKnownLon == 0.0)
            {
                sdmap_lastKnownLat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
                sdmap_lastKnownLon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);
            }
            {
                lv_obj_t *vp = lv_obj_get_parent(map_ta);
                if(vp != NULL)
                {
                    lv_obj_clear_flag(vp, LV_OBJ_FLAG_SCROLLABLE);
                    lv_obj_set_scrollbar_mode(vp, LV_SCROLLBAR_MODE_OFF);
                }
            }
            // TD-07: a map-set switch still redraws (the tile set changed),
            // but stays on the panned point instead of yanking back to GPS.
            {
                double centerLat, centerLon;
                tdeck_map_view_center(&centerLat, &centerLon);
                sdmap_refresh(map_ta, centerLat, centerLon, "setmap");   // refuses 0/0
            }
            map_x[iMap] = sdmap_view_w();
            map_y[iMap] = sdmap_view_h();
            break;
        }
    }

    lv_obj_set_align(map_ta, LV_ALIGN_TOP_LEFT);
    lv_obj_set_pos(map_ta, 0, 0);
    lv_obj_set_size(map_ta, map_x[iMap], map_y[iMap]);
    lv_obj_clean(map_ta);   // entfernt WIRKLICH alle Kind-Objekte (Punkte + Labels), auch verwaiste
    for(int im = 0; im < MAX_POINTS; im++)
    {
        map_point[im] = NULL;
        map_point_label[im] = NULL;
        map_point_call[im] = "";
    }

    refresh_map(iMap);

    // jetzt immer SD-Kartenmodus
    add_map_point(meshcom_settings.node_call, sdmap_lastKnownLat, sdmap_lastKnownLon, true);
    

}

/**
 * turn tft backlight on
 */
void tft_on()
{
    if (bDEBUG)
        Serial.println("[TDECK]...tft_on: called");
    // Bench-Harness: Zustandswechsel des Panels protokollieren (nur wenn es
    // tatsaechlich dunkel war -- tft_on() kommt bei jedem Tastendruck).
    if (tft_is_sleeping || current_brightness_level == 0)
        Serial.printf("[TFT];on;ms;%lu;was_sleeping;%d\n", (unsigned long)millis(), tft_is_sleeping ? 1 : 0);
    // Ensure we have a valid brightness to restore
    if(pre_sleep_brightness_level == 0) pre_sleep_brightness_level = BRIGHTNESS_STEPS;

    // Keyboard backlight: resetBrightness() -> setBrightness() already syncs
    // it from node_kbllightlock (tdeck_helpers.cpp). The "force sync" block
    // that used to follow here tested node_keyboardlock instead (inverted
    // since the v4.35p keyboard-light switch) and lit the keyboard at 150
    // whenever the panel woke with the keylock engaged -- i.e. on every
    // incoming message, the only wake source not gated by the keylock.
    resetBrightness();

    tdeck_tft_timer = millis();
    if (bDEBUG)
        Serial.printf("[TDECK]...tft_on: Timer updated to %lu\n", tdeck_tft_timer);
}

/**
 * turn tft backlight off
 */
void tft_off()
{
    if (!meshcom_settings.node_backlightlock)
    {
        // Only turn off if not already off to avoid recursion loop with setBrightness(0)
        if(current_brightness_level > 0) {
             setBrightness(0);
             // setBrightness(0) calls tft_off() recursively, so we return here to let that call handle the rest
             return;
        }
        
        // If we are here, current_brightness_level is 0.
        // Check if we are already sleeping to avoid spamming the SPI bus
        if (tft_is_sleeping) {
            return;
        }

        if (bDEBUG)
            Serial.println("[TDECK]...tft_off: sending sleep commands");

        tft.writecommand(TFT_DISPOFF);
        tft.writecommand(TFT_SLPIN);
        tft_is_sleeping = true;
        Serial.printf("[TFT];off;ms;%lu;idle_ms;%lu\n", (unsigned long)millis(),
                      (unsigned long)(millis() - tdeck_tft_timer));
    }

    // always turn off keyboard backlight
    if (bDEBUG)
        Serial.println("[TDECK]...tft_off: turn off keyboard backlight");

    setKeyboardBacklight(0);

}


// TM-08: the header is refreshed every 500 ms; with partial refresh every
// lv_label_set_text() / style write invalidates its area even when nothing
// changed -- that was the idle repaint driver (2.5 full flushes/s with
// full_refresh=1). Only touch the object when the value differs.
static void label_set_if_changed(lv_obj_t *obj, const char *text)
{
    if(obj == NULL || text == NULL)
        return;
    const char *cur = lv_label_get_text(obj);
    if(cur != NULL && strcmp(cur, text) == 0)
        return;
    lv_label_set_text(obj, text);
}

static void text_color_set_if_changed(lv_obj_t *obj, lv_color_t color)
{
    if(obj == NULL)
        return;
    lv_color_t cur = lv_obj_get_style_text_color(obj, LV_PART_MAIN);
    if(cur.full == color.full)
        return;
    lv_obj_set_style_text_color(obj, color, LV_PART_MAIN);
}

static void update_header_sat_indicator(void)
{
    if(header_sat_label == NULL || header_sat_icon == NULL)
        return;

    // If GPS was turned off via the command/UI show the icon as 'off' (white)
    if(!bGPSON)
    {
        label_set_if_changed(header_sat_label, "0");
        text_color_set_if_changed(header_sat_icon, lv_color_hex(tdeck_theme_pal().hdr_off));
        lv_obj_add_flag(header_sat_label, LV_OBJ_FLAG_HIDDEN);
        // TD-NAV-01: the icon stays (grey): it is the only way to the GPS page and SEND POS
        lv_obj_clear_flag(header_sat_icon, LV_OBJ_FLAG_HIDDEN);
        return;
    }

    char sat_text[8];
    snprintf(sat_text, sizeof(sat_text), "%u", (unsigned int)posinfo_satcount);
    label_set_if_changed(header_sat_label, sat_text);

    // Show green when we have a fix OR at least some satellites visible, red when GPS on but no sats/fix
    const TdeckPalette &pal = tdeck_theme_pal();
    lv_color_t icon_color = lv_color_hex((posinfo_fix || posinfo_satcount > 0) ? pal.hdr_on : pal.hdr_err);
    text_color_set_if_changed(header_sat_icon, icon_color);
    lv_obj_clear_flag(header_sat_label, LV_OBJ_FLAG_HIDDEN);
    lv_obj_clear_flag(header_sat_icon, LV_OBJ_FLAG_HIDDEN);
}

static void update_header_batt_indicator(float batt, int proz)
{
    if(header_batt_label == NULL || header_batt_icon == NULL)
        return;

    const float usb_voltage_threshold = 4.2f;
    // BAT-01: batt==0.0f is the established "no reading" convention (grounded pin, or the
    // ADC-path no-battery detection in batt_functions.cpp) -- without this, a genuinely
    // absent battery fell through to the percent branch below and showed a misleading
    // "100%"/full-battery icon (before the battery consolidation mv_to_percent() returned 100
    // for <1000 mV; it returns 0 for "no reading" now, this branch still decides first).
    const bool usb_powered = (batt <= 0.0f) || (batt > usb_voltage_threshold);

    if(usb_powered)
    {
        label_set_if_changed(header_batt_label, "USB");
        label_set_if_changed(header_batt_icon, LV_SYMBOL_USB);
        text_color_set_if_changed(header_batt_icon, lv_color_hex(tdeck_theme_pal().hdr_on));
        return;
    }

    int clamped_proz = clamp_int(proz, 0, 100);
    // TDECK-VOLT-01 (#1312): --volt shows "%.1fV", otherwise the clamped percent.
    char percent_text[8];
    batt_label_format(percent_text, sizeof(percent_text), batt, clamped_proz, bDisplayVolt,
                      false, 0, 1, "USB", true);
    label_set_if_changed(header_batt_label, percent_text);

    const char *icon = LV_SYMBOL_BATTERY_EMPTY;
    lv_color_t icon_color = lv_color_hex(tdeck_theme_pal().hdr_on);

    if(clamped_proz >= 80)
    {
        icon = LV_SYMBOL_BATTERY_FULL;
    }
    else if(clamped_proz >= 60)
    {
        icon = LV_SYMBOL_BATTERY_3;
    }
    else if(clamped_proz >= 40)
    {
        icon = LV_SYMBOL_BATTERY_2;
    }
    else if(clamped_proz >= 20)
    {
        icon = LV_SYMBOL_BATTERY_1;
    }
    else
    {
        icon_color = lv_color_hex(tdeck_theme_pal().warn);   // low battery
    }

    label_set_if_changed(header_batt_icon, icon);
    text_color_set_if_changed(header_batt_icon, icon_color);
}

/* WiFi / Bluetooth status in header, one rule in the theme colours (TD-33):
 *   hdr_on  (white)  link up: WLAN connected or AP active / phone connected over BLE
 *   hdr_err (yellow) switched on, no link yet: WLAN not connected / BLE advertising
 *   hdr_off (grey)   switched off (node_wifion / node_bleon), struck through (not colour alone, BITV)
 * The icons stay visible and tappable (TD-30). Both are refreshed from tdeck_update_header_standby();
 * the *_if_changed() helpers touch LVGL only when something really changes.
 */
extern volatile bool deviceConnected; // from esp32_main.cpp (volatile since BLC-01)

static void decor_set_if_changed(lv_obj_t *obj, lv_text_decor_t decor)
{
    if(obj == NULL || lv_obj_get_style_text_decor(obj, LV_PART_MAIN) == decor)
        return;
    lv_obj_set_style_text_decor(obj, decor, LV_PART_MAIN);
}

static void header_link_icon_apply(lv_obj_t *icon, const char *symbol, bool on, bool link)
{
    if(icon == NULL)
        return;
    const TdeckPalette &p = tdeck_theme_pal();
    text_color_set_if_changed(icon, lv_color_hex(tdeck_link_icon_colour(p, on, link)));
    label_set_if_changed(icon, symbol);
    decor_set_if_changed(icon, on ? LV_TEXT_DECOR_NONE : LV_TEXT_DECOR_STRIKETHROUGH);
    if(lv_obj_has_flag(icon, LV_OBJ_FLAG_HIDDEN))
        lv_obj_clear_flag(icon, LV_OBJ_FLAG_HIDDEN);
}

static void update_header_wifi_indicator(void)
{
    const bool link = (WiFi.status() == WL_CONNECTED) ||
                      (WiFi.getMode() == WIFI_MODE_AP) || (WiFi.getMode() == WIFI_MODE_APSTA);
    header_link_icon_apply(header_wifi_icon, LV_SYMBOL_WIFI, meshcom_settings.node_wifion, link);
}

static void update_header_bt_indicator(void)
{
    header_link_icon_apply(header_bt_icon, LV_SYMBOL_BLUETOOTH, meshcom_settings.node_bleon, deviceConnected);
}

/* Public wrappers so other modules can trigger a header refresh */
void tdeck_update_header_wifi(void)
{
    update_header_wifi_indicator();
}

void tdeck_update_header_bt(void)
{
    update_header_bt_indicator();
}

bool save_node_backlightlock=false;
bool save_node_kbllightlock=false;

// TD-LOCK-01: keyboard-lock glyph (mc_lock_img) inside the keyboard button; while locked it replaces the keyboard
// symbol, coloured like it (keyboard backlight on/off), so it never overlaps the BT icon.

static void header_lock_apply(bool locked)
{
    if(header_lock_icon == NULL)
        return;
    lv_obj_set_style_img_recolor_opa(header_lock_icon, LV_OPA_COVER, LV_PART_MAIN);
    tab_icons_recolor();
    if(locked)
    {
        lv_obj_clear_flag(header_lock_icon, LV_OBJ_FLAG_HIDDEN);
        if(tab_kbl_icon_label != NULL)
            lv_obj_add_flag(tab_kbl_icon_label, LV_OBJ_FLAG_HIDDEN);
    }
    else
    {
        lv_obj_add_flag(header_lock_icon, LV_OBJ_FLAG_HIDDEN);
        if(tab_kbl_icon_label != NULL)
            lv_obj_clear_flag(tab_kbl_icon_label, LV_OBJ_FLAG_HIDDEN);
    }
}

// TD-THEME-01: the header indicators compare against the cached state; after a theme change force the
// next standby update to re-apply and recolour the token-coloured indicators right away.
static void header_theme_cb(void)
{
    save_node_keyboardlock = -1;
    header_lock_apply(meshcom_settings.node_keyboardlock);
    save_node_keyboardlock = meshcom_settings.node_keyboardlock ? 1 : 0;
    update_header_batt_indicator(global_batt > 0.0f ? global_batt / 1000.0f : 0.0f, global_proz);
    update_header_sat_indicator();
    update_header_wifi_indicator();
    update_header_bt_indicator();
}

void tdeck_update_header_standby(void)
{
    meshcom_settings.node_backlightlock = meshcom_settings.node_modus & 0x02;

    if(meshcom_settings.node_backlightlock != save_node_backlightlock)
    {
        save_node_backlightlock = meshcom_settings.node_backlightlock;
        tab_icons_recolor();
    }

    meshcom_settings.node_kbllightlock = meshcom_settings.node_modus & 0x01;

    if(meshcom_settings.node_kbllightlock != save_node_kbllightlock)
    {
        save_node_kbllightlock = meshcom_settings.node_kbllightlock;
        tab_icons_recolor();
    }

    const int8_t kbl = meshcom_settings.node_keyboardlock ? 1 : 0;
    if(kbl != save_node_keyboardlock)
    {
        save_node_keyboardlock = kbl;
        header_lock_apply(kbl != 0);
    }

    // WLAN and BLE icons follow the live link state (connect, disconnect, AP), not only switch taps.
    update_header_wifi_indicator();
    update_header_bt_indicator();
}

/* Pause/resume a small set of UI timers when the display is turned off/on.
 * This reduces CPU activity while the screen is dark.
 */
void tdeck_pause_lv_timers(void)
{
    if(msg_flush_timer != NULL)
        lv_timer_pause(msg_flush_timer);

    if(track_clear_timer != NULL)
        lv_timer_pause(track_clear_timer);
}

void tdeck_resume_lv_timers(void)
{
    if(msg_flush_timer != NULL)
        lv_timer_resume(msg_flush_timer);

    if(track_clear_timer != NULL)
        lv_timer_resume(track_clear_timer);
}

static void apply_tab_bar_styles(void)
{
    lv_obj_t *tab_bar = get_tab_bar();
    if(tab_bar == NULL)
        return;

    lv_obj_add_style(tab_bar, &tdeck_style_tab, LV_PART_ITEMS);
    lv_obj_add_style(tab_bar, &tdeck_style_tab_sel, LV_PART_ITEMS | LV_STATE_CHECKED);

    lv_obj_set_style_border_width(tab_bar, 0, LV_PART_ITEMS);
    lv_obj_set_style_pad_all(tab_bar, 4, LV_PART_ITEMS);
}

/*static void update_header_locator_label(void)
{
    if(header_locator_label == NULL)
        return;

    char locator[9];
    if(compute_locator_from_settings(locator, sizeof(locator)))
    {
        lv_label_set_text(header_locator_label, locator);
    }
    else
    {
        lv_label_set_text(header_locator_label, DEFAULT_LOCATOR_TEXT);
    }
}*/

static bool compute_locator_from_settings(char *buffer, size_t len)
{
    if(buffer == NULL || len < 9)
        return false;

    bool lat_valid = (meshcom_settings.node_lat_c == 'N' || meshcom_settings.node_lat_c == 'S');
    bool lon_valid = (meshcom_settings.node_lon_c == 'E' || meshcom_settings.node_lon_c == 'W');

    if(!lat_valid || !lon_valid)
        return false;

    const double lat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
    const double lon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);

    if(lat == 0.0 && lon == 0.0)
        return false;

    return compute_maidenhead_locator(lat, lon, buffer, len);
}

static int clamp_int(int value, int min_val, int max_val)
{
    if(value < min_val)
        return min_val;
    if(value > max_val)
        return max_val;
    return value;
}

static void msg_tabs_update_hint(void)
{
    bool has_entries = !msg_tab_entries.empty();

    if(msg_tab_bar != NULL)
    {
        if(has_entries)
            lv_obj_clear_flag(msg_tab_bar, LV_OBJ_FLAG_HIDDEN);
        else
            lv_obj_add_flag(msg_tab_bar, LV_OBJ_FLAG_HIDDEN);
    }

    if(msg_tab_hint_label == NULL)
        return;

    if(has_entries)
        lv_obj_add_flag(msg_tab_hint_label, LV_OBJ_FLAG_HIDDEN);
    else
        lv_obj_clear_flag(msg_tab_hint_label, LV_OBJ_FLAG_HIDDEN);
}

static void msg_list_clear(void)
{
    if(msg_list == NULL)
        return;

    lv_obj_clean(msg_list);
    msg_list_hint_label = NULL;
}

static void msg_list_show_hint(const char *text)
{
    if(msg_list == NULL)
        return;

    msg_list_clear();
    msg_list_hint_label = lv_label_create(msg_list);
    lv_label_set_text(msg_list_hint_label, text != NULL ? text : "");
    lv_obj_add_style(msg_list_hint_label, &tdeck_style_muted, LV_PART_MAIN);
    lv_obj_align(msg_list_hint_label, LV_ALIGN_CENTER, 0, 0);
}

static void ensure_msg_styles(void)
{
    if(msg_styles_ready)
        return;

    msg_styles_ready = true;

    lv_style_init(&msg_style_incoming);
    lv_style_set_radius(&msg_style_incoming, 14);

    lv_style_init(&msg_style_outgoing);
    lv_style_set_radius(&msg_style_outgoing, 14);

    lv_style_init(&msg_style_system);
    lv_style_set_radius(&msg_style_system, 14);
}

static String build_timestamp_string(void)
{
    char buf[32];
    int year_two_digits = meshcom_settings.node_date_year % 100;
    snprintf(buf, sizeof(buf), "%02i.%02i.%02i %02i:%02i",
        meshcom_settings.node_date_day,
        meshcom_settings.node_date_month,
        year_two_digits,
        meshcom_settings.node_date_hour,
        meshcom_settings.node_date_minute);
    return String(buf);
}

static bool is_numeric_string(const String &value)
{
    if(value.length() == 0)
        return false;

    for(size_t i = 0; i < value.length(); ++i)
    {
        if(!isDigit(value[i]))
            return false;
    }

    return true;
}

static void init_msg_tab_bar(lv_obj_t *parent)
{
    msg_tab_bar = lv_obj_create(parent);
    lv_obj_set_width(msg_tab_bar, lv_pct(100));
    lv_obj_set_height(msg_tab_bar, 28);
    lv_obj_align(msg_tab_bar, LV_ALIGN_BOTTOM_MID, 0, 0);
    lv_obj_set_style_bg_opa(msg_tab_bar, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(msg_tab_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(msg_tab_bar, 6, LV_PART_MAIN);
    lv_obj_set_style_pad_all(msg_tab_bar, 4, LV_PART_MAIN);
    lv_obj_set_style_pad_column(msg_tab_bar, 6, LV_PART_MAIN);
    lv_obj_set_flex_flow(msg_tab_bar, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(msg_tab_bar, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scroll_dir(msg_tab_bar, LV_DIR_HOR);
    lv_obj_set_scrollbar_mode(msg_tab_bar, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_flag(msg_tab_bar, LV_OBJ_FLAG_SCROLLABLE);

    msg_tab_hint_label = lv_label_create(msg_tab_bar);
    lv_label_set_text(msg_tab_hint_label, "No MSG groups");
    lv_obj_add_style(msg_tab_hint_label, &tdeck_style_muted, LV_PART_MAIN);

    msg_tab_entries.clear();
    msg_active_tab_index = -1;
    // load persisted messages from filesystem (if any)
    // load_persisted_messages(); // Moved to explicit call to save RAM for BLE init

    // create a periodic timer to flush messages after a time interval
    msg_flush_timer = lv_timer_create(msg_flush_timer_cb, 60 * 1000, NULL); // check every 60s

    msg_tabs_update_hint();
}

// Mirror msg_active_tab_index into the LV_STATE_CHECKED state of the tab buttons.
static void msg_tabs_refresh_checked(void)
{
    for(size_t i = 0; i < msg_tab_entries.size(); ++i)
    {
        if(msg_tab_entries[i].button == NULL)
            continue;

        if((int)i == msg_active_tab_index)
            lv_obj_add_state(msg_tab_entries[i].button, LV_STATE_CHECKED);
        else
            lv_obj_clear_state(msg_tab_entries[i].button, LV_STATE_CHECKED);
    }
}

static void msg_tabs_select_index(int index)
{
    if(msg_tab_entries.empty())
    {
        msg_active_tab_index = -1;
        boot_logo_sync(false);   // no "booting..." tab left: logo off, list geometry back
        msg_list_show_hint("No messages yet");
        return;
    }

    if(index < 0 || index >= (int)msg_tab_entries.size())
        index = 0;

    msg_active_tab_index = index;
    msg_tabs_refresh_checked();
    msg_render_active_tab();
}

static void msg_flush_timer_cb(lv_timer_t *t)
{
    (void)t;
    if(unsaved_msgs_count <= 0)
        return;

    unsigned long now = millis();
    if(now - last_flush_millis >= FLUSH_INTERVAL_MS)
    {
        save_persisted_messages();
    }
}

// TD-03 / H1: die Ansicht (msg_list) auf dieselbe Obergrenze wie das Modell
// (msg_tabs_trim_history) kuerzen. Der Schnellpfad in msg_tabs_add_message()
// haengt neue Bubbles nur an; ohne diesen Schnitt wuchs die Ansicht des
// gerade offenen Tabs unbegrenzt (2 760 B PSRAM pro Nachricht, tdeck-baseline
// Run 2). lv_obj_del() loest LV_EVENT_DELETE aus, das HeaderEventData und
// DeleteEventData der Bubble freigibt.
//
// TD-22: `target` lets the heap trim shrink the view by exactly the bubbles it
// dropped from the active tab (oldest first) instead of re-rendering. A hint
// label (never a bubble) is skipped and kept.
static void msg_list_trim_view(size_t target)
{
    if(msg_list == NULL)
        return;

    size_t excess = msg_view_excess(lv_obj_get_child_cnt(msg_list), msg_list_hint_label != NULL, target);
    while(excess-- > 0)
    {
        lv_obj_t *oldest = lv_obj_get_child(msg_list, 0);
        if(oldest != NULL && oldest == msg_list_hint_label)
            oldest = lv_obj_get_child(msg_list, 1);
        if(oldest == NULL)
            break;
        lv_obj_del(oldest);
    }
}

static void msg_tabs_trim_history(std::vector<MsgBubble> &bubbles)
{
    if(bubbles.size() <= MSG_TAB_MAX_MESSAGES)
        return;

    size_t overflow = bubbles.size() - MSG_TAB_MAX_MESSAGES;
    bubbles.erase(bubbles.begin(), bubbles.begin() + overflow);
}

static MsgTabEntry *msg_tabs_find_entry(const String &group, int *index_out)
{
    for(size_t i = 0; i < msg_tab_entries.size(); ++i)
    {
        if(msg_tab_entries[i].group.equalsIgnoreCase(group))
        {
            if(index_out != NULL)
                *index_out = static_cast<int>(i);
            return &msg_tab_entries[i];
        }
    }

    return NULL;
}

// Remove tab k (button + entry) and fix the active index, the CHECKED state of the
// remaining buttons and the hint. Does NOT render: callers that need the view
// refreshed (bubble delete) do so themselves after their last read of event data;
// eviction only removes inactive tabs, so the view stays valid. Does not touch
// persisted_msgs (callers may be iterating it); only the user delete path prunes it.
static void msg_tabs_remove_index(size_t k)
{
    if(k >= msg_tab_entries.size())
        return;

    if(msg_tab_entries[k].button != NULL)
    {
        lv_obj_del(msg_tab_entries[k].button);
        msg_tab_entries[k].button = NULL;
    }
    msg_tab_entries.erase(msg_tab_entries.begin() + k);
    instrument_heapmark("ui:msgtab-del");
    msg_active_tab_index = msg_tab_index_after_erase(msg_active_tab_index, k, msg_tab_entries.size());
    msg_tabs_refresh_checked();
    msg_tabs_update_hint();
}

// TD-22: while internal free heap is below MSG_HEAP_FLOOR, drop the oldest bubble
// of the least-recently-active tab. TD-35: a tab the trim empties stays (its
// button and group cost no internal heap worth trimming); removing it made a
// conversation vanish while a newer one stayed. Only the tab cap and the user's
// delete remove tabs. Callers still treat entry pointers as stale. Never
// renders: trimming the active tab deletes the same number of oldest view
// children (view mirrors the active tab 1:1, see msg_list_trim_view). Skipped
// while loading from file (callers iterate persisted_msgs and the view is not
// kept in sync during a load).
static void msg_tabs_heap_trim(void)
{
    if(loading_messages_from_file)
        return;

    int trimmed = 0;
    bool active_trimmed = false;
    while(trimmed < 25 && heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < MSG_HEAP_FLOOR)
    {
        size_t counts[32];
        uint32_t stamps[32];
        size_t n = msg_tab_entries.size() < 32 ? msg_tab_entries.size() : 32;
        for(size_t i = 0; i < n; ++i)
        {
            counts[i] = msg_tab_entries[i].bubbles.size();
            stamps[i] = msg_tab_entries[i].last_activity;
        }
        size_t k = msg_tab_pick_trim(counts, stamps, n, msg_active_tab_index, MSG_ACTIVE_MIN_KEEP);
        if(k == MSG_TAB_NPOS)
            break;
        std::vector<MsgBubble> &b = msg_tab_entries[k].bubbles;
        b.erase(b.begin());
        trimmed++;
        if((int)k == msg_active_tab_index)
            active_trimmed = true;
    }
    if(trimmed > 0)
    {
        Serial.printf("[TDECK];tab;trim;n;%d;ifree;%u\n", trimmed,
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
        if(active_trimmed && msg_active_tab_index >= 0 && msg_active_tab_index < (int)msg_tab_entries.size())
            msg_list_trim_view(msg_tab_entries[msg_active_tab_index].bubbles.size());
    }
}

static void msg_tab_button_event_cb(lv_event_t * e)
{
    if(lv_event_get_code(e) != LV_EVENT_CLICKED)
        return;

    lv_obj_t *btn = lv_event_get_target(e);
    for(size_t i = 0; i < msg_tab_entries.size(); ++i)
    {
        if(msg_tab_entries[i].button == btn)
        {
            // a tab the user just opened is not the next eviction/trim victim
            msg_tab_entries[i].last_activity = msg_tab_stamp();
            msg_tabs_select_index(static_cast<int>(i));
            break;
        }
    }
}

static MsgTabEntry *msg_tabs_get_or_create_entry(const String &group, int *index_out)
{
    MsgTabEntry *entry = msg_tabs_find_entry(group, index_out);
    if(entry != NULL)
        return entry;

    if(msg_tab_bar == NULL)
        return NULL;

    if(msg_tab_entries.size() >= MSG_TAB_MAX_TABS)
    {
        std::vector<uint32_t> stamps;
        stamps.reserve(msg_tab_entries.size());
        for(const MsgTabEntry &e : msg_tab_entries)
            stamps.push_back(e.last_activity);
        size_t victim = msg_tab_pick_victim(stamps.data(), stamps.size(), msg_active_tab_index, MSG_TAB_MAX_TABS);
        if(victim != MSG_TAB_NPOS)
        {
            Serial.printf("[TDECK];tab;evict;%s;bubbles;%u\n", msg_tab_entries[victim].group.c_str(),
                          (unsigned)msg_tab_entries[victim].bubbles.size());
            msg_tabs_remove_index(victim);
        }
    }

    MsgTabEntry new_entry;
    new_entry.group = group;
    new_entry.last_activity = msg_tab_stamp();
    new_entry.button = lv_btn_create(msg_tab_bar);

    lv_obj_add_style(new_entry.button, &tdeck_style_tab, LV_PART_MAIN);
    lv_obj_add_style(new_entry.button, &tdeck_style_tab_sel, LV_PART_MAIN | LV_STATE_CHECKED);
    lv_obj_set_style_bg_opa(new_entry.button, LV_OPA_70, LV_PART_MAIN);
    lv_obj_set_style_bg_opa(new_entry.button, LV_OPA_100, LV_PART_MAIN | LV_STATE_CHECKED);
    // border and padding come from tdeck_style_grp_btn (outline in light mode); a local value would override it
    lv_obj_add_style(new_entry.button, &tdeck_style_grp_btn, LV_PART_MAIN);
    lv_obj_set_style_radius(new_entry.button, 8, LV_PART_MAIN);
    lv_obj_set_style_min_width(new_entry.button, 35, LV_PART_MAIN);
    lv_obj_add_flag(new_entry.button, LV_OBJ_FLAG_SCROLL_ON_FOCUS);
    lv_obj_add_event_cb(new_entry.button, msg_tab_button_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *label = lv_label_create(new_entry.button);
    lv_label_set_text(label, group.c_str());
    lv_obj_center(label);

    msg_tab_entries.push_back(new_entry);
    instrument_heapmark("ui:msgtab-new");
    if(index_out != NULL)
        *index_out = static_cast<int>(msg_tab_entries.size() - 1);

    msg_tabs_update_hint();

    if(msg_active_tab_index < 0)
        msg_tabs_select_index(static_cast<int>(msg_tab_entries.size() - 1));
    else
        msg_tabs_select_index(msg_active_tab_index);

    return &msg_tab_entries.back();
}

static void log_message_to_sd(const String &group, const MsgBubble &bubble, const char* filename = "/messages.json")
{
    #ifdef HEAP_TEST

    if (!meshcom_settings.node_persist_to_sd)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...Not persisting to SD");
        return;
    }

    String type = "incoming";
    if(bubble.type == MsgBubbleType::Outgoing) type = "outgoing";
    else if(bubble.type == MsgBubbleType::System) type = "system";

    String line = "{";
    line += "\"group\":\"" + escape_json(group) + "\",";
    line += "\"type\":\"" + type + "\",";
    line += "\"timestamp\":\"" + escape_json(bubble.timestamp) + "\",";
    line += "\"header\":\"" + escape_json(bubble.header) + "\",";
    line += "\"body\":\"" + escape_json(bubble.body) + "\"";

    line += "}";

    log_json_to_sd(filename, line);

    #endif
}

static lv_timer_t *sys_msg_save_timer = NULL;
static String sys_msg_save_group;

static void sys_msg_save_timer_cb(lv_timer_t *timer)
{
    // Find entry for sys_msg_save_group
    int index = -1;
    MsgTabEntry *entry = msg_tabs_find_entry(sys_msg_save_group, &index);
    if(entry && !entry->bubbles.empty())
    {
        MsgBubble &last = entry->bubbles.back();
        if(last.type == MsgBubbleType::System)
        {
             // Try to update timestamp if it looks invalid (00.00.00...)
             if(last.timestamp.startsWith("00.00.00"))
             {
                 String new_ts = build_timestamp_string();
                 if(!new_ts.startsWith("00.00.00"))
                 {
                     last.timestamp = new_ts;
                 }
             }

             if(bSDDected)
             {
                #ifdef HEAP_TEST
                const char* sys_filename = "/system_messages.json";
                // Check size limit (approx 10000 messages * 100 bytes = 1MB)
                // not held across log_message_to_sd(): log_json_to_sd() takes the bus itself
                if(tdeck_sd_bus_take("system_messages rotation"))
                {
                    if(SD.exists(sys_filename))
                    {
                        File f = SD.open(sys_filename, FILE_READ);
                        if(f)
                        {
                            if(f.size() > 1000000) // 1MB limit
                            {
                                f.close();
                                SD.remove("/system_messages.json.bak");
                                SD.rename(sys_filename, "/system_messages.json.bak");
                            }
                            else
                            {
                                f.close();
                            }
                        }
                    }
                    tdeck_sd_bus_give();
                }
                log_message_to_sd(sys_msg_save_group, last, sys_filename);
                #endif
             }
        }
    }
    sys_msg_save_timer = NULL; 
}

static void msg_tabs_add_message(const String &group, const MsgBubble &bubble)
{
    String normalized = group;
    normalized.trim();
    if(normalized.length() == 0)
        normalized = "MSG";

    int index = -1;
    MsgTabEntry *entry = msg_tabs_get_or_create_entry(normalized, &index);

    if(entry == NULL)
        return;

    entry->last_activity = msg_tab_stamp();

    // Check if we can merge with the last bubble (System messages only)
    if (bubble.type == MsgBubbleType::System && !entry->bubbles.empty())
    {
        MsgBubble &last = entry->bubbles.back();
        if (last.type == MsgBubbleType::System)
        {
            // Merge bodies
            last.body += "\n" + bubble.body;
            // bound the merged body: keep the last MSG_SYSTEM_BODY_MAX characters
            size_t keep_from = msg_utf8_align(last.body.c_str(), last.body.length(),
                                              msg_system_body_keep_from(last.body.length()));
            if(keep_from > 0)
                last.body = last.body.substring(keep_from);
            // Update status to latest
            last.gps = bubble.gps;
            last.sd = bubble.sd;
            last.wlan = bubble.wlan;
            // Update timestamp to latest (in case time synced in between)
            last.timestamp = bubble.timestamp;

            // Debounce save to SD
            sys_msg_save_group = normalized;
            if(sys_msg_save_timer) {
                lv_timer_reset(sys_msg_save_timer);
            } else {
                sys_msg_save_timer = lv_timer_create(sys_msg_save_timer_cb, 2000, NULL);
                lv_timer_set_repeat_count(sys_msg_save_timer, 1);
            }
            
            // Update UI if this tab is active and we are not loading from file
            if (!loading_messages_from_file && index == msg_active_tab_index)
            {
                lv_obj_t *last_wrapper = lv_obj_get_child(msg_list, -1);
                if(last_wrapper)
                {
                    lv_obj_t *bubble_obj = lv_obj_get_child(last_wrapper, 0);
                    if(bubble_obj)
                    {
                        // Body label is at index 1 (0 is header_row)
                        lv_obj_t *body_label = lv_obj_get_child(bubble_obj, 1);
                        if(body_label)
                        {
                            lv_label_set_text(body_label, last.body.c_str());
                            lv_obj_scroll_to_view(last_wrapper, LV_ANIM_ON);
                        }
                    }
                }
            }
            msg_tabs_heap_trim(); // `entry`, `last` are stale after this call
            return; // Done, merged
        }
    }

    entry->bubbles.push_back(bubble);
    msg_tabs_trim_history(entry->bubbles);

    /* Persist messages */
    if(!loading_messages_from_file)
    {
        if (bubble.type != MsgBubbleType::System)
        {
            // Log to SD card immediately (append)
            log_message_to_sd(normalized, bubble);

            // TD-20: stages only when T_DECK_SPIFFS gives it a reader (no String copies otherwise)
            if(TDECK_MSG_PERSIST)
                msg_persist_stage(persisted_msgs, std::make_pair(normalized, bubble),
                                  PERSISTED_MSG_LIMIT, true);

            // If configured to immediate save, write to flash now. Otherwise
            // buffer in RAM and flush periodically to reduce flash wear.
            if(meshcom_settings.node_immediate_save)
            {
                save_persisted_messages();
                unsaved_msgs_count = 0;
            }
            else
            {
                unsaved_msgs_count++;
                if(unsaved_msgs_count >= FLUSH_THRESHOLD)
                {
                    save_persisted_messages();
                    unsaved_msgs_count = 0;
                }
            }
        }
        else
        {
            // System messages: Debounce save to SD
            sys_msg_save_group = normalized;
            if(sys_msg_save_timer) {
                lv_timer_reset(sys_msg_save_timer);
            } else {
                sys_msg_save_timer = lv_timer_create(sys_msg_save_timer_cb, 2000, NULL);
                lv_timer_set_repeat_count(sys_msg_save_timer, 1);
            }
        }
    }

    // Only switch to the new tab if it is NOT a System message,
    // or if we don't have any active tab yet.
    // This prevents System logs from pulling focus away from user conversations.
    // Also do NOT switch tabs if we are currently loading messages from file.
    if (!loading_messages_from_file)
    {
        if (index == msg_active_tab_index)
        {
            // Already active, just append to view -- and trim it like the model
            msg_list_append_bubble(bubble);
            msg_list_trim_view();

            lv_obj_t *last = lv_obj_get_child(msg_list, -1);
            if(last != NULL)
                lv_obj_scroll_to_view(last, LV_ANIM_ON);
        }
        else if (bubble.type != MsgBubbleType::System || msg_active_tab_index < 0)
        {
            msg_tabs_select_index(index);
        }
    }

    // `entry` and `index` are stale after this call
    msg_tabs_heap_trim();
}

// Boot logo above the version lines: only on the "booting..." tab. msg_list moves down by the logo
// height and shrinks by it, so the logo never covers a bubble; any other tab restores the geometry.
static lv_obj_t *s_boot_logo = NULL;

static void boot_logo_sync(bool show)
{
    if(msg_list == NULL)
        return;
    const lv_coord_t full_h = LV_VER_RES * 0.6;
    const lv_coord_t logo_h = 64;
    if(show)
    {
        if(s_boot_logo == NULL)
        {
            s_boot_logo = lv_img_create(lv_obj_get_parent(msg_list));
            lv_img_set_src(s_boot_logo, &mc_logo_img);
            lv_obj_clear_flag(s_boot_logo, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_align(s_boot_logo, LV_ALIGN_TOP_MID, 0, 0);
        }
        lv_obj_clear_flag(s_boot_logo, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_height(msg_list, full_h - logo_h);
        lv_obj_align(msg_list, LV_ALIGN_TOP_MID, 0, logo_h);
    }
    else if(s_boot_logo != NULL && !lv_obj_has_flag(s_boot_logo, LV_OBJ_FLAG_HIDDEN))
    {
        lv_obj_add_flag(s_boot_logo, LV_OBJ_FLAG_HIDDEN);
        lv_obj_set_height(msg_list, full_h);
        lv_obj_align(msg_list, LV_ALIGN_TOP_MID, 0, 0);
    }
}

static void msg_render_active_tab(void)
{
    if(msg_list == NULL)
        return;

    boot_logo_sync(msg_active_tab_index >= 0 && msg_active_tab_index < (int)msg_tab_entries.size() &&
                   msg_tab_entries[msg_active_tab_index].group == "booting...");

    if(msg_active_tab_index < 0 || msg_active_tab_index >= (int)msg_tab_entries.size())
    {
        msg_list_show_hint("No messages yet");
        return;
    }

    const MsgTabEntry &entry = msg_tab_entries[msg_active_tab_index];

    if(entry.bubbles.empty())
    {
        msg_list_show_hint("No messages in this conversation");
        return;
    }
    else
    {
        msg_list_show_hint("");
    }

    msg_list_clear();

    for(const MsgBubble &bubble : entry.bubbles)
    {
        msg_list_append_bubble(bubble);
    }

    lv_obj_t *last = lv_obj_get_child(msg_list, -1);
    if(last != NULL)
        lv_obj_scroll_to_view(last, LV_ANIM_OFF);
}

// TD-11: own_msg_id[][4] status -> glyph appended to the footer (timestamp) label.
// All four are built-in Montserrat symbols (lv_symbol_def.h) and present in
// Montserrat 12, the LV_FONT_DEFAULT of t_deck and t_deck_plus.
static const char *msg_status_glyph(uint8_t status)
{
    switch(status)
    {
        case 0x01: return LV_SYMBOL_OK;                   // heard (echoed by a neighbour)
        case 0x02: return LV_SYMBOL_OK LV_SYMBOL_OK;      // ACK from the destination
        case 0x03: return LV_SYMBOL_CLOSE;                // failed (retransmit gave up)
        case 0x04: return LV_SYMBOL_ENVELOPE;             // held by a store node
        default:   return "";                             // pending / unknown
    }
}

static String msg_footer_text(const MsgBubble &bubble)
{
    String text = bubble.timestamp;
    if(bubble.type == MsgBubbleType::Outgoing && bubble.msg_id != 0)
    {
        const char *glyph = msg_status_glyph(bubble.status);
        if(glyph[0] != '\0')
        {
            text += " ";
            text += glyph;
        }
    }
    return text;
}

static void msg_list_append_bubble(const MsgBubble &bubble)
{
    if(msg_list == NULL)
        return;

    ensure_msg_styles();

    // TD-24: a first bubble replaces the "No messages ..." hint instead of sitting below it.
    if(msg_list_hint_label != NULL)
    {
        lv_obj_del(msg_list_hint_label);
        msg_list_hint_label = NULL;
    }

    lv_obj_t *wrapper = lv_obj_create(msg_list);
    // TD-11: tag the live object with the msg_id so tdeck_set_msg_status() can find
    // it by walking msg_list instead of keeping object pointers in MsgBubble.
    if(bubble.type == MsgBubbleType::Outgoing && bubble.msg_id != 0)
        lv_obj_set_user_data(wrapper, (void *)(uintptr_t)bubble.msg_id);
    lv_obj_set_width(wrapper, lv_pct(100));
    lv_obj_set_height(wrapper, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(wrapper, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(wrapper, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(wrapper, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_left(wrapper, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_right(wrapper, 2, LV_PART_MAIN);
    lv_obj_set_style_pad_top(wrapper, 1, LV_PART_MAIN);
    lv_obj_set_style_pad_bottom(wrapper, 1, LV_PART_MAIN);
    lv_obj_clear_flag(wrapper, LV_OBJ_FLAG_SCROLLABLE);

    lv_coord_t screen_w = lv_disp_get_hor_res(NULL);
    if(screen_w <= 0)
        screen_w = 320; // default safeguard for sizing

    lv_coord_t max_bubble_width = (screen_w * 85) / 100;
    if(max_bubble_width < 80)
        max_bubble_width = 80;

    lv_coord_t content_max_width = max_bubble_width - 16; // 2 x 8 px horizontal padding (pad + border = 8)
    if(content_max_width < 40)
        content_max_width = max_bubble_width;

    lv_obj_t *bubble_obj = lv_obj_create(wrapper);
    lv_obj_set_width(bubble_obj, LV_SIZE_CONTENT);
    lv_obj_set_height(bubble_obj, LV_SIZE_CONTENT);
    lv_obj_set_style_max_width(bubble_obj, max_bubble_width, LV_PART_MAIN);
    // TD-THEME-01: no local border width here; the theme bubble style owns it (outline in light mode only),
    // and a local value would override that style.
    // pad_all comes from the theme bubble style (8 - border width) so the outer geometry equals the dark one.
    lv_obj_set_style_pad_row(bubble_obj, 4, LV_PART_MAIN);
    lv_obj_clear_flag(bubble_obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(bubble_obj, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(bubble_obj, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);

    // TD-THEME-01: the shared style carries bg colour + opa + text colour, the msg style only the shape (radius).
    lv_style_t *theme_style = &tdeck_style_bubble_in;
    const lv_style_t *style = &msg_style_incoming;
    if(bubble.type == MsgBubbleType::Outgoing)
    {
        theme_style = &tdeck_style_bubble_out;
        style = &msg_style_outgoing;
    }
    else if(bubble.type == MsgBubbleType::System)
    {
        theme_style = &tdeck_style_bubble_sys;
        style = &msg_style_system;
    }
    lv_obj_add_style(bubble_obj, theme_style, LV_PART_MAIN);
    lv_obj_add_style(bubble_obj, const_cast<lv_style_t *>(style), LV_PART_MAIN);

    if(bubble.type == MsgBubbleType::Outgoing)
        lv_obj_align(bubble_obj, LV_ALIGN_TOP_RIGHT, 0, 0);
    else
        lv_obj_align(bubble_obj, LV_ALIGN_TOP_LEFT, 0, 0);

    lv_obj_t *header_row = lv_obj_create(bubble_obj);
    lv_obj_set_width(header_row, content_max_width);
    lv_obj_set_height(header_row, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(header_row, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(header_row, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(header_row, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_column(header_row, 4, LV_PART_MAIN);
    lv_obj_clear_flag(header_row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(header_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(header_row, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    String full_header = bubble.header;
    int arrow_pos = full_header.indexOf("->");
    String display_header = full_header;
    if(arrow_pos != -1)
    {
        String left_part = full_header.substring(0, arrow_pos);
        String right_part = full_header.substring(arrow_pos + 2);
        left_part.trim();
        right_part.trim();
        if(right_part.equals("*"))
        {
            display_header = left_part + " -> Public"; // show Public instead of *
        }
    }

    lv_obj_t *header = lv_label_create(header_row);
    lv_label_set_text(header, display_header.c_str());
    lv_obj_add_style(header, &tdeck_style_muted, LV_PART_MAIN);
    lv_label_set_long_mode(header, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(header, LV_SIZE_CONTENT);
    lv_obj_set_style_max_width(header, content_max_width, LV_PART_MAIN);
    lv_obj_set_flex_grow(header, 1);

    lv_obj_add_flag(header, LV_OBJ_FLAG_CLICKABLE);
    
    HeaderEventData *hed = new HeaderEventData();
    if (!hed) return;  // Graceful bail-out

    hed->header = full_header;
    hed->is_sender = false;
    lv_obj_add_event_cb(header, header_label_event_cb, LV_EVENT_CLICKED, hed);
    lv_obj_add_event_cb(header, header_label_event_cb, LV_EVENT_DELETE, hed);

    // add delete icon/button to the header row
    String current_group = "MSG";
    if(msg_active_tab_index >= 0 && msg_active_tab_index < (int)msg_tab_entries.size())
        current_group = msg_tab_entries[msg_active_tab_index].group;

    // reply button (incoming only): sender -> "To" field, jump to compose
    if(bubble.type == MsgBubbleType::Incoming)
    {
        lv_obj_t *reply_btn = lv_btn_create(header_row);
        lv_obj_set_size(reply_btn, 28, 24);
        lv_obj_clear_flag(reply_btn, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *reply_label = lv_label_create(reply_btn);
        lv_label_set_text(reply_label, LV_SYMBOL_NEW_LINE);
        lv_obj_center(reply_label);

        ReplyEventData *red = new ReplyEventData();
        if (!red) return;  // Graceful bail-out

        red->header = bubble.header;
        lv_obj_add_event_cb(reply_btn, bubble_reply_event_cb, LV_EVENT_DELETE, red);
        lv_obj_add_event_cb(reply_btn, bubble_reply_event_cb, LV_EVENT_CLICKED, red);
    }

    if(bubble.type != MsgBubbleType::System)
    {
        lv_obj_t *del_btn = lv_btn_create(header_row);
        lv_obj_set_size(del_btn, 28, 24);
        lv_obj_clear_flag(del_btn, LV_OBJ_FLAG_SCROLLABLE);

        lv_obj_t *del_label = lv_label_create(del_btn);
        lv_label_set_text(del_label, LV_SYMBOL_TRASH);
        lv_obj_center(del_label);

        // attach identifying userdata
        DeleteEventData *ded = new DeleteEventData();
        if (!ded) return;  // Graceful bail-out

        ded->group = current_group;
        ded->timestamp = bubble.timestamp;
        ded->header = bubble.header;
        ded->body = bubble.body;
        lv_obj_add_event_cb(del_btn, bubble_delete_event_cb, LV_EVENT_DELETE, ded);
        // set the same user data for click handling
        lv_obj_add_event_cb(del_btn, bubble_delete_event_cb, LV_EVENT_CLICKED, ded);
    }

    // timestamp moved to footer (bottom-right)
    /*
    lv_obj_t *footer_row = lv_obj_create(bubble_obj);
    lv_obj_set_width(footer_row, content_max_width);
    lv_obj_set_height(footer_row, LV_SIZE_CONTENT);
    lv_obj_set_style_bg_opa(footer_row, LV_OPA_TRANSP, LV_PART_MAIN);
    lv_obj_set_style_border_width(footer_row, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(footer_row, 0, LV_PART_MAIN);
    lv_obj_clear_flag(footer_row, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_flex_flow(footer_row, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(footer_row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    lv_obj_t *time_label = lv_label_create(footer_row);
    lv_label_set_text(time_label, bubble.timestamp.c_str());
    lv_obj_add_style(time_label, &tdeck_style_muted, LV_PART_MAIN);
    lv_label_set_long_mode(time_label, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(time_label, LV_SIZE_CONTENT);
    lv_obj_set_style_text_align(time_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    */
    lv_obj_t *body = lv_label_create(bubble_obj);
    lv_label_set_text(body, bubble.body.c_str());
    lv_label_set_long_mode(body, LV_LABEL_LONG_WRAP);
    lv_obj_set_width(body, content_max_width);
    lv_obj_add_style(body, &tdeck_style_chat_body, LV_PART_MAIN);   // S/M/L chat text size

    // footer row with timestamp aligned to right-bottom
    if(bubble.timestamp.length() > 0)
    {
        lv_obj_t *footer_row = lv_obj_create(bubble_obj);
        lv_obj_set_width(footer_row, content_max_width);
        lv_obj_set_height(footer_row, LV_SIZE_CONTENT);
        lv_obj_set_style_bg_opa(footer_row, LV_OPA_TRANSP, LV_PART_MAIN);
        lv_obj_set_style_border_width(footer_row, 0, LV_PART_MAIN);
        lv_obj_set_style_pad_all(footer_row, 0, LV_PART_MAIN);
        lv_obj_clear_flag(footer_row, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_flex_flow(footer_row, LV_FLEX_FLOW_ROW);
        lv_obj_set_flex_align(footer_row, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

        lv_obj_t *time_label = lv_label_create(footer_row);
        lv_label_set_text(time_label, msg_footer_text(bubble).c_str());
        lv_obj_add_style(time_label, &tdeck_style_muted, LV_PART_MAIN);
        lv_label_set_long_mode(time_label, LV_LABEL_LONG_CLIP);
        lv_obj_set_width(time_label, LV_SIZE_CONTENT);
        lv_obj_set_style_text_align(time_label, LV_TEXT_ALIGN_RIGHT, LV_PART_MAIN);
    }

    lv_obj_scroll_to_view(wrapper, LV_ANIM_OFF);
}

static void header_label_event_cb(lv_event_t * e)
{
    HeaderEventData *data = (HeaderEventData *)lv_event_get_user_data(e);
    if(data == NULL)
        return;

    lv_event_code_t code = lv_event_get_code(e);
    if(code == LV_EVENT_DELETE)
    {
        delete data;
        return;
    }

    if(code != LV_EVENT_CLICKED)
        return;

    lv_obj_t *target = lv_event_get_target(e);
    lv_indev_t *indev = lv_indev_get_act();
    lv_point_t pt;
    bool clicked_left = false;
    if(indev != NULL)
    {
        lv_indev_get_point(indev, &pt);
        lv_area_t area;
        lv_obj_get_coords(target, &area);
        lv_coord_t midx = (area.x1 + area.x2) / 2;
        clicked_left = (pt.x <= midx);
    }

    String hdr = data->header;
    int arrow = hdr.indexOf("->");
    String right = "";
    if(arrow != -1)
        right = hdr.substring(arrow + 2);
    right.trim();

    if(clicked_left)
    {
        tdeck_dm_callsign_set_explicit(dmSenderFromHeader(hdr.c_str()).c_str());
        if(tv != NULL)
            lv_tabview_set_act(tv, 1, LV_ANIM_OFF);
    }
    else
    {
        int comma = right.indexOf(',');
        String token = right;
        if(comma != -1)
            token = right.substring(0, comma);
        token.trim();

        if(token.equals("*") || token.length() == 0)
            tdeck_dm_callsign_set_explicit("");
        else
            tdeck_dm_callsign_set_explicit(token.c_str());

        if(tv != NULL)
            lv_tabview_set_act(tv, 1, LV_ANIM_OFF);
    }
}

static void bubble_reply_event_cb(lv_event_t * e)
{
    ReplyEventData *data = (ReplyEventData *)lv_event_get_user_data(e);
    if(data == NULL)
        return;

    lv_event_code_t code = lv_event_get_code(e);
    if(code == LV_EVENT_DELETE)
    {
        delete data;
        return;
    }

    if(code != LV_EVENT_CLICKED)
        return;

    tdeck_dm_callsign_set_explicit(dmSenderFromHeader(data->header.c_str()).c_str());
    if(tv != NULL)
        lv_tabview_set_act(tv, 1, LV_ANIM_OFF);
}

static void bubble_delete_event_cb(lv_event_t * e)
{
    DeleteEventData *data = (DeleteEventData *)lv_event_get_user_data(e);
    if(data == NULL)
        return;

    lv_event_code_t code = lv_event_get_code(e);
    if(code == LV_EVENT_DELETE)
    {
        delete data;
        return;
    }

    if(code != LV_EVENT_CLICKED)
        return;

    // Find the tab entry for the group
    int idx = -1;
    MsgTabEntry *entry = msg_tabs_find_entry(data->group, &idx);
    if(entry != NULL)
    {
        // find matching bubble
        for(size_t i = 0; i < entry->bubbles.size(); ++i)
        {
            const MsgBubble &b = entry->bubbles[i];
            if(b.timestamp == data->timestamp && b.header == data->header && b.body == data->body)
            {
                entry->bubbles.erase(entry->bubbles.begin() + i);

                // If this conversation became empty, remove its tab so empty groups are not shown
                if(entry->bubbles.empty())
                {
                    // remove button and erase entry
                    if(idx >= 0 && idx < (int)msg_tab_entries.size())
                        msg_tabs_remove_index((size_t)idx);
                }

                break;
            }
        }
    }

    // remove from persisted_msgs
    for(auto it = persisted_msgs.begin(); it != persisted_msgs.end(); )
    {
        const String &g = it->first;
        const MsgBubble &b = it->second;
        bool hit = g.equalsIgnoreCase(data->group) && b.timestamp == data->timestamp && b.header == data->header && b.body == data->body;
        if(hit)
        {
            it = persisted_msgs.erase(it);
        }
        else
            ++it;
    }

    // Save immediately to reflect deletion
    save_persisted_messages();

    // Re-render the active tab so the UI updates. Must stay the LAST statement:
    // it deletes this bubble's button, which frees `data` (LV_EVENT_DELETE).
    msg_tabs_select_index(msg_active_tab_index);
}

static void msg_tabs_clear_all(void)
{
    for(auto &entry : msg_tab_entries)
    {
        if(entry.button != NULL)
        {
            lv_obj_del(entry.button);
            entry.button = NULL;
        }
    }

    msg_tab_entries.clear();
    msg_active_tab_index = -1;
    msg_tabs_update_hint();
    boot_logo_sync(false);   // no "booting..." tab left: logo off, list geometry back
    msg_list_show_hint("No messages yet");
}

// -- Persistence implementation -------------------------------------------------

#ifdef T_DECK_SPIFFS

static String unescape_json(const String &s)
{
    String out;

    out.reserve(s.length());
    for(size_t i = 0; i < s.length(); ++i)
    {
        char c = s[i];
        if(c == '\\' && i + 1 < s.length())
        {
            char n = s[i+1];
            if(n == 'n') { out += '\n'; i++; }
            else if(n == 'r') { out += '\r'; i++; }
            else if(n == 't') { out += '\t'; i++; }
            else if(n == '\\') { out += '\\'; i++; }
            else if(n == '"') { out += '"'; i++; }
            else { out += n; i++; }
        }
        else
        {
            out += c;
        }
    }


    return out;
}
#endif

static void save_persisted_messages(void)
{
    #ifdef T_DECK_SPIFFS

    if (! meshcom_settings.node_persist_to_flash)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...not persisting to flash");
        return;
    }

    if(persisted_msgs.empty())
        return;

    // Attempt to initialize SPIFFS only once and cache the result to avoid
    // flooding the serial console when no SPIFFS partition is present.
    static bool spiffs_init_attempted = false;
    static bool spiffs_available = false;
    if (!spiffs_init_attempted)
    {
        spiffs_init_attempted = true;
        if (SPIFFS.begin(true))
        {
            spiffs_available = true;
        }
        else
        {
            spiffs_available = false;
            Serial.println("[ MSG ]...SPIFFS begin failed (save) — partition not found");
        }
    }
    
    if(!spiffs_available)
        return;

    const char *tmp = "/messages.json.tmp";
    File f;
    if (spiffs_available)
    {
        f = SPIFFS.open(tmp, FILE_WRITE);
        if (!f)
        {
            Serial.println("[ MSG ]...Failed to open temp messages file for writing");
        }
        else
        {
            f.println("[");
        }
    }

    if(!f)
        return;

    size_t count = 0;
    size_t total = persisted_msgs.size();

    for(const auto &p : persisted_msgs)
    {
        count++;
        const String &group = p.first;
        const MsgBubble &b = p.second;
        String type = "incoming";
        if(b.type == MsgBubbleType::Outgoing) type = "outgoing";
        else if(b.type == MsgBubbleType::System) type = "system";

        String line = "{";
        line += "\"group\":\"" + escape_json(group) + "\",";
        line += "\"type\":\"" + type + "\",";
        line += "\"timestamp\":\"" + escape_json(b.timestamp) + "\",";
        line += "\"header\":\"" + escape_json(b.header) + "\",";
        line += "\"body\":\"" + escape_json(b.body) + "\"}";

        if(count < total)
            line += ",";

        if(f) f.println(line);
    }

    if(f)
    {
        f.println("]");
        f.flush();
        f.close();

        // rename tmp -> final
        if(SPIFFS.exists(PERSISTED_MSG_FILE))
            SPIFFS.remove(PERSISTED_MSG_FILE);
        SPIFFS.rename(tmp, PERSISTED_MSG_FILE);
    }

    // SPIFFS.end(); // Do not unmount
    // update flush timestamp and reset unsaved counter
    last_flush_millis = millis();
    unsaved_msgs_count = 0;

    #endif
}

static void load_persisted_messages(void)
{
    #ifdef T_DECK_SPIFFS


    persisted_msgs.clear();
    loading_messages_from_file = true;

    // Use the same one-time SPIFFS init logic as save_persisted_messages
    static bool spiffs_init_attempted = false;
    static bool spiffs_available = false;
    if (!spiffs_init_attempted)
    {
        spiffs_init_attempted = true;
        if (SPIFFS.begin(true))
        {
            spiffs_available = true;
        }
        else
        {
            spiffs_available = false;
            Serial.println("[ MSG ]...SPIFFS begin failed (load) — partition not found");
        }
    }
    if(!spiffs_available)
    {
        loading_messages_from_file = false;
        return;
    }

    if(!SPIFFS.exists(PERSISTED_MSG_FILE))
    {
        // SPIFFS.end(); // Do not unmount
        loading_messages_from_file = false;
        return;
    }

    File f = SPIFFS.open(PERSISTED_MSG_FILE, FILE_READ);
    if (!f)
    {
        Serial.println("[ MSG ]...Failed to open messages file for reading");
        // SPIFFS.end(); // Do not unmount
        loading_messages_from_file = false;
        return;
    }

    while(f.available())
    {
        String line = f.readStringUntil('\n');
        line.trim();
        if(line.length() == 0) continue;
        if(line == "[" || line == "]") continue;
        if(line.endsWith(",")) line.remove(line.length()-1);

        // naive parse because we wrote a controlled JSON format
        auto extract = [&](const char *key)->String{
            String k = String("\"") + key + "\":";
            int pos = line.indexOf(k);
            if(pos == -1) return String();
            pos += k.length();
            // expect a quote
            if(pos >= line.length() || line[pos] != '"') return String();
            pos++;
            String val;
            while(pos < line.length())
            {
                char c = line[pos];
                if(c == '"') break;
                if(c == '\\' && pos + 1 < line.length())
                {
                    char n = line[pos+1];
                    val += '\\';
                    val += n;
                    pos += 2;
                    continue;
                }
                val += c;
                pos++;
            }
            return unescape_json(val);
        };

        String group = extract("group");
        String type = extract("type");
        String timestamp = extract("timestamp");
        String header = extract("header");
        String body = extract("body");

        MsgBubble b;
        if(type.equalsIgnoreCase("outgoing")) b.type = MsgBubbleType::Outgoing;
        else if(type.equalsIgnoreCase("system")) b.type = MsgBubbleType::System;
        else b.type = MsgBubbleType::Incoming;

        b.timestamp = timestamp;
        b.header = header;
        b.body = body;

        persisted_msgs.push_back(std::make_pair(group, b));
        if(persisted_msgs.size() >= PERSISTED_MSG_LIMIT)
            break;
    }

    f.close();
    // SPIFFS.end(); // Do not unmount

    // populate msg_tab_entries with loaded messages
    for(const auto &p : persisted_msgs)
    {
        const String &group = p.first;
        const MsgBubble &b = p.second;
        int idx = -1;
        MsgTabEntry *entry = msg_tabs_get_or_create_entry(group, &idx);
        if(entry != NULL)
        {
            entry->bubbles.push_back(b);
            msg_tabs_trim_history(entry->bubbles);
        }
    }

    loading_messages_from_file = false;
    // set last flush timestamp so timer waits full interval before next auto-save
    last_flush_millis = millis();

    #endif
}

// -----------------------------------------------------------------------------

static bool compute_maidenhead_locator(double lat, double lon, char *buffer, size_t len)
{
    if(buffer == NULL || len < 9)
        return false;

    if(lat < -90.0 || lat > 90.0 || lon < -180.0 || lon > 180.0)
        return false;

    double adj_lon = lon + 180.0;
    double adj_lat = lat + 90.0;

    if(adj_lon < 0.0 || adj_lon >= 360.0 || adj_lat < 0.0 || adj_lat >= 180.0)
        return false;

    int field_lon = (int)floor(adj_lon / 20.0);
    int field_lat = (int)floor(adj_lat / 10.0);

    double remainder_lon = adj_lon - (field_lon * 20.0);
    double remainder_lat = adj_lat - (field_lat * 10.0);

    int square_lon = (int)floor(remainder_lon / 2.0);
    int square_lat = (int)floor(remainder_lat / 1.0);

    remainder_lon -= square_lon * 2.0;
    remainder_lat -= square_lat * 1.0;

    const double subsquare_lon_span = 2.0 / 24.0;
    const double subsquare_lat_span = 1.0 / 24.0;

    int subsquare_lon = (int)floor(remainder_lon / subsquare_lon_span);
    int subsquare_lat = (int)floor(remainder_lat / subsquare_lat_span);

    remainder_lon -= subsquare_lon * subsquare_lon_span;
    remainder_lat -= subsquare_lat * subsquare_lat_span;

    const double extended_lon_span = subsquare_lon_span / 10.0;
    const double extended_lat_span = subsquare_lat_span / 9.0;

    int extended_lon = (int)floor(remainder_lon / extended_lon_span);
    int extended_lat = (int)floor(remainder_lat / extended_lat_span);

    buffer[0] = 'A' + clamp_int(field_lon, 0, 17);
    buffer[1] = 'A' + clamp_int(field_lat, 0, 17);
    buffer[2] = '0' + clamp_int(square_lon, 0, 9);
    buffer[3] = '0' + clamp_int(square_lat, 0, 9);
    buffer[4] = 'A' + clamp_int(subsquare_lon, 0, 23);
    buffer[5] = 'A' + clamp_int(subsquare_lat, 0, 23);
    buffer[6] = '0' + clamp_int(extended_lon, 0, 9);
    buffer[7] = '0' + clamp_int(extended_lat, 0, 9);
    buffer[8] = '\0';

    return true;
}



void tdeck_update_batt_label(float batt, int proz)
{
    char vChar[35];
    if (posinfo_fix)
    {
        snprintf(vChar, sizeof(vChar), "Batt: %.2fV (%i%%) SAT:%i", batt, proz, posinfo_satcount);
    }
    else
    {
        snprintf(vChar, sizeof(vChar), "Batt: %.2fV (%i%%)", batt, proz);
    }

    // BAT-01: same batt<=0 convention as update_header_batt_indicator() below -- otherwise a
    // genuinely absent battery showed "Batt: 0.00V (100%)" instead of "Batt: USB".
    if(batt <= 0.0 || batt > 4.2)
    {
        if(posinfo_fix > 0)
        {
            snprintf(vChar, sizeof(vChar), "Batt: USB SAT:%i", posinfo_satcount);
        }
        else
        {
            snprintf(vChar, sizeof(vChar), "Batt: USB");
        }
    }

    if(btn_batt_label != NULL)
        lv_label_set_text(btn_batt_label, vChar);
    if(btn_batt_label1 != NULL)
        lv_label_set_text(btn_batt_label1, vChar);
    if(btn_batt_label2 != NULL)
        lv_label_set_text(btn_batt_label2, vChar);
    if(btn_batt_label4 != NULL)
        lv_label_set_text(btn_batt_label4, vChar);

    update_header_batt_indicator(batt, proz);
    update_header_sat_indicator();
}

/**
 * update the time label
 */
void tdeck_update_time_label()
{
    char cTime[50];
    snprintf(cTime, sizeof(cTime), "%i-%02i-%02i %02i:%02i:%02i", 
        meshcom_settings.node_date_year,
        meshcom_settings.node_date_month,
        meshcom_settings.node_date_day,
        meshcom_settings.node_date_hour,
        meshcom_settings.node_date_minute,
        meshcom_settings.node_date_second);

    if(btn_time_label != NULL)
        label_set_if_changed(btn_time_label, cTime);
    if(btn_time_label1 != NULL)
        label_set_if_changed(btn_time_label1, cTime);
    if(btn_time_label2 != NULL)
        label_set_if_changed(btn_time_label2, cTime);
    if(btn_time_label4 != NULL)
        label_set_if_changed(btn_time_label4, cTime);

    if(header_time_label != NULL)
    {
        char header_time[8];
        snprintf(header_time, sizeof(header_time), "%02i:%02i",
            meshcom_settings.node_date_hour,
            meshcom_settings.node_date_minute);
        // IDEE-08: no free slot in the header, so the clock label shows "FW!" on every odd minute while the
        // firmware is expired or has fewer than 30 days left (the Info page and --info carry the full text)
        if(fwExpiryBannerText() != nullptr && (meshcom_settings.node_date_minute & 1))
            snprintf(header_time, sizeof(header_time), "FW!");
        label_set_if_changed(header_time_label, header_time);
    }

    // update_header_locator_label();
    update_header_batt_indicator(global_batt > 0.0f ? global_batt / 1000.0f : 0.0f, global_proz);
    update_header_sat_indicator();
}

/**
 * add a point to map position
 */
void tdeck_add_pos_point(String callsign, double u_dlat, char lat_c, double u_dlon, char lon_c)
{
    #ifndef T_DECK_POS

    if (bDEBUG)
        Serial.printf("[ MAP ]...add position point call:%s\n", callsign.c_str());

    // TD-15: hemisphere letters were swapped (lat tested 'W', lon tested 'S'),
    // so southern/western stations were drawn mirrored into N/E.
    double dlat = u_dlat;
    if(lat_c == 'S')
        dlat = u_dlat * -1.0;

    double dlon = u_dlon;
    if(lon_c == 'W')
        dlon = u_dlon * -1.0;

    for(int ip = 0; ip < MAX_POINTS; ip++)
    {
        if (map_pos_call[ip] == callsign)
        {
            if(map_pos_lat[ip] == dlat && map_pos_lon[ip] == dlon)
                return;

            map_pos_lat[ip] = dlat;
            map_pos_lon[ip] = dlon;

            bool bHome=false;
            if (callsign.compareTo(meshcom_settings.node_call) == 0)
                bHome=true;

            add_map_point(callsign, dlat, dlon, bHome);

            return;
        }
    }

    map_pos_call[map_pos_count] = callsign;
    map_pos_lat[map_pos_count] = dlat;
    map_pos_lon[map_pos_count] = dlon;

    bool bHome=false;
    if(map_pos_call[map_pos_count].compareTo(meshcom_settings.node_call) == 0)
        bHome=true;
    
    add_map_point(callsign, dlat, dlon, bHome);
    
    map_pos_count++;

    if (map_pos_count >= MAX_POINTS)
    {
        map_pos_count = 1;
    }

    if (bHome)
    {
        sdmap_lastKnownLat = dlat;
        sdmap_lastKnownLon = dlon;

        if (sdmap_lastKnownLat == 0.0 && sdmap_lastKnownLon == 0.0)
        {
            sdmap_lastKnownLat = nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c);
            sdmap_lastKnownLon = nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c);
        }

        // TD-07: an incoming own-position beacon still updates the tracked
        // GPS position above and the marker draw at the call site below, but
        // must not snap the viewport back while the user has panned.
        // TD-38: no own position at all -> keep the view (sdmap_refresh would
        // replace a map composed at the saved centre with the "no data" label).
        if (!tdeck_map_user_panned() && (sdmap_lastKnownLat != 0.0 || sdmap_lastKnownLon != 0.0))
            sdmap_refresh(map_ta, sdmap_lastKnownLat, sdmap_lastKnownLon, "beacon");
    }

    #endif
}

void savePosPersistence()
{
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        if (!meshcom_settings.node_persist_to_sd)
        {
            if (bDEBUG)
                Serial.println("[TDECK]...POS not persisting to SD");
            return;
        }

        // check to save to SD only every 30 sec
        if((uint32_t)(millis() - lastsavePOSPersistence) < 30000)
            return;

        lastsavePOSPersistence = millis();

        if(bDisplayCont)
            Serial.println("[TDECK]...POS persisting to SD");

        // LIVE-FU-03: the whole write holds the SPI2 bus mutex (rows come from the LVGL table, no TFT access)
        if(!tdeck_sd_bus_take("pos.dat write"))
            return;

        if(SD.exists("/pos.dat")) SD.remove("/pos.dat");
        File file = SD.open("/pos.dat", FILE_WRITE);
        if(!file)
        {
            tdeck_sd_bus_give();
            return;
        }

        unsigned char pos[30] = {0};
        char u_pos[30]={0};

        for(int pos_check = 1; pos_check<posrow+1; pos_check++)
        {
            snprintf(u_pos, sizeof(u_pos), "%-10.10s", lv_table_get_cell_value(position_ta, pos_check, 0));
            memcpy(pos, u_pos, 10);
            file.write(pos, 10);

            snprintf(u_pos, sizeof(u_pos),"%-6.6s", lv_table_get_cell_value(position_ta, pos_check, 1));
            memcpy(pos, u_pos, 6);
            file.write(pos, 6);

            snprintf(u_pos, sizeof(u_pos),"%-24.24s", lv_table_get_cell_value(position_ta, pos_check, 2));
            memcpy(pos, u_pos, 24);
            file.write(pos, 24);
        }

        file.close();
        tdeck_sd_bus_give();

    #endif
}

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
/**
 * TD-15: puts a restored /pos.dat row into the map marker arrays only. No LVGL
 * call: the markers are drawn by refresh_map() when the MAP tab is opened or
 * the map is (re)set, which walks map_pos_call/lat/lon. lat/lon are magnitudes,
 * the sign comes from the hemisphere letter.
 */
static void tdeck_restore_pos_point(const String &callsign, double lat, char lat_c, double lon, char lon_c)
{
    if(callsign.length() == 0)
        return;

    double dlat = (lat_c == 'S') ? -fabs(lat) : fabs(lat);
    double dlon = (lon_c == 'W') ? -fabs(lon) : fabs(lon);

    int islot = -1;

    for(int ip = 0; ip < MAX_POINTS; ip++)
    {
        if(map_pos_call[ip] == callsign)
        {
            // already known (a live beacon or an earlier restore): keep it
            return;
        }

        if(islot < 0 && map_pos_call[ip].length() == 0)
            islot = ip;
    }

    // all slots taken: rows are newest first, the older ones are dropped
    if(islot < 0)
        return;

    map_pos_call[islot] = callsign;
    map_pos_lat[islot] = dlat;
    map_pos_lon[islot] = dlon;

    // live adds write at map_pos_count: keep it behind the restored slots
    if(islot >= map_pos_count)
    {
        map_pos_count = islot + 1;
        if(map_pos_count >= MAX_POINTS)
            map_pos_count = 1;
    }
}
#endif

#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
// LIVE-FU-03: one SD read under the SPI2 bus mutex. Returns the byte count, 0 when the bus was busy
// (the caller treats that like a short read and stops; tdeck_sd_bus_take() logged it).
static size_t posReadLocked(File &file, unsigned char *dst, size_t n)
{
    if(!tdeck_sd_bus_take("pos.dat read"))
        return 0;
    size_t got = (size_t)file.read(dst, n);
    tdeck_sd_bus_give();
    return got;
}
#endif

void loadPosPersistence()
{
    #if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
        if (!meshcom_settings.node_persist_to_sd)
        {
            if (bDEBUG)
                Serial.println("[TDECK]...POS not persisting from SD");
            return;
        }

        // LIVE-FU-03: the bus mutex is held per SD call (open, read, close), not across the LVGL
        // table updates between the reads; a failed take ends the load with a log line.
        if(!tdeck_sd_bus_take("pos.dat open"))
            return;
        File file = SD.open("/pos.dat", FILE_READ);
        tdeck_sd_bus_give();
        if(!file) return;

        unsigned char pos[30] = {0};
        char u_pos[30]={0};

        posrow=0;

        while(1)
        {
           if(posReadLocked(file, pos, 10) != 10)
                break;

            pos[10]=0x00;
            tdeck_pos_trim((const char*)pos, 10, u_pos, sizeof(u_pos));
            String s_pos = u_pos;
            String s_call = s_pos;

            if(s_pos.isEmpty())
                break;

            posrow++;

            tdeck_tbl_set(position_ta, posrow, 0, s_pos.c_str());

            if(posReadLocked(file, pos, 6) != 6)
                break;

            pos[6]=0x00;
            snprintf(u_pos, sizeof(u_pos), "%s", pos);
            s_pos = u_pos;
            s_pos.trim();
            tdeck_tbl_set(position_ta, posrow, 1, s_pos.c_str());

            if(posReadLocked(file, pos, 24) != 24)
                break;

            pos[24]=0x00;
            snprintf(u_pos, sizeof(u_pos), "%s", pos);
            s_pos = u_pos;
            s_pos.trim();
            tdeck_tbl_set(position_ta, posrow, 2, s_pos.c_str());

            // TD-15: the map markers live in their own arrays, restore them too
            double r_lat = 0.0, r_lon = 0.0;
            char r_lat_c = 'N', r_lon_c = 'E';
            int r_alt = 0;

            if(tdeck_parse_pos_field(s_pos.c_str(), r_lat, r_lat_c, r_lon, r_lon_c, r_alt))
                tdeck_restore_pos_point(s_call, r_lat, r_lat_c, r_lon, r_lon_c);
        }

        if(tdeck_sd_bus_take("pos.dat close"))
        {
            file.close();
            tdeck_sd_bus_give();
        }
        else
            file.close();   // the close is not skipped: leaking the handle would keep the file open

    #endif
}
/**
 * adds a position to the POS view
 */
void tdeck_add_to_pos_view(String callsign, double u_dlat, char lat_c, double u_dlon, char lon_c, int alt)
{
    #ifndef T_DECK_POS

    char buf[30];


    if (bDEBUG)
        Serial.printf("[POSVIEW]...add %s act posrow:%i\n", callsign.c_str(), posrow);

    // The row prints the unsigned value plus its hemisphere letter, so no sign flip here
    // (the old flip tested the swapped letters and never fired).
    bool bnotfound=true;

    snprintf(buf, 10, "%s", callsign.c_str());

    for(int pos_check = 1; pos_check<posrow+1; pos_check++)
    {
        if(strcmp(lv_table_get_cell_value(position_ta, pos_check, 0), buf) == 0)
        {
            bnotfound=false;

            break;
        }
    }

    int pos_next_push = posrow-1;
    
    if(bnotfound)
        pos_next_push = posrow;

    if(bDEBUG)
        Serial.printf("[POSVIEW]...pos_next_push:%i\n", pos_next_push);
    
    for(int pos_push = posrow-1; pos_push > 0; pos_push--)
    {
        if(strcmp(lv_table_get_cell_value(position_ta, pos_push, 0), buf) != 0)
        {
            if (bDEBUG)
                Serial.printf("[POSVIEW]...moving row %i to %i (%s)\n", pos_push, pos_next_push, lv_table_get_cell_value(position_ta, pos_push, 0));

            if(pos_push != pos_next_push)
            {
                tdeck_tbl_set(position_ta, pos_next_push, 0, lv_table_get_cell_value(position_ta, pos_push, 0));
                tdeck_tbl_set(position_ta, pos_next_push, 1, lv_table_get_cell_value(position_ta, pos_push, 1));
                tdeck_tbl_set(position_ta, pos_next_push, 2, lv_table_get_cell_value(position_ta, pos_push, 2));
            }

            pos_next_push--;
        }
    }

    snprintf(buf, 10, "%s", callsign.c_str());
    tdeck_tbl_set(position_ta, 1, 0, buf);

    snprintf(buf, 6, "%02i:%02i", meshcom_settings.node_date_hour, meshcom_settings.node_date_minute);
    tdeck_tbl_set(position_ta, 1, 1, buf);

    snprintf(buf, 24, "%.2lf%c/%.2lf%c/%i", u_dlat, lat_c, u_dlon, lon_c, alt);
    tdeck_tbl_set(position_ta, 1, 2, buf);

    if(bnotfound && posrow < MAX_POSROW)
        posrow++;

    savePosPersistence();

    #endif
}

/**
 * refresh SET view with current values
 */
void tdeck_refresh_SET_view()
{
    char vChar[10];

    lv_textarea_set_text(setup_callsign, meshcom_settings.node_call);
    snprintf(vChar, sizeof(vChar), "%.4lf", meshcom_settings.node_lat);
    lv_textarea_set_text(setup_lat, vChar);
    snprintf(vChar, sizeof(vChar), "%c", meshcom_settings.node_lat_c);
    lv_textarea_set_text(setup_lat_c, vChar);
    
    snprintf(vChar, sizeof(vChar), "%.4lf", meshcom_settings.node_lon);
    lv_textarea_set_text(setup_lon, vChar);
    snprintf(vChar, sizeof(vChar), "%c", meshcom_settings.node_lon_c);
    lv_textarea_set_text(setup_lon_c, vChar);

    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_alt);
    lv_textarea_set_text(setup_alt, vChar);

    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_power);
    lv_textarea_set_text(setup_txpower, vChar);

    if(setup_brightness_slider != NULL)
        lv_slider_set_value(setup_brightness_slider, brightnessActiveLevel(), LV_ANIM_OFF);
    setup_sync_segments();

    lv_textarea_set_text(setup_stone, meshcom_settings.node_audio_start);
    lv_textarea_set_text(setup_mtone, meshcom_settings.node_audio_msg);
    lv_textarea_set_text(setup_name, meshcom_settings.node_name);
    lv_textarea_set_text(setup_comment, meshcom_settings.node_atxt);
    lv_textarea_set_text(setup_wifissid, meshcom_settings.node_ssid);
    lv_textarea_set_text(setup_wifipassword, "**********");

    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_gcb[0]);
    lv_textarea_set_text(setup_grc0, vChar);
    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_gcb[1]);
    lv_textarea_set_text(setup_grc1, vChar);
    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_gcb[2]);
    lv_textarea_set_text(setup_grc2, vChar);
    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_gcb[3]);
    lv_textarea_set_text(setup_grc3, vChar);
    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_gcb[4]);
    lv_textarea_set_text(setup_grc4, vChar);
    snprintf(vChar, sizeof(vChar), "%i", meshcom_settings.node_gcb[5]);
    lv_textarea_set_text(setup_grc5, vChar);

    snprintf(vChar, sizeof(vChar), "%08X", _GW_ID);
    lv_label_set_text(setup_id_label, vChar);

    char locator[9];
    if(compute_locator_from_settings(locator, sizeof(locator)))
    {
        lv_label_set_text(setup_locator_label, locator);
    }
    else
    {
        lv_label_set_text(setup_locator_label, DEFAULT_LOCATOR_TEXT);
    }

    // WEB
    if (meshcom_settings.node_wifion && bWEBSERVER)
        lv_obj_add_state(btn_webserver, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_webserver, LV_STATE_CHECKED);
    // MESH
    if (bMESH)
        lv_obj_add_state(btn_mesh, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_mesh, LV_STATE_CHECKED);
    // NOALL
    if (bNoMSGtoALL)
        lv_obj_add_state(btn_noallmsg, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_noallmsg, LV_STATE_CHECKED);
    // GPS
    if (bGPSON)
        lv_obj_add_state(btn_gps, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_gps, LV_STATE_CHECKED);

        // UTC offset        
    snprintf(vChar, sizeof(vChar), "%.1f", meshcom_settings.node_utcoff);
    lv_textarea_set_text(setup_utc, vChar);
    // TRACK
    if (bDisplayTrack)
        lv_obj_add_state(btn_track, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_track, LV_STATE_CHECKED);
    // MUTE
    if (meshcom_settings.node_mute)
        lv_obj_clear_state(btn_soundon, LV_STATE_CHECKED);
    else
        lv_obj_add_state(btn_soundon, LV_STATE_CHECKED);
    // Save to Flash
    if (meshcom_settings.node_persist_to_flash)
        lv_obj_add_state(btn_persist_to_flash, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_persist_to_flash, LV_STATE_CHECKED);
    // Save to SD
    if (meshcom_settings.node_persist_to_sd)
        lv_obj_add_state(btn_persist_to_SD, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_persist_to_SD, LV_STATE_CHECKED);
    // IMMEDIATE SAVE
    if (meshcom_settings.node_immediate_save)
        lv_obj_add_state(btn_persist_immediate, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(btn_persist_immediate, LV_STATE_CHECKED);
    // WIFI
    if (meshcom_settings.node_wifion)
    {
        lv_obj_add_state(btn_wifi, LV_STATE_CHECKED);
    }
    else
    {
        lv_obj_clear_state(btn_wifi, LV_STATE_CHECKED);
    }
    // WIFIAP
    if (meshcom_settings.node_wifion && bWIFIAP)  // bWIFIAP
    {
        lv_obj_add_state(btn_wifiap, LV_STATE_CHECKED);
        lv_obj_add_state(btn_wifi, LV_STATE_CHECKED);
    }
    else
    {
        lv_obj_clear_state(btn_wifiap, LV_STATE_CHECKED);
    }

    // BTN LOCK
    /*
    if (meshcom_settings.node_keyboardlock)
        lv_obj_add_state(kbl_sync_sw, LV_STATE_CHECKED);
    else
        lv_obj_clear_state(kbl_sync_sw, LV_STATE_CHECKED);
    */
}

char ctrack[300];

static void msg_focus_and_alert(bool bWithAudio)
{
    if (bDEBUG)
        Serial.println("[TDECK]...msg_focus_and_alert: Called");
    // Wake the display on a message, even if the keyboard is locked -- unless --msgwake off keeps a dark
    // panel dark (T114-DARK-01, #1314); the message is still stored and shown on the next wake.
    if (dispMsgWakes(bMsgWake, tft_is_sleeping || current_brightness_level == 0))
        tft_on();

    // Only switch to MSG tab if it's an important message (with audio/alert)
    // This prevents System messages (bWithAudio=false) from hijacking the view
    // during startup or normal operation.
    if(tv != NULL && bWithAudio)
    {
        int active = lv_tabview_get_tab_act(tv);
        if(active != 1 && active != 7)
        {
            lv_tabview_set_act(tv, 0, LV_ANIM_OFF);
            
            // Force a full screen redraw to ensure the display buffer is flushed to the hardware
            lv_obj_invalidate(lv_scr_act());
            // Force a task handler run to update the UI before playing audio
            //lv_task_handler(); Y5 check
        }
    }

    // NOTIFY-01: the sound moved to beepOnText() (src/beep.cpp), the one trigger of sendDisplayText().
}

// Timer used to clear the temporary "POSITION SENT" text

static void tdeck_track_clear_cb(lv_timer_t *t)
{
    // Refresh the normal track view (will delete this timer when done)
    tdeck_refresh_track_view();
    if(t != NULL)
        lv_timer_del(t);
    track_clear_timer = NULL;
}

/**
 * show GPS Posítion sent
 */
void tdeck_send_track_view()
{
    if(track_ta == NULL)
        return;

    if(iKeyBoardType == 1)
        snprintf(ctrack, sizeof(ctrack), "\n\n\n\n\n\n        GPS\n   POSITION SENT\n");
    else
        snprintf(ctrack, sizeof(ctrack), "\n\n\n\n        GPS\n   POSITION SENT\n");

    lv_textarea_set_text(track_ta, ctrack);
    tdeckGpsSkyNotice("POS SENT");   // GPS-SKY: track_ta is hidden while the sky plot shows

    // show the message briefly, then restore the normal track view
    // delete any existing timer and create a new short one (2000ms)
    if(track_clear_timer != NULL)
    {
        lv_timer_del(track_clear_timer);
        track_clear_timer = NULL;
    }
    track_clear_timer = lv_timer_create(tdeck_track_clear_cb, 2000, NULL);
}

void tdeck_add_system_message(const char *text)
{
    if(text == NULL)
        return;

    MsgBubble bubble;
    bubble.type = MsgBubbleType::System;
    bubble.header = "System";
    bubble.timestamp = build_timestamp_string();
    bubble.body = String(text);

    bubble.gps = "off";
    if(bGPSON)
    {
        if(posinfo_fix) bubble.gps = "fix";
        else bubble.gps = "on";
    }
    bubble.sd = bSDDected;
    bubble.wlan = bWIFIAP;

    String group = "booting...";
    if(msg_active_tab_index >= 0 && msg_active_tab_index < (int)msg_tab_entries.size())
    {
        group = msg_tab_entries[msg_active_tab_index].group;
    }

    msg_tabs_add_message(group, bubble);
    msg_focus_and_alert(false);
}

/**
 * refresh GPS view
 */
void tdeck_refresh_track_view()
{
    if (lv_tabview_get_tab_act(tv) != TDECK_TAB_GPS) // GPS screen not active
        return;

    tdeckGpsSkyRefresh();   // GPS-SKY: no-op while the text view is shown

    int pos_seconds = posinfoNextSeconds(millis(), (uint32_t)posinfo_timer, (uint32_t)posinfo_interval);

    char cDatum[20];
    snprintf(cDatum, sizeof(cDatum), "%04i-%02i-%02i",
        meshcom_settings.node_date_year,
        meshcom_settings.node_date_month,
        meshcom_settings.node_date_day);
    char cZeit[20];
    snprintf(cZeit, sizeof(cZeit), "%02i:%02i:%02i",
        meshcom_settings.node_date_hour,
        meshcom_settings.node_date_minute,
        meshcom_settings.node_date_second);

    if(bGPSON)
    {
        if(posinfo_fix)
        {
            if(bDisplayTrack)
            {
                snprintf(ctrack, sizeof(ctrack), "TRACK:on %s %i\nDATE :%s\nTIME :%s\nLAT  :%08.4lf %c\nLON  :%08.4lf %c\nDIST :%.0lf m\nRATE :%4li %4isec\nDIR  :old %.0lf\nDIR  :new %.0lf",
                (posinfo_fix ? "fix" : "nofix"), 
                (int)fposinfo_hdop, 
                cDatum, 
                cZeit, 
                meshcom_settings.node_lat, 
                meshcom_settings.node_lat_c, 
                meshcom_settings.node_lon, 
                meshcom_settings.node_lon_c, 
                posinfo_distance, 
                posinfo_interval,
                pos_seconds,
                posinfo_last_direction, 
                posinfo_direction);
            }
            else
            {
                snprintf(ctrack, sizeof(ctrack), "GPS  :on %s %i\nDATE :%s\nTIME :%s\nLAT  :%08.4lf %c\nLON  :%08.4lf %c\nALT  :%i\nRATE :%4li %isec\nSAT  :%u\nDIR  :%.0lf",
                (posinfo_fix ? "fix" : "nofix"), 
                (int)fposinfo_hdop, 
                cDatum, 
                cZeit, 
                meshcom_settings.node_lat, 
                meshcom_settings.node_lat_c, 
                meshcom_settings.node_lon, 
                meshcom_settings.node_lon_c, 
                meshcom_settings.node_alt,
                posinfo_interval,
                pos_seconds,
                posinfo_satcount,
                posinfo_direction);
            }

            lv_textarea_set_text(track_ta, ctrack);
        }
    
    }

    if(!bGPSON || (bGPSON && !posinfo_fix))
    {
        // normal TRACK screen
        char ctypegps[10];
        char ctypetrack[10];

        if(bGPSON)
            snprintf(ctypegps, sizeof(ctypegps), "GPS  :on");
        else
            snprintf(ctypegps, sizeof(ctypegps), "GPS  :off");
        
        if(bDisplayTrack)
            snprintf(ctypetrack, sizeof(ctypetrack), "TRACK:on");
        else
            snprintf(ctypetrack, sizeof(ctypetrack), "TRACK:off");

        snprintf(ctrack, sizeof(ctrack), "%s %s %i\n%s\nDATE :%s\nTIME :%s\nLAT  :%08.4lf %c\nLON  :%08.4lf %c\nALT  :%i m\nAGE  :%u\nSAT  :%u",
            ctypegps,
            (posinfo_fix ? "fix" : "nofix"),
            (int)fposinfo_hdop,
            ctypetrack,
            cDatum,
            cZeit,
            meshcom_settings.node_lat,
            meshcom_settings.node_lat_c,
            meshcom_settings.node_lon,
            meshcom_settings.node_lon_c,
            meshcom_settings.node_alt,
            posinfo_age,
            posinfo_satcount);

        lv_textarea_set_text(track_ta, ctrack);
    }
}

/**
 * CHARS-01: message text goes to LVGL as UTF-8, no utf8ascii(). The mc_font_latin_* fonts carry
 * U+00A0..U+017F plus the phone punctuation (src/t-deck/fonts/). Montserrat has no narrow
 * no-break space U+202F (French puts it before ; : ! ?), so it becomes a plain space instead of
 * a placeholder box.
 */
static String tdeck_display_text(String s)
{
    // Everything the mc_font_latin_* set cannot draw (ș, Greek, CJK, emoji, combining marks, bad
    // bytes) is folded to ASCII / '?' instead of LVGL's placeholder box; see tdeck_text_cover.h.
    // No LV_SYMBOL_* reaches this function (message text only), so U+F000.. is folded too.
    struct StrSink {
        String &str;
        void append(const char *p, size_t n) { str.concat(p, (unsigned int)n); }
    };
    String out;
    out.reserve(s.length() + 1);
    StrSink sink{out};
    tdeck_text_cover(s.c_str(), s.length(), sink);
    return out;
}

/**
 * adds an message to the MSG view
 */
void tdeck_add_MSG(aprsMessage aprsmsg, bool bWithAudio)
{
    String payload = aprsmsg.msg_payload;
    // hide only a trailing ACK marker "{NNN"; a '{' inside the text stays (CHARS-01)
    payload = payload.substring(0, msg_body_visible_len(payload.c_str(), payload.length()));

    payload = tdeck_display_text(payload);
    String local_call = String(meshcom_settings.node_call);
    bool is_outgoing = strcasecmp(aprsmsg.msg_source_path, local_call.c_str()) == 0
        || strcasecmp(aprsmsg.msg_source_call, local_call.c_str()) == 0;

    String conversation = is_outgoing ? aprsmsg.msg_destination_call : aprsmsg.msg_source_call;
    if(conversation.length() == 0)
        conversation = is_outgoing ? aprsmsg.msg_destination_call : aprsmsg.msg_source_path; //aprsmsg.msg_destination_path : aprsmsg.msg_source_path;
    conversation.trim();
    if(conversation.length() == 0)
        conversation = "MSG";

    MsgBubble bubble;
    bubble.type = is_outgoing ? MsgBubbleType::Outgoing : MsgBubbleType::Incoming;
    bubble.timestamp = build_timestamp_string();

    String source_descriptor = strlen(aprsmsg.msg_source_path) > 0 ? aprsmsg.msg_source_path : aprsmsg.msg_source_call;
    String dest_descriptor = aprsmsg.msg_destination_call; // routing nicht berücksichtigt strlen(aprsmsg.msg_destination_path) > 0 ? aprsmsg.msg_destination_path : aprsmsg.msg_destination_call;

    if(source_descriptor.length() == 0)
        source_descriptor = local_call.length() > 0 ? local_call : String("You");
    if(dest_descriptor.length() == 0)
        dest_descriptor = conversation;

    String tab_override = dest_descriptor;
    tab_override.trim();
    if(tab_override.equals("*") || is_numeric_string(tab_override))
        conversation = tab_override;

    bubble.header = source_descriptor + " -> " + dest_descriptor;
    bubble.body = payload;

    // TD-11: the send path (sendMessage() in loop_functions.cpp) fills aprsmsg.msg_id
    // before it calls us and books insertOwnTx() right after, so the id is known here.
    // The receive path calls this overload with bWithAudio = true; a received frame
    // carrying our own source call (late relay after a reboot) must not take its id.
    if(is_outgoing && !bWithAudio && aprsmsg.msg_id != 0)
    {
        bubble.msg_id = aprsmsg.msg_id;
        Serial.printf("[MSGSTAT];%08X;new\n", (unsigned)bubble.msg_id);
    }

    msg_tabs_add_message(conversation, bubble);
    
    // Only focus and alert if NOT loading from file
    if (!loading_messages_from_file) {
        msg_focus_and_alert(bWithAudio);
    }
}                  

/**
 * adds an message to the MSG view
 */
void tdeck_add_MSG(String callsign, String path, String message, bool bWithAudio)
{
    String local_call = String(meshcom_settings.node_call);
    String conversation = callsign;
    conversation.trim();
    if(conversation.length() == 0)
    {
        conversation = path;
        conversation.trim();
    }
    if(conversation.length() == 0)
        conversation = "MSG";

    MsgBubble bubble;
    bool is_outgoing = path.equalsIgnoreCase(local_call);
    bubble.type = is_outgoing ? MsgBubbleType::Outgoing : MsgBubbleType::Incoming;
    bubble.timestamp = build_timestamp_string();

    String header_source = path.length() > 0 ? path : (is_outgoing ? local_call : conversation);
    String header_dest = callsign.length() > 0 ? callsign : conversation;
    bubble.header = header_source;
    if(header_dest.length() > 0)
        bubble.header += " -> " + header_dest;
    bubble.body = tdeck_display_text(message);

    String tab_override = header_dest;
    tab_override.trim();
    if(tab_override.equals("*") || is_numeric_string(tab_override))
        conversation = tab_override;

    msg_tabs_add_message(conversation, bubble);
    
    // Only focus and alert if NOT loading from file
    if (!loading_messages_from_file) {
        msg_focus_and_alert(bWithAudio);
    }
}

/**
 * TD-11: record the send/delivery status of an own message (own_msg_id[][4]) and
 * refresh the glyph on its bubble.
 *
 * MsgBubble holds no LVGL object pointers: the model (msg_tab_entries and the
 * persisted_msgs copy that tdeck_reset_msg_tabs() rebuilds from) is updated by
 * msg_id, the live footer label is looked up in msg_list at call time. A bubble
 * of an inactive tab, or one trimmed out of the view, has no live object and is
 * only updated in the model, so no stale pointer can exist.
 *
 * Caller context: the four status transitions in lora_functions.cpp run inside
 * esp32loop() (OnRxDone() and updateRetransmissionStatus()), the same task that
 * runs lv_task_handler(), so no lock is needed.
 */
void tdeck_set_msg_status(uint32_t msg_id, uint8_t status)
{
    bool found = false;

    if(msg_id != 0)
    {
        MsgBubble match;   // copy of the updated model bubble, source of the footer text

        for(MsgTabEntry &entry : msg_tab_entries)
        {
            for(MsgBubble &b : entry.bubbles)
            {
                if(b.type == MsgBubbleType::Outgoing && b.msg_id == msg_id)
                {
                    b.status = status;
                    match = b;
                    found = true;
                }
            }
        }

        for(auto &p : persisted_msgs)
        {
            if(p.second.type == MsgBubbleType::Outgoing && p.second.msg_id == msg_id)
                p.second.status = status;
        }

        if(found && msg_list != NULL)
        {
            String footer = msg_footer_text(match);

            uint32_t cnt = lv_obj_get_child_cnt(msg_list);
            for(uint32_t i = 0; i < cnt; ++i)
            {
                lv_obj_t *wrapper = lv_obj_get_child(msg_list, i);
                if(wrapper == NULL || (uintptr_t)lv_obj_get_user_data(wrapper) != (uintptr_t)msg_id)
                    continue;

                lv_obj_t *bubble_obj = lv_obj_get_child(wrapper, 0);
                lv_obj_t *footer_row = (bubble_obj != NULL) ? lv_obj_get_child(bubble_obj, -1) : NULL;
                // the footer row exists only for bubbles with a timestamp; without
                // it the last child of bubble_obj is the body label
                if(footer_row == NULL || lv_obj_check_type(footer_row, &lv_label_class))
                    continue;

                lv_obj_t *time_label = lv_obj_get_child(footer_row, 0);
                if(time_label != NULL && lv_obj_check_type(time_label, &lv_label_class))
                    lv_label_set_text(time_label, footer.c_str());
            }
        }
    }

    Serial.printf("[MSGSTAT];%08X;%u;%d\n", (unsigned)msg_id, (unsigned)status, found ? 1 : 0);
}

void tdeck_reset_msg_tabs(void)
{
    // Clear UI tabs (buttons and displayed bubbles), but preserve persisted messages
    msg_tabs_clear_all();

    // If persisted_msgs is empty, try loading from file (first run after boot)
    if(persisted_msgs.empty())
    {
        load_persisted_messages();
    }

    // Re-populate UI from persisted messages without re-persisting them
    bool prev_loading = loading_messages_from_file;
    loading_messages_from_file = true;
    
    // Use a copy or index-based iteration if persisted_msgs is modified during iteration
    // But here we just read.
    // Add a small delay or yield if there are many messages to prevent WDT trigger
    int count = 0;
    for(const auto &p : persisted_msgs)
    {
        msg_tabs_add_message(p.first, p.second);
        count++;
        if (count % 5 == 0) {
             // Yield to other tasks to prevent watchdog timeout
             vTaskDelay(1);
             // Feed watchdog explicitly if needed, but vTaskDelay usually allows IDLE task to run
        }
    }
    loading_messages_from_file = prev_loading;

    // Select first tab if available
    if(!msg_tab_entries.empty())
        msg_tabs_select_index(0);
    
    // Force a screen refresh to ensure UI is updated
    lv_task_handler();
}

void tdeck_hide_tab_menu(void)
{
    tdeck_set_tab_menu_visible(false);
}

static unsigned long parseTimestamp(String ts) {
    // Format: YYYY.MM.DD HH:MM:SS
    if (ts.length() != 19) return 0;
    struct tm tm = {};
    tm.tm_isdst = 0;
    tm.tm_year = ts.substring(0, 4).toInt() - 1900;
    tm.tm_mon = ts.substring(5, 7).toInt() - 1;
    tm.tm_mday = ts.substring(8, 10).toInt();
    tm.tm_hour = ts.substring(11, 13).toInt();
    tm.tm_min = ts.substring(14, 16).toInt();
    tm.tm_sec = ts.substring(17, 19).toInt();
    return mktime(&tm);
}

unsigned long getLatestMessageTimestamp()
{
    unsigned long max_ts = 0;
    for(const auto &pair : persisted_msgs)
    {
        unsigned long ts = parseTimestamp(pair.second.timestamp);
        if(ts > max_ts) max_ts = ts;
    }
    return max_ts;
}

// MeshCom-5-Topologie Welle 4 (docs/meshcom5-topologie/ 4.6/4.7/4.12): rebaut
// mh_ta/path_ta aus nbr_views, ersetzt showMHeardTDECK()/showPathTDECK() aus
// dem entfallenen mheard_functions.cpp. Aufgerufen aus topoUiChanged()
// (src/topo_ui.cpp), das schon Takt und -- ueber diese Tab-Pruefung hier --
// Sichtbarkeit filtert, bevor es ueberhaupt bis hierher kommt; die Pruefung
// bleibt trotzdem zweite, billige Sicherung fuer jeden anderen Aufrufer.
//
// Reihenfolge aus den lv_tabview_add_tab()-Aufrufen oben in setDisplayLayout():
// t2=0 t5=1 t3=2 t7=3 t6=4 t4=5(MHeard) t8=6(Path) t1=7.
#define TDECK_TAB_MHEARD 5
#define TDECK_TAB_PATH   6

static bool tdeckClockValid()
{
    return mcClockYearValid(meshcom_settings.node_date_year, mcBuildYear(__DATE__));
}

// HH:MM Ortszeit aus einem Alter in Minuten, oder "<age>m" ohne gueltige Uhr.
static void tdeckFormatTimeOrAge(uint16_t age_min, char *out, size_t outlen)
{
    if (!tdeckClockValid())
    {
        snprintf(out, outlen, "%um", (unsigned)age_min);
        return;
    }

    // getUnixClock() liefert die rohe UTC-Epoche (Advisor R7, docs/meshcom5-campaign.md
    // Welle 4); die Anzeige braucht Ortszeit wie eh und je -- showPathTDECK()
    // rechnete denselben utcoff vor convertUNIXtoString() dazu.
    // L2 (Advisor): float->uint32_t bei negativem utcoff ist UB, darum der
    // Umweg ueber int32_t.
    uint32_t local_now = getUnixClock() + (uint32_t)(int32_t)(meshcom_settings.node_utcoff * 3600.0);
    uint32_t age_s = (uint32_t)age_min * 60u;
    uint32_t local_epoch = (local_now > age_s) ? (local_now - age_s) : 0;

    String s = convertUNIXtoString(local_epoch);
    snprintf(out, outlen, "%s", s.substring(11, 16).c_str());
}

// Haengt mit "/" getrennt die Rufzeichen der Eintrittszeilen einer
// NbrRouteView an (frueher mheardPathBuffer1[], eine vorformatierte
// Via-Kette).
static void tdeckAppendVia(const NbrMask &entry, char *out, size_t outlen)
{
    if (outlen == 0)
        return;
    out[0] = 0;
    size_t used = 0;
    for (int i = nbrMaskNext(entry, -1); i >= 0; i = nbrMaskNext(entry, i))
    {
        NbrRowView rv;
        if (!nbrRowGet(nbrMatrix, i, &rv))
            continue;
        int n = snprintf(out + used, outlen - used, used ? "/%s" : "%s", rv.call);
        if (n < 0 || (size_t)n >= outlen - used)
        {
            out[used] = '\0';                // no half call in the Path column
            if (used + 3 < outlen)
                snprintf(out + used, outlen - used, "/+");
            break;
        }
        used += (size_t)n;
    }
}

void tdeck_refresh_mh_view()
{
    if (mh_ta == NULL || tv == NULL || lv_tabview_get_tab_act(tv) != TDECK_TAB_MHEARD)
        return;

    uint16_t now_min = uptimeMin16();

    uint8_t idx[NBR_MAX_ROWS];
    int n = nbrMhRows(nbrMatrix, now_min, NBR_WINDOW_MIN, idx, NBR_MAX_ROWS);
    if (n > NBR_MAX_ROWS)
        n = NBR_MAX_ROWS;

    char buf[24];
    uint16_t row = 0;

    tdeck_tbl_set(mh_ta, row, 0, (char*)"Call");
    tdeck_tbl_set(mh_ta, row, 1, (char*)"Time");
    tdeck_tbl_set(mh_ta, row, 2, (char*)"Typ");
    tdeck_tbl_set(mh_ta, row, 3, (char*)"HW");
    tdeck_tbl_set(mh_ta, row, 4, (char*)"SSI");
    tdeck_tbl_set(mh_ta, row, 5, (char*)"SNR");
    tdeck_tbl_set(mh_ta, row, 6, (char*)"NC");
    row++;

    for (int k = 0; k < n; k++)
    {
        NbrMhView v;
        if (!nbrMhGet(nbrMatrix, idx[k], now_min, &v))
            continue;

        snprintf(buf, sizeof(buf), "%s", v.call);
        tdeck_tbl_set(mh_ta, row, 0, buf);

        tdeckFormatTimeOrAge(v.age_min, buf, sizeof(buf));
        tdeck_tbl_set(mh_ta, row, 1, buf);

        snprintf(buf, sizeof(buf), "%s", nbrPayloadTypeName(v.plt));
        tdeck_tbl_set(mh_ta, row, 2, buf);

        snprintf(buf, sizeof(buf), "%s", nbrHardwareName(v.hw));
        tdeck_tbl_set(mh_ta, row, 3, buf);

        if (v.rssi == NBR_MH_RSSI_UNKNOWN)
            snprintf(buf, sizeof(buf), "   -");
        else
            snprintf(buf, sizeof(buf), "%4d", (int)v.rssi);
        tdeck_tbl_set(mh_ta, row, 4, buf);

        if (v.snr == NBR_SNR_UNKNOWN)
            snprintf(buf, sizeof(buf), "   -");
        else
            snprintf(buf, sizeof(buf), "%4d", (int)v.snr);
        tdeck_tbl_set(mh_ta, row, 5, buf);

        snprintf(buf, sizeof(buf), "%4u", (unsigned)v.ncnt);
        tdeck_tbl_set(mh_ta, row, 6, buf);

        row++;
    }

    // L1 (Advisor): erst jetzt kappen -- lv_table_set_cell_value() erweitert
    // die Tabelle selbst automatisch (lv_table.c), ein vorab auf 1+n
    // gesetzter row_cnt liesse bei uebersprungenen Zeilen (nbrMhGet()==false)
    // stehengebliebene alte Zeilen unten haengen.
    lv_table_set_row_cnt(mh_ta, row);
}

void tdeck_refresh_path_view()
{
    if (path_ta == NULL || tv == NULL || lv_tabview_get_tab_act(tv) != TDECK_TAB_PATH)
        return;

    uint16_t now_min = uptimeMin16();

    char buf[200];   // TD-34: was 64/48, cut long via chains
    char via[160];
    uint16_t row = 0;

    tdeck_tbl_set(path_ta, row, 0, (char*)"Call");
    tdeck_tbl_set(path_ta, row, 1, (char*)"Time");
    tdeck_tbl_set(path_ta, row, 2, (char*)"Path");
    row++;

    int count = nbrRouteCount(nbrMatrix, now_min);

    for (int i = 0; i < count; i++)
    {
        NbrRouteView v;
        if (!nbrRouteGet(nbrMatrix, i, now_min, &v))
            continue;

        snprintf(buf, sizeof(buf), "%s", v.call);
        tdeck_tbl_set(path_ta, row, 0, buf);

        tdeckFormatTimeOrAge(v.age_min, buf, sizeof(buf));
        tdeck_tbl_set(path_ta, row, 1, buf);

        tdeckAppendVia(v.entry, via, sizeof(via));
        snprintf(buf, sizeof(buf), "%u%s/%s", (unsigned)v.hops, v.gw ? "G" : "", via);
        // TD-34: path column wraps (no TEXT_CROP), the row grows; set_cell_value recomputes the height
        lv_table_set_cell_value(path_ta, row, 2, buf);

        row++;
    }

    // L1 (Advisor): siehe tdeck_refresh_mh_view().
    lv_table_set_row_cnt(path_ta, row);
}
