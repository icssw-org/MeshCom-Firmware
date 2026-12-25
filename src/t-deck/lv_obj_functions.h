/**
 * @file        lv_obj_functions.h
 * @brief       object functions for lvgl
 * @author      Ing. Jakob Gurnhofer (OE3GJC)
 * @author      Ing. Kurt Baumann (OE1KBC)
 * @license     MIT
 * @copyright   Copyright (c) 2025 ICSSW.org
 * @date        2025-03-24
 */

#ifndef _LV_OBJ_FUNCTIONS_H_
#define _LV_OBJ_FUNCTIONS_H_

#include <Arduino.h>
#include <aprs_structures.h>
#include <lvgl.h>

void setDisplayLayout(lv_obj_t *parent);
void lv_msgbox(char* hinweis, char* mtext);
void add_map_point(String callsign, double u_dlat, double u_dlon, bool bHome);
void add_pos_point(String callsign, double u_dlat, char lat_c, double u_dlon, char lon_c);

void set_map(int iMap);
void init_map();
void refresh_map(int iMap);
void tdeck_map_zoom(int dir);
void tdeck_map_pan(int dxPx, int dyPx);
void tdeck_map_recenter();
bool tdeck_map_user_panned();

void tdeck_add_pos_point(String callsign, double u_dlat, char lat_c, double u_dlon, char lon_c);
void tdeck_add_to_pos_view(String callsign, double u_dlat, char lat_c, double u_dlon, char lon_c, int alt);

void tft_on();
void tft_off();

String getMap(int iMap) ;
int getMapID(String strMap);
String getMapDropbox();
int getMapDropboxID(String strMap);

void tdeck_refresh_SET_view();
void tdeck_refresh_track_view();
void tdeck_send_track_view();

// MeshCom-5-Topologie Welle 4 (docs/meshcom5-topologie/ 4.6/4.7/4.12): rebuilds
// mh_ta/path_ta from nbr_views if that tab is the one currently shown, called
// from topoUiChanged() (src/topo_ui.cpp). Cheap no-op otherwise -- neither
// table exists until setDisplayLayout() has run.
void tdeck_refresh_mh_view();
void tdeck_refresh_path_view();
void tdeck_add_MSG(aprsMessage aprsmsg, bool bWithAudio);
void tdeck_add_MSG(String callsign, String path, String message, bool bWithAudio);
void tdeck_reset_msg_tabs();
void tdeck_add_system_message(const char *text);
void tdeck_dm_callsign_set_explicit(const char *text);
void tdeck_dm_callsign_prefill(void);
void tdeck_msg_bad_dest(void);   // "Invalid call" below the message field
// TD-11: send/delivery status of an own message (own_msg_id[][4]: 1 heard, 2 ACK,
// 3 failed, 4 held) -> glyph on the bubble footer; prints [MSGSTAT];<id>;<status>;<found>
void tdeck_set_msg_status(uint32_t msg_id, uint8_t status);

void tdeck_hide_tab_menu();
void tdeck_show_tab_menu();
void tdeck_toggle_tab_menu();
bool tdeck_tab_menu_is_visible();

void tdeck_show_pos_tab();

void loadPosPersistence();

#endif // _LV_OBJ_FUNCTIONS_H_