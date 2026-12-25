/**
 * @file        event_functions.cpp
 * @brief       functions for handling events
 * @author      Ing. Jakob Gurnhofer (OE3GJC)
 * @author      Ing. Kurt Baumann (OE1KBC)
 * @author      Ralph Weich (DD5RW)
 * @license     MIT
 * @copyright   Copyright (c) 2025 ICSSW.org
 * @date       2025-12-03
 */

#include <configuration.h>
#include "scan_num.h"
#include "uptime_min.h"   // wrap-safe 16-bit uptime minutes (NBR stamps)
#include "node_position.h"   // nodeSignedLat/Lon: own position as signed degrees (#1279)
#include <debugconf.h>
#include "event_functions.h"
#include "tdeck_extern.h"
#include "tdeck_helpers.h"   // tdeck_sd_bus_take/give (LIVE-FU-03)
#include "msg_input_budget.h"   // TD-25
#include "lv_obj_functions.h"
#include "lv_obj_functions_extern.h"
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <command_functions.h>
#include <esp32/esp32_flash.h>
#include <lora_setchip.h>
#include <SD.h>
#include "num_parse.h"   // LIVE-HAZ-01: checked parsing of UI text fields
#include "nbr_matrix.h"   // nbrReset(), nbrMatrix -- btn_event_handler_clear_mheards()

#include <Arduino.h>
#include <AceButton.h>
using namespace ace_button;
#include <TFT_eSPI.h>
#include <lvgl.h>
#include <WiFi.h>
#include <esp32/esp32_audio.h>
#include <esp32/esp32_main.h>   // TD-30: esp32SetWifiEnabled

extern TFT_eSPI tft;

#include <udp_functions.h>
#include <Preferences.h>

#include <gps_functions.h>

#ifdef GPS_L76K
#include "gps_l76k.h"
#endif 


// LIVE-HAZ-01 D6: the setup text fields are user input. Parse into a temporary and
// write the setting only on success; a rejected field leaves the setting unchanged.
static bool tdeckFieldInt(const char *txt, int32_t lo, int32_t hi, int32_t *out)
{
    const char *p = txt;
    size_t n = strlen(txt);
    mcTrimSpan(&p, &n);
    return mcParseInt(p, n, lo, hi, out);
}

static bool tdeckFieldDec3(const char *txt, int32_t lo_milli, int32_t hi_milli, int32_t *milli)
{
    const char *p = txt;
    size_t n = strlen(txt);
    mcTrimSpan(&p, &n);
    return mcParseDec3(p, n, lo_milli, hi_milli, milli);
}

// Coordinates keep full precision (mcParseDec3 stops at 3 decimals): count-checked sscanf, range-checked.
static bool tdeckFieldCoord(const char *txt, double lim, double *out)
{
    double v = 0.0;
    if(scanNum(txt, &v) != 1 || !(v >= -lim && v <= lim))
        return false;
    *out = v;
    return true;
}

/**
 * handler for APRS setup
 */
void btn_event_handler_aprs(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    switch (code)
    {
        default:
            break;
        case LV_EVENT_VALUE_CHANGED:
            char buf[50];

            lv_dropdown_get_selected_str(dropdown_aprs, buf, 20);

            if (DO_DEBUG)
                Serial.printf("DROPDOWN_APRS:%s\n", buf);

            meshcom_settings.node_symid = '/';

            // Runner\nCar\nCycle\nBike\nWX\nPhone\nBulli\nHouse\nNode");

            if (strcmp(buf, "Runner") == 0)
                meshcom_settings.node_symcd = '[';
            else
            if (strcmp(buf, "Car") == 0)
                meshcom_settings.node_symcd = '>';
            else
            if (strcmp(buf, "Cycle") == 0)
                meshcom_settings.node_symcd = '<';
            else
            if (strcmp(buf, "Bike") == 0)
                meshcom_settings.node_symcd = 'b';
            else
            if (strcmp(buf, "WX") == 0)
                meshcom_settings.node_symcd = '_';
            else
            if (strcmp(buf, "Phone") == 0)
                meshcom_settings.node_symcd = '$';
            else
            if (strcmp(buf, "Bulli") == 0)
                meshcom_settings.node_symcd = 'V';
            else
            if (strcmp(buf, "House") == 0)
                meshcom_settings.node_symcd = '-';
            else
            if (strcmp(buf, "Node") == 0)
                meshcom_settings.node_symcd = 'n';
            else
                meshcom_settings.node_symcd = '&';

            lv_dropdown_close(dropdown_aprs);

            save_settings();
            
            break;
    
        case LV_EVENT_CLICKED:
            int isel = 0;

            // Runner\nCar\nCycle\nBike\nWX\nPhone\nBulli\nHouse\nNode");

            switch (meshcom_settings.node_symcd)
            {
                case '[':
                    isel = 0;
                    break;
                case '(':
                    isel = 1;
                    break;
                case '<':
                    isel = 2;
                    break;
                case 'b':
                    isel = 3;
                    break;
                case '_':
                    isel = 4;
                    break;
                case '$':
                    isel = 5;
                    break;
                case 'V':
                    isel = 6;
                    break;
                case '-':
                    isel = 7;
                    break;
                case 'n':
                    isel = 8;
                    break;
                default:
                    break;
            }

            lv_dropdown_set_selected(dropdown_aprs, isel);

            lv_dropdown_open(dropdown_aprs);
            break;
    }
}


/**
 * handler for kbl sync switch
 */
void btn_event_handler_kbl_sync_sw(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);
    lv_obj_t * obj = lv_event_get_target(e);

    if(code == LV_EVENT_VALUE_CHANGED) {
        meshcom_settings.node_kbl_sync = lv_obj_has_state(obj, LV_STATE_CHECKED);
        save_settings();
        
        // Apply immediately if display is on
        if(current_brightness_level > 0 && !meshcom_settings.node_keyboardlock) {
            if(meshcom_settings.node_kbl_sync) {
                setKeyboardBacklight(current_brightness_level); // Or just ON? User said "an bzw aus"
            } else {
                setKeyboardBacklight(0);
            }
        }
    }
}

/**
 * handler for mapselect dropdown
 */
void btn_event_handler_dropdown_mapselect(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_VALUE_CHANGED)
    {
        char buf[50];

        lv_dropdown_get_selected_str(dropdown_mapselect, buf, 20);

        if(DO_DEBUG)
            Serial.printf("DROPDOWN_MAPSELECT:%s\n", buf);

        meshcom_settings.node_map = getMapID(buf);

        if(DO_DEBUG)
            Serial.printf("node_mapselect:%i\n", meshcom_settings.node_map);

        if(meshcom_settings.node_map < 0)
        {
            meshcom_settings.node_map = 0;
        }

        set_map(meshcom_settings.node_map);
        save_settings();

        lv_dropdown_close(dropdown_mapselect);
    }
    else
    if(code == LV_EVENT_CLICKED)
    {
        int isel = 0;

        String strMap = getMap(meshcom_settings.node_map);

        isel = getMapDropboxID(strMap);

        if(DO_DEBUG)
            Serial.printf("node_map:%i strMap:%s isel:%i\n", meshcom_settings.node_map, strMap.c_str(), isel);

        lv_dropdown_set_selected(dropdown_mapselect, isel);

        lv_dropdown_open(dropdown_mapselect);
    }
}

/**
 * handler for country dropdown
 */
void btn_event_handler_dropdown_country(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_VALUE_CHANGED)
    {
        char buf[50];

        lv_dropdown_get_selected_str(dropdown_country, buf, 20);

        if(DO_DEBUG)
            Serial.printf("DROPDOWN_COUNTRY:%s\n", buf);

        meshcom_settings.node_country = getCountryID(buf);

        if(DO_DEBUG)
            Serial.printf("node_country:%i\n", meshcom_settings.node_country);

        if(meshcom_settings.node_country < 0)
        {
            meshcom_settings.node_country = 0;
        }

        lv_dropdown_close(dropdown_country);

    }
    else
    if(code == LV_EVENT_CLICKED)
    {
        int isel = 0;

        String node_strCountry = getCountry(meshcom_settings.node_country);

        isel = getCountryID(node_strCountry);

        if(DO_DEBUG)
            Serial.printf("node_country:%i strCountry:%s isel:%i\n", meshcom_settings.node_country, node_strCountry.c_str(), isel);

        lv_dropdown_set_selected(dropdown_country, isel);

        lv_dropdown_open(dropdown_country);
    }
}

/**
 * TD-32: WLAN on/off for the setup checkbox AND the header icon (one sequence)
 */
void tdeck_wifi_set(bool wifi_want)
{
    if (wifi_want)
    {
        // turn webserver on and AP off
        commandAction((char*)"--wifiap off", false);
        commandAction((char*)"--webserver on", false);
    }
    else
    {
        // turn webserver and AP off (makes no sense without wifi)
        commandAction((char*)"--webserver off", false);
        commandAction((char*)"--gateway off", false);
        commandAction((char*)"--wifiap off", false);
    }
    // TD-30: store + start/stop through the one shared function (console, icon, checkbox)
    esp32SetWifiEnabled(wifi_want);
    save_settings();
    tdeck_update_header_wifi();
}

/**
 * handler for setup buttons
 */
void btn_event_handler_setup_btn(lv_event_t * e)
{
    // WIFI (overall enable/disable)
    if (lv_event_get_target(e) == btn_wifi)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_wifi pressed");

        tdeck_wifi_set(lv_obj_has_state(btn_wifi, LV_STATE_CHECKED));

        tdeck_refresh_SET_view();

        return;
    }
    else if (lv_event_get_target(e) == btn_gps)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_gps pressed");

        // GPSON
        if (lv_obj_has_state(btn_gps, LV_STATE_CHECKED))
        {
            commandAction((char*)"--gps on", false);
        }
        else
        {
            commandAction((char*)"--gps off", false);
        }

        return;
    }
    else if (lv_event_get_target(e) == btn_soundon)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_soundon pressed");

        // MUTE
        // HL-03: der Schalter rief nur audio_set_mute() und liess
        // meshcom_settings.node_mute unberuehrt -- gespeichert wurde also der
        // ALTE Wert, und nach dem naechsten Reset stand der Ton wieder wie
        // vorher. Ueber commandAction() geht er jetzt denselben Weg wie
        // "--mute on/off" und wie alle anderen Schalter dieser Seite; Zustand
        // und Persistenz koennen nicht mehr auseinanderlaufen.
        // Knopf ist "Sound on": gedrueckt == Ton an == nicht stumm.
        // commandAction() speichert selbst (wie bei --track/--gps), deshalb
        // kein zweites save_settings() mehr.
        if (lv_obj_has_state(btn_soundon, LV_STATE_CHECKED))
            commandAction((char*)"--mute off", false);
        else
            commandAction((char*)"--mute on", false);

        return;
    }
    else if (lv_event_get_target(e) == btn_track)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_track pressed");

        // TRACKON
        if (lv_obj_has_state(btn_track, LV_STATE_CHECKED))
        {
            commandAction((char*)"--gps on", false);
            commandAction((char*)"--track on", false);
        }
        else
        {
            commandAction((char*)"--track off", false);
        }

        return;
    }
    else if (lv_event_get_target(e) == btn_wifiap)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_wifiap pressed");

        if (!meshcom_settings.node_wifion)
        {
            Serial.println("[TDECK]...WIFI disabled - no AP possible!");
            commandAction((char*)"--wifiap off", false);
            return;
        }

        if (lv_obj_has_state(btn_wifiap, LV_STATE_CHECKED))
        {
            commandAction((char*)"--wifiap on", false);
        }
        else
        {
            commandAction((char*)"--wifiap off", false);
        }

        return;

    }
    else if (lv_event_get_target(e) == btn_webserver)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_webserver pressed");

        if (lv_obj_has_state(btn_webserver, LV_STATE_CHECKED))
        {
            commandAction((char*)"--webserver on", false);
        }
        else
        {
            commandAction((char*)"--webserver off", false);
        }

        return;
    }
    else if (lv_event_get_target(e) == btn_mesh)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_mesh pressed");

        if (lv_obj_has_state(btn_mesh, LV_STATE_CHECKED))
        {
            commandAction((char*)"--mesh on", false);
        }
        else
        {
            commandAction((char*)"--mesh off", false);
        }

        return;
    }
    else if (lv_event_get_target(e) == btn_noallmsg)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_noallmsg pressed");

        if (lv_obj_has_state(btn_noallmsg, LV_STATE_CHECKED))
        {
            commandAction((char*)"--nomsgall on", false);
        }
        else
        {
            commandAction((char*)"--nomsgall off", false);
        }

        return;
    }
    else if (lv_event_get_target(e) == btn_persist_to_flash)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_persist_to_flash pressed");

        meshcom_settings.node_persist_to_flash = lv_obj_has_state(btn_persist_to_flash, LV_STATE_CHECKED);
        save_settings();

        return;
    }
    else if (lv_event_get_target(e) == btn_persist_to_SD)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_persist_to_SD pressed");

        meshcom_settings.node_persist_to_sd = lv_obj_has_state(btn_persist_to_SD, LV_STATE_CHECKED);
        save_settings();

        loadPosPersistence();
        
        return;
    }
    else if (lv_event_get_target(e) == btn_persist_immediate)
    {
        if (bDEBUG)
            Serial.println("[TDECK]...btn_event_handler - btn_persist_immediate pressed");

        meshcom_settings.node_immediate_save = lv_obj_has_state(btn_persist_immediate, LV_STATE_CHECKED);
        save_settings();

        return;
    }
    else
        Serial.println("[TDECK]...btn_event_handler - button not found!");
}


/**
 *  handler for clearing nodes
 */
void btn_event_handler_clear_nodes(lv_event_t * e)
{

}

/**
 *  handler for clearing messages
 */
void btn_event_handler_clear_messages(lv_event_t * e)
{

}

/**
 * handler for clearing MHeard/path/topology state (MeshCom-5-Topologie
 * Welle 4, docs/meshcom5-topologie/ 4.12): resets the in-RAM topology the
 * same way the console's "--nbrreset" does, and drops the SD backup so a
 * reboot right after does not just reload what was just cleared.
 */
void btn_event_handler_clear_mheards(lv_event_t * e)
{
    uint16_t now_min = uptimeMin16();
    nbrReset(nbrMatrix, now_min);

    // LIVE-FU-03: SD shares SPI2 with the TFT; LVGL event context, lock not held.
    if (tdeck_sd_bus_take("remove /topo.dat"))
    {
        if (SD.exists("/topo.dat"))
            SD.remove("/topo.dat");
        tdeck_sd_bus_give();
    }
}

/**
 * handler for rebooting
 */
void btn_event_handler_reboot(lv_event_t * e)
{
    commandAction((char*)"--reboot", false);
}

/**
 * handler for saving setup
 */
void btn_event_handler_setup(lv_event_t * e)
{
    String strVar;
    char cCmd[100];

    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_CLICKED)
    {
        // CALL
        char cNewCall[10] = {0};
        strVar = lv_textarea_get_text(setup_callsign);
        strVar.toUpperCase();
        snprintf(cNewCall, sizeof(cNewCall), "%s", strVar.c_str());
        if(memcmp(cNewCall, meshcom_settings.node_call, 10) != 0)
        {
            if (bDEBUG)
                Serial.printf("[TDECK]...changing call from '%s' to '%s'\n", meshcom_settings.node_call, cNewCall);
            snprintf(cCmd, sizeof(cCmd), "--setcall %s", cNewCall);
            commandAction(cCmd, false);
        }

        // GPS-11: position before the save, for gpsPosFilterManualSet()
        double oldLat = meshcom_settings.node_lat, oldLon = meshcom_settings.node_lon;
        char oldLatC = meshcom_settings.node_lat_c, oldLonC = meshcom_settings.node_lon_c;

        // LAT
        strVar = lv_textarea_get_text(setup_lat);
        char cNew[15] = {0};
        snprintf(cNew, sizeof(cNew), "%s", strVar.c_str());
        {
            double dNew;
            if(tdeckFieldCoord(cNew, 90.0, &dNew))
                meshcom_settings.node_lat = dNew;
        }

        strVar = lv_textarea_get_text(setup_lat_c);
        meshcom_settings.node_lat_c = strVar.charAt(0);

        // LON
        strVar = lv_textarea_get_text(setup_lon);
        snprintf(cNew, sizeof(cNew), "%s", strVar.c_str());
        {
            double dNew;
            if(tdeckFieldCoord(cNew, 180.0, &dNew))
                meshcom_settings.node_lon = dNew;
        }

        strVar = lv_textarea_get_text(setup_lon_c);
        meshcom_settings.node_lon_c = strVar.charAt(0);
        gpsPosFilterManualSet(oldLat, oldLatC, oldLon, oldLonC);   // GPS-11: resets only on a change

        // ALT
        strVar = lv_textarea_get_text(setup_alt);
        snprintf(cNew, sizeof(cNew), "%s", strVar.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -1000, 40000, &iNew) && (int)iNew != meshcom_settings.node_alt)
                nodeSetAlt((int)iNew);   // unchanged on Save: no reseed, no re-anchor   // ALT-QNH wave 6: typed altitude, seeds + relatches
        }

        // UTC
        String strNewUtc = lv_textarea_get_text(setup_utc);
        snprintf(cNew, sizeof(cNew), "%s", strNewUtc.c_str());
        {
            float fNewUtc = meshcom_settings.node_utcoff;
            int32_t utcMilli;
            if(tdeckFieldDec3(cNew, -12000, 14000, &utcMilli))
                fNewUtc = (float)utcMilli / 1000.0f;

            // TZ-01 D1: a manually changed offset wins over a TZ rule. Only a real
            // change clears node_tz: with a rule set, node_utcoff is the derived
            // value the field was filled with, so saving the page unchanged keeps it.
            if (meshcom_settings.node_tz[0] != '\0' && (fNewUtc > meshcom_settings.node_utcoff + 0.001f || fNewUtc < meshcom_settings.node_utcoff - 0.001f))
                meshcom_settings.node_tz[0] = '\0';

            meshcom_settings.node_utcoff = fNewUtc;
        }

        // START TONE
        strVar = lv_textarea_get_text(setup_stone);
        if (strncmp(meshcom_settings.node_audio_start, strVar.c_str(), sizeof(meshcom_settings.node_audio_start)) != 0)
        {
            snprintf(meshcom_settings.node_audio_start, sizeof(meshcom_settings.node_audio_start), "%s", strVar.c_str());
        }

        // MESSAGE TONE
        strVar = lv_textarea_get_text(setup_mtone);
        if (strncmp(meshcom_settings.node_audio_msg, strVar.c_str(), sizeof(meshcom_settings.node_audio_msg)) != 0)
        {
            snprintf(meshcom_settings.node_audio_msg, sizeof(meshcom_settings.node_audio_msg), "%s", strVar.c_str());
        }

        // NAME
        strVar = lv_textarea_get_text(setup_name);
        char cNewName[20] = {0};
        snprintf(cNewName, sizeof(cNewName), "%s", strVar.c_str());
        if (memcmp(cNewName, meshcom_settings.node_name, sizeof(cNewName)) != 0)
        {
            if (bDEBUG)
                Serial.printf("[TDECK]...changing name from '%s' to '%s'\n", meshcom_settings.node_name, cNewName);
            snprintf(cCmd, sizeof(cCmd), "--setname %s", cNewName);
            commandAction(cCmd, false);
        }

        // Comment
        strVar = lv_textarea_get_text(setup_comment);
        char cNewComment[40] = {0};
        snprintf(cNewComment, sizeof(cNewComment), "%s", strVar.c_str());
        if (memcmp(cNewComment, meshcom_settings.node_atxt, sizeof(cNewComment)) != 0)
        {
            if (bDEBUG)
                Serial.printf("[TDECK]...changing comment from '%s' to '%s'\n", meshcom_settings.node_atxt, cNewComment);
            snprintf(cCmd, sizeof(cCmd), "--atxt %s", cNewComment);
            commandAction(cCmd, false);
        }

        // Wifi SSID
        strVar = lv_textarea_get_text(setup_wifissid);
        char cNewSSID[33] = {0};
        snprintf(cNewSSID, sizeof(cNewSSID), "%s", strVar.c_str());
        if (memcmp(cNewSSID, meshcom_settings.node_ssid, sizeof(cNewSSID)) != 0)
        {
            if (bDEBUG)
                Serial.printf("[TDECK]...changing SSID from '%s' to '%s'\n", meshcom_settings.node_ssid, cNewSSID);
            snprintf(cCmd, sizeof(cCmd), "--setssid %s", cNewSSID);
            commandAction(cCmd, false);
        }

        // Wifi Password
        strVar = lv_textarea_get_text(setup_wifipassword);
        char cNewPassword[64] = {0};
        snprintf(cNewPassword, sizeof(cNewPassword), "%s", strVar.c_str());
        if (memcmp(cNewPassword, meshcom_settings.node_passwd, sizeof(cNewPassword)) != 0)
        {
            // nicht ändern wenn das Musterpasswort nicht geändert wurde
            if (strcmp(cNewPassword, (char*)"**********") != 0)
            {
                if (bDEBUG)
                    Serial.println("[TDECK]...changing Wifi password");
                snprintf(cCmd, sizeof(cCmd), "--setpwd %s", cNewPassword);
                commandAction(cCmd, false);
            }
        }


        // GRC
        String strNewGrc = lv_textarea_get_text(setup_grc0);

        snprintf(cNew, sizeof(cNew), "%s", strNewGrc.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -2147483647, 2147483647, &iNew))
                meshcom_settings.node_gcb[0] = iNew;   // out of range -> 0 below
        }
        if(meshcom_settings.node_gcb[0] < 0 || meshcom_settings.node_gcb[0] > 99999)
            meshcom_settings.node_gcb[0]=0;

        strNewGrc = lv_textarea_get_text(setup_grc1);
        snprintf(cNew, sizeof(cNew), "%s", strNewGrc.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -2147483647, 2147483647, &iNew))
                meshcom_settings.node_gcb[1] = iNew;   // out of range -> 0 below
        }
        if (meshcom_settings.node_gcb[1] < 0 || meshcom_settings.node_gcb[1] > 99999)
            meshcom_settings.node_gcb[1]=0;

        strNewGrc = lv_textarea_get_text(setup_grc2);
        snprintf(cNew, sizeof(cNew), "%s", strNewGrc.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -2147483647, 2147483647, &iNew))
                meshcom_settings.node_gcb[2] = iNew;   // out of range -> 0 below
        }
        if(meshcom_settings.node_gcb[2] < 0 || meshcom_settings.node_gcb[2] > 99999)
            meshcom_settings.node_gcb[2]=0;

        strNewGrc = lv_textarea_get_text(setup_grc3);
        snprintf(cNew, sizeof(cNew), "%s", strNewGrc.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -2147483647, 2147483647, &iNew))
                meshcom_settings.node_gcb[3] = iNew;   // out of range -> 0 below
        }
        if(meshcom_settings.node_gcb[3] < 0 || meshcom_settings.node_gcb[3] > 99999)
            meshcom_settings.node_gcb[3]=0;

        strNewGrc = lv_textarea_get_text(setup_grc4);
        snprintf(cNew, sizeof(cNew), "%s", strNewGrc.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -2147483647, 2147483647, &iNew))
                meshcom_settings.node_gcb[4] = iNew;   // out of range -> 0 below
        }
        if(meshcom_settings.node_gcb[4] < 0 || meshcom_settings.node_gcb[4] > 99999)
            meshcom_settings.node_gcb[4]=0;

        strNewGrc = lv_textarea_get_text(setup_grc5);
        snprintf(cNew, sizeof(cNew), "%s", strNewGrc.c_str());
        {
            int32_t iNew;
            if(tdeckFieldInt(cNew, -2147483647, 2147483647, &iNew))
                meshcom_settings.node_gcb[5] = iNew;   // out of range -> 0 below
        }
        if(meshcom_settings.node_gcb[5] < 0 || meshcom_settings.node_gcb[5] > 99999)
            meshcom_settings.node_gcb[5]=0;

        // TX POWER
        strVar = lv_textarea_get_text(setup_txpower);
        snprintf(cNew, sizeof(cNew), "%s", strVar.c_str());
        int32_t iNewPower;
        // same range as the console setter (--txpower); a rejected field leaves node_power unchanged
        if(tdeckFieldInt(cNew, TX_POWER_MIN, TX_POWER_MAX, &iNewPower) && iNewPower != meshcom_settings.node_power)
        {
             meshcom_settings.node_power = iNewPower;
        }

        save_settings();

        tdeck_refresh_SET_view();

        // TD-12: an animated switch here can be stalled mid-way by a second
        // press landing on a focusable widget while the scroll animation is
        // running -- SCROLL_ON_FOCUS deletes the running animation and the
        // replacement scroll is zeroed by LV_DIR_NONE on the tabview content.
        // An immediate jump leaves no window for that.
        lv_tabview_set_act(tv, 0, LV_ANIM_OFF);
    }
    else
        if(code == LV_EVENT_VALUE_CHANGED)
        {
            Serial.println("Setup Toggled");
        }
}

/**
 * handler for pressing send
 */
void btn_event_handler_send(lv_event_t * e)
{
    char message_text[200] = {0};   // ":{CALL}" + text

    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_CLICKED)
    {
        if(bDisplayCont)
            Serial.println("Clicked");
            
        Serial.println(lv_textarea_get_text(text_input));

        String strText = lv_textarea_get_text(text_input);
        String strDMText = lv_textarea_get_text(dm_callsign);

        // TD-25: clamp the text part on a code-point boundary to the byte budget
        size_t keep = msg_input_clamp(strText.c_str(), strText.length(), msg_input_budget(strDMText.c_str()));
        strText = strText.substring(0, keep);

        if (strDMText.length() > 0)
            snprintf(message_text, sizeof(message_text), ":{%s}%s", strDMText.c_str(), strText.c_str());
        else
            snprintf(message_text, sizeof(message_text), ":%s", strText.c_str());

        int iml = strlen(message_text);

        // BP-01: origin GUI -- a QRS/QRT/QTA/QRV lands in the on-screen
        // message list (addMessage()), the same place a received text goes.
        setMsgOrigin(ORIGIN_GUI);
        int bp_rc = sendMessage(message_text, iml);
        setMsgOrigin(ORIGIN_NONE);

        // BP-07/BP-09 interaction: a refusal writes its "QRT/QTA NOT SENT"
        // receipt as a system bubble on the message tab (tdeck_add_system_message()
        // -> msg_focus_and_alert(false), which never switches tabs on its own --
        // see lv_obj_functions.cpp). So the tab switch below must stay
        // unconditional, or a refused send is silently invisible to the
        // operator. Only the typed-text clear is gated on BP_SEND_OK: on
        // REFUSED/DROPPED/INVALID the text stays in the field so the operator
        // can resend after the QRV instead of retyping. The DM callsign field
        // is left alone either way -- it names the target, not the attempt,
        // and the operator may want to keep sending to the same station.
        if(bp_rc == BP_SEND_OK)
        {
            lv_textarea_set_text(text_input, "");
        }

        // TD-12: same rationale as the Save Setting handler above -- an
        // animated switch can be stalled mid-way by a second press on a
        // focusable widget (SCROLL_ON_FOCUS kills the running scroll
        // animation, LV_DIR_NONE zeroes the replacement), so jump instead
        // of animating. SCROLL_END still fires synchronously inside
        // lv_obj_scroll_by, so tabview_event_cb and the msg_controls
        // hide/show logic behave exactly as before.
        lv_tabview_set_act(tv, 0, LV_ANIM_OFF);
    }
    else if(code == LV_EVENT_VALUE_CHANGED)
    {
        Serial.println("Toggled");
    }
}


/**
 * handling of trackball presses
 */
void handleTrackballPressEvent(AceButton*, uint8_t eventType, uint8_t)
{
    switch (eventType)
    {
        case AceButton::kEventClicked:
            clicked = true;
            break;
        case AceButton::kEventLongPressed:
        #if TFT_BL !=  TDECK_BL_PIN
            #error "Not using the already configured T-Deck file, please remove <Arduino/libraries/TFT_eSPI> and replace with <lib/TFT_eSPI>, please do not click the upgrade library button when opening sketches in ArduinoIDE versions 2.0 and above, otherwise the original configuration file will be replaced !!!"
        #endif
            break;
    }
}

/**
 * TODO
 */
void tv_event_cb(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    //Serial.printf("text input selected:%i\n", code);

    if(code == LV_EVENT_PRESSING)
    {
        //Serial.printf("Pressed:%i\n", lv_tabview_get_tab_act(tv));
        // Setup
        if(lv_tabview_get_tab_act(tv) == 1)
        {
            bInputSelected = true;
        }
    }
}

/**
 * TODO
 */
void btn_event_handler_clear(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_CLICKED)
    {
        if(bDisplayCont)
            Serial.println("clear Clicked");

        lv_textarea_set_text(text_input, (char*)"");
        tdeck_dm_callsign_set_explicit("");

        lv_group_focus_obj(text_input);
    }
}

/**
 * Handler for changing input
 */
void btn_event_handler_up(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_CLICKED)
    {
        if(bDisplayCont)
            Serial.println("up Clicked");

        iKeyBoardType++;
        if(iKeyBoardType>4)
            iKeyBoardType=1;
        
        if(iKeyBoardType == 1)
        {
            lv_label_set_text(btnlabelup, "abc");
        }
        else
        if(iKeyBoardType == 2)
        {
            lv_label_set_text(btnlabelup, "ABC");
        }
        else
        if(iKeyBoardType == 3)
        {
            lv_label_set_text(btnlabelup, "123");
        }
        else
        if(iKeyBoardType == 4)
        {
            lv_label_set_text(btnlabelup, "sym");
        }

        lv_group_focus_obj(text_input);
    }
}

/**
 * Handler for sending position
 */
void btn_event_handler_sendpos(lv_event_t * e)
{
    lv_event_code_t code = lv_event_get_code(e);

    if(code == LV_EVENT_CLICKED)
    {
        if(bDisplayCont)
            Serial.println("sendpos Clicked");

        if(bDisplayTrack)
            commandAction((char*)"--sendtrack", false);
        else
            commandAction((char*)"--sendpos", false);
    }
}

/**
 * Handler for sending position
 */
void btn_event_handler_zoomin(lv_event_t * e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        tdeck_map_zoom(1);
    }
}

/**
 * Handler for sending position
 */
void btn_event_handler_zoomout(lv_event_t * e)
{
    if (lv_event_get_code(e) == LV_EVENT_CLICKED)
    {
        tdeck_map_zoom(-1);
    }
}

/**
 * event handler for tabview changes
 */
void tabview_event_cb(lv_event_t * e)
{
    if(lv_event_get_code(e) == LV_EVENT_VALUE_CHANGED) {
        // TD-14: the tab button matrix carries LV_OBJ_FLAG_EVENT_BUBBLE
        // (lv_tabview.c:233), so its own VALUE_CHANGED bubbles up to `tv`
        // and this callback fires a second time for the same tab switch --
        // once with target == tv (from cont_scroll_end_event_cb) and once
        // with target == the btnmatrix. Keep only the first.
        if (lv_event_get_target(e) != lv_event_get_current_target(e))
            return;

        int tab_idx = lv_tabview_get_tab_act(tv);
        // TD-38: leaving the map tab flushes the debounced zoom/centre write.
        static int s_prev_tab = -1;
        if (s_prev_tab == 3 && tab_idx != 3)
            sdmap_view_tick(millis(), true);
        s_prev_tab = tab_idx;

        switch (tab_idx)
        {
            case 0: // MSG
                break;
            case 1: // SND
                tdeck_dm_callsign_prefill();
                lv_group_focus_obj(text_input);
                break;
            case 2: // POS
                break;
                        case 3: // MAP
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

                // TD-14: hide the tab bar before composing so the single
                // remaining rebuild already measures the bar-collapsed
                // viewport (sdmap_refresh calls lv_obj_update_layout itself,
                // which applies the pending hide). The generic call at the
                // end of this callback still runs but is then a no-op.
                tdeck_hide_tab_menu();

                // TD-07: do not yank the view back to the own position on tab
                // switch while the user has panned -- see tdeck_map_pan(). The
                // own-position marker still gets repositioned either way (it
                // must not fight the pan, but it must not go stale either);
                // refresh_map() only moves marker widgets against whatever
                // origin the last sdmap_refresh() set, it does not redraw tiles.
                if (!tdeck_map_user_panned())
                {
                    // TD-38: own position (GPS fix, node position), else the saved
                    // view centre (never stored as own position); with none the
                    // map shows its empty label (sdmap_refresh refuses 0/0).
                    double cLat = sdmap_lastKnownLat, cLon = sdmap_lastKnownLon;
                    sdmap_centre_or_saved(&cLat, &cLon);
                    sdmap_refresh(map_ta, cLat, cLon, "tab");
                }
                refresh_map(meshcom_settings.node_map);

                break;
            case 4: // GPS
                tdeck_refresh_track_view();
                break;
            case 5: // MHD
                // R4 (Advisor): topoUiChanged() only rebuilds a table while
                // its tab is already active, so without this the MHeard tab
                // shows just the header row from a switch until the next
                // received frame happens to land while it stays open.
                tdeck_refresh_mh_view();
                break;
            case 6: // PATH
                tdeck_refresh_path_view();
                break;
            case 7: // SET
                tdeck_refresh_SET_view();
                break;
        }

        if(msg_controls != NULL) {
            if(tab_idx == 1) {
                lv_obj_clear_flag(msg_controls, LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(msg_controls, LV_OBJ_FLAG_HIDDEN);
            }
        }

        tdeck_hide_tab_menu();
    }
}

/**
 * center first row of lvgl table on draw callback
 */
void table_center_first_row(lv_event_t * e)
{
    lv_obj_t * obj = lv_event_get_target(e);
    lv_obj_draw_part_dsc_t * dsc = lv_event_get_draw_part_dsc(e);

    // If the cells are drawn...
    if(dsc->part == LV_PART_ITEMS) {
        uint32_t row = dsc->id /  lv_table_get_col_cnt(obj);
        //not used uint32_t col = dsc->id - row * lv_table_get_col_cnt(obj);

        // align the first row centered
        if (row == 0) {
            dsc->label_dsc->align = LV_TEXT_ALIGN_CENTER;
        }
    }
}

/**
 * callback when position table is drawn
 */
void position_ta_draw_event(lv_event_t * e)
{
    table_center_first_row(e);
}

/**
 * callback when the MHeard table is drawn
 */
void mh_ta_draw_event(lv_event_t * e)
{
    table_center_first_row(e);
}

/**
 * callback when the path table is drawn
 */
void path_ta_draw_event(lv_event_t * e)
{
    table_center_first_row(e);
}
