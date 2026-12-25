// Setup and message fields of all T-Decks, see ui_form.h.
#include <Arduino.h>
#include "ui_form.h"
#include "backpressure.h"
#include "command_functions.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "mesh_log.h"
#include "msg_input_budget.h"
#include "node_position.h"

void uiFormFieldRules(lv_obj_t *ta, UiField field)
{
    // In the order of UiField. LVGL keeps the pointer to the accepted characters.
    static const struct { uint8_t len; const char *chars; } rules[] = {
        {9, "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-"},
        {7, "0123456789."},     // 90.0000, the sign is the hemisphere
        {1, "NS"},
        {8, "0123456789."},     // 179.9999
        {1, "EW"},
        {5, "-0123456789"},     // -1000..40000
        {5, "0123456789"},
    };
    lv_textarea_set_max_length(ta, rules[field].len);
    lv_textarea_set_accepted_chars(ta, rules[field].chars);
}

static void storeCall(const char *text)
{
    String call = text;
    call.trim();
    call.toUpperCase();
    if(call.length() == 0 || strcmp(call.c_str(), meshcom_settings.node_call) == 0)
        return;

    // --setcall checks the call sign and also sets the short name
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "--setcall %s", call.c_str());
    commandAction(cmd, false);
}

static char hemisphere(const char *text, char positive, char negative, char current)
{
    return (text[0] == positive || text[0] == negative) ? text[0] : current;
}

// The fields show four decimals: an untouched one must not round the stored position (and restart its filter).
static bool coordChanged(double now, double stored)
{
    return fabs(now - stored) > 0.00006;
}

void uiFormStoreNode(const UiNodeForm &form)
{
    double lat = meshcom_settings.node_lat;
    uiFieldCoord(form.lat, 90.0, &lat);
    const char lat_c = hemisphere(form.lat_c, 'N', 'S', meshcom_settings.node_lat_c);
    lat = nodeSignedLat(lat, lat_c);
    if(lat_c != meshcom_settings.node_lat_c || coordChanged(lat, nodeSignedLat(meshcom_settings.node_lat, meshcom_settings.node_lat_c)))
        nodeSetLat(lat);

    double lon = meshcom_settings.node_lon;
    uiFieldCoord(form.lon, 180.0, &lon);
    const char lon_c = hemisphere(form.lon_c, 'E', 'W', meshcom_settings.node_lon_c);
    lon = nodeSignedLon(lon, lon_c);
    if(lon_c != meshcom_settings.node_lon_c || coordChanged(lon, nodeSignedLon(meshcom_settings.node_lon, meshcom_settings.node_lon_c)))
        nodeSetLon(lon);

    for(int i = 0; i < UI_FORM_GROUPS; i++)
    {
        int32_t group = 0;
        uiFieldInt(form.group[i], 0, 99999, &group);
        meshcom_settings.node_gcb[i] = group;
    }

    storeCall(form.call);   // last: a command may refresh the screen, and with it the texts `form` points to
}

int uiFormSend(const char *dest, const char *text)
{
    // The text goes behind ":". A text that starts with ":" itself needs {*}, or the first character is lost.
    const bool toAll = dest[0] == '\0';
    if(toAll && text[0] == ':')
        dest = "*";
    else if(!toAll && !msg_input_dest_valid(dest))   // TD-26: must not go out to all
        return UI_SEND_BAD_DEST;

    const size_t keep = msg_input_clamp(text, strlen(text), msg_input_budget(dest));
    if(keep == 0)
        return BP_SEND_INVALID;

    // ":" marks a text: without it a text that starts with "-" would run as a command
    char msg[200];
    if(dest[0] == '\0')
        snprintf(msg, sizeof(msg), ":%.*s", (int)keep, text);
    else
        snprintf(msg, sizeof(msg), ":{%s}%.*s", dest, (int)keep, text);

    // BP-01: a QRS/QRT/QTA/QRV is shown where received texts appear
    setMsgOrigin(ORIGIN_GUI);
    const int rc = sendMessage(msg, strlen(msg));
    setMsgOrigin(ORIGIN_NONE);
    return rc;
}

bool uiFormSwitch(UiSwitch sw, bool on)
{
    static const char *const names[] = {"gps", "track", "webserver", "wifiap", "mesh", "nomsgall", "mute"};

    if(sw == UI_SW_WIFIAP && on && !meshcom_settings.node_wifion)
    {
        mlog('W', "ui.reject what=ap why=no_wifi");
        if(!bWIFIAP)
            return false;       // the command would restart the T-Deck Pro for nothing
        on = false;
    }

    if(sw == UI_SW_WEBSERVER && on && !meshcom_settings.node_wifion)
    {
        mlog('W', "ui.reject what=web why=no_wifi");
        return false;           // uiSwitchState() shows it off as well
    }

    if(sw == UI_SW_TRACK && on)
        uiFormSwitch(UI_SW_GPS, true);      // TRACK needs the position

    char cmd[24];
    snprintf(cmd, sizeof(cmd), "--%s %s", names[sw], on ? "on" : "off");
    commandAction(cmd, false);
    return sw == UI_SW_WEBSERVER ? bWEBSERVER : on;     // refused without a WiFi name
}

bool uiSwitchState(UiSwitch sw)
{
    switch(sw)
    {
        case UI_SW_GPS:       return bGPSON;
        case UI_SW_TRACK:     return bDisplayTrack;
        case UI_SW_WEBSERVER: return meshcom_settings.node_wifion && bWEBSERVER;
        case UI_SW_WIFIAP:    return meshcom_settings.node_wifion && bWIFIAP;
        case UI_SW_MESH:      return bMESH;
        case UI_SW_NOMSGALL:  return bNoMSGtoALL;
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS) || defined(BOARD_T_DECK_PRO)
        case UI_SW_MUTE:      return meshcom_settings.node_mute;
#else
        case UI_SW_MUTE:      break;    // the T5 build compiles this file too and has no tone
#endif
    }
    return false;
}

void uiFormBudget(lv_obj_t *text_ta, lv_obj_t *dest_ta, lv_obj_t *label)
{
    static bool busy = false;   // lv_textarea_set_text() sends VALUE_CHANGED again
    if(busy || text_ta == NULL || dest_ta == NULL)
        return;
    busy = true;

    const size_t budget = msg_input_budget(lv_textarea_get_text(dest_ta));
    const char *text = lv_textarea_get_text(text_ta);
    size_t len = strlen(text);
    const size_t keep = msg_input_clamp(text, len, budget);
    if(keep < len)
    {
        String cut = String(text).substring(0, keep);
        lv_textarea_set_text(text_ta, cut.c_str());
        lv_textarea_set_cursor_pos(text_ta, LV_TEXTAREA_CURSOR_LAST);
        len = keep;
    }

    if(label != NULL)
        lv_label_set_text_fmt(label, "%u bytes left", (unsigned)(budget - len));
    busy = false;
}
