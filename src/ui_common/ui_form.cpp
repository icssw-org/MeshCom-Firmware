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

void uiFormStoreNode(const UiNodeForm &form)
{
    double lat = meshcom_settings.node_lat;
    uiFieldCoord(form.lat, 90.0, &lat);
    nodeSetLat(nodeSignedLat(lat, hemisphere(form.lat_c, 'N', 'S', meshcom_settings.node_lat_c)));

    double lon = meshcom_settings.node_lon;
    uiFieldCoord(form.lon, 180.0, &lon);
    nodeSetLon(nodeSignedLon(lon, hemisphere(form.lon_c, 'E', 'W', meshcom_settings.node_lon_c)));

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

    if(sw == UI_SW_TRACK && on)
        uiFormSwitch(UI_SW_GPS, true);      // TRACK needs the position

    char cmd[24];
    snprintf(cmd, sizeof(cmd), "--%s %s", names[sw], on ? "on" : "off");
    commandAction(cmd, false);
    return sw == UI_SW_WEBSERVER ? bWEBSERVER : on;     // refused without a WiFi name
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
