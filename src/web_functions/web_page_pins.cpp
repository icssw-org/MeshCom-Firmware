#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"

void sub_page_mcp23017()
{

    char onclick[100];
    char caption[40];
    char id[40];
    char value[40];

    uint16_t t_io = meshcom_settings.node_mcp17io;
    uint16_t t_out = meshcom_settings.node_mcp17out;
    uint16_t t_in = meshcom_settings.node_mcp17in;

    _create_meshcom_subheader("MCP23017 Status");
    web_client.println("<div id=\"content_inner\">");

    web_client.println("<table class=\"table mw-600\">");
    web_client.println("<colgroup>");
    web_client.println("<col style=\"width: 10%;\">");
    web_client.println("<col style=\"width: 16%;\">");
    web_client.println("<col style=\"width: 49%;\">");
    web_client.println("<col style=\"width: 15%;\">");
    web_client.println("<col style=\"width: 10%;\">");
    web_client.println("</colgroup>");
    web_client.println("<thead><tr class=\"font-bold\"><td>PORT</td><td>In/Out</td><td>Name</td><td>Status</td><td>Set</td></tr></thead>");


    if(bDEBUG)
    {
        Serial.printf("t_out = %i\n", t_out);
        Serial.printf("t_in = %i\n", t_in);
    }


    for (int io = 0; io < 16; io++)
    {
        bool bOut = false;
        if ((t_io & 0x0001) == 0x0001)
            bOut = true;

        bool bOutValue = false;
        if ((t_out & 0x0001) == 0x0001)
            bOutValue = true;

        bool bInValue = false;
        if ((t_in & 0x0001) == 0x0001)
            bInValue = true;

        char cAB = 'B';
        int iAB = io - 8;
        if (io < 8)
        {
            cAB = 'A';
            iAB = io;
        }

        if(bDEBUG)
            Serial.printf("Port %c%i has mask %i and t_in %i and t_out %i\n",cAB, iAB, t_io, t_in, t_out);

        web_client.printf("<tr><td>[%c%i]</td><td>", cAB, iAB);
        snprintf(onclick, 100, "setvalue('mcpio%c%i','%s',true)", cAB, iAB, bOut ?"in":"out");
        snprintf(caption, 4, "%s",  bOut ?"out":"in");
        uic_button(&web_client, onclick, caption);
        web_client.println("</td><td>");

        snprintf(id, 40, "mcpname%c%i", cAB, iAB);
        snprintf(value, 100, "%s", meshcom_settings.node_mcp17t[io]);
        uic_input(&web_client, id, (char*)"", value);

        snprintf(onclick, 100, "setvalue('mcpname%c%i', document.getElementById('mcpname%c%i').value,true);", cAB, iAB, cAB, iAB);
        snprintf(caption, 4,  "set");
        uic_button(&web_client, onclick, caption);

        web_client.println("</td>");

        if (bOut)
        {
                web_client.printf("<td>%s</td><td>", (bOutValue ? "HIGH" : "LOW"));
                snprintf(onclick, 100, "setvalue('mcpout%c%i','%s',true)", cAB, iAB, (bOutValue ? "off" : "on"));
                snprintf(caption, 5,  "%s", (bOutValue ? "LOW" : "HIGH"));
                uic_button(&web_client, onclick, caption);
                web_client.println("</td></tr>");
        }
        else
        {
            if (meshcom_settings.node_mcp17t[io][0] == 0x00)
                web_client.printf("<td>%s</td><td></td></tr>\n", (bInValue ? "HIGH" : "LOW"));
            else
                web_client.printf("<td><b>%s</b></td><td></td></tr>\n", (bInValue ? "HIGH" : "LOW"));
        }

        t_io >>= 1;
        t_out >>= 1;
        t_in >>= 1;
    }

    web_client.println("<tr><td colspan=\"5\">");
    snprintf(onclick, 100, "setvalue('mcpclear','',true)");
    snprintf(caption, 10,  "%s", "clear all");
    uic_button(&web_client, onclick, caption);
    web_client.println("</td></tr></table></div>");
}

/**
 * ###########################################################################################################################
 * Pins page: only the frame. The rows are made by pinsInit()/pnRender() in web/mc.js from GET /pinstatus (scripts of
 * sub-pages never run). PINS-HTML-BEGIN is read by tools/webgui_pins_test.js.
 * Switches: board LED through setparam boardled, MCP pins through mcpout/mcpio/mcpname, the same handlers as the
 * MCP23017 page (kept as it is: server-rendered, no polling). Everything is hidden until the first answer says what exists.
 */
void sub_page_pins()
{
    _create_meshcom_subheader("Pins");
    // PINS-HTML-BEGIN
    web_client.println("<div id=\"content_inner\">");
    web_client.println("<div id=\"pn_led\" hidden><label id=\"pn_led_lbl\">Board LED</label>");
    web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"pn_led_lbl\">");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_led_off\" aria-pressed=\"false\" onclick=\"pinsLed('off')\">off</button>");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_led_flash\" aria-pressed=\"false\" onclick=\"pinsLed('flash')\">flash</button>");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_led_steady\" aria-pressed=\"false\" onclick=\"pinsLed('steady')\">steady</button>");
    web_client.println("</div><p class=\"font-small\" id=\"pn_led_st\"></p></div>");
    web_client.println("<div id=\"pn_chg\" hidden><label id=\"pn_chg_lbl\">Charge LED</label>");
    web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"pn_chg_lbl\">");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_chg_off\" aria-pressed=\"false\" onclick=\"pinsChg('off')\">off</button>");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_chg_auto\" aria-pressed=\"false\" onclick=\"pinsChg('auto')\">auto</button>");
    web_client.println("</div><p class=\"font-small\">auto = follows charging, off = dark. Now: <span id=\"pn_chg_st\"></span></p></div>");
    web_client.println("<table class=\"table mw-600\" id=\"pn_asg\" hidden><caption class=\"font-small\">Pin assignments</caption>");
    web_client.println("<thead><tr class=\"font-bold\"><th scope=\"col\">Function</th><th scope=\"col\">Pin</th><th scope=\"col\">Default</th><th scope=\"col\">In use</th><th scope=\"col\">Note</th></tr></thead>");
    web_client.println("<tbody id=\"pn_asg_body\"></tbody></table>");
    web_client.println("<p class=\"font-small\" id=\"pn_asg_hint\" hidden>A pin the board uses itself is refused.</p>");
    web_client.println("<div id=\"pn_gpioctl\" hidden><label id=\"pn_gpioctl_lbl\">GPIO control</label>");
    web_client.println("<div class=\"mcledgrp\" role=\"group\" aria-labelledby=\"pn_gpioctl_lbl\">");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_gpioctl_off\" aria-pressed=\"false\" onclick=\"pinsGpioCtl('off')\">off</button>");
    web_client.println("<button type=\"button\" class=\"mctab mcledbtn\" id=\"pn_gpioctl_on\" aria-pressed=\"false\" onclick=\"pinsGpioCtl('on')\">on</button>");
    web_client.println("</div></div>");
    web_client.println("<table class=\"table mw-600\" id=\"pn_gpio\" hidden><caption class=\"font-small\">Free GPIO</caption>");
    web_client.println("<thead><tr class=\"font-bold\"><th scope=\"col\">Pin</th><th scope=\"col\">Owner</th><th scope=\"col\">Direction</th><th scope=\"col\">Level</th><th scope=\"col\">Switch</th></tr></thead>");
    web_client.println("<tbody id=\"pn_gpio_body\"></tbody></table>");
    web_client.println("<p class=\"font-small\" id=\"pn_gpio_off\" hidden>GPIO control is off. Turn it on above to switch the pins; every pin returns to input after a restart.</p>");
    web_client.println("<p id=\"pn_none\" hidden>No switchable outputs on this node.</p>");
    web_client.println("<table class=\"table mw-600\" id=\"pn_mcp\" hidden><caption class=\"font-small\">MCP23017 pins</caption>");
    web_client.println("<thead><tr class=\"font-bold\"><th scope=\"col\">Pin</th><th scope=\"col\">Name</th><th scope=\"col\">In/Out</th><th scope=\"col\">Level</th></tr></thead>");
    web_client.println("<tbody id=\"pn_body\"></tbody></table>");
    web_client.println("<p class=\"font-small pn-note\" id=\"pn_note\" role=\"status\"></p>");
    web_client.println("<p class=\"font-small pn-note\" id=\"pn_msg\" role=\"status\"></p>");
    web_client.println("<p class=\"font-small\">Refreshed every 5 s while this page is open. Output levels are what the node was told to set; input levels are sampled by the node every 5 s.</p>");
    web_client.println("</div>");
    // PINS-HTML-END
}

/**
 * ###########################################################################################################################
 * GET /pinassign -- the four user pin assignments with board default, pin in use and the pins the policy accepts
 * (src/pin_assign_json.h documents the shape). Read-only and GET only; behind the WEB-AUTH gate like the pages.
 * Writes go through /setparam/ (onewiregpio, buttongpio, angpio, windpin, beeppin, beepled) -> console setters -> pinCanAssign().
 */
void __attribute__((noinline)) sub_pin_assign()
{
    PinAssignIn in;
    memset(&in, 0, sizeof(in));
    in.chip = pinBoardChip();

    for (int i = 0; i < (int)PIN_FN_COUNT; i++)
    {
        const PinFunc f = (PinFunc)i;
        PinAssignFn &o = in.fn[i];
        o.def = pinBoardDefault(f);
        o.eff = pinBoardInUse(f);   // the button: the pin read at boot (a new setting needs a restart)
        o.ok = pinAssignMask(pinBoardContext(f), f, o.def < 0 ? 0 : o.def, pinBoardSetterRefused(f));   // policy: 0 = no default
    }
    for (int i = 0; i < (int)PIN_FN_COUNT; i++)
        in.fn[i].avail = pinAssignAvail((PinFunc)i);
    in.fn[PIN_FN_ONEWIRE].pin = meshcom_settings.node_owgpio;
    in.fn[PIN_FN_ONEWIRE].on = bONEWIRE;
    in.fn[PIN_FN_BUTTON].pin = meshcom_settings.node_button_pin;
    in.fn[PIN_FN_BUTTON].on = bButtonCheck;
    in.fn[PIN_FN_BUTTON].restart = true;     // GPIO-01 W0: the button pin is read at boot
    in.fn[PIN_FN_ANALOG].pin = meshcom_settings.node_analog_pin >= 99 ? 0 : meshcom_settings.node_analog_pin;   // 99 = unset
    in.fn[PIN_FN_ANALOG].on = bAnalogCheck;
#if defined(ESP32)
    in.fn[PIN_FN_WIND].pin = meshcom_settings.node_wind_pin;
    in.fn[PIN_FN_WIND].on = bWINDON;
    in.fn[PIN_FN_BUZZER].pin = meshcom_settings.node_beep_pin;
    in.fn[PIN_FN_BUZZER].on = meshcom_settings.node_beep_pin > 0;
    in.fn[PIN_FN_BEEPLED].pin = meshcom_settings.node_beep_led;
    in.fn[PIN_FN_BEEPLED].on = meshcom_settings.node_beep_led > 0;
#endif

#if defined(NRF52_SERIES)
    static char body[PIN_ASSIGN_JSON_MAX];   // the 8 KB loop stack is tight; the web server runs in this one task only
#else
    char body[PIN_ASSIGN_JSON_MAX];
#endif
    const size_t n = pinAssignJson(in, body, sizeof(body));
    web_cors_ok = false; // node-local read, as /pinstatus
    send_http_header(n ? 200 : 500, RESPONSE_TYPE_JSON);
    if (n)
        web_client.println(body);
    else
        web_client.println("{\"ok\":false}");
}

/**
 * ###########################################################################################################################
 * GET /gpiostatus -- the free GPIOs with owner, direction and level (src/gpio_status_json.h documents the shape). Read-only,
 * GET only, node-local. Switching goes through /setparam/?gpio<N>=on|off|in|release (web_setup.cpp, needs X-MC); the master
 * switch has one web path, /setparam/?gpioctl=on|off (X-MC), besides the console --gpiocontrol. nRF52: always the empty document.
 */
void __attribute__((noinline)) sub_gpio_status()
{
#if defined(ESP32)
    GpioStatusPin pins[GPIO_STATUS_MAX_PINS];
    GpioStatusIn in = {false, false, pins, 0};
    in.n = pinFreeRows(pins, GPIO_STATUS_MAX_PINS);
    in.avail = in.n > 0;
    in.master = gpioCtlMaster();
    char body[GPIO_STATUS_JSON_MAX];
    const size_t n = gpioStatusJson(in, body, sizeof(body));
    web_cors_ok = false; // node-local read, as /pinassign
    send_http_header(n ? 200 : 500, RESPONSE_TYPE_JSON);
    if (n)
        web_client.println(body);
    else
        web_client.println("{\"ok\":false}");
#else
    // nRF52: constant empty document, no buffers on the 8 KB loop stack
    web_cors_ok = false;
    send_http_header(200, RESPONSE_TYPE_JSON);
    web_client.println("{\"avail\":0,\"master\":0,\"pins\":[]}");
#endif
}

/**
 * ###########################################################################################################################
 * GET /pinstatus -- cached state of the switched pins as one JSON document (src/pin_status_json.h documents the shape).
 * Read-only and GET only; behind the WEB-AUTH gate like the pages. No I2C access here: the MCP levels are the settings
 * fields as loopMCP23017() (scheduler, every 5 s, and right after --setout / --setio) last left them.
 */
void __attribute__((noinline)) sub_pin_status()
{
    PinStatusIn in;
    memset(&in, 0, sizeof(in));

    const LedFitted ledHw = ledFittedNow();
    in.ledFitted = ledHw.board;
#if defined(BOARD_LED) || (defined(LED_PIN) && defined(LED_PIXEL) && LED_PIXEL > 0)
    if (ledHw.board)
    {
        in.ledMode = bUSER_BOARD_LED ? (boardLedModeGet() == BOARD_LED_MODE_STEADY ? PIN_LED_STEADY : PIN_LED_FLASH) : PIN_LED_OFF;
        in.ledBusy = !boardLedPinUsable();
    }
#endif
#if defined(REMOTE_LED_PIN)
    in.ledRm = bRemoteLedFlash ? PIN_RM_FLASH : (bRemoteLed ? PIN_RM_ON : PIN_RM_NONE);
#endif

    in.chgMode = "off";
#if defined(XPOWERS_CHIP_AXP192) || defined(XPOWERS_CHIP_AXP2101)
    in.chgFitted = ledHw.charge;
    in.chgMode = bCHARGE_LED ? "auto" : "off";
    in.chgEff = chargeLedModeName(chargeLedEffective());
    in.chgRm = chargeLedOverrideActive();
#endif

    in.mcpPresent = bMCP23017;
    in.mcpIo = (uint16_t)meshcom_settings.node_mcp17io;
    in.mcpOut = (uint16_t)meshcom_settings.node_mcp17out;
    in.mcpIn = (uint16_t)meshcom_settings.node_mcp17in;
    in.names = meshcom_settings.node_mcp17t;   // not copied; pinJsonEscape reads at most PIN_NAME_MAX - 1 bytes

#if defined(NRF52_SERIES)
    static char body[PIN_STATUS_JSON_MAX];   // the 8 KB loop stack is tight; the web server runs in this one task only
#else
    char body[PIN_STATUS_JSON_MAX];
#endif
    const size_t n = pinStatusJson(in, body, sizeof(body));
    web_cors_ok = false; // node-local read, as /austatus
    send_http_header(n ? 200 : 500, RESPONSE_TYPE_JSON);
    if (n)
        web_client.println(body);
    else
        web_client.println("{\"ok\":false}");
}

#endif
