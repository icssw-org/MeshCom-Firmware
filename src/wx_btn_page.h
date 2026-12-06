// WXPAGE-01: E290 BOOT-button weather page. Pure C++11, host-testable, no Arduino.
// Gate: may the BOOT button (GPIO 0) act now? State: IDLE <-> SHOWN with a wrap-safe timeout.
// The caller passes `now` (millis()) and the pins the functions really drive (0 = GPIO 0):
// analogPin = wxAnalogPinInUse(node_analog_pin, ANALOG_PIN or -1), buttonPin = pinBoardInUse(PIN_FN_BUTTON),
// onewirePin/windPin = the pin in use or -1. Not pinBoardEffective(): it maps a board default of 0 to -1.
#pragma once
#include <stdint.h>

#ifndef WX_BTN_HOLD_S
#define WX_BTN_HOLD_S 30 // seconds the weather page stays up (D4)
#endif

// Pin the analog code drives: initAnalogPin() uses the board's ANALOG_PIN when the stored pin is
// <= 0 or >= 99, else the stored pin. boardDefault is ANALOG_PIN, or -1 when the board has none.
inline int wxAnalogPinInUse(int stored, int boardDefault)
{
    if (stored <= 0 || stored >= 99) return boardDefault;
    return stored;
}

enum WxBtnGate : uint8_t
{
    WXB_OK = 0,
    WXB_NO_BOARD,    // board has no BOOT weather page
    WXB_OFF_DISPLAY, // display off (D3)
    WXB_PIN_CLASH    // GPIO 0 used by another pin function
};

struct WxBtnGateIn
{
    bool boardHasFeature;
    bool displayOn;
    bool analogCheckOn;
    int analogPin; // pin the analog code drives (wxAnalogPinInUse); 0 = GPIO 0
    int buttonPin;
    int onewirePin;
    int windPin;
    WxBtnGateIn() : boardHasFeature(false), displayOn(true), analogCheckOn(false), analogPin(0), buttonPin(-1), onewirePin(-1), windPin(-1) {}
};

inline WxBtnGate wxBtnGate(const WxBtnGateIn &g)
{
    if (!g.boardHasFeature)
        return WXB_NO_BOARD;
    if (!g.displayOn)
        return WXB_OFF_DISPLAY;
    if ((g.analogCheckOn && g.analogPin == 0) || g.buttonPin == 0 || g.onewirePin == 0 || g.windPin == 0)
        return WXB_PIN_CLASH;
    return WXB_OK;
}

inline const char *wxBtnGateText(WxBtnGate r)
{
    switch (r)
    {
    case WXB_OK: return "ok";
    case WXB_NO_BOARD: return "board has no BOOT weather page";
    case WXB_OFF_DISPLAY: return "display off";
    case WXB_PIN_CLASH: return "GPIO 0 in use by another pin function";
    }
    return "?";
}

// WXB_EV_FOREIGN: another screen (a text message, a pong) was drawn over the page. The page is gone
// without a redraw: WXB_ACT_RELEASE tells the glue to drop its page hold, nothing is repainted.
enum WxBtnEvent : uint8_t { WXB_EV_PRESS = 0, WXB_EV_TICK, WXB_EV_FOREIGN };
enum WxBtnAction : uint8_t { WXB_ACT_NONE = 0, WXB_ACT_OPEN, WXB_ACT_CLOSE, WXB_ACT_RELEASE };

struct WxBtnState
{
    bool shown;
    uint32_t openedMs;
    WxBtnState() : shown(false), openedMs(0) {}
};

inline WxBtnAction wxBtnStep(WxBtnState &s, WxBtnEvent ev, uint32_t now)
{
    if (!s.shown)
    {
        if (ev != WXB_EV_PRESS)
            return WXB_ACT_NONE;
        s.shown = true;
        s.openedMs = now;
        return WXB_ACT_OPEN;
    }
    if (ev == WXB_EV_FOREIGN)
    {
        s.shown = false;
        return WXB_ACT_RELEASE;
    }
    // SHOWN: second press or hold elapsed (unsigned subtraction survives the millis() wrap)
    if (ev == WXB_EV_PRESS || (uint32_t)(now - s.openedMs) >= (uint32_t)WX_BTN_HOLD_S * 1000u)
    {
        s.shown = false;
        return WXB_ACT_CLOSE;
    }
    return WXB_ACT_NONE;
}
