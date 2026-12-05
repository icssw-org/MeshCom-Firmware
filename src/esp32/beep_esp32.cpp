// NOTIFY-01: ESP32 output of the unified beeper. See beep_esp32.h.

#include "beep_esp32.h"

#if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)

#include <Arduino.h>
#include <driver/gpio.h>
#include <driver/rtc_io.h>

#include "configuration.h"
#include "loop_functions_extern.h"
#include "meshcom_settings.h"
#include "beep_core.h"
#include "pin_board.h"

static int  g_pin = -1;      // buzzer pin, -1 = none or not usable on this board
static int  g_led = -1;      // LED pin, -1 = none
static bool g_low = false;   // --beep pol low: the module is active low (buzzer only)
static bool g_tone = false;  // the LEDC channel is attached to g_pin

// Boards whose deep-sleep code (esp32_sleep.cpp) arms the global digital-pad hold on its own: it latches every digital
// pad at its pre-sleep level, so the idle level written by beepOutHold() survives there on any pin.
#if defined(RADIO_LDO_EN) || defined(BOARD_HELTEC_V4)
#define BEEP_BOARD_ARMS_DEEP_SLEEP_HOLD 1
#else
#define BEEP_BOARD_ARMS_DEEP_SLEEP_HOLD 0
#endif

static int usablePin(PinFunc f, int pin)
{
    if(pin != 0 && !pinBoardLoadedUsable(f, pin))
    {
        Serial.printf("[BEEP] stored gpio %i not usable for the %s on this board, output off\n", pin, f == PIN_FN_BUZZER ? "buzzer" : "beep LED");
        return -1;
    }
    return pin != 0 ? pin : -1;   // 0 = off; a forbidden or strapping pin is never driven
}

static void releasePin(int pin)
{
    if(pin < 0)
        return;
    if(g_tone && pin == g_pin)
    {
        ledcDetachPin(pin);
        g_tone = false;
    }
    pinMode(pin, INPUT);
}

void beepOutInit()
{
    const int pin = usablePin(PIN_FN_BUZZER, meshcom_settings.node_beep_pin);
    int led = usablePin(PIN_FN_BEEPLED, meshcom_settings.node_beep_led);
    if(led == pin)
        led = -1;

    if(g_pin >= 0 && g_pin != pin)
        releasePin(g_pin);
    if(g_led >= 0 && g_led != led)
        releasePin(g_led);

    g_low = meshcom_settings.node_beep_pol != 0;
    g_pin = pin;
    g_led = led;

    if(g_pin >= 0)
    {
        gpio_hold_dis((gpio_num_t)g_pin);   // a hold from the last deep sleep would ignore the writes below
        if(g_tone)
        {
            ledcDetachPin(g_pin);
            g_tone = false;
        }
        digitalWrite(g_pin, beepIdleLevel(g_low) ? HIGH : LOW);   // idle level before the pin becomes an output
        pinMode(g_pin, OUTPUT);
    }
    if(g_led >= 0)
    {
        gpio_hold_dis((gpio_num_t)g_led);
        digitalWrite(g_led, beepLedLevel(false, false) ? HIGH : LOW);
        pinMode(g_led, OUTPUT);
    }
}

bool beepOutConfigured()
{
    return g_pin >= 0 || g_led >= 0;
}

void beepOutTone(uint16_t hz)
{
    if(g_pin < 0 || hz == 0)
        return;
    ledcSetup(BEEP_LEDC_CH, hz, 8);
    ledcAttachPin(g_pin, BEEP_LEDC_CH);
    ledcWriteTone(BEEP_LEDC_CH, hz);
    g_tone = true;
}

void beepOutOff()
{
    if(g_pin < 0)
        return;
    if(g_tone)
    {
        ledcDetachPin(g_pin);
        g_tone = false;
    }
    digitalWrite(g_pin, beepIdleLevel(g_low) ? HIGH : LOW);
    pinMode(g_pin, OUTPUT);
}

void beepOutLed(bool on)
{
    if(g_led >= 0)
        digitalWrite(g_led, beepLedLevel(on, false) ? HIGH : LOW);   // polarity V3 applies to the buzzer only
}

// Idle level through deep sleep. The beeper never arms the global deep-sleep hold (it would latch EVERY digital pad,
// and only RADIO_LDO_EN, T-Deck and V4 release it again at boot). A pin is held only when it is an RTC pad (gpio_hold_en
// alone survives the sleep there) or the board arms the global hold anyway. Otherwise nothing is held: an active-low
// module on a non-RTC pin may click while the chip sleeps. Released by gpio_hold_dis() in beepOutInit() at the next boot.
static void holdPin(int pin)
{
    if(rtc_gpio_is_valid_gpio((gpio_num_t)pin) || BEEP_BOARD_ARMS_DEEP_SLEEP_HOLD)
        gpio_hold_en((gpio_num_t)pin);
}

void beepOutHold()
{
    if(g_pin >= 0)
    {
        beepOutOff();
        holdPin(g_pin);
    }
    if(g_led >= 0)
    {
        beepOutLed(false);
        holdPin(g_led);
    }
}

#endif
