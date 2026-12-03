// Heltec T114: piezo beeper. See t114_beep.h.

#if defined(BOARD_HELTEC_T114)

#include <Arduino.h>
#include <string.h>
#include "HardwarePWM.h"

#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "t114_beep.h"

#if defined(PIN_BEEPER)

#define BEEP_TOKEN    0x54424550u   // owner token of the PWM module ("TBEP")
#define MORSE_HZ      3400
#define MORSE_UNIT_MS 50            // one dot (120 characters per minute); a dash is 3 units
#define MAX_STEPS     128

struct BeepStep { uint16_t hz; uint16_t ms; };   // hz 0 = silence

static BeepStep g_seq[MAX_STEPS];
static uint8_t  g_n = 0;
static uint8_t  g_i = 0;
static bool     g_run = false;
static bool     g_pwm = false;
static uint32_t g_start = 0;   // millis() when the current step began
static uint32_t g_dur = 0;     // length of the current step in ms

static void pwmOff()
{
    if(!g_pwm)
        return;

    HwPWM2.removePin(PIN_BEEPER);
#if defined(PIN_BEEPER2)
    HwPWM2.removePin(PIN_BEEPER2);
#endif
    HwPWM2.stop();
    HwPWM2.releaseOwnership(BEEP_TOKEN);
    pinMode(PIN_BEEPER, OUTPUT);
    digitalWrite(PIN_BEEPER, LOW);   // idle low: no DC across the piezo
#if defined(PIN_BEEPER2)
    pinMode(PIN_BEEPER2, OUTPUT);
    digitalWrite(PIN_BEEPER2, LOW);
#endif
    g_pwm = false;
}

static void pwmOn(uint16_t hz)
{
    if(g_pwm || hz < 100 || hz > 8000)
        return;

    if(!HwPWM2.takeOwnership(BEEP_TOKEN))   // module busy: stay silent, keep the timing
        return;

    const uint16_t top = (uint16_t)(1000000UL / hz);   // 16 MHz / 16 = 1 MHz counter clock

    HwPWM2.setMaxValue(top);
    HwPWM2.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16);
    HwPWM2.addPin(PIN_BEEPER);
#if defined(PIN_BEEPER2)
    HwPWM2.addPin(PIN_BEEPER2);
#endif
    HwPWM2.writePin(PIN_BEEPER, top / 2);   // 50 % duty: loudest
#if defined(PIN_BEEPER2)
    HwPWM2.writePin(PIN_BEEPER2, top / 2, true);   // inverted: antiphase to PIN_BEEPER, the piezo sees +/-3.3 V
#endif
    g_pwm = true;
}

static void startStep()
{
    pwmOff();
    pwmOn(g_seq[g_i].hz);
    g_start = millis();
    g_dur = g_seq[g_i].ms;
}

static void add(uint16_t hz, uint16_t ms)
{
    if(g_n < MAX_STEPS)
    {
        g_seq[g_n].hz = hz;
        g_seq[g_n].ms = ms;
        g_n++;
    }
}

static void begin()
{
    if(g_n == 0)
        return;

    g_i = 0;
    g_run = true;
    startStep();
}

void t114BeepTick()
{
    if(!g_run)
        return;

    if((uint32_t)(millis() - g_start) < g_dur)
        return;

    g_i++;
    if(g_i >= g_n)
    {
        pwmOff();
        g_run = false;
        g_n = 0;
        return;
    }

    startStep();
}

void t114BeepTone(uint16_t freq_hz, uint16_t ms)
{
    if(g_run)
        return;

    g_n = 0;
    add(freq_hz, ms);
    begin();
}

void t114BeepWake()
{
    if(!meshcom_settings.node_beep || g_run)
        return;

    g_n = 0;
    add(2600, 150);   // low
    add(0, 50);
    add(3400, 150);   // high (the loudest pitch of the piezo)
    begin();
}

void t114BeepStart()
{
    if(!meshcom_settings.node_beep || g_run)
        return;

    g_n = 0;
    add(3000, 200);   // dark
    add(3400, 200);   // bright (the loudest pitch of the piezo)
    begin();
}

void t114BeepSleep()
{
    if(!meshcom_settings.node_beep)
        return;

    if(g_run)   // drop a sequence that is still running
    {
        pwmOff();
        g_run = false;
    }

    g_n = 0;
    add(3400, 200);   // bright
    add(3000, 200);   // dark: the power-on tones, reversed
    begin();

    while(g_run)      // blocking on purpose: System OFF follows right after this
    {
        t114BeepTick();
        delay(5);
    }
}

void t114BeepMsg()
{
    if(!meshcom_settings.node_beep || g_run)
        return;

    g_n = 0;
    add(3400, 120);
    begin();
}

void t114BeepGroup()
{
    if(!meshcom_settings.node_beep || g_run)
        return;

    g_n = 0;
    add(3400, 30);    // the position tone, twice
    add(0, 50);
    add(3400, 30);
    begin();
}

void t114BeepPos()
{
    if(!meshcom_settings.node_beep || g_run)
        return;

    g_n = 0;
    add(3400, 30);   // short
    begin();
}

static const char *morseOf(char c)
{
    static const char *const letters[26] = {
        ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--",
        "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--", "--.." };
    static const char *const digits[10] = {
        "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----." };

    if(c >= 'A' && c <= 'Z') return letters[c - 'A'];
    if(c >= 'a' && c <= 'z') return letters[c - 'a'];
    if(c >= '0' && c <= '9') return digits[c - '0'];
    if(c == '/')             return "-..-.";
    return NULL;
}

void t114BeepMorse(const char *call)
{
    if(!meshcom_settings.node_beep || g_run || call == NULL)
        return;

    g_n = 0;

    for(const char *p = call; *p != 0 && *p != '-'; p++)   // the SSID after '-' is left out
    {
        const char *code = morseOf(*p);
        if(code == NULL)
            continue;

        for(const char *q = code; *q != 0; q++)
        {
            add(MORSE_HZ, (*q == '.') ? MORSE_UNIT_MS : 3 * MORSE_UNIT_MS);
            add(0, MORSE_UNIT_MS);                       // gap between the elements
        }
        add(0, 2 * MORSE_UNIT_MS);                       // letter gap: 3 units in total
    }

    begin();
}

#else

void t114BeepTick() {}
void t114BeepTone(uint16_t, uint16_t) {}
void t114BeepWake() {}
void t114BeepStart() {}
void t114BeepSleep() {}
void t114BeepMsg() {}
void t114BeepGroup() {}
void t114BeepPos() {}
void t114BeepMorse(const char *) {}

#endif

#endif
