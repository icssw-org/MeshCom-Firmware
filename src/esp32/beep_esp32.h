// NOTIFY-01: ESP32 output of the unified beeper (src/beep.cpp): a LEDC tone on the --beep pin
// (polarity --beep pol) and the LED on --beep led. The T-Deck and T-Deck Plus have no pin output:
// there src/beep.cpp plays the sound file / CW of esp32_audio.cpp instead.
#pragma once

#if defined(ESP32) && !defined(BOARD_T_DECK) && !defined(BOARD_T_DECK_PLUS)

#include <stdint.h>

#define BEEP_LEDC_CH 4   // SCREEN_BL uses channels 0 and 1 (loop_functions.cpp, esp32_main.cpp); 4 has its own timer

void beepOutInit();                // read pins and polarity, idle level first; repeated after a pin or polarity change
bool beepOutConfigured();          // a usable beeper pin or LED pin is set
void beepOutTone(uint16_t hz);     // LEDC tone on the beeper pin
void beepOutOff();                 // detach the LEDC channel and write the idle level
void beepOutLed(bool on);          // LED pin, active high
void beepOutHold();                // idle level held through deep sleep (a floating pin must not sound an active-low module)

#endif
