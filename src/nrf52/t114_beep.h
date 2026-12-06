// Heltec T114: piezo beeper on PIN_BEEPER (variants/heltec_t114/configuration.h, header GPIO45), PWM output by DH1FR.
// The pin is driven with a PWM square wave of the tone frequency (a piezo only reacts to a changing
// voltage). With PIN_BEEPER2 defined the piezo sits between the two pins, driven in antiphase (+/-3.3 V);
// without it the other lead goes to GND. Idle level is LOW on both pins, so the piezo carries no DC.
// NOTIFY-01: sequences, patterns and the alarm live in src/beep_core.h / src/beep.cpp (beepTick() once per
// main loop pass); this file is the output of that glue. The switch is --beep (meshcom_settings.node_beep).
// Whole file is compiled for BOARD_HELTEC_T114 only.
#pragma once

#if defined(BOARD_HELTEC_T114)

#include <stdint.h>

void beepOutTone(uint16_t hz);                      // restart the PWM at hz (100..8000 Hz); anything else = silence
void beepOutOff();                                  // PWM off, both pins LOW

#endif
