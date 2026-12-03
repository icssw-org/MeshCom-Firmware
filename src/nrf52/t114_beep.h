// Heltec T114: piezo beeper on PIN_BEEPER (variants/heltec_t114/configuration.h, header GPIO45).
// The pin is driven with a PWM square wave of the tone frequency (a piezo only reacts to a changing
// voltage). With PIN_BEEPER2 defined the piezo sits between the two pins, driven in antiphase (+/-3.3 V);
// without it the other lead goes to GND. Idle level is LOW on both pins, so the piezo carries no DC.
// Sequences are played without blocking: t114BeepTick() advances them once per main loop pass.
// A request while a sequence is running is ignored (no backlog). The switch is --beep
// (meshcom_settings.node_beep). Whole file is compiled for BOARD_HELTEC_T114 only.
#pragma once

#if defined(BOARD_HELTEC_T114)

#include <stdint.h>

void t114BeepTick();                                // once per main loop pass
void t114BeepTone(uint16_t freq_hz, uint16_t ms);   // one tone, whatever --beep says (--beeptest)
void t114BeepWake();                                // --beep on: two pitches after a wake-up from deep sleep
void t114BeepStart();                               // --beep on: two tones (dark, bright) after a power-on / reset
void t114BeepSleep();                               // --beep on: the power-on tones in reverse order; WAITS until they are played (deep sleep follows at once)
void t114BeepMsg();                                 // --beep on: one short tone for a new message
void t114BeepGroup();                               // --beep on: the position tone twice for a group message
void t114BeepPos();                                 // --beep on: one short tone for a received position
void t114BeepMorse(const char *call);               // --beep on: the callsign (without -SSID) as Morse code

#endif
