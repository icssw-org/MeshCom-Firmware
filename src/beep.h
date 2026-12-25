// NOTIFY-01: unified beeper glue for every board (src/beep_core.h holds the pure logic).
// One core state; reads meshcom_settings (node_beep, node_beep_alarm, node_beep_time, node_beep_emgrp,
// node_beep_pin, node_beep_led, node_beep_pol) and millis(). The board output is
//   Heltec T114      src/nrf52/t114_beep.cpp (DH1FR, PWM on PIN_BEEPER)
//   ESP32            src/esp32/beep_esp32.cpp (LEDC channel 4 on --beep pin, LED on --beep led)
//   T-Deck (+ Plus)  the sound file / CW of esp32_audio.cpp, gated by --mute only
// Boards without an output compile the same calls to stubs. Tones are never blocking, except beepSleep().
#pragma once

#include <stdint.h>

struct aprsMessage;

void beepTick();                       // once per main loop pass: advances the sequence and the alarm
void beepTone(uint16_t hz, uint16_t ms);   // one tone, whatever --beep says (--beeptest); ignored while a sequence or alarm runs
void beepWake();                       // --beep on: two pitches after a wake-up from deep sleep
void beepStart();                      // --beep on: two tones after a power-on / reset
void beepSleep();                      // --beep on: the power-on tones reversed; WAITS until played (deep sleep follows); releases the pins
void beepPos();                        // --beep on: one short tone for a received position
void beepOnText(struct aprsMessage &aprsmsg, int group_no);   // the one trigger of sendDisplayText(); group_no = CheckGroup(destination)
bool beepAlarmClear();                 // true when an alarm was active (the click is consumed); silences the output
bool beepBusy();                       // a sequence (pauses included) or an alarm runs
void beepAlarmTest();                  // --beep test: DM cycle with the own call, then one emergency cycle, whatever --beep says
void beepOutputApply();                // (re)initialise the output after boot, a pin or a polarity change
