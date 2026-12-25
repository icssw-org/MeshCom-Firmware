/**
 * @file        tdeck_helpers.h
 * @brief       T-DECK helper functions
 * @author      Ing. Jakob Gurnhofer (OE3GJC)
 * @author      Ralph Weich (DD5RW)
 * @license     MIT
 * @copyright   Copyright (c) 2025 ICSSW.org
 * @date        2025-12-03
 */

#ifndef _TDECK_HELPERS_H_
#define _TDECK_HELPERS_H_

#define BRIGHTNESS_STEPS 16

#include <configuration.h>
#include <daylight.h> // BlMode helpers (header-only)

extern uint8_t current_brightness_level;
extern uint8_t pre_sleep_brightness_level;
extern bool tft_is_sleeping; // Add this line

void cycleBrightness();
void resetBrightness();
void setBrightness(uint8_t);
// TD-23: saved day/night backlight level
void brightnessApplySaved();
void brightnessTick(bool force);
void brightnessLogState(const char *why);
uint8_t brightnessActiveLevel();
int brightnessMode();                                  // BlMode from node_bl_auto / node_bl_fnight
void brightnessSetActiveLevel(uint8_t level);          // 1..16, no callback
void brightnessSetChangeCallback(void (*cb)(uint8_t)); // fired by cycleBrightness (SYM+B) only
void setKeyboardBacklight(uint8_t value);
extern int keyboard_backlight_sent;   // last value written to the keyboard, -1 = none yet

void log_json_to_sd(const char* filename, const String& json_object_str);

// LIVE-FU-03: SD shares SPI2 with the TFT (disp_flush() holds xSemaphore). Bounded take (200 ms); a failed take
// prints one line naming the skipped access and returns false. Give on every path.
bool tdeck_sd_bus_take(const char *what);
void tdeck_sd_bus_give();
String escape_json(const String &s);

#endif // _TDECK_HELPERS_H_