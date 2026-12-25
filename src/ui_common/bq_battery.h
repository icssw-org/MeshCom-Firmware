// BQ27220 gauge values for the battery screens of T-Deck Pro and T5 e-paper.
#pragma once

#include <stdint.h>

// each board's port file: was the chip found at boot?
bool bqBatteryFound(void);

// C linkage as in ui_deckpro_port.h
extern "C" {
bool ui_battery_27220_is_vaild(void);
bool ui_battery_27220_get_input(void);
bool ui_battery_27220_get_charge_finish(void);
uint16_t ui_battery_27220_get_status(void);
uint16_t ui_battery_27220_get_voltage(void);
int16_t ui_battery_27220_get_current(void);
uint16_t ui_battery_27220_get_temperature(void);
uint16_t ui_battery_27220_get_full_capacity(void);
uint16_t ui_battery_27220_get_design_capacity(void);
uint16_t ui_battery_27220_get_remain_capacity(void);
uint16_t ui_battery_27220_get_percent(void);    // percent = remain_capacity / full_capacity
uint16_t ui_battery_27220_get_health(void);     // health = full_capacity / design_capacity
const char * ui_battert_27220_get_percent_level(void);
}
