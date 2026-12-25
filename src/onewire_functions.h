#ifndef _ONEWIRE_FUNCTIONS_H_
#define _ONEWIRE_FUNCTIONS_H_

//#ifndef BOARD_TLORA_OLV216

#include <Arduino.h>
#include <configuration.h>

void init_onewire_ds18(void);
bool loop_onewire_ds18();

void init_onewire_dht(void);
bool loop_onewire_dht(void);

//#endif

#endif