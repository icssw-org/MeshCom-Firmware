#ifndef _SPECTRAL_SCAN_H_
#define _SPECTRAL_SCAN_H_

#include <Arduino.h>
#include "configuration.h"

#include "radio_object.h"   // extern radio, one declaration for all files

int sx126x_spectral_init_scan(float freq);                          // initializes the scan
uint16_t *sx126x_spectral_scan_freq(float freq, uint16_t samples);  // scan a certain frequency range; caller deletes[]; nullptr on timeout
int sx126x_spectral_finish_scan();                                  // returns to normal LoRa working conditions; 0 or the first RadioLib error (logged)
void sx126x_spectral_scan();                                        // performs a scan over a wider frequency range (430.0 MHZ-440.2 MHz)

#endif // _COMMAND_FUNCTIONS_H_