#pragma once

#include <Arduino.h>
#include <math.h>
#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "command_functions.h"
#include "printfdeb_functions.h"

#if defined(USE_NEW_BATT)

// Battery
void init_batt(void);
float read_batt(void);
float mv_to_percent(float mvolts);
void setMaxBatt(float u_max_batt);

void check_efuse(void);

void VextON(void);
void VextOFF(void);  // Vext default OFF

void ADC_BATT_ON(void);
void ADC_BATT_OFF(void);

#if defined(BOARD_WIRELESS_PAPER)
#define WP_VHIST_MAX 12                     // Anzahl gepufferter Spannungs-Rohwerte (AKKU-LOW-Anzeige: 4 Zeilen x 3)
extern bool bWpAkkuLow;                    // true vor Low-Voltage-Deepsleep -> Display "AKKU LOW"
int wpBattHistory(float* out, int maxn);   // letzte Spannungs-Rohwerte, neueste zuerst, liefert Anzahl
#endif

#else

#if defined(BOARD_HELTEC_T114) || defined(BOARD_T_ECHO) || defined(NRF52_SERIES)
    #include "nrf52/nrf52_functions.h"
    #include "nrf52/t_echo_utilities.h"
#endif

// Ładuj nagłówek ESP32 tylko wtedy, gdy NIE kompilujemy dla serii nRF52
#if !defined(BOARD_RAK4630) && !defined(NRF52_SERIES) && !defined(ARDUINO_ARCH_NRF52)
    #include <esp_adc_cal.h>
#endif

#if defined(BOARD_E290) || defined(BOARD_WIRELESS_PAPER)
    void VextON(void);
    void VextOFF(void);  // Vext default OFF
#endif

void init_batt(void);
float read_batt(void);
uint8_t mv_to_percent(float mvolts);
void setMaxBatt(float u_max_batt);

void check_efuse(void);

#endif