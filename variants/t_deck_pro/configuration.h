/**
 * definitions for T-Deck Board
 */

#pragma once

#include <Arduino.h>
#include <configuration_global.h>

// T-Deck specifig config
#define MODUL_HARDWARE T_DECK_PRO
#define SX1262X  // some functions differ from SX127x and SX126x in RadioLib based on Semtech Chip
#define GPS_L76K
#define ENABLE_BMX280_DISABLED
#define ENABLE_BMX680_DISABLED
#define ENABLE_MCP23017_DISABLED
#define ENABLE_INA226_DISABLED
#define ENABLE_MC811_DISABLED
#define ENABLE_RTC_DISABLED
#define ENABLE_BMP390_DISABLED
#define ENABLE_AHT20_DISABLED
#define ENABLE_SHT21_DISABLED

//#define ENABLE_SOFTSER
//#define ENABLE_AUDIO

#define BUTTON_PIN 0



#define TDECK_TFT_TIMEOUT 30  // time until display turns dark in seconds

#define WAIT_TX 5         // ticks waiting after Lora TX in doTX()
#define TX_OUTPUT_POWER 21  // SX1268 have up to +22dBm
#define CURRENT_LIMIT 140 // in mA +20dBm are about 120mA -> check if enough headroom 


/**
 * RadioLib Coding Rate: Allowed values range from 5 to 8.
 * case 5: CR_4_5;
    case 6: CR_4_6;
    case 7: CR_4_7;
    case 8: CR_4_8;
*/

// RadioLib LoRa Bandwidth Setting in kHz

/** RadioLib Spreading Factor
 * case 6: SF_6;
    case 7: SF_7;
    case 8: SF_8;
    case 9: SF_9;
    case 10: SF_10;
    case 11: SF_11;
    case 12: SF_12;
*/


// OE3GJC: TODO check

// GPIO-09: no TDECK_POWERON, TDECK_TFT_* or TDECK_ES7210_* here. Those are T-Deck copies that are wrong on the Pro
// (10 = A7682E RXD, 42 = keyboard LED, 48 = SD CS, e-paper instead of a TFT) and unused; src/pin_board.cpp refuses them.

#define TDECK_SDCARD_CS     48

#define TDECK_SPI_MOSI      33
#define TDECK_SPI_MISO      47
#define TDECK_SPI_SCK       36

#define GPS_RX_PIN        44
#define GPS_TX_PIN        43

#define LORA_RST  4
#define LORA_DIO0 6 // aka BUSY Pin
#define LORA_DIO1 5 // aka INT Pin
//#define LORA_DIO2 32 //?
#define LORA_CS 3

#define LED 2 // ?

// touchscreen
#define TDECK_TOUCH_INT     12

#define I2C_SDA 13
#define I2C_SCL 14

// lora radio
#define SX1262X_CS LORA_CS
#define SX1262X_IRQ LORA_DIO1
#define SX1262X_RST LORA_RST
#define SX1262X_GPIO LORA_DIO0

#define BATTERY_PIN       4

#define I2S_BCLK            7
#define I2S_LRC             5
#define I2S_DOUT            6

#define BOARD_I2S_WS        I2S_LRC
#define BOARD_I2S_BCK       I2S_BCLK
#ifndef BOARD_I2S_DOUT
#define BOARD_I2S_DOUT      I2S_DOUT
#endif

// T-Deck GUI configuration
#define MAX_MAP 5                          // max count of maps
#define MAX_POINTS 30                      // max count of points
#define MAX_POSROW 40                       // max numbers of rows in POS view

#define TDECK_KEYBOARD_INT  15   // GPIO-06: keyboard IRQ (was 46 = LoRa EN, copied from T-Deck)
#define TDECK_BL_PIN        42

// EN
#define BOARD_GPS_EN  39  // enable GPS module
#define GPS_POWER_PIN BOARD_GPS_EN
#define GPS_POWER_ON  HIGH
#define BOARD_1V8_EN  38  // enable gyroscope module
#define BOARD_6609_EN 41  // enable 7682 module
#define BOARD_LORA_EN 46  // enable LORA module

// W7 (D6-01): die Flottenvorgaben stehen in src/configuration_default.h.
// Der Include gehoert ans ENDE: was diese Datei oben selbst setzt, hat es
// dann schon gesetzt, und die #ifndef-Waechter dort ueberspringen es.
#include <configuration_default.h>   // W7: Flottenvorgaben, #ifndef -- was oben steht, gewinnt
