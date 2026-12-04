/**
 * definitions for T-Deck Board
 */

#pragma once

#include <Arduino.h>
#include <configuration_global.h>

// T-Deck specifig config
#define MODUL_HARDWARE T_DECK
#define SX1262X  // some functions differ from SX127x and SX126x in RadioLib based on Semtech Chip


#define ENABLE_MCP23017_DISABLED
#define ENABLE_INA226_DISABLED
#define ENABLE_MC811_DISABLED
#define ENABLE_RTC_DISABLED
#define ENABLE_BMP390_DISABLED
#define ENABLE_AHT20_DISABLED
#define ENABLE_SHT21_DISABLED

#define ENABLE_SOFTSER

#define ENABLE_AUDIO



#define TDECK_TFT_TIMEOUT 30  // time until display turns dark in seconds

#define WAIT_TX 5         // ticks waiting after Lora TX in doTX()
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

//! The board peripheral power control pin needs to be set to HIGH when using the peripheral
#define TDECK_POWERON 10

#define TDECK_SDCARD_CS     39
#define TDECK_SPI_MOSI      41
#define TDECK_SPI_MISO      38
#define TDECK_SPI_SCK       40

#define TDECK_TFT_CS        12
#define TDECK_TFT_DC        11
#define TDECK_TFT_BACKLIGHT 42

#define BAUD_CHARS 250
#define GPS_RX_PIN        44
#define GPS_TX_PIN        43
// GPS-06: Zweitbelegung fuer selbst verdrahtete Module nach der Belegung bis
// 4.35d (SoftwareSerial RX=43/TX=44). Greift nur, wenn auf RX=44/TX=43 kein
// NMEA-Satz gefunden wird; siehe detectBaudrate() in gps_functions.cpp.
#define GPS_FALLBACK_RX_PIN 43
#define GPS_FALLBACK_TX_PIN 44

#define LORA_RST  17
#define LORA_DIO0 13 // aka BUSY Pin
#define LORA_DIO1 45
#define LORA_DIO2 32 //?
#define LORA_CS 9
//#define LED 2 // ? KBC Fehler GPIO 2 ist Trackball-Button

// trackball
#define TDECK_BOOT_PIN      0
#define TDECK_TBOX_G02      2
#define TDECK_TBOX_G01      3
#define TDECK_TBOX_G04      1
#define TDECK_TBOX_G03      15

// touchscreen
#define TDECK_TOUCH_INT     16


#define I2C_SDA 18
#define I2C_SCL 8

// lora radio
#define SX1262X_CS LORA_CS
#define SX1262X_IRQ LORA_DIO1
#define SX1262X_RST LORA_RST
#define SX1262X_GPIO LORA_DIO0

#define OneWire_GPIO 25 // getestet OE5HWN

#define USE_NEW_BATT              // neu batt_functions.cpp nehmen (kommt wenn alle Nodes umgestellt sind raus)
#define USE_BATT
#ifdef USE_BATT
  #define BATTERY_PIN             4
  #define BAT_VOLT_PIN            BATTERY_PIN
  // voltage divider connected here to measure battery voltage
  #define BAT_ADC_PULLUP_RES      100000.0  //intern verbaut
  #define BAT_ADC_PULLDOWN_RES    100000.0  //intern verbaut
  #define BAT_MULTIPLIER (BAT_ADC_PULLUP_RES+BAT_ADC_PULLDOWN_RES)/BAT_ADC_PULLDOWN_RES
  #define BAT_MAX_VOLTAGE         4.1     //für Volt => Proz Umrechnung, definiert durch Akku
  #define BAT_MIN_VOLTAGE         3.3       //für Volt => Proz Umrechnung, definiert durch LDO
  #define BAT_VOLT_OFFSET         0         //offset
  #define BAT_VOLT_FACTOR         1.08      //factor
  #define BAT_ATTEN               ADC_11db
  #define BAT_WIDTH               12
#endif

#define BUTTON_PIN TDECK_BOOT_PIN

#define I2S_BCLK            7
#define I2S_LRC             5
#define I2S_DOUT            6

// Audio input
#define TDECK_ES7210_MCLK   48
#define TDECK_ES7210_LRCK   21
#define TDECK_ES7210_SCK    47
#define TDECK_ES7210_DIN    14

#define BOARD_I2S_WS        I2S_LRC
#define BOARD_I2S_BCK       I2S_BCLK
#define BOARD_I2S_DOUT      I2S_DOUT

// T-Deck GUI configuration
#define MAX_MAP 5                          // max count of maps
#define MAX_POINTS 30                      // max count of points
#define MAX_POSROW 40                       // max numbers of rows in POS view

#define TDECK_KEYBOARD_INT  46
#define TDECK_BL_PIN        42

// W7 (D6-01): die Flottenvorgaben stehen in src/configuration_default.h.
// Der Include gehoert ans ENDE: was diese Datei oben selbst setzt, hat es
// dann schon gesetzt, und die #ifndef-Waechter dort ueberspringen es.
#include <configuration_default.h>   // W7: Flottenvorgaben, #ifndef -- was oben steht, gewinnt
