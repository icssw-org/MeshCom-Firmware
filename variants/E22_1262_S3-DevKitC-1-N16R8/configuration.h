/*
definitions for E22 + ESP32-S3_DevKitC-1_N16R8 Board
*/

#pragma once

#include <Arduino.h>
#include <configuration_global.h>

// E22 specifig config
#define MODUL_HARDWARE ESP32_S3_EBYTE_E22
#define LORA_MODULE_PA_HINT   // the module may have its own amplifier: hint at the TX power on the setup page

// bleibt auch bei E22-900 --> BOARD_COUNTRY schaltet um
//

#define BOARD_COUNTRY 5   // E22-900 -> 868


//#define ENABLE_SOFTSER

#define SX126x_V3
#define SX1262_E22  // E22 900M30S/900M33S

#define CURRENT_LIMIT 140 // in mA +20dBm are about 120mA -> check if enough headroom 


#define WAIT_TX 5         // ticks waiting after Lora TX in doTX()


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

// =============================================
// Custom Board homemade E22-Ebyte Module + ESP32-S3 DevKitC-1-N16R8V
// ===== GPIOs =====
#define USE_NEW_BATT              // neu batt_functions.cpp nehmen (kommt wenn alle Nodes umgestellt sind raus)
#define USE_BATT
#ifdef USE_BATT
  #define BATTERY_PIN             1 // A battery voltage measurement pin, voltage divider connected here to measure battery voltage
  #define BAT_VOLT_PIN            BATTERY_PIN
  #define BAT_ADC_PULLUP_RES      47000.0  //extern
  #define BAT_ADC_PULLDOWN_RES    10000.0  //extern
  #define BAT_MULTIPLIER (BAT_ADC_PULLUP_RES+BAT_ADC_PULLDOWN_RES)/BAT_ADC_PULLDOWN_RES
  #define BAT_MAX_VOLTAGE         4.1     //für Volt => Proz Umrechnung, definiert durch Akku
  #define BAT_MIN_VOLTAGE         3.3       //für Volt => Proz Umrechnung, definiert durch LDO
  #define BAT_VOLT_OFFSET         0         //offset
  #define BAT_VOLT_FACTOR         1      //factor
  #define BAT_ATTEN               ADC_11db
  #define BAT_WIDTH               12
#endif

#define ANALOG_REFRESH_INTERVAL 30 // sec messure intervall

#define BAT_VOL_COMPENSATION        (0.0)

#define BUTTON_PIN  0
#define BUTTON_EXT  21

// Only user LED is the addressable RGB (NeoPixel): GPIO38 on DevKitC-1 v1.1, GPIO48 on v1.0
// (build with -DLED_PIN=48). No plain BOARD_LED.
#define LED_PIXEL 1     // NEOPIXEL
#ifndef LED_PIN
#define LED_PIN 38      // NEOPIXEL
#endif

#define OneWire_GPIO 47

// I2C GPIOs
#define I2C_SDA  8
#define I2C_SCL  9

// SPI GPIOs
#define SCK 12
#define MISO 13
#define MOSI 11
#define SS 10

// E22 Module
#define E22_RXEN 4
#define E22_TXEN 5
#define E22_DIO1 6
#define E22_BUSY 7
#define E22_NRST 17
#define E22_SCK SCK
#define E22_NSS SS
#define LORA_RST E22_NRST // do be compatible with other config.h  

// SX126x_V3 alternative definitions - duplicates 433MHz/868MHz
#define SX126x_CS E22_NSS
#define SX126x_IRQ E22_DIO1
#define SX126x_RST E22_NRST
#define SX126x_GPIO E22_BUSY

#define GPS_TX_PIN  15
#define GPS_RX_PIN  16

//#define GPS_BAUDRATE_SOFTCHECK        // GPS Baudratenermittlung wird mit Software Loop geprüft
//#define ENABLE_GPS_UBLOX_FIX          // UBLOX wird fix festgelegt und kein setup gemacht
//#define GPS_BAUDRATE_SETFIX 38400     // Die Baudrate für GPS wird auf FIXWERT gesetzt

// W7 (D6-01): die Flottenvorgaben stehen in src/configuration_default.h.
// Der Include gehoert ans ENDE: was diese Datei oben selbst setzt, hat es
// dann schon gesetzt, und die #ifndef-Waechter dort ueberspringen es.
#include <configuration_default.h>   // W7: Flottenvorgaben, #ifndef -- was oben steht, gewinnt
