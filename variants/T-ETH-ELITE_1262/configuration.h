/*
definitions for LILYGO T-ETH-Elite S3 + SX1262 shield
*/

#pragma once

#include <Arduino.h>
#include <configuration_global.h>

#define HAS_ETHERNET

// Manteniamo compatibilità MeshCom
#define MODUL_HARDWARE T_ETH_ELITE_1262

// Frequenze
#define BOARD_COUNTRY 8

// External Hardware
#define ENABLE_BMP390_DISABLED
#define ENABLE_AHT20_DISABLED
#define ENABLE_SHT21_DISABLED
#define ENABLE_BMX680_DISABLED
#define ENABLE_MCP23017_DISABLED
#define ENABLE_INA226_DISABLED
#define ENABLE_MC811_DISABLED
#define ENABLE_RTC_DISABLED
//#define ENABLE_SOFTSER

#define CURRENT_LIMIT 140
#define WAIT_TX 5
#define LORA_BANDWIDTH 125

// GPIO
#define ANALOG_PIN 7
#define ANALOG_REFRESH_INTERVAL 30

#define BATTERY_PIN 2
#define ADC_MULTIPLIER 1

#define BUTTON_PIN 0
#define BUTTON_EXT -1

// Plain user LED on IO38 (GPIO1 is MODEM_RI_PIN)
#define BOARD_LED 38

#define OneWire_GPIO -1

// I2C
#define I2C_SDA 17
#define I2C_SCL 18

// =========================
// Ethernet W5500 (T-ETH-ELITE)
#define ETH_CS_PIN    45
#define ETH_INT_PIN   14
#define ETH_RST_PIN   -1   // not wired (LilyGO pin list); GPIO16 is the LoRa BUSY line
#define ETH_SCLK_PIN  48
#define ETH_MISO_PIN  47
#define ETH_MOSI_PIN  21

// Radio
#define USING_SX1262

// SPI radio
#define RADIO_MISO    9
#define RADIO_MOSI    11
#define RADIO_SCK     10

#define RADIO_CS_PIN    40
#define RADIO_IRQ_PIN   8
#define RADIO_RST_PIN   46
#define RADIO_BUSY_PIN  16

// GPS
#define GPS_RESET_MODE 1
#define GPS_TX_PIN 42
#define GPS_RX_PIN 39

// W7 (D6-01): die Flottenvorgaben stehen in src/configuration_default.h.
// Der Include gehoert ans ENDE: was diese Datei oben selbst setzt, hat es
// dann schon gesetzt, und die #ifndef-Waechter dort ueberspringen es.
#include <configuration_default.h>   // W7: Flottenvorgaben, #ifndef -- was oben steht, gewinnt
