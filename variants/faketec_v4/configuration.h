/*
definitions for FakeTec v4 (nRF52840 ProMicro / SuperMini + SX1262)
*/

#pragma once

#include <Arduino.h>
#include <configuration_global.h>

// Flagi architektury procesora (sprawdzamy, czy nie są już zdefiniowane)
#ifndef NRF52_SERIES
  #define NRF52_SERIES
#endif

#ifndef RAK4631
  #define RAK4631 9
#endif

// FakeTec v4 specific config
#define HARDWARE_ID 58
#define MODUL_HARDWARE FAKETEC_V4
#define HW_SHORT_NAME "FakeTec-v4"
#define HW_VERSION_STR "nRF52840 SX1262"

// --- Częstotliwości i moc nadawania ---
#define RF_FREQUENCY 433175000         // Hz
#define LORA_APRS_FREQUENCY 433775000    // Hz
#define TX_POWER_MAX 22                 // max 22 dBm (SX1262)
#define TX_POWER_MIN 2
#define TX_OUTPUT_POWER 22              // dBm

// --- Wyświetlacz OLED ---
#define HAS_OLED
#define OLED_SDA 17                     // P0.17
#define OLED_SCL 20                     // P0.20

// --- Przycisk i Bateria ---
#define BUTTON_PIN 6                    // D6 / P0.06
#define BATTERY_PIN 4                   // A2 / P0.04
#define ADC_MULTIPLIER 2.0f             // Dzielnik napięcia 10M / 10M

// --- Moduł GPS (UART Serial) ---
#define ENABLE_GPS
#define HAS_GPS
#define GPS_RX_PIN 8                    // nRF RX (połączony z GPS TX)
#define GPS_TX_PIN 9                    // nRF TX (połączony z GPS RX)
#define PIN_GPS_RX 8                    // Kompatybilność wsteczna
#define PIN_GPS_TX 9                    // Kompatybilność wsteczna
#define PIN_GPS_EN 7                    // MOSFET T1 - Sterowanie zasilaniem GPS

// --- Tranzystory MOSFET peryferyjne ---
#define PIN_MOSFET_T2 5                 // MOSFET T2
#define PIN_MOSFET_T3 3                 // MOSFET T3

// --- Czujniki opcjonalne (I2C) ---
#define ENABLE_BMX280
#define ENABLE_BMP390
#define ENABLE_AHT20
#define ENABLE_BMX680
#define ENABLE_INA226
#define ENABLE_RTC

// --- Parametry LoRa APRS / MeshCom ---
#define LORA_PREAMBLE_LENGTH DEFAULT_PREAMPLE_LENGTH

#define LORA_APRS_BANDWIDTH 0         // [0: 125 kHz, 1: 250 kHz, 2: 500 kHz, 3: Reserved]
#define LORA_APRS_SPREADING_FACTOR 12 // [SF7..SF12]
#define LORA_APRS_CODINGRATE 1        // [1: 4/5, 2: 4/6, 3: 4/7, 4: 4/8]
#define LORA_APRS_PREAMBLE_LENGTH 8

#define LORA_BANDWIDTH 1              // [0: 125 kHz, 1: 250 kHz, 2: 500 kHz, 3: Reserved]
#define LORA_SF 11                    // [SF7..SF12]
#define LORA_CR 2                     // [1: 4/5, 2: 4/6, 3: 4/7, 4: 4/8]

#define LORA_SYMBOL_TIMEOUT 0
#define LORA_FIX_LENGTH_PAYLOAD_ON false
#define LORA_IQ_INVERSION_ON false
#define RX_TIMEOUT_VALUE 0            // continuous rx
#define TX_TIMEOUT_VALUE 3000

#define MAX_DEVICE_ID 0xfFfFfFfFfFfF