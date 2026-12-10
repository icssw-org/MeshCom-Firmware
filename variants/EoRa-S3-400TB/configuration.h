/*
 * EBYTE EoRa-S3-400TB
 * ESP32-S3FH4R2 (4 MB flash, 2 MB PSRAM) + E22-400MM22S (SX1268, 433 MHz)
 * OLED SSD1306 on Wire1; external I2C sensors on Wire.
 */

#pragma once

#include <Arduino.h>
#include <configuration_global.h>

#define MODUL_HARDWARE EBYTE_EORA_S3_HW

#define SX126x_V3
#define SX1268_E22

#define ENABLE_GPS_DISABLED

#define CURRENT_LIMIT 140
#define WAIT_TX 5
#define TX_OUTPUT_POWER 22
#define TX_POWER_MAX 22

#define BUTTON_PIN 0

#define USE_NEW_BATT
#define USE_BATT
#define BATTERY_PIN             1
#define BAT_VOLT_PIN            BATTERY_PIN
#define BAT_MULTIPLIER          2.0
#define BAT_MAX_VOLTAGE         4.2
#define BAT_MIN_VOLTAGE         3.3
#define BAT_VOLT_OFFSET         0.0
#define BAT_VOLT_FACTOR         1.0
#define BAT_ATTEN               ADC_11db
#define BAT_WIDTH               12
#define ANALOG_REFRESH_INTERVAL 30

#define OneWire_GPIO -1

// External I2C sensors
#define I2C_SDA 38
#define I2C_SCL 39

// Built-in SSD1306 OLED on the second I2C bus
#define SDA_PIN 18
#define SCL_PIN 17

// E22-400MM22S / SX1268 radio GPIO mapping
#define RADIO_SCLK_PIN 5
#define RADIO_MISO_PIN 3
#define RADIO_MOSI_PIN 6
#define RADIO_CS_PIN   7
#define RADIO_DIO1_PIN 33
#define RADIO_IRQ_PIN  33
#define RADIO_RST_PIN  8
#define RADIO_BUSY_PIN 34

#define E22_SCK  RADIO_SCLK_PIN
#define E22_NSS  RADIO_CS_PIN
#define E22_DIO1 RADIO_DIO1_PIN
#define E22_BUSY RADIO_BUSY_PIN
#define E22_NRST RADIO_RST_PIN
#define LORA_RST E22_NRST

#define SX126x_CS   E22_NSS
#define SX126x_IRQ  E22_DIO1
#define SX126x_RST  E22_NRST
#define SX126x_GPIO E22_BUSY

#include <configuration_default.h>
