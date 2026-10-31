#pragma once

#ifndef _VARIANT_FAKETEC_V4_
#define _VARIANT_FAKETEC_V4_

/** Master clock frequency */
#define VARIANT_MCK (64000000ul)

#define USE_LFXO // Board uses 32khz crystal for LF

#include <Arduino.h>

#ifdef __cplusplus
extern "C"
{
#endif

// Number of pins defined in PinDescription array
#define PINS_COUNT (48)
#define NUM_DIGITAL_PINS (48)
#define NUM_ANALOG_INPUTS (6)
#define NUM_ANALOG_OUTPUTS (0)

// LEDs
#define PIN_LED1 (15)
#define PIN_LED2 (15)

#define LED_BUILTIN PIN_LED1
#define LED_CONN PIN_LED1
#define LED_GREEN PIN_LED1
#define LED_BLUE PIN_LED2
#define LED_STATE_ON 1

/*
 * Analog pins
 */
#define PIN_A0 (2)
#define PIN_A1 (3)
#define PIN_A2 (4)      // Batt% measurement pin (A2 / P0.04)
#define PIN_A3 (28)
#define PIN_A4 (29)
#define PIN_A5 (30)

static const uint8_t A0 = PIN_A0;
static const uint8_t A1 = PIN_A1;
static const uint8_t A2 = PIN_A2;
static const uint8_t A3 = PIN_A3;
static const uint8_t A4 = PIN_A4;
static const uint8_t A5 = PIN_A5;

#define ADC_RESOLUTION 14

// Other pins
#define PIN_AREF (2)

static const uint8_t AREF = PIN_AREF;

/*
 * Serial interfaces (GPS UART)
 */
#define PIN_SERIAL1_RX (8)   // nRF RX polaczony z GPS TX
#define PIN_SERIAL1_TX (9)   // nRF TX polaczony z GPS RX

/*
 * SPI Interfaces (SX1262 LoRa Radio)
 */
#define SPI_INTERFACES_COUNT 1

#define PIN_SPI_MISO (14)
#define PIN_SPI_MOSI (11)
#define PIN_SPI_SCK  (13)

static const uint8_t SS   = 10;
static const uint8_t MOSI = PIN_SPI_MOSI;
static const uint8_t MISO = PIN_SPI_MISO;
static const uint8_t SCK  = PIN_SPI_SCK;

/*
 * Wire Interfaces (OLED SSD1306 Display)
 */
#define WIRE_INTERFACES_COUNT 1

#define PIN_WIRE_SDA (17)
#define PIN_WIRE_SCL (20)

#ifdef __cplusplus
}
#endif

#endif // _VARIANT_FAKETEC_V4_