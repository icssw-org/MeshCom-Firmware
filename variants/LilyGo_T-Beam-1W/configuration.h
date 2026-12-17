#pragma once
/*
definitions for LilyGo T-BEAM 1W Board OE3WAS
*/

#include <Arduino.h>
#include <configuration_global.h>

//original LilyGo T-Beam-1W mit MesCom definitions ergänzt und tw. andere Namen

#define UNUSED_PIN                   (0)

#define BOARD_VARIANT_NAME          "LoRa 1W"
#define MODUL_HARDWARE TBEAM_1W

#define RADIO_TYPE_STR  "SX1262"
#define USING_SX1262

#define I2C_SDA                     (8)
#define I2C_SCL                     (9)

#define HAS_GPS
#define GPS_SLEEP_HOLD_ON_LOW
//#define GPS_BAUDRATE_MODUL          9600
#define GPS_RX_PIN                  (5)
#define GPS_TX_PIN                  (6)
#define GPS_PPS_PIN                 (7)
#define GPS_EN_PIN                  (16)
// GPS power switch (generic WZ_GPS_Deactivate()/WZ_GPS_Reset()): enable pin, HIGH = on
#define GPS_POWER_PIN               GPS_EN_PIN
#define GPS_POWER_ON                HIGH
#define GPS_POWER_CYCLE_MS          200   // opt-in: 200 ms off-pulse before power on in WZ_GPS_Reset() (the 1W's previous behaviour)

#define BOARD_LED                   18
#define LED_ON                      HIGH
#define LED_OFF                     LOW

#define BUTTON0_PIN                 (0)   /*BUTTON 0 = GPIO0 (BOOT)*/
#define BUTTON_PIN                  17    /*BUTTON 1 = GPIO17*/

// SPI GPIOs
#define SPI_MOSI                    (11)
#define SPI_SCK                     (13)
#define SPI_MISO                    (12)
#define SPI_CS                      (10)

#define SDCARD_CS                   SPI_CS
#define RADIO_SCLK_PIN              (SPI_SCK)
#define RADIO_MISO_PIN              (SPI_MISO)
#define RADIO_MOSI_PIN              (SPI_MOSI)

#define RADIO_CS_PIN                15
#define RADIO_RST_PIN               3
#define RADIO_LDO_EN                (40)
#define RADIO_CTRL                  (21)
#define RADIO_IRQ_PIN               (1)
#define RADIO_BUSY_PIN              (38)

// SX1262 alternative definitions - duplicates 433MHz/868MHz
#define SX1262_CS RADIO_CS_PIN
#define SX1262_CTL RADIO_CTRL
#define SX126x_BUSY RADIO_BUSY_PIN
#define SX1262_IRQ RADIO_DIO1_PIN
#define SX1262_RST RADIO_RST_PIN

#define NTC_PIN                     (14)
#define FAN_CTRL                    (41)

#define USE_NEW_BATT              // neu batt_functions.cpp nehmen (kommt wenn alle Nodes umgestellt sind raus)
#define USE_BATT
#ifdef USE_BATT
  #define BATTERY_PIN             4
  #define BAT_VOLT_PIN            BATTERY_PIN
  // voltage divider connected here to measure battery voltage
  #define BAT_ADC_PULLUP_RES      300000.0  //intern verbaut
  #define BAT_ADC_PULLDOWN_RES    150000.0  //intern verbaut
  #define BAT_MULTIPLIER (BAT_ADC_PULLUP_RES+BAT_ADC_PULLDOWN_RES)/BAT_ADC_PULLDOWN_RES
  #define ADC_MULTIPLIER          BAT_MULTIPLIER
  #define BAT_MAX_VOLTAGE         8.1       // [--maxv 4.1] für Volt => Proz Umrechnung, definiert durch Akku
  #define BAT_MIN_VOLTAGE         6.5       // für Volt => Proz Umrechnung, definiert durch LDO
  // TBEAM1W-UVLO-01: low-battery deep sleep (src/batt_uvlo.h). Cut-off and recovery are unloaded 2S pack
  // voltages; BAT_MIN_VOLTAGE above stays the 0 % point of the percentage curve.
  #define BAT_UVLO_SUPPORT                  // compile the guard and --lowbattsleep (shared code: off)
  #define BAT_UVLO_DEFAULT_ON     1         // setting default for this board (--lowbattsleep on)
  #define BAT_CUTOFF_VOLTAGE      6.9       // below this for 60 s (filtered): deep sleep
  #define BAT_RECOVER_VOLTAGE     7.2       // timer wake (10 min) boots again at or above this, unloaded
  #define BAT_VOLT_COMPENSATION   0.005    // offset
  #define BAT_VOLT_OFFSET         0         //offset
  #define BAT_VOLT_FACTOR         1.00      //factor
  #define BAT_ATTEN               ADC_11db  // Standard für ESP32 mit VREF = 1.1 V für 0 bis ≈3,9 V Messbereich
  #define BAT_WIDTH               12
  //#define S3_VREF                 (1.1)     // 1.0 - 1.2 V
  //hier ev. noch spezielle Board spezifische Parameter, GPIO, ...
  //...
#endif


#define ADC_PIN                     4
// voltage divider connected here to measure battery voltage
#define BAT_VOL_COMPENSATION        0.25
#define S3_VREF                     (1.1)  // 1.0 - 1.2 V

#define ANALOG_PIN ADC_PIN  //testweise
#define ANALOG_REFRESH_INTERVAL 30 // sec messure intervall

#define HAS_SDCARD
#define HAS_GPS
#define SDCARD_MOSI                 SPI_MOSI
#define SDCARD_MISO                 SPI_MISO
#define SDCARD_SCLK                 SPI_SCK
#define SDCARD_CS                   SPI_CS
#define SD_SHARE_SPI_BUS           // SD-CARD AND RADIO SHARE SPI BUS
#define __HAS_SPI1__

#define HAS_DISPLAY
#define DISPLAY_MODEL               U8G2_SH1106_128X64_NONAME_F_HW_I2C
#define DISPLAY_MODEL_SSD_LIB       SH1106Wire

#define __HAS_SPI1__

// end original LilyGo T-Beam-1W



#define BOARD_COUNTRY 8   // EU8


//#define ENABLE_SOFTSER


#define CURRENT_LIMIT 140 // in mA +20dBm are about 120mA -> check if enough headroom 
#define TX_OUTPUT_POWER 8


//todo #define WAIT_TX x         // waiting after Lora TX in doTX() >800µs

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
// LilyGo T-BEAM 1W + ESP32-S3-WROOM-1-N16R8
// spezielle externe User GPIO noch nicht voll ausdefiniert
// ===== GPIOs =====
//#define OneWire_GPIO xxx

// W7 (D6-01): die Flottenvorgaben stehen in src/configuration_default.h.
// Der Include gehoert ans ENDE: was diese Datei oben selbst setzt, hat es
// dann schon gesetzt, und die #ifndef-Waechter dort ueberspringen es.
#include <configuration_default.h>   // W7: Flottenvorgaben, #ifndef -- was oben steht, gewinnt
