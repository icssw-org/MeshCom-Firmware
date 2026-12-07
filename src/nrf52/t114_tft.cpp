#if defined(BOARD_HELTEC_T114)
#include <configuration.h>

#include <Arduino.h>
#include <Adafruit_ST7789.h>

extern Adafruit_ST7789 tft1;   // nrf52_main.cpp
static bool s_tftIsAsleep = false;

void t114TftSleep() {
    digitalWrite(PIN_TFT_LEDA_CTL, HIGH);   // backlight off
    if (!s_tftIsAsleep) {
        tft1.enableSleep(true);             // sleep-in (0x10)
        delay(5);
        s_tftIsAsleep = true;
    }
}

void t114TftWake() {
    if (s_tftIsAsleep) {
        tft1.enableSleep(false);            // sleep-out (0x11)
        delay(5);
        s_tftIsAsleep = false;
    }
    digitalWrite(PIN_TFT_LEDA_CTL, LOW);    // backlight on
}
#endif // BOARD_HELTEC_T114
