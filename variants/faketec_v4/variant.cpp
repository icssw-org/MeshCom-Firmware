#include "variant.h"
#include "wiring_constants.h"
#include "wiring_digital.h"
#include "nrf.h"

#ifdef __cplusplus
extern "C"
{
#endif

const uint32_t g_ADigitalPinMap[] =
{
    // Port P0 (0 .. 31)
    0,  1,  2,  3,  4,  5,  6,  7,
    8,  9,  10, 11, 12, 13, 14, 15,
    16, 17, 18, 19, 20, 21, 22, 23,
    24, 25, 26, 27, 28, 29, 30, 31,

    // Port P1 (32 .. 47)
    32, 33, 34, 35, 36, 37, 38, 39,
    40, 41, 42, 43, 44, 45, 46, 47
};

void initVariant()
{
    // Zaczenie przetwornicy zasilajcej 3.3V (VCC / LoRa / I2C)
    pinMode(13, OUTPUT);
    digitalWrite(13, HIGH);

    // Zaczenie zasilania GPS (P0.24)
    pinMode(24, OUTPUT);
    digitalWrite(24, HIGH);

    // Dioda LED na Nice!Nano (P0.15)
    pinMode(PIN_LED1, OUTPUT);
    digitalWrite(PIN_LED1, !LED_STATE_ON);
}

#ifdef __cplusplus
}
#endif