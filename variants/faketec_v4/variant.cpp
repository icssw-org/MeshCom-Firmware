/*
  Copyright (c) 2014-2015 Arduino LLC.  All right reserved.
  Copyright (c) 2016 Sandeep Mistry All right reserved.
  Copyright (c) 2018, Adafruit Industries (adafruit.com)

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
*/

#include "variant.h"
#include "wiring_constants.h"
#include "wiring_digital.h"
#include "nrf.h"

#ifdef __cplusplus
extern "C"
{
#endif // __cplusplus

    // Liniowa mapa pinów GPIO dla mikrokontrolera nRF52840 (Port P0 i Port P1)
    const uint32_t g_ADigitalPinMap[] =
        {
            // P0.00 - P0.31
            0, 1, 2, 3, 4, 5, 6, 7,
            8, 9, 10, 11, 12, 13, 14, 15,
            16, 17, 18, 19, 20, 21, 22, 23,
            24, 25, 26, 27, 28, 29, 30, 31,

            // P1.00 - P1.15
            32, 33, 34, 35, 36, 37, 38, 39,
            40, 41, 42, 43, 44, 45, 46, 47
        };

    void initVariant()
    {
        // Inicjalizacja podstawowej diody LED na płytce Nice!Nano / SuperMini (jeśli występuje)
#ifdef PIN_LED1
        pinMode(PIN_LED1, OUTPUT);
        digitalWrite(PIN_LED1, LOW);
#endif
    }

#ifdef __cplusplus
}
#endif