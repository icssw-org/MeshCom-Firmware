#pragma once

// The one declaration of the RadioLib radio object, included by every file that uses it and by
// esp32/esp32_main.cpp, which defines it. A class here that differs from the definition is then a
// compile error: with a wrong class the calls go to that chip's limits (SX1278 ends at 525 MHz, the
// SX1276 that is really there reaches 1020 MHz). Keep the blocks in step with the definitions.
// Boards without one of these macros (nRF52, T5-ePaper) have no declaration here.

#include <configuration.h>

#ifdef SX127X
    #include <RadioLib.h>
    extern SX1276 radio;
#endif

#ifdef BOARD_E220
    #include <RadioLib.h>
    // RadioModule derived from SX1262
    extern LLCC68 radio;
#endif

#ifdef SX126X
    #include <RadioLib.h>
    extern SX1268 radio;
#endif

#ifdef SX1268_E22
    #include <RadioLib.h>
    extern SX1268 radio;
#endif

#if defined(SX1262X) || defined(SX1262_E22) || defined(USING_SX1262) || defined(SX1262_V3) || \
    defined(SX1262_E290) || defined(SX1262_V4)
    #include <RadioLib.h>
    extern SX1262 radio;
#endif
