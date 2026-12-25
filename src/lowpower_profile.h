#pragma once
// Low power, runtime switch: `--lowpower on|off` (stored setting meshcom_settings.node_lowpower). It caps the CPU
// clock (every ESP32) and lets the loop light sleep (boards in MC_LP_LIGHT_SLEEP). Nothing else is switched: WiFi,
// Bluetooth, display, GPS and positions have their own switches. A change takes effect at once,
// on the classic ESP32 partly after a restart (MC_LP_TWO_PLLS).
// nRF52 sleeps between tasks in every mode and has no clock switch: nothing to switch there.

// The one list of boards that can light sleep: ESP32 boards with the console on a UART bridge; their pins are in
// esp32/lowpower_board.h. Out: boards with the console on the chip's own USB, which a light sleep drops (Heltec V4,
// Wireless Tracker, E290, E213, T-Deck, T-Deck Plus, T-Deck Pro, T5, T-Beam Supreme, T3-S3, T-Connect Pro,
// T-ETH Elite, EoRa). Not checked yet: Heltec V2, T-Beam 1W and the classic ESP32 E22 and loraprs boards.
#if defined(BOARD_HELTEC_V3) || defined(BOARD_STICK_V3) || defined(BOARD_WIRELESS_PAPER) || defined(BOARD_E22_S3) || \
    defined(BOARD_TLORA_OLV216) || defined(BOARD_TBEAM) || defined(BOARD_SX1262) || defined(BOARD_SX1268)
#define MC_LP_LIGHT_SLEEP 1
#else
#define MC_LP_LIGHT_SLEEP 0
#endif

#if defined(ESP32) || MC_LP_LIGHT_SLEEP
#define MC_LP_SUPPORTED 1
#else
#define MC_LP_SUPPORTED 0
#endif

// The T-Deck sets its own clock (tdeck_main.cpp) and keeps it until scrolling and sound are checked at the cap.
#if defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
#define MC_LP_CPU_FIXED true
#else
#define MC_LP_CPU_FIXED false
#endif

// Classic ESP32: 240 MHz runs from the 480 MHz PLL, 80 and 160 MHz from the 320 MHz PLL. A change between them
// stops the PLL that clocks WiFi and Bluetooth, so it happens before the radios start and never afterwards.
// ESP32-S3 runs 80 and 240 MHz from one PLL.
#if defined(ESP32) && __has_include("sdkconfig.h")
#include "sdkconfig.h"   // CONFIG_IDF_TARGET_ESP32
#endif
#if defined(CONFIG_IDF_TARGET_ESP32)
#define MC_LP_TWO_PLLS 1
#else
#define MC_LP_TWO_PLLS 0
#endif

// true while the stored setting is on and the board is supported.
bool lowpowerActive(void);

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

#define LP_CPU_MHZ           80u          // lowest clock that runs WiFi and Bluetooth; APB stays 80 MHz
#define LP_PLL320_MAX_MHZ    160u         // two PLLs: the highest clock the 320 MHz PLL gives

// Zero-initialise: static LpCpu cpu;
struct LpCpu
{
    uint32_t bootMhz;   // clock found on the first call, restored when the cap goes
    bool     capped;
};

// The clock to set now in MHz, 0 = leave it alone. The cap holds while the profile is on and no update job runs.
// The first call is the boot call, before the radios: any change is allowed there. Later calls on a chip with two PLLs
// stay on the running one: above 160 MHz the clock is kept until the restart, a lifted cap ends at 160 MHz.
static inline uint32_t lpCpuStep(LpCpu &c, uint32_t curMhz, bool active, bool updating, bool fixedClock, bool twoPlls)
{
    const bool boot = c.bootMhz == 0;
    if (boot) c.bootMhz = curMhz;
    const bool cap = active && !updating && !fixedClock && c.bootMhz > LP_CPU_MHZ;
    if (cap == c.capped) return 0;
    uint32_t mhz = cap ? LP_CPU_MHZ : c.bootMhz;
    if (twoPlls && !boot)
    {
        if (curMhz > LP_PLL320_MAX_MHZ) return 0;
        if (mhz > LP_PLL320_MAX_MHZ) mhz = LP_PLL320_MAX_MHZ;
    }
    c.capped = cap;
    return mhz;
}

// The CPU part of the --lowpower on|off answer; curMhz is the clock running when the command arrives.
static inline const char *lpCpuAnswer(bool on, bool fixedClock, bool twoPlls, uint32_t curMhz)
{
    if (fixedClock) return "CPU stays at 160 MHz on the T-Deck";
    if (twoPlls && on && curMhz > LP_PLL320_MAX_MHZ) return "CPU capped at 80 MHz after a restart";
    if (twoPlls && !on && curMhz <= LP_PLL320_MAX_MHZ) return "CPU at 160 MHz, full clock after a restart";
    return on ? "CPU capped at 80 MHz" : "CPU clock restored";
}

// State for --info, --lowpower and the web Info page; curMhz is the running clock.
static inline const char *lpStatus(bool active, bool fixedClock, bool twoPlls, uint32_t curMhz)
{
    if (active && twoPlls && !fixedClock && curMhz > LP_PLL320_MAX_MHZ) return "on after a restart";
    return active ? "on" : "off";
}

// The running CPU clock in MHz where the answers depend on it (MC_LP_TWO_PLLS), else 0.
uint32_t lowpowerCpuMhz(void);

// Power hint: what holds the light sleep off, in plain words. Set by the platform glue, read by --lowpower, --info and
// the web Info page; "" while the profile is off.
void lowpowerSetKeptReason(const char *text);
const char *lowpowerKeptReason(void);
