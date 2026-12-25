#pragma once
// Low power, runtime switch: `--lowpower on|off` (stored setting meshcom_settings.node_lowpower). It caps the CPU
// clock (every ESP32) and lets the loop light sleep (boards in MC_LP_LIGHT_SLEEP). Nothing else is switched: WiFi,
// Bluetooth, display, GPS and positions have their own switches. A change takes effect at once,
// on the classic ESP32 partly after a restart (MC_LP_TWO_PLLS).
// nRF52 sleeps between tasks in every mode and has no clock switch: nothing to switch there.

// The one list of boards that can light sleep (ESP32, radio interrupt on a GPIO below 32).
#if defined(BOARD_HELTEC_V3)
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

// lpRailCutAllowed, lpI2cDeviceName and lpFormatFound have no caller yet: the sensor rail switch of the RAK4631
// (`--gps off`, wave 4) uses them.
// RAK4631: the switched 3V3_S rail feeds the WisBlock slot modules. Cutting it under a present I2C device lets the loop
// poll a dead chip; the Adafruit nRF52 Wire has no timeout, so the node could hang with no BLE or serial way back.
// The decision rests on an I2C scan taken while the rail is still on (a hand-kept device list missed the MCP23017):
// the rail is cut only when no device answered.
static inline bool lpRailCutAllowed(unsigned found_count)
{
    return found_count == 0;
}

// Typical WisBlock / MeshCom I2C devices by address; a hint, not an identification (addresses are shared).
static inline const char *lpI2cDeviceName(uint8_t a)
{
    if (a >= 0x20 && a <= 0x27) return "MCP23017 IO";
    switch (a)
    {
        case 0x3C: case 0x3D: return "OLED";
        case 0x52: return "RTC";
        case 0x38: return "AHT20";
        case 0x40: return "SHT21/INA226";
        case 0x41: case 0x44: case 0x45: return "INA226";
        case 0x53: return "LTR390";
        case 0x5A: case 0x5B: return "CCS811";
        case 0x5C: case 0x5D: return "LPS22/LPS33";
        case 0x76: case 0x77: return "BME/BMP";
        case 0x55: return "fuel gauge";
        default: return "I2C device";
    }
}

// "RTC (0x52), OLED (0x3C)" into out (always terminated, truncated to cap).
static inline void lpFormatFound(const uint8_t *addrs, size_t n, char *out, size_t cap)
{
    if (cap == 0) return;
    out[0] = 0;
    size_t len = 0;
    for (size_t i = 0; i < n && len + 1 < cap; i++)
    {
        int w = snprintf(out + len, cap - len, "%s%s (0x%02X)", i ? ", " : "", lpI2cDeviceName(addrs[i]), (unsigned)addrs[i]);
        if (w < 0) break;
        len += (size_t)w;
        if (len >= cap) { out[cap - 1] = 0; break; }
    }
}

// Power hint: what holds the light sleep off, in plain words. Set by the platform glue, read by --lowpower, --info and
// the web Info page; "" while the profile is off.
void lowpowerSetKeptReason(const char *text);
const char *lowpowerKeptReason(void);
