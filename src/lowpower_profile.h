#pragma once
// PWR-02: low-power relay profile, runtime switch (operator 2026-12-17).
//
// The stored setting meshcom_settings.node_lowpower (`--lowpower on|off`) is read once at boot; the profile is
// latched for the whole run (WiFi/Ethernet, display and GPS are decided at boot), so a change takes effect after a
// reboot. BLE stays on in every case: it is the remote control path back out of the profile.
//
// Supported boards: Heltec V3 (ESP32-S3 + SX1262, light sleep on DIO1) and the RAK4631 (nRF52840 + SX1262).
// On every other board the command answers "n/a" and lowpowerActive() is false.

#if defined(BOARD_HELTEC_V3)
#define MC_LP_SUPPORTED 1
#elif defined(BOARD_RAK4630) && !defined(BOARD_T_ECHO) && !defined(BOARD_HELTEC_T114) && !defined(BOARD_FAKETEC_V4)
#define MC_LP_SUPPORTED 1
#else
#define MC_LP_SUPPORTED 0
#endif

// true when the profile was latched on at boot (setting on and board supported); false before the boot latch.
bool lowpowerActive(void);

// ---- PWR-02 rework (IMPL-1217 wave 3, J2): everything below is added to the contract above ----
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>

// POS in the profile: at most once an hour (a longer --postime is kept). HEY keeps the normal trickle ceiling
// TRICKLE_IMAX_S: an hourly HEY would break the neighbour matrix (operator 2026-12-17).
#define LP_POS_INTERVAL_S    3600u

// Raise a configured POS interval (seconds) to the profile minimum; 0 (= the firmware default) becomes the minimum.
static inline uint32_t lpPosIntervalS(uint32_t userPostimeS)
{
    return userPostimeS > LP_POS_INTERVAL_S ? userPostimeS : LP_POS_INTERVAL_S;
}

// The POS interval the loops must use: untouched without the profile, at least LP_POS_INTERVAL_S with it. Every
// writer of posinfo_interval (GPS block, --postime, GPS commands, web setup) may overwrite the profile value, so
// the loops apply this right before the "beacon due" test (esp32_main.cpp, nrf52_main.cpp).
static inline uint32_t lpEffectivePosIntervalS(bool active, uint32_t configuredS)
{
    return active ? lpPosIntervalS(configuredS) : configuredS;
}

// Decision of the boot latch: the profile runs only on a supported board with the stored setting on.
static inline bool lpProfileDecide(bool supported, bool settingOn)
{
    return supported && settingOn;
}

// Latch the profile once, early in setup() right after the settings are loaded; settingOn is
// meshcom_settings.node_lowpower. The first call decides for the whole run, later calls are ignored (the setting
// itself can change at runtime, the profile only after the next boot). lowpowerActive() is false before it.
void lowpowerLatch(bool settingOn);

// RAK4631: the switched 3V3_S rail feeds the WisBlock slot modules. Cutting it under a present I2C device lets the loop
// poll a dead chip; the Adafruit nRF52 Wire has no timeout, so the node could hang with no BLE or serial way back.
// The decision rests on an I2C scan taken while the rail is still on (a hand-kept device list missed the MCP23017):
// the rail is cut only when no device answered. The found devices are named in the log, in --lowpower and in --info,
// as a hint on what keeps drawing the battery (operator 2026-12-17).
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

// Power hint: what the profile could not switch off, in plain words ("" when everything is off). Set by the platform
// glue, read by --lowpower, --info and the web Info page.
void lowpowerSetKeptReason(const char *text);
const char *lowpowerKeptReason(void);
