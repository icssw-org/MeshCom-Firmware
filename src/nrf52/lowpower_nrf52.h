// PWR-02: nRF52 (RAK4631) part of the low-power relay profile. Runtime switch: lowpowerActive() (lowpower_profile.h).
//
// Profile on the RAK4631 (no WiFi, no ESP32 light sleep): GPS off, display off, Ethernet (RAK13800 web server,
// gateway, ext-UDP, AppLink) off, POS at most hourly (lpEffectivePosIntervalS, shared with the ESP32 loop; HEY keeps
// the normal trickle ceiling TRICKLE_IMAX_S), BLE on, and the SoftDevice power mode LOWPWR instead of the constant
// latency mode the firmware sets at boot. The CPU idling needs no new code: FreeRTOS tickless idle is on in the
// Adafruit core (freertos/config/FreeRTOSConfig.h: configUSE_TICKLESS_IDLE 1) and vPortSuppressTicksAndSleep() ends
// in sd_app_evt_wait() (freertos/portable/CMSIS/nrf52/port_cmsis_systick.c), and nrf52loop() ends in
// delay(csmaLoopDelayMs()) = vTaskDelay() of 100 ms (1 ms while a CAD runs, csma_timing.h): the loop task is blocked
// and the idle task sleeps in sd_app_evt_wait() between the passes. No SoftDevice-incompatible sleep call is added.
//
// Decisions come from lowpower_profile.h (lpEffectivePosIntervalS); this unit holds the glue only.
#pragma once

#include "lowpower_profile.h"

// 1 = SoftDevice power mode LOWPWR in the profile (the boot code sets CONSTLAT, which keeps the HF clock/regulator
// ready: some hundred uA more in every idle phase). 0 = bench fallback, the mode stays as it is.
#ifndef LP_NRF_LOWPWR_MODE
#define LP_NRF_LOWPWR_MODE 1
#endif
// 1 = cut the WisBlock 3V3_S rail (WB_IO2 low, as nrf52EnterDeepSleep() does) after boot: the RAK12500 GPS, the
// W5100S Ethernet and every sensor/display module in the slots lose power. 0 = bench fallback, GPS keeps its power.
#ifndef LP_NRF_CUT_3V3S
#define LP_NRF_CUT_3V3S 1
#endif

#if defined(NRF52_SERIES) && MC_LP_SUPPORTED
// Setup hook, right after the settings flags are loaded (RAM only, the stored settings stay): GPS, display and the
// Ethernet flags off before the setup code acts on them; prints the [LPR];profile;on line.
void lowpowerNrf52Apply(void);
// Loop hook, before the loop delay: first pass = the hardware actions that must wait for the end of setup (display
// blank, 3V3_S cut, power mode); every pass = keep the Ethernet flags off (the Ethernet hardware is not initialised in
// the profile, a runtime --extudp/--webserver would block the loop, see N-20 in nrf52loop()).
void lowpowerNrf52LoopTail(void);
#else
static inline void lowpowerNrf52Apply(void) {}
static inline void lowpowerNrf52LoopTail(void) {}
#endif
