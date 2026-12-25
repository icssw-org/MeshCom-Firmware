/**
 * Radio front end of the Heltec V4 for 868/915 MHz: transmit amplifier and receive amplifier.
 * The 433 MHz version has none. Built with HELTEC_V4_HAS_PA (platformio.ini).
 *
 * Two versions exist, told apart at boot by the pull inside the chip at GPIO 2:
 *
 *   pin                      V4.2 (GC1109)           V4.3 (KCT8103L)
 *   GPIO 7  P_LORA_PA_POWER  supply                  supply
 *   GPIO 2  P_LORA_PA_EN     chip on, pulled low     chip on, pulled high
 *   GPIO 46 P_LORA_PA_TX_EN  high while sending      not used
 *   GPIO 5  P_LORA_PA_CTX    not used                high while sending; receive: low = amplifier, high = bypass
 *
 * DIO2 of the SX1262 switches between sending and receiving on both.
 */

#pragma once

#include <Arduino.h>

#if defined(BOARD_HELTEC_V4) && defined(HELTEC_V4_HAS_PA)

/** Finds the front end and sets its pins for receive. Call once during setup, after the settings are loaded and before the radio starts. */
void initPAControl();

/** Call before radio.startTransmit(). */
void enablePATransmit();

/** Back to receive. Call after radio.finishTransmit(). */
void disablePATransmit();

/** True on a V4.3: its receive amplifier can be bypassed (--rxamp off). */
bool paHasRxBypass(void);

/** Takes node_rxamp over now; during a transmission it waits for disablePATransmit(). */
void paApplyRxAmp(void);

#else

static inline bool paHasRxBypass(void) { return false; }
static inline void paApplyRxAmp(void) {}

#endif
