#pragma once

/**
 * @brief Put the T114 TFT into low-power state.
 *
 * Switches the backlight off and sends the ST7789 sleep-in command (0x10).
 * According to the datasheet: "In this mode, the DC: DC converter, internal
 * oscillator and panel driver circuit are stopped. Only the MCU interface and
 * memory works with VDDI power supply. Contents of the memory are safe."
 * The display content is therefore retained and needs no redraw after wake-up.
 *
 * @note The datasheet requires at least 120 ms between sleep-out and the next
 *       sleep-in. This is not enforced here; it is guaranteed by the caller,
 *       because sleep is only requested after an inactivity timeout of seconds.
 *
 * @see Sitronix ST7789V Datasheet, Version 1.6 (2017/09).
 */
void t114TftSleep();

/**
 * @brief Wake the T114 TFT from the low-power state.
 *
 * Sends the ST7789 sleep-out command (0x11), waits for the controller to
 * become ready, then switches the backlight on.
 */
void t114TftWake();
