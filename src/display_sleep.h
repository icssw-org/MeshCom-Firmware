#pragma once

/**
 * @brief Put the TFT into its low-power state.
 *
 * Only the display sleeps, the node keeps running.
 *
 * Heltec T114 (ST7789): switches the backlight off and sends the sleep-in
 * command (0x10). According to the datasheet: "In this mode, the DC: DC
 * converter, internal oscillator and panel driver circuit are stopped. Only the
 * MCU interface and memory works with VDDI power supply. Contents of the memory
 * are safe." The display content is therefore retained and needs no redraw
 * after wake-up.
 *
 * LilyGo T-Connect Pro: switches the backlight off only.
 *
 * All other boards: displaySleep() and displayWake() do nothing.
 *
 * @note T114: the datasheet requires at least 120 ms between sleep-out and the
 *       next sleep-in. This is not enforced here; it is guaranteed by the
 *       caller, because sleep is only requested after an inactivity timeout of
 *       seconds.
 *
 * @see Sitronix ST7789V Datasheet, Version 1.6 (2017/09).
 */
void displaySleep();

/**
 * @brief Make sure the TFT is awake and lit.
 *
 * Heltec T114 (ST7789): if the controller is asleep, sends the sleep-out
 * command (0x11) and waits 5 ms, as the datasheet requires before the next
 * command. Then switches the backlight on. The display memory was retained
 * during sleep, so the last drawn content appears; this function does not
 * redraw. If the content changed in the meantime, the caller has to redraw.
 *
 * LilyGo T-Connect Pro: switches the backlight on only.
 *
 * All other boards: does nothing.
 *
 * Safe to call while the display is already awake (then it only sets the
 * backlight). It is also called on every redraw.
 *
 * @note Does not change bDisplayIsOff; the caller sets it.
 * @note T114: do not call displaySleep() within 120 ms after a wake-up that
 *       actually sent sleep-out (datasheet).
 */
void displayWake();
