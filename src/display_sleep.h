#pragma once

/**
 * @brief Put the TFT into its low-power state.
 *
 * Only the display sleeps, the node keeps running.
 *
 * Heltec T114 (ST7789) and LilyGo T-Connect Pro (ST7796S): switches the
 * backlight off and sends the sleep-in command (0x10). Both datasheets describe
 * the command identically: "In this mode, the DC: DC converter, internal
 * oscillator and panel driver circuit are stopped. Only the MCU interface and
 * memory works with VDDI power supply. Contents of the memory are safe." The
 * display content is therefore retained and needs no redraw after wake-up.
 * Both datasheets require a wait of 5 ms before the next command; the T114
 * waits exactly that.
 *
 * Heltec Wireless Tracker (ST7735S): sets the backlight PWM duty to 0, then
 * sends the sleep-in command (0x10) through TFT_eSPI and waits 120 ms, as the
 * datasheet requires before the next command. In sleep-in the DC/DC converter,
 * the internal display oscillator and the panel scanning are stopped. The
 * datasheet section does not say whether the display memory keeps its content.
 *
 * All other boards: displaySleep() and displayWake() do nothing.
 *
 * @note Wireless Tracker: blocks the calling (loop) task for 120 ms on each
 *       sleep-in and on each sleep-out, never when the state does not change.
 *       The 120 ms wait after sleep-out also keeps the 120 ms minimum between
 *       sleep-out and the next sleep-in.
 * @note T114: the datasheet requires at least 120 ms between sleep-out and the
 *       next sleep-in. This is not enforced here; it is guaranteed by the
 *       caller, because sleep is only requested after an inactivity timeout of
 *       seconds.
 * @note T-Connect Pro: Arduino_GFX displayOff() and displayOn() wait 120 ms
 *       after the command, longer than the 5 ms required. This blocks the
 *       calling (loop) task on each sleep-in and on each sleep-out, never when
 *       the state does not change. The 120 ms wait after sleep-out also keeps
 *       the 120 ms minimum between sleep-out and the next sleep-in.
 *
 * @see Sitronix ST7735S Datasheet, Version 1.1, 10.1.11 SLPIN (10h) and
 *      10.1.12 SLPOUT (11h):
 *      https://cdn.sparkfun.com/assets/9/0/2/5/8/ST7735S_v1.1.pdf
 * @see Sitronix ST7789V Datasheet, Version 1.6 (2017/09).
 * @see Sitronix ST7796S Datasheet, Version 1.0, 9.2.12 SLPIN (10h) and
 *      9.2.13 SLPOUT (11h):
 *      https://dl.espressif.com/dl/schematics/ST7796S_SPEC_V1.0.pdf
 */
void displaySleep();

/**
 * @brief Make sure the TFT is awake and lit.
 *
 * Heltec T114 (ST7789) and LilyGo T-Connect Pro (ST7796S): if the controller is
 * asleep, sends the sleep-out command (0x11) and waits before the next command:
 * both datasheets require 5 ms, and the T114 waits exactly that. Then switches
 * the backlight on. The display memory was retained during sleep, so the last
 * drawn content appears; this function does not redraw. If the content changed
 * in the meantime, the caller has to redraw.
 *
 * Heltec Wireless Tracker (ST7735S): if the controller is asleep, sends the
 * sleep-out command (0x11) through TFT_eSPI and waits 120 ms, as the datasheet
 * requires before the next command. Then restores the backlight through
 * tftBacklight() (node_contrast; stays dark while bDisplayIsOff is set). This
 * function does not redraw.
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
