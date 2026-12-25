#pragma once

#include <stdint.h>

// displaySleep() and displayWake() are the only code that switches a display controller. Loop task only.

/**
 * @brief Put the display into its low-power state.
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
 * sends the sleep-in command (0x10) through TFT_eSPI, waits 120 ms, as the
 * datasheet requires before the next command, and releases the drawing buffer. In sleep-in the DC/DC converter,
 * the internal display oscillator and the panel scanning are stopped. The
 * datasheet section does not say whether the display memory keeps its content.
 *
 * OLED boards (SSD1306 / SH1106): u8g2 power save, nothing without a display
 * object. The caller sends the black frame first (displayBlankAndSleep()).
 *
 * T5 e-paper and T-Deck Pro: switch the front / key light off; the panel holds
 * its image unpowered.
 *
 * All other boards: displaySleep() and displayWake() do nothing.
 * *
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
 * @brief Make sure the display is awake and lit.
 *
 * Heltec T114 (ST7789) and LilyGo T-Connect Pro (ST7796S): if the controller is
 * asleep, sends the sleep-out command (0x11) and waits before the next command:
 * both datasheets require 5 ms, and the T114 waits exactly that. Then switches
 * the backlight on. The display memory was retained during sleep, so the last
 * drawn content appears; this function does not redraw. If the content changed
 * in the meantime, the caller has to redraw.
 *
 * Heltec Wireless Tracker (ST7735S): if the controller is asleep, sends the
 * sleep-out command (0x11) through TFT_eSPI, waits 120 ms, as the datasheet
 * requires before the next command, and allocates the drawing buffer (not while
 * an update job runs). With a buffer it restores the backlight through
 * tftBacklight() (node_contrast; stays dark while bDisplayIsOff is set), without
 * one the backlight is left as it is. This function does not redraw.
 *
 * OLED boards: ends power save and invalidates the frame compare, so the next
 * frame is sent. T5 e-paper and T-Deck Pro: light on.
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

/** @brief The black frame for an off display; e-paper boards draw nothing. In loop_functions.cpp. */
void displayBlankFrame();

/** @brief Off: black frame first, then sleep. The caller has set bDisplayIsOff. */
void displayBlankAndSleep();

#define DISPLAY_WAKE_MS 30000UL

/**
 * @brief Wake for content that is shown for ms: clears bDisplayIsOff, arms
 *        DisplayOffWait and wakes. Call it before drawing.
 */
void displayWakeFor(uint32_t ms);

/**
 * @brief A button click. With the display stored as off every click restarts the
 *        DISPLAY_WAKE_MS timer. Returns true if this click woke the display.
 */
bool displayButtonWake(bool storedOff);

/**
 * @brief Switch the display off when its timer (DisplayOffWait) has run out and
 *        `--display off` is stored. Called by both main loops on every pass, on every board.
 */
void displayOffTick();
