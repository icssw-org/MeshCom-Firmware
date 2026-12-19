// Heltec T114: weather page. Shows only the values of sensors that are switched on and deliver a value
// (0 counts as "no value", as in the position beacon); the page does not exist while there is none.
// Whole file is compiled for BOARD_HELTEC_T114 only.
#pragma once

#if defined(BOARD_HELTEC_T114)

bool t114WxAvailable();      // at least one sensor is switched on (a failed read shows "--")

bool t114WxPageActive();
void t114WxPageOpen();       // draws the page and holds it (pageHold); does nothing without a value
void t114WxPageClose();      // leaves the page state only, the caller redraws what comes next
void t114WxPageRedraw();     // full redraw (e.g. after the display was woken)
void t114WxPageUpdate();     // once per second while the page is active: redraws the values if they changed

#endif
