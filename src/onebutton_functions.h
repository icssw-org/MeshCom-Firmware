#ifndef _ONEBUTTON_FUNCTIONS_H_
#define _ONEBUTTON_FUNCTIONS_H_

#include <Arduino.h>

void init_onebutton(void);
void deinit_onebutton(void);   // BTN-OFF-01: --button off detaches the handlers

#include <OneButton.h>
extern OneButton btn;

#if defined(BOARD_E290)
void wxBtnPageTick();   // WXPAGE-01: tick the BOOT button and the weather page timeout
void wxBtnForeignDraw(); // WXPAGE-01: another screen replaced the BOOT weather page
#endif

void singleClick();
void doubleClick();
void tripleClick();
void PressLong();

#endif