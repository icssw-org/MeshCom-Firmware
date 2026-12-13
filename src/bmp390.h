
#ifndef _BMP390_H_
#define _BMP390_H_

#include <Arduino.h>

#if defined (ENABLE_BMP390)

void setupBMP390(bool bNewStart);

bool loopBMP390(void);

double getTemp3();
double getPress3();
float getPressALT3f();                // barometric altitude against the base pair, 0.0 = no base yet
int getPressALT3();
void bmp390BaseSet(float alt_m);      // base altitude + reset of the base pressure (re-anchored on the next read)
void bmp390BaseClear(void);           // altitude "not set": forget the base

#endif

#endif
