#ifndef _BMX280_H_
#define _BMX280_H_

#include <Arduino.h>

#if defined (ENABLE_BMX280)

void setupBMX280(bool bNewStart);

bool loopBMX280(void);

float getTemp();
bool getTempOk();   // concept B.8: the last getTemp() is a real reading, not the 0.0 fallback
float getPress();
float getHum();
int getPressALT();
float getPressALTf();
void bmxBaseClear(void);        // altitude "not set": forget the base (no barometric altitude until bmxBaseSet())
void bmxBaseSet(float alt_m);   // base altitude + reset of the base pressure (re-anchored on the next read)

#endif

#endif
