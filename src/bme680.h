#ifndef _BME680_H_
#define _BME680_H_

#include <Arduino.h>

#if defined (ENABLE_BMX680)

void setupBME680(void);

int bme680_get_endTime();

void getBME680();

void bme680BaseClear(void);        // altitude "not set": forget the base
void bme680BaseSet(float alt_m);   // base altitude + reset of the base pressure (re-anchored on the next read)

#endif

#endif
