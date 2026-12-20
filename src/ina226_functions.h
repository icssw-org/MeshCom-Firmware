#ifndef _INA226_FUNCTIONS_H_
#define _INA226_FUNCTIONS_H_

#include <Arduino.h>

bool setupINA226();
bool loopINA226();
bool ina226ReadOk();   // APP-SENS-01: the last loopINA226() read had no bus error

float getvBUS();
float getvSHUNT();
float getvCURRENT();
float getvPOWER();

#endif
