#ifndef _INA226_FUNCTIONS_H_
#define _INA226_FUNCTIONS_H_

#include <Arduino.h>

bool setupINA226();
void bootINA226();     // setupINA226() unless "--ina226 off" is stored (node_ina226off)
bool loopINA226();
bool ina226ReadOk();   // APP-SENS-01: the last loopINA226() read had no bus error

float getvBUS();
float getvSHUNT();
float getvCURRENT();
float getvPOWER();

#endif
