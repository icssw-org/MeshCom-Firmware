// Periodic radio transmissions of the two main loops (esp32_main.cpp, nrf52_main.cpp).
#pragma once

void loopPositionBeacon(void);

// firstAllowed releases the first HEY after boot (ESP32: the network start is done).
void loopHeyBeacon(bool firstAllowed);

void loopPingTick(void);
