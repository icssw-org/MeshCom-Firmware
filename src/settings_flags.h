// Switches loaded from the stored settings at boot (esp32_main.cpp, nrf52_main.cpp).
#pragma once

// Call after the settings are complete and before anything reads or overrides one of these flags.
// Only bits with the same meaning on both platforms; the others stay in the platform file.
void settingsToFlags(void);
