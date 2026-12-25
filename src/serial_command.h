#pragma once

// Reads one byte per call from the serial console (ESP32 also: net console) and runs a completed line.
// One source for ESP32 and nRF52 (serial_command.cpp); ESP32 adds the TX gate and the net console.
// Call from the loop task only. Test: test_serial_command_twin, built once per platform (native_serial_*).
void checkSerialCommand(void);

// SER-JUNK-01: true while the node transmits on LoRa (ESP32: esp32_main.cpp). The serial reader holds UART input
// during TX and discards it afterwards (supply spikes of 1-2 W PAs put noise on the UART).
bool serialLoraTxBusy(void);
