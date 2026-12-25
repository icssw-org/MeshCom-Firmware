// no_cc310.h -- force-included (-include) by [env:wiscore_rak4631] only (IMAGE-SLIM-01 item 1).
// The framework core and Bluefruit52Lib switch the CryptoCell-310 code (LESC pairing, ECDH, 30 kB) on with
// #ifdef NRF_CRYPTOCELL. BLE pairing here is legacy with a static PIN (Security.setPIN sets lesc = 0), so
// that code never runs; undefining the macro in every translation unit keeps class layouts identical.
// Only valid with setPIN() in nrf52_ble.cpp: without a static PIN the node would lose LESC silently (test_pin_hash checks both together).
// <nrf.h> comes first in every file now, so __CORTEX_M is always set: SX126x aes.cpp takes its 32 bit path (not linked today).
// The build does not track this file as a dependency: clean build after a change.
#ifndef __ASSEMBLER__
#include <nrf.h>
#undef NRF_CRYPTOCELL
#endif
