// phone_gw.h -- gateway over the phone, firmware glue. The logic is in phone_gw_core.h.
// The compile switch HAS_PHONE_GW lives there; with 0 everything here is an empty inline.
#ifndef PHONE_GW_H
#define PHONE_GW_H

#include <stddef.h>
#include <stdint.h>

#include "phone_gw_core.h"      // HAS_PHONE_GW
#include "loop_functions.h"     // meshcom_settings, through the platform's settings header
#include "loop_functions_extern.h"
#if HAS_PHONE_GW
#include "ble_phone_drain.h"    // BlePhoneSinkFn, BlePhoneDrain
#endif

#if HAS_PHONE_GW

void phoneGwLoop();                  // every loop pass, both switches off: returns at once
bool phoneGwOpen();                  // relay open (STATE 0)
bool phoneGwOwnWay();                // the own way may send KEEP and drain the queue (no relay running)
bool phoneGwOwnWayResumed();         // true once after a relay ended

// phone_commands.cpp
void phoneGwSessionStart(int provenCode);   // every accepted login; provenCode 0 = no code proven (or not Bluetooth)
void phoneGwSessionEnd();
void phoneGwFrameIn(const uint8_t *buf, size_t len, PhoneLinkOwner src);
BlePhoneDrain phoneGwWindow(BlePhoneSinkFn sink, void *ctx, uint16_t mtu, bool ringHasFrame);   // EMPTY = not its turn
void phoneGwRingSent();
void phoneGwRingRefused();
uint16_t phoneBleMtu();              // defined in phone_commands.cpp

// the main loops: "something waits for the app" and the pause between two windows
bool phoneGwOutPending();
uint32_t phoneGwPaceMs(uint32_t normalMs);

// commands
void phoneGwCodeChanged();
void phoneGwStatusText(char *out, size_t n);

#else

static inline void phoneGwLoop() {}
static inline bool phoneGwOpen() { return false; }
static inline bool phoneGwOwnWay() { return true; }
static inline bool phoneGwOwnWayResumed() { return false; }
static inline bool phoneGwOutPending() { return false; }
static inline uint32_t phoneGwPaceMs(uint32_t normalMs) { return normalMs; }

#endif

// Is there a way to the MeshCom server: an own address, or the relay over the phone. Only where the server is meant.
static inline bool gwHasWay() { return meshcom_settings.node_hasIPaddress || phoneGwOpen(); }

#endif
