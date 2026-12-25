// When Bluetooth runs, and when switching a radio off would lock the operator out. The decisions have no Arduino calls
//; the functions at the end are implemented per platform.
//
// Bluetooth runs for 5 minutes after every restart, also when stored off, and longer while a phone stays linked.
// The stored setting never changes by this.
#pragma once

#include <stdint.h>

#define BLE_BOOT_WINDOW_MS (5u * 60u * 1000u)
#define BLE_OFF_DELAY_MS   1500u   // a linked phone gets the answer to its "--ble off" before the link is dropped

struct BleRun
{
    bool windowOver;   // latched: millis() wraps after 49 days
    bool forcedOff;    // switched off by hand after the window: a linked phone does not keep it up
    uint32_t offAtMs;  // when that was
};

// Time left of the window after the restart, 0 once it has run out.
static inline uint32_t bleWindowLeftMs(BleRun &r, uint32_t nowMs)
{
    if(nowMs >= BLE_BOOT_WINDOW_MS)
        r.windowOver = true;
    return r.windowOver ? 0 : BLE_BOOT_WINDOW_MS - nowMs;
}

// linked false: may a new phone come (advertise)? linked true: does the present one keep the stack up?
static inline bool bleWanted(BleRun &r, bool storedOn, bool linked, uint32_t nowMs)
{
    const bool window = bleWindowLeftMs(r, nowMs) > 0;
    if(storedOn)
        r.forcedOff = false;
    return storedOn || window || (linked && (!r.forcedOff || nowMs - r.offAtMs < BLE_OFF_DELAY_MS));
}

// A switch command or touch. True: apply it now. False: it is "off" and the window still runs.
static inline bool bleSwitch(BleRun &r, bool on, uint32_t nowMs)
{
    if(!on && bleWindowLeftMs(r, nowMs) > 0)
        return false;
    r.forcedOff = !on;
    r.offAtMs = nowMs;
    return true;
}

// The ways into the node over the network besides Bluetooth.
struct NetWays
{
    bool ethernet;    // the node's network is the cable, not WiFi
    bool ethUp;       // ... and it has an address
    bool wifiSetUp;   // access point, or a network name is stored
    bool service;     // something answers there (web page, console)
};

static inline bool netWayLeft(bool bleStored, bool wifiStored, const NetWays &w)
{
    return bleStored || (w.service && (w.ethernet ? w.ethUp : wifiStored && w.wifiSetUp));
}

static inline const char *bleStateText(bool stored, bool running)
{
    if(stored)
        return "on";
    return running ? "off (still running: after a restart or for a linked phone)" : "off";
}

// Commands (cmd_services.cpp).
#define CMD_WAYS_BACK "Ways back: the serial console, or Bluetooth for 5 minutes after a restart.\n"
bool netWayInLeft(bool bleStored, bool wifiGoingOff);   // netWayLeft() with this node's state
void cmdTell(const char *fmt, ...) __attribute__((format(printf, 1, 2)));   // an answer to the console and the phone

// Platform side: esp32_main.cpp and nrf52_ble.cpp.
uint32_t bleBootLeftMs();   // bleWindowLeftMs() of this node
bool bleRadioRunning();     // advertising or linked
#if defined(NRF52_SERIES)
void nrf52BleSetEnabled(bool on);   // as esp32SetBleEnabled(): the caller has stored node_bleon
#endif
