// Light sleep part of --lowpower, ESP32 (boards in MC_LP_LIGHT_SLEEP, src/lowpower_profile.h). The loop sleeps between
// passes, woken by the radio's receive interrupt (packet received), the button, the console or a timer. The node stays a relay:
// the radio keeps receiving in continuous RX while the host sleeps, and every frame is processed, deduplicated and
// re-sent by the normal loop after the wake.
//
// This header is the pure decision part (host-testable, no Arduino includes): lpCanSleep() decides
// whether the loop may sleep now, lpSleepBudgetMs() how long. The ESP32 glue (lowpower_relay.cpp)
// fills LpState from the firmware globals and owns the sleep itself.

#ifndef _LOWPOWER_RELAY_H_
#define _LOWPOWER_RELAY_H_

#include <stddef.h>
#include <stdint.h>

#include "lowpower_profile.h"   // MC_LP_LIGHT_SLEEP, lowpowerActive()

// Sleep constants.
// Classic ESP32: the Bluetooth controller does not survive a light sleep. Its modem sleep runs from the main crystal
// (sdkconfig CONFIG_BTDM_CTRL_LPCLK_SEL_MAIN_XTAL, no 32 kHz crystal), which a light sleep stops, so the node sleeps
// only with the controller off. The rule below is for the ESP32-S3.
// BLE duty cycle (advertising stays on, the phone must find the node): the controller has no modem sleep here
// (prebuilt sdkconfig CONFIG_BT_CTRL_SLEEP_MODE_EFF 0, internal RC clock, no 32 kHz crystal), so
// it advertises only while the chip is awake, and the FreeRTOS tick (NimBLE host timers) does not advance in a light
// sleep. Rule: one light sleep of at most LP_SLEEP_CAP_MS, then at least LP_AWAKE_WINDOW_MS awake. NimBLE's default
// advertising interval for a connectable undirected advertiser is 30-60 ms (ble_gap_adv_dflt_itvls, no setting
// needed), so an awake window of 250 ms holds four or more advertising events.
#define LP_SLEEP_CAP_MS      1000u        // longest single light sleep: loop jobs on a 1-s cadence slip by <= 1 s
#define LP_AWAKE_WINDOW_MS   250u         // awake after every light sleep: BLE advertising and host timers
// 1 = light sleep between loop passes; 0 = bench fallback with one edit (-D LP_LIGHT_SLEEP_ENABLED=0 also works):
// --lowpower then only caps the CPU clock, the loop never sleeps.
#ifndef LP_LIGHT_SLEEP_ENABLED
#define LP_LIGHT_SLEEP_ENABLED 1
#endif
#define LP_MIN_SLEEP_MS      20u          // shorter budgets are not worth the sleep entry/exit
#define LP_BOOT_HOLD_MS      180000u      // no sleep in the first 3 min: console access, first POS/HEY window
#define LP_CONSOLE_HOLD_MS   60000u       // stay awake 60 s after console activity (typed input is not lost)
#define LP_BUTTON_HOLD_MS    1000u        // stay awake after the button was low, until the click is decoded
#define LP_REJECT_HOLD_MS    1000u        // wait after a rejected sleep before the next try

// Everything lpCanSleep() looks at. One field per blocking condition; the glue documents the
// firmware variable behind each one.
struct LpState
{
    uint32_t nowMs;            // millis()
    bool     radioUp;          // bRadio: no radio, no DIO1 wake -> stay awake
    bool     txActive;         // tx_is_active: a transmission is on air
    bool     txIrqArmed;       // bEnableInterruptTransmit: TX started, TX-done IRQ not yet seen
    bool     txDonePending;    // transmittedFlag: TX-done IRQ seen, loop has not handled it
    bool     rxIrqDisarmed;    // !bEnableInterruptReceive: RX gated off (CAD, spectrum sweep, restart)
    bool     rxFlagPending;    // receiveFlag: DIO1 fired, packet not read yet
    bool     rxReading;        // is_receiving: a read/process is in flight
    bool     rxParked;         // rxParkCount() > 0: packets parked by the web wait, not drained yet
    bool     packetMidAir;     // preamble/header IRQ with a real signal: a packet is arriving
    bool     rxPinHigh;        // the radio's receive interrupt pin already high: an IRQ the loop has not seen yet
    bool     txRingBusy;       // txRingDepth() > 0: relay/ACK/beacon pending or awaiting its retry
    bool     csmaGatePending;  // iReceiveTimeOutTime == 0 and no TX armed: TX gate runs next pass
    bool     serialInput;      // Serial.available() > 0
    bool     phoneConnected;   // BLE client connected
    bool     btControllerOn;   // classic ESP32: the Bluetooth controller is enabled
    bool     wifiOn;           // WiFi.getMode() != WIFI_OFF: the radio's real state, not the setting
    bool     ethernetOn;       // the node's network runs over Ethernet
    bool     gpsOn;            // GPS on and detected: its characters are lost while asleep
    bool     windOn;           // wind sensor counting: pulses are lost while asleep
    bool     softSerialOn;     // soft serial on: received bytes are lost while asleep
    bool     beeping;          // a beeper tone or alarm runs: it stops while asleep
    bool     buttonDown;       // the button is pressed now
    bool     buttonSeen;       // the button was low at least once (lastButtonMs valid)
    uint32_t lastButtonMs;     // millis() of the last pass or wake that saw the button low
    bool     consoleSeen;      // console activity seen at least once (lastConsoleMs valid)
    uint32_t lastConsoleMs;    // millis() of the last console activity
    bool     bootHoldDone;     // latched once millis() reached LP_BOOT_HOLD_MS (lpBootHoldDone): no re-arm after the wrap
    bool     bleOff;           // Bluetooth not running: no advertising, so no awake window between sleeps
    bool     haveSlept;        // at least one light sleep ran (lastWakeMs valid)
    uint32_t lastWakeMs;       // millis() at the end of the last light sleep (awake window)
};

// Where a GPIO's latched interrupt status is cleared: pins 32 and up are in a second register.
struct LpIntrClear { bool high; uint32_t mask; };
static inline LpIntrClear lpIntrClear(int pin)
{
    LpIntrClear c = { pin >= 32, (uint32_t)1u << (pin & 31) };
    return c;
}

// The button is a wake source only when enabled, on a usable GPIO that is not the radio interrupt.
static inline bool lpButtonWakeArm(bool enabled, bool pinValid, int pin, int radioPin)
{
    return enabled && pinValid && pin != radioPin;
}

// Did the button end the sleep? A GPIO wake with the radio line low is the button even if it is released again.
static inline bool lpButtonWoke(bool armed, bool gpioWake, bool pinLow, bool radioHigh)
{
    return armed && (pinLow || (gpioWake && !radioHigh));
}

// One scheduled loop job: due at atMs (millis() clock) when armed.
struct LpDue
{
    bool     armed;
    uint32_t atMs;
};

// Sleep budget in ms: the time to the nearest armed job that is still ahead, at most capMs.
// Wrap-safe (signed distance on the 32-bit millis() clock). A job already due (distance <= 0) is
// skipped: the loop pass that just ran had its turn, and a job it held back (spacing, suppression)
// must not keep the node awake -- capMs bounds how late its next look comes. 0 = do not sleep
// (nearest job closer than LP_MIN_SLEEP_MS, or capMs below it).
static inline uint32_t lpSleepBudgetMs(uint32_t nowMs, const LpDue *due, size_t n, uint32_t capMs)
{
    uint32_t budget = capMs;
    for (size_t i = 0; i < n; i++)
    {
        if (!due[i].armed)
            continue;
        const int32_t ahead = (int32_t)(due[i].atMs - nowMs);
        if (ahead <= 0)
            continue;
        if ((uint32_t)ahead < budget)
            budget = (uint32_t)ahead;
    }
    return budget < LP_MIN_SLEEP_MS ? 0u : budget;
}

// The timed loop jobs that bound the sleep length, as the glue reads them from the firmware globals. All stamps are
// millis() values (32-bit, wrap-safe in lpSleepBudgetMs).
struct LpJobs
{
    uint32_t posTimerMs;       // posinfo_timer: last POS
    uint32_t posIntervalS;     // posinfo_interval
    uint32_t heyTimerMs;       // heyinfo_timer: last HEY
    uint32_t heyIntervalMs;    // trickle_interval_ms: current HEY trickle interval (extra_hey_time only delays it)
    uint32_t rxTimeoutStampMs; // iReceiveTimeOutTime: CSMA / RX restart stamp, 0 = no timeout pending
    uint32_t csmaTimeoutMs;    // csma_timeout
};

// Number of entries lpBuildDue() writes.
#define LP_DUE_COUNT 3u

// POS, HEY and the CSMA / RX-restart timeout as sleep-limiting jobs. POS and HEY are always armed; the CSMA job only
// while a timeout stamp is pending (stamp 0 = none).
static inline size_t lpBuildDue(const LpJobs &j, LpDue out[LP_DUE_COUNT])
{
    out[0] = { true, (uint32_t)(j.posTimerMs + j.posIntervalS * 1000UL) };
    out[1] = { true, (uint32_t)(j.heyTimerMs + j.heyIntervalMs) };
    out[2] = { j.rxTimeoutStampMs > 0, (uint32_t)(j.rxTimeoutStampMs + j.csmaTimeoutMs) };
    return LP_DUE_COUNT;
}

// Boot hold as a one-shot: true from the first time millis() reached LP_BOOT_HOLD_MS for the rest of the run, so the
// 49-day millis() wrap does not hold the node awake for another LP_BOOT_HOLD_MS.
static inline bool lpBootHoldDone(bool alreadyDone, uint32_t nowMs)
{
    return alreadyDone || nowMs >= LP_BOOT_HOLD_MS;
}

// Hold after a rejected sleep, true while it runs. Armed flag plus elapsed time: a deadline compared by sign reads as
// "in the future" from 2^31 ms of uptime on when it was never set, or was set that long ago.
static inline bool lpRejectHold(bool &armed, uint32_t rejectedAtMs, uint32_t nowMs)
{
    if (armed && (uint32_t)(nowMs - rejectedAtMs) >= LP_REJECT_HOLD_MS) armed = false;
    return armed;
}

// ---- Power hint: what held the light sleep off (operator 2026-12-17) -------------------------------------------
// Every rejected sleep attempt is attributed to the first blocking reason (fixed priority, the order lpFirstBlocker()
// tests them) and the time until the next attempt is added to it. Every 15 min the shares are printed and stored
// with lowpowerSetKeptReason(), then the counters restart.
enum LpBlocker : uint8_t
{
    LP_B_NONE = 0,         // nothing blocks (sleep allowed)
    LP_B_SLEEP_OFF,        // light sleep compiled off
    LP_B_RADIO_OFF,        // no radio
    LP_B_RADIO_SENDING,    // TX on air, TX-done IRQ armed or not yet handled
    LP_B_RADIO_PAUSED,     // RX gated off (CAD, spectrum sweep, restart)
    LP_B_PACKET_WAITING,   // DIO1 fired / packet parked, not processed yet
    LP_B_RADIO_RECEIVING,  // read in flight or packet arriving
    LP_B_TX_QUEUE,         // relay/ACK/beacon pending or awaiting its retry
    LP_B_CSMA_WAIT,        // TX gate runs next pass
    LP_B_CONSOLE_INPUT,    // serial bytes waiting
    LP_B_PHONE,            // BLE client connected
    LP_B_BLUETOOTH,        // classic ESP32: Bluetooth on
    LP_B_WIFI,             // WiFi on
    LP_B_ETHERNET,
    LP_B_GPS,
    LP_B_WIND,
    LP_B_SOFTSER,
    LP_B_BEEPER,
    LP_B_BUTTON,           // pressed, or the click not decoded yet
    LP_B_BOOT_HOLD,        // first 3 min
    LP_B_AWAKE_WINDOW,     // awake window after the last sleep (BLE advertising)
    LP_B_CONSOLE_HOLD,     // 60 s after console activity
    LP_B_NEXT_JOB,         // glue: nearest loop job closer than LP_MIN_SLEEP_MS
    LP_B_SLEEP_REFUSED,    // glue: esp_light_sleep_start() failed, retry hold
    LP_B_COUNT
};

#define LP_KEPT_PERIOD_MS      900000UL   // report period (the [LPR];stat period)
#define LP_KEPT_MIN_PCT        5u         // reasons below this share are not reported

// First blocking reason; LP_B_NONE = nothing blocks.
static inline LpBlocker lpFirstBlocker(const LpState &s)
{
    if (!LP_LIGHT_SLEEP_ENABLED)
        return LP_B_SLEEP_OFF;
    if (!s.radioUp)
        return LP_B_RADIO_OFF;
    if (s.txActive || s.txIrqArmed || s.txDonePending)
        return LP_B_RADIO_SENDING;
    if (s.rxIrqDisarmed)
        return LP_B_RADIO_PAUSED;
    if (s.rxFlagPending || s.rxParked)
        return LP_B_PACKET_WAITING;
    if (s.rxReading)
        return LP_B_RADIO_RECEIVING;
    if (s.packetMidAir)
        return LP_B_RADIO_RECEIVING;
    if (s.rxPinHigh)
        return LP_B_PACKET_WAITING;
    if (s.txRingBusy)
        return LP_B_TX_QUEUE;
    if (s.csmaGatePending)
        return LP_B_CSMA_WAIT;
    if (s.serialInput)
        return LP_B_CONSOLE_INPUT;
    if (s.phoneConnected)
        return LP_B_PHONE;
    if (s.btControllerOn)
        return LP_B_BLUETOOTH;
    if (s.wifiOn)
        return LP_B_WIFI;
    if (s.ethernetOn)
        return LP_B_ETHERNET;
    if (s.gpsOn)
        return LP_B_GPS;
    if (s.windOn)
        return LP_B_WIND;
    if (s.softSerialOn)
        return LP_B_SOFTSER;
    if (s.beeping)
        return LP_B_BEEPER;
    if (s.buttonDown || (s.buttonSeen && (uint32_t)(s.nowMs - s.lastButtonMs) < LP_BUTTON_HOLD_MS))
        return LP_B_BUTTON;
    if (!s.bootHoldDone && s.nowMs < LP_BOOT_HOLD_MS)
        return LP_B_BOOT_HOLD;
    if (!s.bleOff && s.haveSlept && (uint32_t)(s.nowMs - s.lastWakeMs) < LP_AWAKE_WINDOW_MS)   // advertise between sleeps
        return LP_B_AWAKE_WINDOW;
    if (s.consoleSeen && (uint32_t)(s.nowMs - s.lastConsoleMs) < LP_CONSOLE_HOLD_MS)
        return LP_B_CONSOLE_HOLD;
    return LP_B_NONE;
}

// true only when every blocking condition is clear, the awake window after the last sleep is over and the boot
// and console hold windows have passed.
static inline bool lpCanSleep(const LpState &s)
{
    return lpFirstBlocker(s) == LP_B_NONE;
}

// Detailed name of a reason ("" for NONE / out of range). Used for the machine line ([LPR];kept) in snake_case below.
static inline const char *lpBlockerName(LpBlocker b)
{
    switch (b)
    {
        case LP_B_SLEEP_OFF:        return "light sleep off in this build";
        case LP_B_RADIO_OFF:        return "radio off";
        case LP_B_RADIO_SENDING:    return "radio sending";
        case LP_B_RADIO_PAUSED:     return "radio listening paused";
        case LP_B_PACKET_WAITING:   return "packet waiting";
        case LP_B_RADIO_RECEIVING:  return "radio receiving";
        case LP_B_TX_QUEUE:         return "TX queue";
        case LP_B_CSMA_WAIT:        return "CSMA wait";
        case LP_B_CONSOLE_INPUT:    return "console input";
        case LP_B_PHONE:            return "phone connected";
        case LP_B_BLUETOOTH:        return "Bluetooth on";
        case LP_B_WIFI:             return "WiFi on";
        case LP_B_ETHERNET:         return "Ethernet in use";
        case LP_B_GPS:              return "GPS on";
        case LP_B_WIND:             return "wind sensor";
        case LP_B_SOFTSER:          return "soft serial";
        case LP_B_BEEPER:           return "beeper sounding";
        case LP_B_BUTTON:           return "button";
        case LP_B_BOOT_HOLD:        return "boot hold";
        case LP_B_AWAKE_WINDOW:     return "awake window";
        case LP_B_CONSOLE_HOLD:     return "console activity";
        case LP_B_NEXT_JOB:         return "next job due";
        case LP_B_SLEEP_REFUSED:    return "sleep refused";
        default:                    return "";
    }
}

// Machine name of a reason: stable snake_case, one per blocker ("" for NONE / out of range).
static inline const char *lpBlockerMachine(LpBlocker b)
{
    switch (b)
    {
        case LP_B_SLEEP_OFF:        return "light_sleep_off_in_this_build";
        case LP_B_RADIO_OFF:        return "radio_off";
        case LP_B_RADIO_SENDING:    return "radio_sending";
        case LP_B_RADIO_PAUSED:     return "radio_listening_paused";
        case LP_B_PACKET_WAITING:   return "packet_waiting";
        case LP_B_RADIO_RECEIVING:  return "radio_receiving";
        case LP_B_TX_QUEUE:         return "tx_queue";
        case LP_B_CSMA_WAIT:        return "csma_wait";
        case LP_B_CONSOLE_INPUT:    return "console_input";
        case LP_B_PHONE:            return "phone_connected";
        case LP_B_BLUETOOTH:        return "bluetooth_on";
        case LP_B_WIFI:             return "wifi_on";
        case LP_B_ETHERNET:         return "ethernet";
        case LP_B_GPS:              return "gps_on";
        case LP_B_WIND:             return "wind_sensor";
        case LP_B_SOFTSER:          return "soft_serial";
        case LP_B_BEEPER:           return "beeper";
        case LP_B_BUTTON:           return "button";
        case LP_B_BOOT_HOLD:        return "boot_hold";
        case LP_B_AWAKE_WINDOW:     return "awake_window";
        case LP_B_CONSOLE_HOLD:     return "console_activity";
        case LP_B_NEXT_JOB:         return "next_job_due";
        case LP_B_SLEEP_REFUSED:    return "sleep_refused";
        default:                    return "";
    }
}

// Plain reasons for the text people read (operator 2026-12-17: tell them in plain words what draws the battery).
// Users can act on the phone, WiFi and console; the radio-internal states are one "radio traffic". Normal operation
// (boot hold, the awake window after each sleep, a button click, a job due soon) is not a reason and has no plain group: it stays
// in the machine line only.
enum LpPlain : uint8_t
{
    LP_PL_HIDDEN = 0,   // normal operation: never in the plain text
    LP_PL_RADIO,        // radio sending / receiving / paused, packet waiting, TX queue, CSMA wait
    LP_PL_CONSOLE,      // console input and the hold after it
    LP_PL_PHONE,
    LP_PL_BLUETOOTH,
    LP_PL_WIFI,
    LP_PL_ETHERNET,
    LP_PL_GPS,
    LP_PL_WIND,
    LP_PL_SOFTSER,
    LP_PL_BEEPER,
    LP_PL_RADIO_OFF,
    LP_PL_SLEEP_OFF,
    LP_PL_REFUSED,
    LP_PL_COUNT
};

static inline LpPlain lpPlainGroup(LpBlocker b)
{
    switch (b)
    {
        case LP_B_RADIO_SENDING: case LP_B_RADIO_PAUSED: case LP_B_PACKET_WAITING: case LP_B_RADIO_RECEIVING:
        case LP_B_TX_QUEUE: case LP_B_CSMA_WAIT:
            return LP_PL_RADIO;
        case LP_B_CONSOLE_INPUT: case LP_B_CONSOLE_HOLD: return LP_PL_CONSOLE;
        case LP_B_PHONE:           return LP_PL_PHONE;
        case LP_B_BLUETOOTH:       return LP_PL_BLUETOOTH;
        case LP_B_WIFI:            return LP_PL_WIFI;
        case LP_B_ETHERNET:        return LP_PL_ETHERNET;
        case LP_B_GPS:             return LP_PL_GPS;
        case LP_B_WIND:            return LP_PL_WIND;
        case LP_B_SOFTSER:         return LP_PL_SOFTSER;
        case LP_B_BEEPER:          return LP_PL_BEEPER;
        case LP_B_RADIO_OFF:       return LP_PL_RADIO_OFF;
        case LP_B_SLEEP_OFF:       return LP_PL_SLEEP_OFF;
        case LP_B_SLEEP_REFUSED:   return LP_PL_REFUSED;
        default:                   return LP_PL_HIDDEN;   // NONE, button, boot hold, awake window, next job
    }
}

static inline const char *lpPlainName(LpPlain g)
{
    switch (g)
    {
        case LP_PL_RADIO:      return "radio traffic";
        case LP_PL_CONSOLE:    return "console activity";
        case LP_PL_PHONE:      return "phone connected";
        case LP_PL_BLUETOOTH:  return "Bluetooth on (--ble off)";
        case LP_PL_WIFI:       return "WiFi on";
        case LP_PL_ETHERNET:   return "Ethernet in use";
        case LP_PL_GPS:        return "GPS on";
        case LP_PL_WIND:       return "wind sensor";
        case LP_PL_SOFTSER:    return "soft serial";
        case LP_PL_BEEPER:     return "beeper";
        case LP_PL_RADIO_OFF:  return "radio off";
        case LP_PL_SLEEP_OFF:  return "light sleep off in this build";
        case LP_PL_REFUSED:    return "the chip refused light sleep (please report)";
        default:               return "";
    }
}

// Accounting: ms awake per blocker, ms asleep, one period.
struct LpAcct
{
    uint32_t  ms[LP_B_COUNT];   // awake ms held off by each reason (index LP_B_NONE unused)
    uint32_t  sleptMs;
    uint32_t  periodStartMs;
    uint32_t  lastMs;           // time of the last note
    LpBlocker lastBlocker;      // reason of the last note (LP_B_NONE = not blocked)
    bool      haveLast;
};

// Full clear (first use).
static inline void lpAcctInit(LpAcct &a, uint32_t nowMs)
{
    for (size_t i = 0; i < (size_t)LP_B_COUNT; i++)
        a.ms[i] = 0;
    a.sleptMs = 0;
    a.periodStartMs = nowMs;
    a.lastMs = nowMs;
    a.lastBlocker = LP_B_NONE;
    a.haveLast = false;
}

// New period: the counters restart, the open loop-pass segment (lastBlocker, from nowMs on) carries over so the
// pass that straddles the roll-over is not lost. The caller closes the old segment first
// (lpAcctNote(a, now, a.lastBlocker)).
static inline void lpAcctReset(LpAcct &a, uint32_t nowMs)
{
    for (size_t i = 0; i < (size_t)LP_B_COUNT; i++)
        a.ms[i] = 0;
    a.sleptMs = 0;
    a.periodStartMs = nowMs;
    a.lastMs = nowMs;   // lastBlocker and haveLast stay
}

// A sleep attempt at nowMs ended with reason b (LP_B_NONE = it sleeps): the time since the previous attempt goes to
// the previous reason. Wrap-safe (32-bit difference).
static inline void lpAcctNote(LpAcct &a, uint32_t nowMs, LpBlocker b)
{
    if (a.haveLast && a.lastBlocker != LP_B_NONE && (unsigned)a.lastBlocker < (unsigned)LP_B_COUNT)
        a.ms[a.lastBlocker] += (uint32_t)(nowMs - a.lastMs);
    a.lastMs = nowMs;
    a.lastBlocker = b;
    a.haveLast = true;
}

static inline void lpAcctSlept(LpAcct &a, uint32_t ms) { a.sleptMs += ms; }

// true once a full period has passed (wrap-safe).
static inline bool lpAcctPeriodDue(const LpAcct &a, uint32_t nowMs)
{
    return (uint32_t)(nowMs - a.periodStartMs) >= LP_KEPT_PERIOD_MS;
}

// Rounded percent of total (0 when total is 0).
static inline uint32_t lpPct(uint32_t ms, uint32_t total_ms)
{
    return total_ms == 0 ? 0u : (uint32_t)(((uint64_t)ms * 100u + total_ms / 2u) / total_ms);
}

// ---- bounded text building (no snprintf: nothing for -Wformat-truncation to prove, always terminated) ----
// Append s to d at position at (cap bytes in total); returns the new length. Truncates at cap - 1.
static inline size_t lpPutStr(char *d, size_t cap, size_t at, const char *s)
{
    if (cap == 0) return 0;
    if (at >= cap) at = cap - 1;   // safe on its own, whatever the caller passes
    while (*s && at + 1 < cap)
        d[at++] = *s++;
    d[at] = 0;
    return at;
}

static inline size_t lpPutUint(char *d, size_t cap, size_t at, uint32_t v)
{
    char t[12];
    size_t n = 0;
    do { t[n++] = (char)('0' + v % 10u); v /= 10u; } while (v && n < sizeof(t));
    char r[12];
    for (size_t i = 0; i < n; i++)
        r[i] = t[n - 1 - i];
    r[n] = 0;
    return lpPutStr(d, cap, at, r);
}

// "phone connected 72 %, radio traffic 9 %" into out: reasons with >= LP_KEPT_MIN_PCT of total_ms, largest first
// (ties: lower enum value first), whole reasons only (the list stops at the last reason that fits completely; never a
// half name or a name without its percent). ms[] has LP_B_COUNT entries. Always terminated; returns the length ("" and
// 0 when no reason qualifies or none fits).
// machine = false: plain text, radio-internal states grouped as "radio traffic", normal operation (boot hold, awake
// window, next job due) left out. machine = true: every blocker with its snake_case name, "phone_connected;72;..".
static inline size_t lpFormatSharesEx(const uint32_t ms[], uint32_t total_ms, char *out, size_t cap, bool machine)
{
    if (cap == 0) return 0;
    out[0] = 0;
    if (total_ms == 0) return 0;
    uint64_t v[LP_B_COUNT] = {};
    const size_t n = machine ? (size_t)LP_B_COUNT : (size_t)LP_PL_COUNT;
    for (size_t i = 1; i < (size_t)LP_B_COUNT; i++)
    {
        if (machine)
            v[i] = ms[i];
        else if (lpPlainGroup((LpBlocker)i) != LP_PL_HIDDEN)
            v[lpPlainGroup((LpBlocker)i)] += ms[i];
    }
    bool used[LP_B_COUNT] = {};
    size_t len = 0;
    for (size_t k = 0; k < n; k++)
    {
        int best = -1;
        for (int i = 1; i < (int)n; i++)
            if (!used[i] && v[i] * 100u >= (uint64_t)total_ms * LP_KEPT_MIN_PCT && (best < 0 || v[i] > v[best]))
                best = i;
        if (best < 0) break;
        used[best] = true;
        const unsigned pct = (unsigned)lpPct(v[best] > 0xFFFFFFFFu ? 0xFFFFFFFFu : (uint32_t)v[best], total_ms);
        char piece[96];
        size_t pl = 0;
        if (len) pl = lpPutStr(piece, sizeof(piece), pl, machine ? ";" : ", ");
        pl = lpPutStr(piece, sizeof(piece), pl, machine ? lpBlockerMachine((LpBlocker)best) : lpPlainName((LpPlain)best));
        pl = lpPutStr(piece, sizeof(piece), pl, machine ? ";" : " ");
        pl = lpPutUint(piece, sizeof(piece), pl, pct);
        if (!machine) pl = lpPutStr(piece, sizeof(piece), pl, " %");
        if (len + pl + 1 > cap) break;   // this reason does not fit whole: stop here
        for (size_t j = 0; j <= pl; j++)
            out[len + j] = piece[j];
        len += pl;
    }
    return len;
}

static inline size_t lpFormatShares(const uint32_t ms[], uint32_t total_ms, char *out, size_t cap)
{
    return lpFormatSharesEx(ms, total_ms, out, cap, false);
}

// Text for the last finished period, a full sentence (--lowpower, --info and the web Info row print it as is):
// "Light sleep held off by radio traffic 12 %, console activity 6 % (last 15 min, asleep 74 %). These keep the node
// awake and draw battery." ageMin = minutes since the period ended: 0 -> "last 15 min", else "15 min up to 7 min ago"
// (the glue refreshes the text once a minute, so the age is never stale). "" when no reason reaches LP_KEPT_MIN_PCT
// (a node that is idle is in normal operation: no hint). The "(...)" tail is always kept whole; the reason list is cut
// to whole reasons to make room.
static inline void lpFormatKept(const LpAcct &a, uint32_t total_ms, uint32_t ageMin, char *out, size_t cap)
{
    if (cap == 0) return;
    out[0] = 0;
    char tail[112];
    size_t tl = 0;
    tl = lpPutStr(tail, sizeof(tail), tl, " (");
    const uint32_t periodMin = (total_ms + 30000UL) / 60000UL;
    if (ageMin == 0)
    {
        tl = lpPutStr(tail, sizeof(tail), tl, "last ");
        tl = lpPutUint(tail, sizeof(tail), tl, periodMin);
        tl = lpPutStr(tail, sizeof(tail), tl, " min");
    }
    else
    {
        tl = lpPutUint(tail, sizeof(tail), tl, periodMin);
        tl = lpPutStr(tail, sizeof(tail), tl, " min up to ");
        tl = lpPutUint(tail, sizeof(tail), tl, ageMin);
        tl = lpPutStr(tail, sizeof(tail), tl, " min ago");
    }
    tl = lpPutStr(tail, sizeof(tail), tl, ", asleep ");
    tl = lpPutUint(tail, sizeof(tail), tl, lpPct(a.sleptMs, total_ms));
    tl = lpPutStr(tail, sizeof(tail), tl, " %). These keep the node awake and draw battery.");
    static const char prefix[] = "Light sleep held off by ";
    const size_t fixed = (sizeof(prefix) - 1u) + tl + 1u;   // prefix + tail + terminator
    if (cap <= fixed + 1u)
        return;
    char sh[120];
    const size_t room = cap - fixed;   // for the shares, terminator included
    if (lpFormatShares(a.ms, total_ms, sh, room < sizeof(sh) ? room : sizeof(sh)) == 0)
        return;
    size_t len = lpPutStr(out, cap, 0, prefix);
    len = lpPutStr(out, cap, len, sh);
    lpPutStr(out, cap, len, tail);
}

// Live part of the hint: the blockers a person can end right now. A sentence, "" when none holds.
static inline size_t lpFormatLive(bool phone, bool bluetooth, bool wifi, char *out, size_t cap)
{
    if (cap == 0) return 0;
    out[0] = 0;
    const bool on[3] = { phone, bluetooth, wifi };
    static const char *const what[3] = { "phone connected", "Bluetooth on", "WiFi on" };
    static const char *const todo[3] = { "disconnect the app", "switch Bluetooth off (--ble off)", "switch WiFi off" };
    if (!phone && !bluetooth && !wifi)
        return 0;
    size_t len = lpPutStr(out, cap, 0, "Light sleep is held off right now: ");
    const char *sep = "";
    for (int i = 0; i < 3; i++)
        if (on[i]) { len = lpPutStr(out, cap, len, sep); len = lpPutStr(out, cap, len, what[i]); sep = ", "; }
    sep = ". To let the node sleep: ";
    for (int i = 0; i < 3; i++)
        if (on[i]) { len = lpPutStr(out, cap, len, sep); len = lpPutStr(out, cap, len, todo[i]); sep = ", "; }
    return lpPutStr(out, cap, len, ".");
}

// The stored hint: a persistent blocker active right now wins (also in the first 15 min after boot, when no period is
// finished yet); else the last finished period; else "" (idle = normal operation).
static inline void lpComposeHint(bool phone, bool bluetooth, bool wifi, const LpAcct &a, uint32_t total_ms, uint32_t ageMin, char *out, size_t cap)
{
    if (lpFormatLive(phone, bluetooth, wifi, out, cap) > 0)
        return;
    lpFormatKept(a, total_ms, ageMin, out, cap);
}

#if MC_LP_LIGHT_SLEEP
// End of esp32loop(): while lowpowerActive(), light sleep up to the budget when lpCanSleep() allows it.
void lowpowerRelayLoopTail(void);
#endif

#endif
