/**
 * TM-32: plausibility check of the radio settings after they were loaded from
 * flash (upstream #661, #57). The load paths validate the struct's markers and
 * size (N-12) but not its content: a struct that passes the markers and carries
 * an out-of-range value went straight into radio.setOutputPower() & co.
 *
 * Pure C++, no Arduino dependency -- unit-tested natively (test_settings_sanitize).
 * Sentinels the firmware relies on ("not set": power -20, freq/bw/sf/cr 0) are
 * preserved; only values that are neither a sentinel nor in range are reset to
 * the sentinel, so the existing default logic resolves them.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

struct RadioLimits
{
    int   power_min;        // TX_POWER_MIN
    int   power_max;        // TX_POWER_MAX
    float freq_min;         // plausible band edges in the platform's unit
    float freq_max;         //   (MHz on ESP32, Hz on nRF52)
    int   bw_style;         // 0: kHz values 125/250/500 (ESP32)  1: index 0..2 (nRF52)
    int   cr_style;         // 0: 5..8 (ESP32)                     1: index 1..4 (nRF52)
    int   country_count;    // max_country (exclusive upper bound)
};

struct RadioParams
{
    int   power;
    float freq;
    float bw;
    int   sf;
    int   cr;
    int   country;
};

/* Called once per corrected field with the field name and both values as text. */
typedef void (*sanitize_log_fn)(const char *field, const char *old_value, const char *new_value);

/* Returns the number of fields that had to be corrected. */
int sanitize_radio_params(RadioParams &p, const RadioLimits &lim, sanitize_log_fn log);

/* Makes sure a fixed-size char array is NUL-terminated (a corrupt flash image
 * can lose the terminator; strlen()/printf on it then reads past the field).
 * Returns true if a terminator had to be written. */
bool sanitize_cstring(char *s, size_t n);

/* CS-01: max_hop_text is loaded from flash on both platforms now (ESP32 NVS key
 * "max_hop_text", nRF52 as part of the struct), so an old file or a wiped key
 * hands over a 0 and a corrupt one anything at all. Resets both to the
 * compile-time default (see maxhop.h). Returns true if the value was corrected. */
bool sanitize_max_hop_text(int &v, sanitize_log_fn log);

/* The stored full-charge voltage (node_maxv, --maxv) must lie above the board's
 * empty voltage (BAT_MIN_VOLTAGE), otherwise the percent scale inverts and the
 * no-battery detection (BAT-01, band relative to node_maxv) declares a present
 * pack absent. Hit on the 2S TBEAM_1W: a wipe leaves the single-cell default
 * 4.2 V, below its 6.5 V empty voltage, and the display shows "USB" for good.
 * Resets anything at or below board_min (and NaN) to board_max. Returns true if
 * the value was corrected. */
bool sanitize_max_voltage(float &v, float board_min, float board_max, sanitize_log_fn log);

/* #1132: resolves the stored TX power to the value the radio and the app should
 * use. Both "not set" sentinels count: 0 (structs written before v4.35p and the
 * compat merge) and -20 (default since upstream 50c1ce59). Anything else is
 * returned unchanged; range clamping stays in getPower(). */
int resolve_tx_power(int stored, int board_default);

/* TD-23: a stored T-Deck backlight level (node_bl_day / node_bl_night) must lie
 * in 1..16; 0 would mean "panel off" and is never stored. Anything else is
 * reset to `def`. Returns true if the value was corrected. */
bool sanitize_backlight_level(int &v, int def, const char *field, sanitize_log_fn log);

/* SENS-04: the one-wire DHT type (node_dht_type, --dht) is 11 (DHT11) or 22 (DHT22). */
bool dht_type_valid(int v);
/* Resets anything else (a wiped or corrupt value reads 0) to 11. Returns true if corrected. */
bool sanitize_dht_type(int &v, sanitize_log_fn log);
/* TEMP-SWAP-01: node_temp_swap (--tempswap) is 0 or 1; anything else (ESP32 NVS does not clamp) becomes 0. */
bool sanitize_temp_swap(int &v, sanitize_log_fn log);
/* #1353: node_wifi_power (--wifitxpower) is stored in dBm, 2..20. Old images stored 60 in
 * 0.25 dBm units; (int8_t)60*4 overflowed to -16 and ESP-IDF rejected it (valid range [8, 84]). */
#define WIFI_TXPOWER_DBM_MIN 2
#define WIFI_TXPOWER_DBM_MAX 20
#define WIFI_TXPOWER_DBM_DEFAULT 15
/* Migrates/validates the stored WiFi TX power (dBm). 2..20 unchanged; 21..84 = legacy 0.25 dBm units ->
 * v/4 clamped to 2..20 (60 -> 15); anything else (0, negative, >84) -> 15. Returns true if corrected. */
bool sanitize_wifi_power(int &v, sanitize_log_fn log);
/* ESP-IDF esp_wifi_set_max_tx_power() argument for a dBm value: computed in int, dBm*4 clamped to [8, 84], cast last. */
int8_t wifi_power_idf_arg(int dbm);
/* DHT-PROBE-01: "found" = a read returned numbers. found latches on the first valid read and never clears;
 * an invalid read only burns one of the probe tries. */
#define DHT_PROBE_TRIES 3
void dht_probe_step(bool &found, uint8_t &tries_left, bool read_valid);
/* "found" / "read error" / "probing" / "not found" (longest 10 chars) */
const char *dht_status_word(bool found, bool last_read_ok, uint8_t tries_left);

/* LRF 2.1 (D1): a stored ping target (node_pingcall) must be a plain callsign:
 * no group, no special target, not the node's own call (see ping_target.h).
 * An invalid one is cleared to "" and logged once as
 * field "node_pingcall", old value -> "". An empty target is valid ("off").
 * Returns true if the value was cleared. */
bool sanitize_ping_target(char *pingcall, size_t n, const char *own_call, sanitize_log_fn log);

// nRF52840 pins a stored GPIO setting must never claim: P0.00 and P0.01 carry the
// 32 kHz crystal (driving them stops the FreeRTOS tick: the node hangs in the first
// delay() of setup, console and web dead, reflashing does not help), P0.18 is nRESET.
inline bool mcPinReservedNrf52840(int pin)
{
    return pin == 0 || pin == 1 || pin == 18;
}

// TXP-SX127-02: the SX127x boards are the ones with a limit of 20 dBm. Their amplifier output takes 2 to 17 dBm and, in
// its high power mode, exactly 20: RadioLib refuses 18 and 19. Below 2 dBm RadioLib switches to the other output of the
// chip, which has no antenna on these modules, so their TX_POWER_MIN is 2.
#define TX_POWER_SX127X_MAX 20
#define TX_POWER_SX127X_NORMAL_MAX 17

inline bool txPowerAllowed(int power, int lo, int hi)
{
    const bool gap = hi == TX_POWER_SX127X_MAX && power > TX_POWER_SX127X_NORMAL_MAX && power < TX_POWER_SX127X_MAX;
    return power >= lo && power <= hi && !gap;
}

// The next lower value the radio takes, or the lowest one.
inline int txPowerClamp(int power, int lo, int hi)
{
    if (power < lo)
        return lo;
    if (power > hi)
        return hi;
    return txPowerAllowed(power, lo, hi) ? power : TX_POWER_SX127X_NORMAL_MAX;
}

// TXP-MIN-01 / TXP-SX127-01: a TX power an older firmware could store or export goes to the next value the board takes.
// Below the lowest value that is the lowest, not the default, because such a node was meant to be quiet. Everything else
// (not set, garbage) is returned as it is.
inline int txPowerFromOlderFirmware(int power, int lo, int hi, bool zeroIsNotSet)
{
    if (power < -9 || power > 22 || (power == 0 && zeroIsNotSet))
        return power;
    return txPowerClamp(power, lo, hi);
}

