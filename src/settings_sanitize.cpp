#include "settings_sanitize.h"
#include "maxhop.h"
#include "ping_target.h"

#include <stdio.h>
#include <string.h>

static const int   POWER_NOT_SET = -20;
static const float FLOAT_NOT_SET = 0.0f;

static bool float_is_finite(float x)
{
    return x == x && x <= 3.4e38f && x >= -3.4e38f;
}

static bool float_near(float a, float b)
{
    float d = a - b;
    return d < 0.01f && d > -0.01f;
}

static void report(sanitize_log_fn log, const char *field, const char *oldv, const char *newv)
{
    if (log != NULL)
        log(field, oldv, newv);
}

static void report_int(sanitize_log_fn log, const char *field, int oldv, int newv)
{
    char a[16], b[16];
    snprintf(a, sizeof(a), "%d", oldv);
    snprintf(b, sizeof(b), "%d", newv);
    report(log, field, a, b);
}

static void report_float(sanitize_log_fn log, const char *field, float oldv, float newv)
{
    char a[32], b[32];
    snprintf(a, sizeof(a), "%g", (double)oldv);
    snprintf(b, sizeof(b), "%g", (double)newv);
    report(log, field, a, b);
}

int sanitize_radio_params(RadioParams &p, const RadioLimits &lim, sanitize_log_fn log)
{
    int fixed = 0;

    /* TXP-MIN-01: -9..0 could be set until 12/2026. Such a node was meant to be quiet, so it goes to 1 dBm and not
       to the board default below. 0 on nRF52 has always meant "not set" (resolve_tx_power()). */
    const bool was_quiet = p.power >= -9 && p.power <= 0 && !(p.power == 0 && lim.bw_style == 1);
    if (lim.power_min == 1 && was_quiet)
    {
        report_int(log, "node_power", p.power, lim.power_min);
        p.power = lim.power_min;
        fixed++;
    }

    /* power: sentinel or within [min, max] */
    if (p.power != POWER_NOT_SET && (p.power < lim.power_min || p.power > lim.power_max))
    {
        report_int(log, "node_power", p.power, POWER_NOT_SET);
        p.power = POWER_NOT_SET;
        fixed++;
    }

    /* frequency: 0 (default) or inside the plausible band edges */
    if (!float_is_finite(p.freq) || (p.freq != FLOAT_NOT_SET && (p.freq < lim.freq_min || p.freq > lim.freq_max)))
    {
        report_float(log, "node_freq", p.freq, FLOAT_NOT_SET);
        p.freq = FLOAT_NOT_SET;
        fixed++;
    }

    /* bandwidth */
    {
        bool ok;
        if (!float_is_finite(p.bw))
            ok = false;
        else if (lim.bw_style == 0)
            ok = float_near(p.bw, 0.0f) || float_near(p.bw, 125.0f) || float_near(p.bw, 250.0f) || float_near(p.bw, 500.0f);
        else
            ok = float_near(p.bw, 0.0f) || float_near(p.bw, 1.0f) || float_near(p.bw, 2.0f);
        if (!ok)
        {
            report_float(log, "node_bw", p.bw, FLOAT_NOT_SET);
            p.bw = FLOAT_NOT_SET;
            fixed++;
        }
    }

    /* spreading factor: 0 or 6..12 */
    if (p.sf != 0 && (p.sf < 6 || p.sf > 12))
    {
        report_int(log, "node_sf", p.sf, 0);
        p.sf = 0;
        fixed++;
    }

    /* coding rate: 0 or 5..8 (ESP32) / 0..4 (nRF52 index) */
    {
        bool ok = (p.cr == 0) || (lim.cr_style == 0 ? (p.cr >= 5 && p.cr <= 8) : (p.cr >= 1 && p.cr <= 4));
        if (!ok)
        {
            report_int(log, "node_cr", p.cr, 0);
            p.cr = 0;
            fixed++;
        }
    }

    /* country: index into strCountry[] */
    if (p.country < 0 || p.country >= lim.country_count)
    {
        report_int(log, "node_country", p.country, 0);
        p.country = 0;
        fixed++;
    }

    return fixed;
}

bool sanitize_max_hop_text(int &v, sanitize_log_fn log)
{
    int fixed = maxHopTextSanitize(v);
    if (fixed == v)
        return false;

    report_int(log, "max_hop_text", v, fixed);
    v = fixed;
    return true;
}

bool sanitize_max_voltage(float &v, float board_min, float board_max, sanitize_log_fn log)
{
    if (float_is_finite(v) && v > board_min)
        return false;

    report_float(log, "node_maxv", v, board_max);
    v = board_max;
    return true;
}

bool sanitize_backlight_level(int &v, int def, const char *field, sanitize_log_fn log)
{
    if (v >= 1 && v <= 16)
        return false;

    report_int(log, field, v, def);
    v = def;
    return true;
}

bool dht_type_valid(int v)
{
    return v == 11 || v == 22;
}

bool sanitize_dht_type(int &v, sanitize_log_fn log)
{
    if (dht_type_valid(v))
        return false;

    report_int(log, "node_dht", v, 11);
    v = 11;
    return true;
}

bool sanitize_temp_swap(int &v, sanitize_log_fn log)
{
    if (v == 0 || v == 1)
        return false;

    report_int(log, "node_tswap", v, 0);
    v = 0;
    return true;
}

bool sanitize_wifi_power(int &v, sanitize_log_fn log)
{
    if (v >= WIFI_TXPOWER_DBM_MIN && v <= WIFI_TXPOWER_DBM_MAX)
        return false;

    int fixed = WIFI_TXPOWER_DBM_DEFAULT;
    if (v > WIFI_TXPOWER_DBM_MAX && v <= 84)
    {
        fixed = v / 4;
        if (fixed < WIFI_TXPOWER_DBM_MIN)
            fixed = WIFI_TXPOWER_DBM_MIN;
        if (fixed > WIFI_TXPOWER_DBM_MAX)
            fixed = WIFI_TXPOWER_DBM_MAX;
    }

    report_int(log, "node_wifi_power", v, fixed);
    v = fixed;
    return true;
}

int8_t wifi_power_idf_arg(int dbm)
{
    // WIFI-TXP-02: the same 2..20 dBm as --wifitxpower and the boot sanitizer (it was 2..21)
    if (dbm < WIFI_TXPOWER_DBM_MIN)
        dbm = WIFI_TXPOWER_DBM_MIN;
    if (dbm > WIFI_TXPOWER_DBM_MAX)
        dbm = WIFI_TXPOWER_DBM_MAX;
    int arg = dbm * 4;
    if (arg < 8)
        arg = 8;
    if (arg > 84)
        arg = 84;
    return (int8_t)arg;
}

void dht_probe_step(bool &found, uint8_t &tries_left, bool read_valid)
{
    if (found)
        return;
    if (read_valid)
    {
        found = true;
        tries_left = 0;
        return;
    }
    if (tries_left > 0)
        tries_left--;
}

const char *dht_status_word(bool found, bool last_read_ok, uint8_t tries_left)
{
    if (found)
        return last_read_ok ? "found" : "read error";
    return tries_left > 0 ? "probing" : "not found";
}

int resolve_tx_power(int stored, int board_default)
{
    if (stored == 0 || stored == POWER_NOT_SET)
        return board_default;
    return stored;
}

bool sanitize_ping_target(char *pingcall, size_t n, const char *own_call, sanitize_log_fn log)
{
    if (pingcall == NULL || n == 0)
        return false;

    sanitize_cstring(pingcall, n);

    if (pingcall[0] == 0 || pingTargetValid(pingcall, own_call))
        return false;

    if (log != NULL)
        log("node_pingcall", pingcall, "\"\"");   // prints: -> ""
    pingcall[0] = 0;
    return true;
}

bool sanitize_cstring(char *s, size_t n)
{
    if (s == NULL || n == 0)
        return false;
    if (memchr(s, 0, n) != NULL)
        return false;
    s[n - 1] = 0;
    return true;
}
