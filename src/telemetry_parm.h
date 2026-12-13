/**
 * TELE-WEB-01 -- validation of the APRS telemetry lists --parm, --unit and --values.
 *
 * Arduino-free, header-only, host-testable. Shared by the console setters
 * (command_functions.cpp). The storage is char[50] (meshcom_settings.node_parm / node_unit /
 * node_values), so a list is at most 49 bytes. PARM / UNIT take up to 13 comma-separated items
 * (5 analogue + 8 bit labels), VALUES five slots (APRS telemetry carries five analogue channels;
 * a gap is a valid empty slot). The literal "none" clears a list.
 *
 * No existing list helper fits: count_char() (loop_functions.h) takes an Arduino String and
 * counts only; charset_filter.h filters bytes, blocked_calls.h / rm_commands.h parse other
 * grammars.
 */
#ifndef TELEMETRY_PARM_H
#define TELEMETRY_PARM_H

#include <stddef.h>
#include <string.h>

#define TEL_LIST_MAX_ITEMS 5     // VALUES: five analogue slots
#define TEL_LABEL_MAX_ITEMS 13   // PARM / UNIT: 5 analogue + 8 bit labels (the T# frame carries the MCP23017 bits)
#define TEL_LIST_MAX_BYTES 49

static inline bool telIsNone(const char *s)
{
    return s != NULL && strcmp(s, "none") == 0;
}

// PARM / UNIT labels: "none" or 1..13 comma-separated, non-empty items. Forbidden: control bytes
// and | ~ { (APRS message text); : and } are fine.
static inline bool telLabelListOk(const char *s, const char **why)
{
    static const char *dummy;
    if (why == NULL) why = &dummy;

    if (s == NULL || s[0] == 0) { *why = "empty, use none to clear"; return false; }
    if (telIsNone(s)) return true;

    size_t len = strlen(s);
    if (len > TEL_LIST_MAX_BYTES) { *why = "longer than 49 bytes"; return false; }

    int items = 1;
    size_t itemLen = 0;
    for (size_t i = 0; i < len; i++)
    {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x20 || c == 0x7F) { *why = "control character"; return false; }
        if (c == '|' || c == '~' || c == '{') { *why = "contains | ~ or {"; return false; }
        if (c == ',')
        {
            if (itemLen == 0) { *why = "empty item"; return false; }
            items++;
            itemLen = 0;
        }
        else
            itemLen++;
    }
    if (itemLen == 0) { *why = "empty item"; return false; }
    if (items > TEL_LABEL_MAX_ITEMS) { *why = "more than 13 items"; return false; }
    return true;
}

// Keywords sendTelemetry() resolves (src/loop_functions.cpp), in this order; the last
// TEL_VALUE_KEYWORDS_WX (uvindex/wind/gust) only on builds with ENABLE_LTR390 or ENABLE_WIND
// (wxBuilt). One list for the console setter and the web setup selects.
static const char *const TEL_VALUE_KEYWORDS[] = {"press", "hum", "temp", "onewire", "gasres", "co2",
                                                 "batt", "proz", "vbus", "vcurrent", "qnh",
                                                 "uvindex", "wind", "gust"};
#define TEL_VALUE_KEYWORDS_WX 3

// Number of keywords valid on this build (index into TEL_VALUE_KEYWORDS).
static inline size_t telValueKeywordCount(bool wxBuilt)
{
    const size_t all = sizeof(TEL_VALUE_KEYWORDS) / sizeof(TEL_VALUE_KEYWORDS[0]);
    return wxBuilt ? all : all - TEL_VALUE_KEYWORDS_WX;
}

static inline bool telValueKeywordKnown(const char *kw, size_t len, bool wxBuilt)
{
    if (kw == NULL || len == 0) return false;
    for (size_t i = 0; i < telValueKeywordCount(wxBuilt); i++)
        if (strlen(TEL_VALUE_KEYWORDS[i]) == len && strncmp(kw, TEL_VALUE_KEYWORDS[i], len) == 0) return true;
    return false;
}

// VALUES: "none" or 1..5 comma-separated positions, each empty (an empty analogue slot, as
// sendTelemetry() sends for "temp,,hum") or a known keyword (spaces around an item are ignored).
// At least one position must carry a keyword.
static inline bool telValuesListOk(const char *s, bool wxBuilt, const char **why)
{
    static const char *dummy;
    if (why == NULL) why = &dummy;

    if (s == NULL || s[0] == 0) { *why = "empty, use none to clear"; return false; }
    if (telIsNone(s)) return true;

    size_t len = strlen(s);
    if (len > TEL_LIST_MAX_BYTES) { *why = "longer than 49 bytes"; return false; }

    int items = 0;
    int keywords = 0;
    size_t pos = 0;
    while (pos <= len)
    {
        size_t end = pos;
        while (end < len && s[end] != ',') end++;

        size_t b = pos, e = end;
        while (b < e && s[b] == ' ') b++;
        while (e > b && s[e - 1] == ' ') e--;

        if (++items > TEL_LIST_MAX_ITEMS) { *why = "more than 5 slots"; return false; }
        if (e > b)
        {
            if (!telValueKeywordKnown(s + b, e - b, wxBuilt)) { *why = "unknown keyword"; return false; }
            keywords++;
        }

        pos = end + 1;
    }
    if (keywords == 0) { *why = "no keyword, use none to clear"; return false; }
    return true;
}

// Slot idx (0-based) of a stored VALUES list, trimmed, into out. Empty for a gap, an index past
// the list, "none", "" and a SOFTSER-style "T:..." value. Longer items are cut to fit out.
static inline bool telValuesSlot(const char *values, int idx, char *out, size_t n)
{
    if (out == NULL || n == 0) return false;
    out[0] = 0;
    if (values == NULL || idx < 0 || values[0] == 0) return true;
    if (telIsNone(values) || strncmp(values, "T:", 2) == 0) return true;

    const char *p = values;
    for (int i = 0; ; i++)
    {
        const char *comma = strchr(p, ',');
        if (i == idx)
        {
            size_t len = comma ? (size_t)(comma - p) : strlen(p);
            while (len > 0 && *p == ' ') { p++; len--; }
            while (len > 0 && p[len - 1] == ' ') len--;
            if (len > n - 1) len = n - 1;
            memcpy(out, p, len);
            out[len] = 0;
            return true;
        }
        if (!comma) return true;
        p = comma + 1;
    }
}

// ---------------------------------------------------------------------------------------------
// TELE-WEB-02: per-keyword defaults (label / unit) and the sensor each keyword needs, as data for the
// web card. Same order as TEL_VALUE_KEYWORDS (a test pins it). The header names no runtime global:
// the web side maps TelSensor to its sensor flag (bBME680ON, bMCU811ON, bINA226ON, bONEWIRE ...).
enum TelSensor
{
    TEL_SENS_ALWAYS = 0,   // no sensor flag (battery readings)
    TEL_SENS_ENV,          // temp / hum / press / qnh: any of the environment sensors
    TEL_SENS_ONEWIRE,
    TEL_SENS_BME680,       // gasres
    TEL_SENS_MCU811,       // co2
    TEL_SENS_INA226,       // vbus / vcurrent
    TEL_SENS_LTR390,       // uvindex
    TEL_SENS_WIND          // wind / gust
};

struct TelKeywordInfo
{
    const char *kw;
    const char *label;
    const char *unit;
    TelSensor sensor;
};

static const TelKeywordInfo TEL_KEYWORD_INFO[] = {
    {"press",    "Press",   "hPa",  TEL_SENS_ENV},
    {"hum",      "Hum",     "%",    TEL_SENS_ENV},
    {"temp",     "Temp",    "degC", TEL_SENS_ENV},
    {"onewire",  "TempOut", "degC", TEL_SENS_ONEWIRE},
    {"gasres",   "Gas",     "kOhm", TEL_SENS_BME680},
    {"co2",      "CO2",     "ppm",  TEL_SENS_MCU811},
    {"batt",     "Batt",    "V",    TEL_SENS_ALWAYS},
    {"proz",     "Batt",    "%",    TEL_SENS_ALWAYS},
    {"vbus",     "Vbus",    "V",    TEL_SENS_INA226},
    {"vcurrent", "Curr",    "mA",   TEL_SENS_INA226},
    {"qnh",      "QNH",     "hPa",  TEL_SENS_ENV},
    {"uvindex",  "UV",      "idx",  TEL_SENS_LTR390},
    {"wind",     "Wind",    "km/h", TEL_SENS_WIND},
    {"gust",     "Gust",    "km/h", TEL_SENS_WIND},
};

#define TEL_PTIME_MIN 5
#define TEL_PTIME_MAX 120
#define TEL_BUF_BYTES (TEL_LIST_MAX_BYTES + 1)   // meshcom_settings.node_values / node_parm / node_unit are char[50]

// Number of positions of a list (commas + 1).
static inline int telPositions(const char *s)
{
    int n = 1;
    for (; *s; s++)
        if (*s == ',') n++;
    return n;
}

// Check a PARM / UNIT list against the VALUES list: at most as many positions as VALUES has slots, an
// empty item only where the VALUES slot is a gap (telLabelListOk() itself refuses empty items, so the
// non-empty items are checked as one list). "none" is always fine.
static inline bool telLabelForValues(const char *list, const char *values, const char **why)
{
    if (telIsNone(list)) return telLabelListOk(list, why);
    if (list[0] == 0) { *why = "empty, use none to clear"; return false; }
    if (strlen(list) > TEL_LIST_MAX_BYTES) { *why = "longer than 49 bytes"; return false; }
    if (telPositions(list) > telPositions(values)) { *why = "more positions than values"; return false; }

    char used[TEL_BUF_BYTES];
    size_t o = 0;
    int pos = 0;
    for (const char *p = list; ; pos++)
    {
        const char *comma = strchr(p, ',');
        const size_t n = comma ? (size_t)(comma - p) : strlen(p);
        if (n == 0)
        {
            char slot[TEL_BUF_BYTES];
            telValuesSlot(values, pos, slot, sizeof(slot));
            if (slot[0] != 0) { *why = "empty label under a used value"; return false; }
        }
        else
        {
            if (o > 0) used[o++] = ',';
            memcpy(used + o, p, n);   // fits: the sum of the items is below strlen(list) <= 49
            o += n;
        }
        if (!comma) break;
        p = comma + 1;
    }
    used[o] = 0;
    if (o == 0) { *why = "empty, use none to clear"; return false; }
    return telLabelListOk(used, why);
}

// WEB-UI-02 R2: PARM / UNIT positions 6..13 are the MCP23017 bit labels and the web card edits positions 1..5
// only. Merge: the incoming list (a validated analogue part, "none" excepted) padded with empty items to 5
// positions, then the stored items from position 6 on. A stored list with no valid tail (none, empty, at most 5
// positions, an empty item or more than 8 items in the tail) adds nothing: the incoming list is copied as is.
// Refused (false, *why set, out untouched) when the merged list exceeds 49 bytes. out is TEL_BUF_BYTES big.
// The bit labels only matter while the T# frame goes out at all: sendTelemetry() returns before the frame when
// VALUES, PARM or UNIT is "none" (and the MCP23017 bits ride in that frame), so a "none" list keeps no tail.
#define TEL_ANALOG_POSITIONS TEL_LIST_MAX_ITEMS
static inline bool telKeepBitLabels(const char *incoming, const char *stored, char *out, const char **why)
{
    const char *tail = NULL;
    if (stored != NULL && !telIsNone(incoming) && !telIsNone(stored) && stored[0] != 0)
    {
        int commas = 0;
        for (const char *p = stored; *p; p++)
            if (*p == ',' && ++commas == TEL_ANALOG_POSITIONS) { tail = p + 1; break; }
        if (tail != NULL)
        {
            const char *w = NULL;
            if (!telLabelListOk(tail, &w) || telIsNone(tail) || telPositions(tail) > TEL_LABEL_MAX_ITEMS - TEL_ANALOG_POSITIONS)
                tail = NULL;
        }
    }

    const size_t inLen = strlen(incoming);
    if (tail == NULL)
    {
        memcpy(out, incoming, inLen + 1);
        return true;
    }

    const int pad = TEL_ANALOG_POSITIONS - telPositions(incoming);   // incoming has at most 5 positions here
    const size_t total = inLen + (pad > 0 ? (size_t)pad : 0) + 1 + strlen(tail);
    if (total > TEL_LIST_MAX_BYTES) { *why = "MCP23017 bit labels would not fit; shorten labels"; return false; }

    memcpy(out, incoming, inLen);
    size_t o = inLen;
    for (int i = 0; i < pad; i++) out[o++] = ',';
    out[o++] = ',';
    memcpy(out + o, tail, strlen(tail) + 1);
    return true;
}

// The four telemetry settings from one string "values|parm|unit|ptime" (web parameter "telemetry"),
// all or nothing. values / parm / unit are char[TEL_BUF_BYTES]; ptime 5..120, refused, never clamped.
// "none" as VALUES sets all three lists to "none". Outputs are untouched on false; *why names the reason.
// storedParm / storedUnit (optional, the node's current lists): PARM / UNIT items from position 6 on are the
// MCP23017 bit labels and are carried over (telKeepBitLabels); NULL keeps the plain behaviour.
static inline bool telApplyAllEx(const char *in, bool wxBuilt, char *values, char *parm, char *unit, int *ptime,
                                 const char **why, const char *storedParm = NULL, const char *storedUnit = NULL)
{

    static const char *dummy;
    if (why == NULL) why = &dummy;
    if (in == NULL || in[0] == 0) { *why = "empty"; return false; }

    char f[4][TEL_BUF_BYTES + 1];
    int nf = 0;
    for (const char *p = in; ; )
    {
        const char *bar = strchr(p, '|');
        const size_t n = bar ? (size_t)(bar - p) : strlen(p);
        if (nf >= 4) { *why = "expected values|parm|unit|ptime"; return false; }
        if (n > TEL_LIST_MAX_BYTES) { *why = "longer than 49 bytes"; return false; }
        memcpy(f[nf], p, n);
        f[nf][n] = 0;
        nf++;
        if (!bar) break;
        p = bar + 1;
    }
    if (nf != 4) { *why = "expected values|parm|unit|ptime"; return false; }

    int pt = 0;
    {
        const char *t = f[3];
        bool ok = (*t != 0 && strlen(t) <= 3);
        for (; ok && *t; t++)
        {
            if (*t < '0' || *t > '9') ok = false;
            else pt = pt * 10 + (*t - '0');
        }
        if (!ok || pt < TEL_PTIME_MIN || pt > TEL_PTIME_MAX) { *why = "interval must be 5 to 120"; return false; }
    }

    if (!telValuesListOk(f[0], wxBuilt, why)) return false;
    char mParm[TEL_BUF_BYTES], mUnit[TEL_BUF_BYTES];
    if (telIsNone(f[0]))
    {
        strcpy(parm, "none");
        strcpy(unit, "none");
    }
    else
    {
        if (!telLabelForValues(f[1], f[0], why)) return false;
        if (!telLabelForValues(f[2], f[0], why)) return false;
        if (!telKeepBitLabels(f[1], storedParm, mParm, why)) return false;
        if (!telKeepBitLabels(f[2], storedUnit, mUnit, why)) return false;
        strcpy(parm, mParm);
        strcpy(unit, mUnit);
    }
    strcpy(values, f[0]);
    *ptime = pt;
    return true;
}

// Same, with wxBuilt from the build (uvindex / wind / gust offered with ENABLE_LTR390 or ENABLE_WIND).
static inline bool telApplyAll(const char *in, char *values, char *parm, char *unit, int *ptime, const char **why,
                               const char *storedParm = NULL, const char *storedUnit = NULL)
{
#if defined(ENABLE_LTR390) || defined(ENABLE_WIND)
    const bool wxBuilt = true;
#else
    const bool wxBuilt = false;
#endif
    return telApplyAllEx(in, wxBuilt, values, parm, unit, ptime, why, storedParm, storedUnit);
}

#endif
