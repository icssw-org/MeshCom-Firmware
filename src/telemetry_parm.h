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

#endif
