#pragma once
// WEBUI-EXT-APRSWX B.5: which sensor values go into the APRS-IS weather report (setting node_aprswxfld,
// --aprswxfields). Pure C/C++, header-only, host-testable (no Arduino, no settings).
//
// List words, comma separated: wind, gust, t:main, t:second, hum, b:qnh, b:station.
// Each field at most once (one temperature, one pressure), gust only with wind, at least one of
// temperature / humidity / pressure. Canonical output is in report order.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define APRSWX_FIELDS_DEFAULT "wind,gust,t:main,hum,b:qnh"
#define APRSWX_FIELDS_BUF 41      // 40 characters + NUL (setting node_aprswxfld)

enum : uint8_t
{
    APRSWX_F_WIND  = 0x01,
    APRSWX_F_GUST  = 0x02,
    APRSWX_F_TMAIN = 0x04,
    APRSWX_F_TSEC  = 0x08,
    APRSWX_F_HUM   = 0x10,
    APRSWX_F_QNH   = 0x20,
    APRSWX_F_BSTA  = 0x40
};

#define APRSWX_F_TEMP_ANY  ((uint8_t)(APRSWX_F_TMAIN | APRSWX_F_TSEC))
#define APRSWX_F_PRESS_ANY ((uint8_t)(APRSWX_F_QNH | APRSWX_F_BSTA))
#define APRSWX_F_VALUE_ANY ((uint8_t)(APRSWX_F_TEMP_ANY | APRSWX_F_HUM | APRSWX_F_PRESS_ANY))

// Refusal texts (console and web "why"). The "at least one" text is also the B.7 refusal text.
#define APRSWX_WHY_NONE     "Choose at least one of temperature, humidity, pressure."
#define APRSWX_WHY_UNKNOWN  "Unknown field word (use wind, gust, t:main, t:second, hum, b:qnh, b:station)."
#define APRSWX_WHY_DOUBLE   "Each field only once (one temperature, one pressure)."
#define APRSWX_WHY_GUST     "gust needs wind."
#define APRSWX_WHY_LONG     "List too long (40 characters at most)."

struct AprsWxWord { const char *word; uint8_t bit; };

// Report order = canonical order.
static const AprsWxWord APRSWX_WORDS[] = {
    {"wind", APRSWX_F_WIND}, {"gust", APRSWX_F_GUST}, {"t:main", APRSWX_F_TMAIN}, {"t:second", APRSWX_F_TSEC},
    {"hum", APRSWX_F_HUM}, {"b:qnh", APRSWX_F_QNH}, {"b:station", APRSWX_F_BSTA}
};
#define APRSWX_WORD_COUNT ((int)(sizeof(APRSWX_WORDS) / sizeof(APRSWX_WORDS[0])))

// Canonical string of a mask (report order). out >= APRSWX_FIELDS_BUF. Returns the length.
static inline size_t aprsWxFieldsToString(uint8_t mask, char *out, size_t n)
{
    size_t l = 0;
    if(out == NULL || n == 0)
        return 0;
    out[0] = 0x00;
    for(int i = 0; i < APRSWX_WORD_COUNT; i++)
    {
        if(!(mask & APRSWX_WORDS[i].bit))
            continue;
        size_t wl = strlen(APRSWX_WORDS[i].word);
        if(l + (l ? 1 : 0) + wl + 1 > n)
            break;
        if(l)
            out[l++] = ',';
        memcpy(out + l, APRSWX_WORDS[i].word, wl);
        l += wl;
        out[l] = 0x00;
    }
    return l;
}

// Validates a list. true: *mask set, canonical (report order) string in canon (canon may be NULL).
// false: *why = refusal text, mask/canon untouched. Spaces around words are ignored, case is ignored.
static inline bool aprsWxFieldsParse(const char *list, uint8_t *mask, char *canon, size_t canon_n, const char **why)
{
    const char *dummy = NULL;
    if(why == NULL)
        why = &dummy;
    if(list == NULL)
        list = "";
    if(strlen(list) > 40)
    {
        *why = APRSWX_WHY_LONG;
        return false;
    }

    uint8_t m = 0;
    const char *p = list;
    for(;;)
    {
        while(*p == ' ')
            p++;
        char w[12];
        size_t wl = 0;
        while(*p != 0x00 && *p != ',')
        {
            if(wl < sizeof(w) - 1)
                w[wl++] = (*p >= 'A' && *p <= 'Z') ? (char)(*p + 32) : *p;
            else
                wl = sizeof(w);      // too long for any word
            p++;
        }
        if(wl >= sizeof(w))
        {
            *why = APRSWX_WHY_UNKNOWN;
            return false;
        }
        while(wl > 0 && w[wl - 1] == ' ')
            wl--;
        w[wl] = 0x00;

        if(wl == 0 && *p == 0x00 && m == 0)     // "" or only blanks: nothing chosen
        {
            *why = APRSWX_WHY_NONE;
            return false;
        }
        uint8_t bit = 0;
        for(int i = 0; i < APRSWX_WORD_COUNT; i++)
            if(strcmp(w, APRSWX_WORDS[i].word) == 0)
                bit = APRSWX_WORDS[i].bit;
        if(bit == 0)
        {
            *why = APRSWX_WHY_UNKNOWN;
            return false;
        }
        if((m & bit) || ((bit & APRSWX_F_TEMP_ANY) && (m & APRSWX_F_TEMP_ANY)) || ((bit & APRSWX_F_PRESS_ANY) && (m & APRSWX_F_PRESS_ANY)))
        {
            *why = APRSWX_WHY_DOUBLE;
            return false;
        }
        m |= bit;
        if(*p == 0x00)
            break;
        p++;      // the comma
    }

    if((m & APRSWX_F_GUST) && !(m & APRSWX_F_WIND))
    {
        *why = APRSWX_WHY_GUST;
        return false;
    }
    if(!(m & APRSWX_F_VALUE_ANY))
    {
        *why = APRSWX_WHY_NONE;
        return false;
    }
    if(mask != NULL)
        *mask = m;
    if(canon != NULL)
        aprsWxFieldsToString(m, canon, canon_n);
    return true;
}

// Mask of a stored list; an unusable stored value (import, corrupt NVS) falls back to the default list.
static inline uint8_t aprsWxFieldsMaskOrDefault(const char *list)
{
    uint8_t m = 0;
    if(!aprsWxFieldsParse(list, &m, NULL, 0, NULL))
        aprsWxFieldsParse(APRSWX_FIELDS_DEFAULT, &m, NULL, 0, NULL);
    return m;
}
