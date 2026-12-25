// pos_values.h -- POSFRAME-BUILDER wave 1: value table, keyword list and byte budget of the user-selectable
// position frame. Pure C/C++, no Arduino, no globals beyond static const tables; host-testable.
//
// node_posvals (16 bytes) holds one storage letter per selected value in send order: "" = legacy frame,
// "-" = builder frame with no optional values. The on-air letter equals the storage letter except temp/onewire,
// which swap with tswap (TEMP-SWAP-01): letter 'T' takes the main (unswapped) temperature reading and 'O' the
// second sensor's, as the caller holds them; posValTag() applies the swap to the on-air letter (the same two tags
// posTempSlots() + posTagTemp() produce). A tag is built only while posValPresent() says a reading exists.
#ifndef _POS_VALUES_H_
#define _POS_VALUES_H_

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <strings.h>
#include <ctype.h>
#include <math.h>

#include "pos_text_budget.h"
#include "pos_uv_tag.h"
#include "mcp17_bits.h"

#define POS_MAND_B_LONGEST 6    // "/B=100"
#define POS_MAND_A_LONGEST 9    // "/A=-01640" or 6-digit feet
#define POS_MAND_N_LONGEST 4    // "/N99"
#define POS_TELE_Y_LEN     4    // "/Y=1"
#define POS_VKEY_LEN       4    // "/V=5", "/V=2" or "/V=3": version key derived from the kept U/I, C or G value
#define POS_MAND_LONGEST   (POS_MAND_B_LONGEST + POS_MAND_A_LONGEST + POS_MAND_N_LONGEST)
// The /N count is capped to NBR_NCNT_AIR_MAX on air; POS_MAND_N_LONGEST assumes two digits (checked by
// a host test that can include nbr_matrix.h; this header stays free of it).
#define POS_VALS_KW_MAX    80   // longest keyword list "press,hum,...,digital" including the NUL (all 12: 76 bytes)

struct PosValueDef
{
    char letter;
    const char *kw;
    const char *unit;
    float vmin;
    float vmax;
    uint8_t longest;   // byte length of the longest possible tag
};

// The table is a template static member (C++11, no inline variables): one merged copy in the image, not one per
// translation unit (IMAGE-SLIM-01). POS_VALUE_TABLE stays usable as an array name.
#define POS_VALUE_COUNT 12   // rows of the table below (an initializer with more rows does not compile)

template <typename T>
struct PosValueTableT
{
    static const PosValueDef t[POS_VALUE_COUNT];
};

template <typename T>
const PosValueDef PosValueTableT<T>::t[POS_VALUE_COUNT] = {
    {'P', "press",    "hPa",  300.0f,   1100.0f, 9},    // /P=1100.0
    {'H', "hum",      "%",    0.0f,     100.0f,  8},    // /H=100.0
    {'T', "temp",     "C",    -55.0f,   125.0f,  8},    // /T=-55.0
    {'O', "onewire",  "C",    -55.0f,   125.0f,  8},    // /O=-55.0
    {'F', "baroalt",  "m",    -500.0f,  9999.0f, 7},    // /F=-500
    {'Q', "qnh",      "hPa",  850.0f,   1100.0f, 9},    // /Q=1100.0
    {'G', "gasres",   "kOhm", 0.0f,     9999.9f, 9},    // /G=9999.9
    {'C', "co2",      "ppm",  0.0f,     8192.0f, 7},    // /C=8192
    {'U', "vbus",     "V",    0.0f,     36.0f,   8},    // /U=36.00
    {'I', "vcurrent", "mA",   -3200.0f, 3200.0f, 10},   // /I=-3200.0
    {'S', "uvindex",  "",     0.0f,     POS_UV_TAG_MAX, 7},  // /S=15.0
    {'D', "digital",  "",     0.0f,     0.0f,    3 + MCP17_BITS_LEN},  // /D=xxxxxxxx
};

#define POS_VALUE_TABLE PosValueTableT<void>::t

static inline size_t posValueCount(void) { return POS_VALUE_COUNT; }

static inline const PosValueDef *posValueAt(size_t i)
{
    return i < posValueCount() ? &POS_VALUE_TABLE[i] : NULL;
}

static inline const PosValueDef *posValueByLetter(char letter)
{
    for(size_t i = 0; i < posValueCount(); i++)
        if(POS_VALUE_TABLE[i].letter == letter)
            return &POS_VALUE_TABLE[i];
    return NULL;
}

static inline const PosValueDef *posValueByKw(const char *kw, size_t len)
{
    if(kw == NULL)
        return NULL;
    for(size_t i = 0; i < posValueCount(); i++)
    {
        const char *k = POS_VALUE_TABLE[i].kw;
        if(strlen(k) != len)
            continue;
        size_t j = 0;
        while(j < len && tolower((unsigned char)kw[j]) == k[j])
            j++;
        if(j == len)
            return &POS_VALUE_TABLE[i];
    }
    return NULL;
}

static inline float posValClamp(char letter, float v)
{
    const PosValueDef *d = posValueByLetter(letter);
    if(d == NULL || letter == 'D' || isnan(v))
        return v;
    if(v < d->vmin)
        return d->vmin;
    if(v > d->vmax)
        return d->vmax;
    return v;
}

// A reading exists, the same gate PositionToAPRS() applies before it builds a tag (loop_functions.cpp): pressure,
// humidity, baro altitude, QNH, gas and CO2 only above 0 (0 is the boot value, not a reading); temperatures, /U, /I
// and /S whenever the value is a number (0.0 C, -0.0 and negative currents are readings); 'D' is always present
// (its bits come from posValTagDigital). NaN is never present. Unknown letter: false.
// Sensor and freshness gates stay with the caller, which passes NaN when they fail: /G needs the BME680, /C the
// CCS811, /S the UV sensor plus a fresh reading (posUvValid), /U /I the INA226.
static inline bool posValPresent(char letter, float v)
{
    switch(letter)
    {
        case 'P': case 'H': case 'F': case 'Q': case 'G': case 'C':
            return v > 0.0f;   // false for NaN, 0 and -0.0
        case 'T': case 'O': case 'U': case 'I': case 'S':
            return !isnan(v);
        case 'D':
            return true;
        default:
            return false;
    }
}

// "/X=value" of the clamped value; "" and 0 when !posValPresent (NaN, 0 for the >0 letters), for an unknown letter,
// 'D' (see posValTagDigital) or when the tag does not fit cap (never cut).
static inline int posValTag(char *out, size_t cap, char letter, float v, bool tswap)
{
    if(out == NULL || cap == 0)
        return 0;
    out[0] = 0;
    if(posValueByLetter(letter) == NULL || letter == 'D' || !posValPresent(letter, v))
        return 0;

    v = posValClamp(letter, v);
    char air = letter;
    if(tswap && letter == 'T')
        air = 'O';
    else if(tswap && letter == 'O')
        air = 'T';

    int w;
    switch(letter)
    {
        case 'F': w = snprintf(out, cap, "/%c=%i", air, (int)lroundf(v)); break;
        case 'C': w = snprintf(out, cap, "/%c=%.0f", air, v); break;
        case 'U': w = snprintf(out, cap, "/%c=%.2f", air, v); break;
        default:  w = snprintf(out, cap, "/%c=%.1f", air, v); break;
    }
    if(w < 0 || (size_t)w >= cap)
    {
        out[0] = 0;
        return 0;
    }
    return w;
}

// "/D=" + MCP17_BITS_LEN bits; "" and 0 when bits is NULL or has another length.
static inline int posValTagDigital(char *out, size_t cap, const char *bits)
{
    if(out == NULL || cap == 0)
        return 0;
    out[0] = 0;
    if(bits == NULL || strlen(bits) != MCP17_BITS_LEN || cap < 3 + MCP17_BITS_LEN + 1)
        return 0;
    memcpy(out, "/D=", 3);
    memcpy(out + 3, bits, MCP17_BITS_LEN);
    out[3 + MCP17_BITS_LEN] = 0;
    return 3 + MCP17_BITS_LEN;
}

static inline void posValsErr(char *err, size_t errcap, const char *kind, const char *kw, size_t len)
{
    if(err != NULL && errcap > 0)
        snprintf(err, errcap, "%s value '%.*s'", kind, (int)len, kw);
}

// "press, hum,temp" -> "PHT" (order kept). "none" -> "-", "off" -> "". Unknown or duplicate keyword -> false and
// err set ("unknown value 'foo'", "duplicate value 'hum'"). The result including NUL must fit cap.
static inline bool posValsParse(const char *list, char *letters, size_t cap, char *err, size_t errcap)
{
    if(err != NULL && errcap > 0)
        err[0] = 0;
    if(list == NULL || letters == NULL || cap == 0)
        return false;
    letters[0] = 0;

    char out[32];
    size_t n = 0;
    bool special = false;      // "none" / "off" seen
    size_t items = 0;
    const char *p = list;

    for(;;)
    {
        while(*p == ' ' || *p == '\t')
            p++;
        const char *s = p;
        while(*p != ',' && *p != 0)
            p++;
        const char *e = p;
        while(e > s && (e[-1] == ' ' || e[-1] == '\t'))
            e--;
        size_t len = (size_t)(e - s);
        items++;

        if(len == 0)
        {
            if(err != NULL && errcap > 0)
                snprintf(err, errcap, "empty value");
            return false;
        }

        if((len == 4 && strncasecmp(s, "none", 4) == 0) || (len == 3 && strncasecmp(s, "off", 3) == 0))
        {
            if(items > 1 || *p == ',')
            {
                if(err != NULL && errcap > 0)
                    snprintf(err, errcap, "'%.*s' stands alone", (int)len, s);
                return false;
            }
            out[0] = (len == 4) ? '-' : 0;
            out[1] = 0;
            n = (len == 4) ? 1 : 0;
            special = true;
        }
        else
        {
            const PosValueDef *d = posValueByKw(s, len);
            if(d == NULL)
            {
                posValsErr(err, errcap, "unknown", s, len);
                return false;
            }
            if(memchr(out, d->letter, n) != NULL)
            {
                posValsErr(err, errcap, "duplicate", s, len);
                return false;
            }
            if(n + 1 >= sizeof(out))
            {
                if(err != NULL && errcap > 0)
                    snprintf(err, errcap, "too many values");
                return false;
            }
            out[n++] = d->letter;
        }

        if(*p == 0)
            break;
        p++;   // the comma
    }

    (void)special;
    out[n] = 0;
    if(n + 1 > cap)
    {
        if(err != NULL && errcap > 0)
            snprintf(err, errcap, "too many values");
        return false;
    }
    memcpy(letters, out, n + 1);
    return true;
}

// letters -> "press,hum"; "-" -> "none"; "" -> "off". Unknown letters are skipped. Returns the length written. When the
// whole list would not fit cap, out is "" and 0 is returned (never a cut list); POS_VALS_KW_MAX always suffices.
static inline size_t posValsToKw(const char *letters, char *out, size_t cap)
{
    if(out == NULL || cap == 0)
        return 0;
    out[0] = 0;
    if(letters == NULL)
        return 0;
    const char *fixed = NULL;
    if(letters[0] == 0)
        fixed = "off";
    else if(letters[0] == '-' && letters[1] == 0)
        fixed = "none";
    if(fixed != NULL)
    {
        if(strlen(fixed) + 1 > cap)
            return 0;
        strcpy(out, fixed);
        return strlen(out);
    }

    size_t n = 0;
    for(const char *p = letters; *p; p++)
    {
        const PosValueDef *d = posValueByLetter(*p);
        if(d == NULL)
            continue;
        size_t k = strlen(d->kw);
        if(n + (n ? 1 : 0) + k + 1 > cap)
        {
            out[0] = 0;
            return 0;
        }
        if(n)
            out[n++] = ',';
        memcpy(out + n, d->kw, k);
        n += k;
        out[n] = 0;
    }
    return n;
}

// A stored or imported node_posvals: "", "-", or known letters without duplicates ('-' only alone), at most 15.
static inline bool posValsLettersValid(const char *letters)
{
    if(letters == NULL)
        return false;
    if(letters[0] == 0 || (letters[0] == '-' && letters[1] == 0))
        return true;
    size_t n = 0;                       // bounded: the stored field is 16 bytes and may lack its NUL
    while(n < 16 && letters[n] != 0)
        n++;
    if(n == 16)
        return false;
    for(size_t i = 0; i < n; i++)
    {
        if(posValueByLetter(letters[i]) == NULL)
            return false;
        if(memchr(letters, letters[i], i) != NULL)
            return false;
    }
    return true;
}

// The one rule for "the builder frame is in use": node_posvals is non-empty ("-" = mandatory parts only counts) and
// holds valid letters. "" = classic frame; a corrupt stored value also falls back to the classic frame.
static inline bool posValsInUse(const char *letters)
{
    return letters != NULL && letters[0] != 0 && posValsLettersValid(letters);
}

// Edit a stored list (the --ina226 tx / --uvtag aliases): on = append the letters missing from cur, in the given order;
// off = remove them from cur. The result is "-" when no letter is left. Nothing is refused here (the byte budget is the
// caller's). Returns false (out "") when out/cap is unusable or the result would not fit cap.
static inline bool posValsEdit(const char *cur, const char *letters, bool on, char *out, size_t cap)
{
    if(out == NULL || cap < 2)
        return false;
    out[0] = 0;
    if(cur == NULL)
        cur = "";
    if(letters == NULL)
        letters = "";
    size_t n = 0;
    for(size_t i = 0; cur[i] != 0 && i < 16; i++)
    {
        if(cur[i] == '-' || (!on && strchr(letters, cur[i]) != NULL))
            continue;
        if(n + 1 >= cap)
        {
            out[0] = 0;
            return false;
        }
        out[n++] = cur[i];
    }
    if(on)
        for(size_t i = 0; letters[i] != 0; i++)
        {
            if(memchr(out, letters[i], n) != NULL)
                continue;
            if(n + 1 >= cap)
            {
                out[0] = 0;
                return false;
            }
            out[n++] = letters[i];
        }
    if(n == 0)
        out[n++] = '-';
    out[n] = 0;
    return true;
}

struct PosBudget
{
    int now;            // text + mandatory tags at their longest + selected values' current tag lengths + grc (+ tele)
    int maxTotal;       // the same with each value's longest tag
    int budget;         // POS_TEXT_BUDGET
    int over;           // maxTotal - budget, <= 0 fits
    int firstOverIdx;   // index of the first selected letter crossing the budget; -1 none; -2 text+mandatory alone overflow
};

// atxtLen: comment bytes after wire sanitising; nameLen: with the leading '#' (0 = no name); grcLen: the whole
// "/R=...;" tag; teleOn reserves POS_TELE_Y_LEN; nowLens[i]: current tag length of the i-th selected letter (NULL =
// longest). The version key (POS_VKEY_LEN) is counted once, at the first selected U, I, G or C. nowLens is indexed by the valid selected letters only (an unknown letter is skipped and takes no slot).
static inline PosBudget posBudgetCheck(const char *letters, size_t atxtLen, size_t nameLen, size_t grcLen, bool teleOn,
                                       const int *nowLens)
{
    PosBudget b;
    int base = (int)atxtLen + (int)nameLen + POS_MAND_LONGEST + (int)grcLen + (teleOn ? POS_TELE_Y_LEN : 0);
    int baseNow = base;
    int cum = base;

    b.budget = POS_TEXT_BUDGET;
    b.firstOverIdx = (base > b.budget) ? -2 : -1;

    int idx = 0;
    bool vkey = false;
    for(const char *p = (letters != NULL) ? letters : ""; *p; p++)
    {
        const PosValueDef *d = posValueByLetter(*p);
        if(d == NULL)
            continue;
        if(!vkey && (*p == 'U' || *p == 'I' || *p == 'G' || *p == 'C'))
        {
            vkey = true;
            cum += POS_VKEY_LEN;
            baseNow += POS_VKEY_LEN;
        }
        cum += d->longest;
        baseNow += (nowLens != NULL) ? nowLens[idx] : (int)d->longest;
        if(b.firstOverIdx == -1 && cum > b.budget)
            b.firstOverIdx = idx;
        idx++;
    }

    b.maxTotal = cum;
    b.now = baseNow;
    b.over = cum - b.budget;
    return b;
}

// "" when it fits, else "over budget by 5 bytes: comment, name and tags need up to 105 of 100 bytes".
static inline size_t posBudgetReason(char *out, size_t cap, const PosBudget &b)
{
    if(out == NULL || cap == 0)
        return 0;
    out[0] = 0;
    if(b.over <= 0)
        return 0;
    int w = snprintf(out, cap, "over budget by %d byte%s: comment, name and tags need up to %d of %d bytes", b.over,
                     b.over == 1 ? "" : "s", b.maxTotal, b.budget);
    if(w < 0 || (size_t)w >= cap)
        return strlen(out);
    return (size_t)w;
}

#endif
