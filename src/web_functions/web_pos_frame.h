// POS-CFG-01 w5: the tag block of the own position payload, for the locked rows of the "Position frame" card.
// Arduino-free, host-tested by test/test_web_pos_frame (env native_web_coord).
#pragma once

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../pos_values.h"   // POSFRAME-BUILDER: value table, posValTag

// The tag "/<letter>..." in the tag block of a position payload; returns its length with the slash (0 = absent).
// txt receives the tag without the slash. tagsAt is the offset where the tags start (PosTextFit::tagsAt, -1 = no tags).
// Only the tail from tagsAt is read: the operator name ("#Max/Berlin") sits in front of it and may hold a '/'.
static inline int webPosFrameTag(const char *pf, int tagsAt, char letter, char *txt, size_t txtLen)
{
    static const char TL[] = "BANPHTOFQGCRVUISDY";
    const int len = (int)strlen(pf);
    txt[0] = '\0';
    if (tagsAt < 19 || tagsAt >= len)
        return 0;
    int p = tagsAt;
    while (p < len && pf[p] == '/' && p + 1 < len && strchr(TL, pf[p + 1]) != NULL)
    {
        int e = p + 1;   // the tag ends at the next '/' + tag letter, or at the end of the frame
        while (e < len && !(pf[e] == '/' && e + 1 < len && strchr(TL, pf[e + 1]) != NULL))
            e++;
        if (pf[p + 1] == letter)
        {
            snprintf(txt, txtLen, "%.*s", e - p - 1, pf + p + 1);
            return e - p;
        }
        p = e;
    }
    return 0;
}

// POSFRAME-BUILDER w3a: the longest tag one table value can send ("/T=-55.0"), for the data-max of a chip. The longer of
// the tag at the smallest and at the largest value of its range, presence ignored (posValTag still refuses 0 for the
// ">0" letters, the other end then wins); 'D' is "/D=" + MCP17_BITS_LEN bits. "" for an unknown letter.
static inline int webPosValMax(char *out, size_t cap, char letter)
{
    if(out == NULL || cap == 0)
        return 0;
    out[0] = '\0';
    const PosValueDef *d = posValueByLetter(letter);
    if(d == NULL)
        return 0;
    if(letter == 'D')
    {
        char bits[MCP17_BITS_LEN + 1];
        memset(bits, '0', MCP17_BITS_LEN);
        bits[MCP17_BITS_LEN] = '\0';
        return posValTagDigital(out, cap, bits);
    }
    char lo[16], hi[16];
    int nl = posValTag(lo, sizeof(lo), letter, d->vmin, false);
    if(nl == 0 && letter == 'F')   // -500 m is a range end but no reading to posValPresent(); "/F=%i" as posValTag formats it
        nl = snprintf(lo, sizeof(lo), "/F=%i", (int)d->vmin);
    const int nh = posValTag(hi, sizeof(hi), letter, d->vmax, false);
    const char *best = (nl >= nh) ? lo : hi;   // a tie takes the negative end ("/T=-55.0", D6)
    const int n = (nl >= nh) ? nl : nh;
    if(n <= 0 || (size_t)n >= cap)
        return 0;
    memcpy(out, best, (size_t)n + 1);
    return n;
}

// What a chip says about where its value comes from (data-src); "" for an unknown letter.
static inline const char *webPosValSource(char letter)
{
    switch(letter)
    {
        case 'P': return "station pressure (QFE), BME280";
        case 'H': return "humidity, BME280";
        case 'T': return "BME280, in the case";
        case 'O': return "DS18B20, outside";
        case 'F': return "barometric altitude, BME280";
        case 'Q': return "pressure reduced to sea level (QNH), BME280";
        case 'G': return "air quality, BME680";
        case 'C': return "eCO2, CCS811";
        case 'U': return "solar battery, INA226";
        case 'I': return "charge current, INA226";
        case 'S': return "UV sensor";
        case 'D': return "MCP23017 port bits";
        default:  return "";
    }
}

// POSFRAME-BUILDER w3 rework: the storage letters of the classic frame, read back from its own dry frame (what it really
// sends, not what has a reading): per table value, in table order, the letter whose tag is in the tag block. The two
// temperatures trade places on air with node_temp_swap (TEMP-SWAP-01): the on-air /T= is the main temperature (temp,
// letter 'T') unless swapped, /O= the second sensor ('O'). Writes the letters and a NUL, returns their count.
static inline size_t webPosClassicLetters(const char *pf, int tagsAt, bool swap, char *out, size_t cap)
{
    if(out == NULL || cap == 0)
        return 0;
    out[0] = '\0';
    if(pf == NULL)
        return 0;
    size_t n = 0;
    char t[48];
    for(size_t i = 0; i < posValueCount() && n + 1 < cap; i++)
    {
        const char L = posValueAt(i)->letter;
        const char air = (swap && L == 'T') ? 'O' : (swap && L == 'O') ? 'T' : L;
        if(webPosFrameTag(pf, tagsAt, air, t, sizeof(t)) > 0)
            out[n++] = L;
    }
    out[n] = '\0';
    return n;
}

// POSFRAME-BUILDER w3 rework: the whole check of the "posframe" parameter "KEYWORDS|TSWAP|POSTIME" as one pure function
// (like telApplyAll): web_setup.cpp stores the three results only when this returns true. KEYWORDS: comma list, "none"
// (mandatory parts only) or "off" (classic frame); anything but "off" must fit the byte budget at its longest values with
// the node's own comment / name / groups lengths (posBudgetInputs()). On a refusal letters, tswap and postime are not
// touched and why holds the reason. postime is returned as sent (the setter clamps it like --postime).
static inline bool webPosFrameApply(const char *value, size_t atxtLen, size_t nameLen, size_t grcLen, char *letters, size_t lcap,
                                    long *tswap, long *postime, char *why, size_t whycap)
{
    char w[120];
    char lt[16];
    char kw[POS_VALS_KW_MAX + 8];
    long ts = 0, pt = 0;
    w[0] = 0;
    lt[0] = 0;
    const char *s1 = value != NULL ? strchr(value, '|') : NULL;
    const char *s2 = s1 != NULL ? strchr(s1 + 1, '|') : NULL;
    if(letters == NULL || lcap == 0 || tswap == NULL || postime == NULL)
        snprintf(w, sizeof(w), "no output");
    else if(s2 == NULL)
        snprintf(w, sizeof(w), "expected values|tempswap|postime");
    else if((size_t)(s1 - value) >= sizeof(kw))
        snprintf(w, sizeof(w), "too many values");
    else
    {
        memcpy(kw, value, (size_t)(s1 - value));
        kw[s1 - value] = 0;
        const size_t tl = (size_t)(s2 - s1) - 1;   // the TSWAP field
        const char *pts = s2 + 1;                  // the POSTIME field, to the end
        char perr[48];
        if(!posValsParse(kw, lt, sizeof(lt), perr, sizeof(perr)))
            snprintf(w, sizeof(w), "%s", perr);
        else if(!(tl == 1 && (s1[1] == '0' || s1[1] == '1')))
            snprintf(w, sizeof(w), "tempswap must be 0 or 1");
        else if(pts[0] == 0 || strlen(pts) > 6 || pts[strspn(pts, "0123456789")] != 0)
            snprintf(w, sizeof(w), "postime must be a whole number of seconds");
        else
        {
            ts = s1[1] - '0';
            pt = atol(pts);
            if(strlen(lt) + 1 > lcap)
                snprintf(w, sizeof(w), "too many values");
            else if(lt[0] != 0)   // not "off": the builder frame must fit the budget at its longest
            {
                const PosBudget pb = posBudgetCheck(lt, atxtLen, nameLen, grcLen, false, NULL);
                if(pb.over > 0)
                    posBudgetReason(w, sizeof(w), pb);
            }
        }
    }
    if(w[0] != 0)
    {
        if(why != NULL && whycap > 0)
            snprintf(why, whycap, "%s", w);
        return false;
    }
    memcpy(letters, lt, strlen(lt) + 1);
    *tswap = ts;
    *postime = pt;
    if(why != NULL && whycap > 0)
        why[0] = 0;
    return true;
}
