// pos_builder.h -- POSFRAME-BUILDER wave 2a: tag assembly of the user-selected position frame (node_posvals set).
// Pure C/C++, no Arduino, no globals; host-tested by test/test_pos_builder. PositionToAPRS() (loop_functions.cpp)
// gathers the readings and the ready-made mandatory tags, this header orders them and applies the byte budget.
//
// Order: batt, alt, ncnt (mandatory), then the selected values in their selection order, then grc, then the /V= key
// (derived from the kept values), then tele.
// When comment + name + tags exceed POS_TEXT_BUDGET (strict '>', as posTextFit), selected values are dropped from the
// LAST selected backwards until the frame fits. Mandatory tags, grc, tele and the key are never dropped on their own; the key (POS_VKEY_LEN)
// counts in the total and leaves only when the value needing it (U or I -> /V=5, else C -> /V=2, else G -> /V=3) was dropped.
#ifndef _POS_BUILDER_H_
#define _POS_BUILDER_H_

#include <stddef.h>
#include <string.h>

#include "pos_values.h"

#define POS_BUILDER_VALS_MAX 16

struct PosBuilderIn
{
    const char *letters;       // node_posvals storage letters, "-" or "" = none selected
    const float *vals;         // indexed by posValueAt(i) table order; NAN = no reading
    const char *digitalBits;   // MCP17_BITS_LEN bits, "" if no MCP23017
    bool tswap;                // node_temp_swap
    const char *batt;          // ready-made mandatory tags, "" when absent
    const char *alt;
    const char *ncnt;
    const char *grc;           // "/R=...;" or ""
    const char *tele;          // "/Y=1" or ""
    size_t textLen;            // comment + #name actually sent
};

static inline const char *posBuilderStr(const char *s) { return s != NULL ? s : ""; }

// Writes the tag block to out (NUL terminated, only whole tags; cap should be POS_TEXT_BUDGET + 1 or more). dropped
// (may be NULL) gets the letters of the dropped values in selection order. Returns the length of out.
static inline int posBuilderAssemble(char *out, size_t cap, const PosBuilderIn &in, char *dropped, size_t dcap)
{
    if(dropped != NULL && dcap > 0)
        dropped[0] = 0;
    if(out == NULL || cap == 0)
        return 0;
    out[0] = 0;

    char tags[POS_BUILDER_VALS_MAX][16];
    char let[POS_BUILDER_VALS_MAX];
    size_t len[POS_BUILDER_VALS_MAX];
    bool keep[POS_BUILDER_VALS_MAX];
    size_t n = 0;

    const char *letters = posBuilderStr(in.letters);
    for(const char *p = letters; *p && n < POS_BUILDER_VALS_MAX; p++)
    {
        size_t idx = posValueCount();
        for(size_t i = 0; i < posValueCount(); i++)
            if(POS_VALUE_TABLE[i].letter == *p)
                idx = i;
        if(idx == posValueCount())
            continue;
        tags[n][0] = 0;
        int w;
        if(*p == 'D')
            w = posValTagDigital(tags[n], sizeof(tags[n]), posBuilderStr(in.digitalBits));
        else
            w = (in.vals != NULL) ? posValTag(tags[n], sizeof(tags[n]), *p, in.vals[idx], in.tswap) : 0;
        if(w <= 0)
            continue;   // no reading: skipped
        let[n] = *p;
        len[n] = (size_t)w;
        keep[n] = true;
        n++;
    }

    const char *batt = posBuilderStr(in.batt), *alt = posBuilderStr(in.alt), *ncnt = posBuilderStr(in.ncnt);
    const char *grc = posBuilderStr(in.grc), *tele = posBuilderStr(in.tele);

    // version key from the values that stay: U or I -> 5, else C -> 2, else G -> 3, else none
    auto vkey = [&]() -> const char *
    {
        bool u = false, c = false, g = false;
        for(size_t i = 0; i < n; i++)
        {
            if(!keep[i])
                continue;
            u = u || let[i] == 'U' || let[i] == 'I';
            c = c || let[i] == 'C';
            g = g || let[i] == 'G';
        }
        return u ? "/V=5" : c ? "/V=2" : g ? "/V=3" : "";
    };
    auto total = [&]() -> size_t
    {
        size_t t = in.textLen + strlen(batt) + strlen(alt) + strlen(ncnt) + strlen(grc) + strlen(tele) +
                   (vkey()[0] ? POS_VKEY_LEN : 0);
        for(size_t i = 0; i < n; i++)
            if(keep[i])
                t += len[i];
        return t;
    };

    for(size_t i = n; i > 0 && total() > POS_TEXT_BUDGET; i--)
        keep[i - 1] = false;
    const char *vk = vkey();

    size_t o = 0;
    bool full = false;
    auto add = [&](const char *t)
    {
        size_t l = strlen(t);
        if(l == 0 || full)
            return;
        if(o + l + 1 > cap)
        {
            full = true;   // whole tags only, never cut
            return;
        }
        memcpy(out + o, t, l + 1);
        o += l;
    };

    add(batt);
    add(alt);
    add(ncnt);
    size_t d = 0;
    for(size_t i = 0; i < n; i++)
    {
        if(keep[i])
            add(tags[i]);
        else if(dropped != NULL && d + 1 < dcap)
        {
            dropped[d++] = let[i];
            dropped[d] = 0;
        }
    }
    add(grc);
    add(vk);
    add(tele);
    return (int)o;
}

#endif
