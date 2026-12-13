// POS-CFG-01 w5: the tag block of the own position payload, for the locked rows of the "Position frame" card.
// Arduino-free, host-tested by test/test_web_pos_frame (env native_web_coord).
#pragma once

#include <stddef.h>
#include <stdio.h>
#include <string.h>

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
