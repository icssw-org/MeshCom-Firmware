/* help_text.h - column padding for the --help text (IMAGE-SLIM-01).
 *
 * The help literals carry one tab between a command and its description instead of up to 22 spaces;
 * the tab becomes the spaces up to HELP_COL. Saves about 1.5 KB flash on the RAK4631.
 */
#pragma once

#include <stddef.h>

#define HELP_COL 24

/* Expands text and hands it to out(chunk) line by line; a chunk holds at most 127 characters. */
template <typename Out>
static void helpExpand(const char *text, Out out)
{
    char buf[128];
    size_t n = 0;
    size_t col = 0;
    for (const char *p = text; *p != '\0'; p++)
    {
        size_t rep = 1;
        char c = *p;
        if (c == '\t')
        {
            rep = col < HELP_COL ? HELP_COL - col : 1;
            c = ' ';
        }
        while (rep-- > 0)
        {
            buf[n++] = c;
            col = c == '\n' ? 0 : col + 1;
            if (c == '\n' || n == sizeof(buf) - 1)
            {
                buf[n] = '\0';
                out(buf);
                n = 0;
            }
        }
    }
    if (n > 0)
    {
        buf[n] = '\0';
        out(buf);
    }
}
