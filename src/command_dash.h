/**
 * CMD-DASH-01 (discussion #1042): console commands typed with look-alike dashes.
 *
 * Every command starts with two ASCII hyphens ("--save"). Text copied from a web
 * page often carries two minus signs U+2212 instead, and phone keyboards turn
 * "--" into one en dash U+2013 or em dash U+2014. The command ladder
 * compares bytes, so all of these ended in "wrong command", which the web GUI
 * and the app barely show.
 *
 * commandFoldDashes() rewrites such a dash run to "--" in place:
 *   - the run is one or two dash-like characters: ASCII '-' or U+2010..U+2015,
 *     U+2212, U+FE63, U+FF0D;
 *   - it contains at least one non-ASCII dash (pure ASCII is left alone);
 *   - it starts the line or follows a space or tab (a command boundary of the
 *     multi-command splitter, "--setcall X --save");
 *   - it is followed by a lowercase ASCII letter (every command name is
 *     lowercase), so a dash inside a name or comment ("Max <U+2014>Moritz", "a <U+2014> b")
 *     stays as it is.
 * A run of three or more dashes is not a command and is left alone.
 *
 * The rewrite only ever shrinks the string (a non-ASCII dash is 3 bytes), so it
 * works in place. A string without non-ASCII dashes is never written to.
 * Header-only and Arduino-free: tested in env native_command_match.
 */
#ifndef COMMAND_DASH_H
#define COMMAND_DASH_H

#include <stddef.h>
#include <string.h>

// Length in bytes of a dash-like character at s, 0 if s does not start with one.
// *ascii is set to true for the plain hyphen.
inline size_t commandDashLen(const char *s, bool *ascii)
{
    const unsigned char *u = (const unsigned char *)s;
    *ascii = false;
    if (u[0] == '-')
    {
        *ascii = true;
        return 1;
    }
    if (u[0] == 0xE2 && u[1] == 0x80 && u[2] >= 0x90 && u[2] <= 0x95)   // U+2010..U+2015
        return 3;
    if (u[0] == 0xE2 && u[1] == 0x88 && u[2] == 0x92)                   // U+2212 minus sign
        return 3;
    if (u[0] == 0xEF && u[1] == 0xB9 && u[2] == 0xA3)                   // U+FE63 small hyphen-minus
        return 3;
    if (u[0] == 0xEF && u[1] == 0xBC && u[2] == 0x8D)                   // U+FF0D fullwidth hyphen-minus
        return 3;
    return 0;
}

// Non-mutating, boundary- and case-free view for guards: bytes of a dash run at s that commandFoldDashes() could
// turn into "--" (one or two dash-like characters, at least one non-ASCII), else 0. Over-approximation: ignores the
// command-boundary and the lowercase-letter conditions, so a guard that treats it like "--" never misses a fold.
inline size_t commandDashRunLen(const char *s)
{
    size_t run = 0;
    int count = 0;
    bool anyUnicode = false;
    bool ascii = false;
    size_t n;
    while (count < 2 && (n = commandDashLen(s + run, &ascii)) > 0)
    {
        if (!ascii)
            anyUnicode = true;
        run += n;
        count++;
    }
    return anyUnicode ? run : 0;
}

// Rewrites look-alike command dashes to "--" in place. Returns the new length.
inline size_t commandFoldDashes(char *s)
{
    if (s == NULL)
        return 0;

    size_t len = strlen(s);
    size_t i = 0;
    while (i < len)
    {
        const bool boundary = (i == 0) || s[i - 1] == ' ' || s[i - 1] == '\t';
        if (!boundary)
        {
            i++;
            continue;
        }

        size_t run = 0;   // bytes in the dash run
        int count = 0;    // characters in the dash run
        bool anyUnicode = false;
        bool ascii = false;
        size_t n;
        while (count < 3 && (n = commandDashLen(s + i + run, &ascii)) > 0)
        {
            if (!ascii)
                anyUnicode = true;
            run += n;
            count++;
        }

        const char next = s[i + run];
        if (count >= 1 && count <= 2 && anyUnicode && next >= 'a' && next <= 'z')
        {
            s[i] = '-';
            s[i + 1] = '-';
            memmove(s + i + 2, s + i + run, len - (i + run) + 1);   // + 1 carries the terminator
            len -= run - 2;
            i += 2;
        }
        else
        {
            i += (run > 0) ? run : 1;
        }
    }
    return len;
}

// Whether text (behind "--") is a command name: it starts with a letter, or is one of the three sensor names.
inline bool commandNameStarts(const char *text)
{
    if ((text[0] >= 'a' && text[0] <= 'z') || (text[0] >= 'A' && text[0] <= 'Z'))
        return true;
    static const char *const sensors[] = {"680 o", "811 o", "390 o"};   // --680 on/off
    for (const char *name : sensors)
        if (strncmp(text, name, 4) == 0 && (text[4] == 'o' || text[4] == 'O'))
            return true;
    return false;
}

// CMD-SPLIT-01: a second command starts at pos: "--" and a command name, right after a blank. "my--secret" and
// "a -- b" are values and stay whole.
inline bool commandStartsAt(const char *s, size_t pos)
{
    return pos > 0 && (s[pos - 1] == ' ' || s[pos - 1] == '\t') && s[pos] == '-' && s[pos + 1] == '-' &&
           commandNameStarts(s + pos + 2);
}

// Whether a command line "--<name> <value>" would run a second command out of value.
inline bool commandValueStartsCommand(const char *value)
{
    if (value[0] == '-' && value[1] == '-' && commandNameStarts(value + 2))
        return true;
    for (size_t i = 1; value[i] != 0; i++)
        if (commandStartsAt(value, i))
            return true;
    return false;
}

#endif // COMMAND_DASH_H
