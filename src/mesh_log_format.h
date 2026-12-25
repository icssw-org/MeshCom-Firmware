#pragma once

// LOG-FORMAT-01: pure formatter of one "~1 <uptime> <number> <level> <text>\n" line.
// No Arduino include: tested natively.
// Contract: docs/log-format.md.
//
// The format string is trusted and literal; every %s/%c argument may be remote input.
//  * outside quotes: blanks, control characters and a leading '"' become '_'
//  * inside name="...": \" \\ and \xNN for control characters and U+2028/U+2029;
//    what follows "{MCP}" or "{mcp}" (remote switch message, any case) is masked,
//    so a message text goes into one single "%s" (mesh_log.h)
//  * conversions: %d %i %u %x %X (with 0 and width, hh h l ll z), %c, %s, %.*s, %f, %%

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MLOG_LINE_MAX 600   // bytes of one line, '\n' included

// 64 bit milliseconds from a tick counter and its number of overflows.
static inline uint64_t mlogTicksToMs(uint32_t overflows, uint32_t ticks, uint32_t tick_hz)
{
    return ((((uint64_t)overflows) << 32) | ticks) * 1000ULL / tick_hz;
}

struct MlogBuf
{
    char *p;
    size_t cap;
    size_t len;
    size_t mark;    // in quotes: longest prefix that still has room for ..."\n
    size_t pair;    // outside quotes: where the current " name=value" starts
    bool quoted;
    bool done;      // line is full, nothing more is added
};

// One indivisible unit: a character, an escape or a number.
static inline void mlogPut(MlogBuf &b, const char *s, size_t n)
{
    if(b.done)
        return;
    if(b.quoted)
    {
        if(b.len + n + 2 > b.cap)       // no room for this and "\n
        {
            b.len = b.mark;
            memcpy(b.p + b.len, "...", 3);
            b.len += 3;
            b.done = true;
            return;
        }
        memcpy(b.p + b.len, s, n);
        b.len += n;
        if(b.len + 5 <= b.cap)
            b.mark = b.len;
    }
    else
    {
        if(b.len + n + 1 > b.cap)       // lists and hex are never cut: drop the whole value
        {
            b.len = b.pair;
            b.done = true;
            return;
        }
        if(*s == ' ')
            b.pair = b.len;
        memcpy(b.p + b.len, s, n);
        b.len += n;
    }
}

// Digits of v, at least `width` characters.
static inline void mlogNumber(MlogBuf &b, uint64_t v, bool neg, unsigned base, bool upper,
                              int width, bool zero, bool left)
{
    char tmp[40];
    int at = sizeof(tmp);
    do
    {
        const unsigned d = (unsigned)(v % base);
        tmp[--at] = (char)(d < 10 ? '0' + d : (upper ? 'A' : 'a') + d - 10);
        v /= base;
    } while(v != 0);
    int n = (int)sizeof(tmp) - at + (neg ? 1 : 0);
    if(width > 20)
        width = 20;
    if(zero && !left)
        for(; n < width; n++)
            tmp[--at] = '0';
    if(neg)
        tmp[--at] = '-';
    if(!zero && !left)
        for(; n < width; n++)
            tmp[--at] = ' ';
    mlogPut(b, tmp + at, sizeof(tmp) - at);
    if(left)
        for(; n < width; n++)
            mlogPut(b, " ", 1);
}

// %.<prec>f without printf: no heap, little stack.
static inline void mlogFloat(MlogBuf &b, double v, int prec)
{
    if(v != v)
    {
        mlogPut(b, "nan", 3);
        return;
    }
    const bool neg = v < 0;
    if(neg)
        v = -v;
    if(v > 1e12)
    {
        mlogPut(b, neg ? "-inf" : "inf", neg ? 4 : 3);
        return;
    }
    if(prec < 0 || prec > 6)
        prec = 6;
    uint32_t scale = 1;
    for(int i = 0; i < prec; i++)
        scale *= 10;
    const uint64_t s = (uint64_t)(v * scale + 0.5);
    mlogNumber(b, s / scale, neg && s != 0, 10, false, 0, false, false);
    if(prec > 0)
    {
        mlogPut(b, ".", 1);
        mlogNumber(b, s % scale, false, 10, false, prec, true, false);
    }
}

// Length of the UTF-8 character at s, 1 for anything that is not a complete one.
static inline size_t mlogUtf8Len(const unsigned char *s, size_t left)
{
    size_t n = s[0] >= 0xF0 && s[0] <= 0xF4 ? 4 : s[0] >= 0xE0 && s[0] < 0xF0 ? 3 : s[0] >= 0xC2 && s[0] < 0xE0 ? 2 : 1;
    if(n > left)
        return 1;
    for(size_t i = 1; i < n; i++)
        if((s[i] & 0xC0) != 0x80)
            return 1;
    return n;
}

// Bytes of the control character or line separator at s, 0 if it is none.
static inline size_t mlogControlLen(const unsigned char *s, size_t left)
{
    if(s[0] < 0x20 || s[0] == 0x7F)
        return 1;
    if(left >= 2 && s[0] == 0xC2 && s[1] >= 0x80 && s[1] <= 0x9F)
        return 2;
    if(left >= 3 && s[0] == 0xE2 && s[1] == 0x80 && (s[2] == 0xA8 || s[2] == 0xA9))
        return 3;
    return 0;
}

// "{MCP}", any case: the text of a remote switch message follows.
static inline bool mlogIsRemoteSwitch(const unsigned char *s, size_t left)
{
    return left >= 5 && s[0] == '{' && (s[1] | 0x20) == 'm' && (s[2] | 0x20) == 'c' && (s[3] | 0x20) == 'p' && s[4] == '}';
}

static inline void mlogArg(MlogBuf &b, const char *text, size_t left)
{
    static const char hex[] = "0123456789abcdef";
    const unsigned char *s = (const unsigned char *)text;
    while(left > 0 && !b.done)
    {
        if(mlogIsRemoteSwitch(s, left))
        {
            mlogPut(b, "{MCP}***", 8);
            return;
        }
        const size_t ctl = mlogControlLen(s, left);
        size_t n = ctl ? ctl : mlogUtf8Len(s, left);
        if(!b.quoted)
        {
            if(ctl || *s == ' ' || (*s == '"' && b.len > 0 && b.p[b.len - 1] == '='))
                mlogPut(b, "_", 1);
            else
                mlogPut(b, (const char *)s, n);
        }
        else if(ctl)
        {
            char esc[12];
            for(size_t i = 0; i < ctl; i++)
            {
                esc[4 * i] = '\\';
                esc[4 * i + 1] = 'x';
                esc[4 * i + 2] = hex[s[i] >> 4];
                esc[4 * i + 3] = hex[s[i] & 0x0F];
            }
            mlogPut(b, esc, 4 * ctl);
        }
        else if(*s == '"' || *s == '\\')
        {
            const char esc[2] = {'\\', (char)*s};
            mlogPut(b, esc, 2);
        }
        else
            mlogPut(b, (const char *)s, n);
        s += n;
        left -= n;
    }
}

static inline void mlogBody(MlogBuf &b, const char *fmt, va_list ap)
{
    for(const char *f = fmt; *f != 0 && !b.done; f++)
    {
        if(*f == '"' && b.quoted)
        {
            b.quoted = false;               // mlogPut() kept room for it
            b.p[b.len++] = '"';
            continue;
        }
        if(*f == '"' && b.len > 0 && b.p[b.len - 1] == '=')
        {
            if(b.len + 6 > b.cap)           // no room for "..."\n
            {
                b.len = b.pair;
                b.done = true;
                return;
            }
            b.p[b.len++] = '"';
            b.quoted = true;
            b.mark = b.len;
            continue;
        }
        if(*f != '%' || f[1] == '%')
        {
            mlogPut(b, f, 1);
            if(*f == '%')
                f++;
            continue;
        }

        bool zero = false, left = false;
        for(f++; *f == '0' || *f == '-' || *f == '+' || *f == ' ' || *f == '#'; f++)
        {
            zero = zero || *f == '0';
            left = left || *f == '-';
        }
        int width = 0, prec = -1;
        if(*f == '*')
        {
            width = va_arg(ap, int);
            f++;
        }
        for(; *f >= '0' && *f <= '9'; f++)
            width = width * 10 + (*f - '0');
        if(*f == '.')
        {
            f++;
            prec = 0;
            if(*f == '*')
            {
                prec = va_arg(ap, int);
                f++;
            }
            for(; *f >= '0' && *f <= '9'; f++)
                prec = prec * 10 + (*f - '0');
        }
        int longs = 0, shorts = 0;
        bool size = false;
        for(; *f == 'l' || *f == 'h' || *f == 'z'; f++)
        {
            longs += *f == 'l';
            shorts += *f == 'h';
            size = size || *f == 'z';
        }

        switch(*f)
        {
        case 'd':
        case 'i':
        {
            long long v = longs >= 2 ? va_arg(ap, long long)
                          : longs == 1 ? va_arg(ap, long)
                          : size ? (long long)va_arg(ap, ptrdiff_t)
                          : va_arg(ap, int);
            if(shorts)      // the argument arrives as int: cut it back to what was passed
                v = shorts >= 2 ? (long long)(signed char)v : (long long)(short)v;
            mlogNumber(b, v < 0 ? 0ULL - (unsigned long long)v : (unsigned long long)v, v < 0,
                       10, false, width, zero, left);
            break;
        }
        case 'u':
        case 'x':
        case 'X':
        {
            unsigned long long v = longs >= 2 ? va_arg(ap, unsigned long long)
                                   : longs == 1 ? va_arg(ap, unsigned long)
                                   : size ? va_arg(ap, size_t)
                                   : va_arg(ap, unsigned int);
            if(shorts)      // a negative char printed with %hhX has two digits
                v = shorts >= 2 ? (unsigned long long)(unsigned char)v : (unsigned long long)(unsigned short)v;
            mlogNumber(b, v, false, *f == 'u' ? 10 : 16, *f == 'X', width, zero, left);
            break;
        }
        case 'c':
        {
            const char c[2] = {(char)va_arg(ap, int), 0};
            if(c[0] == 0 || (unsigned char)c[0] >= 0x80)
                mlogPut(b, "_", 1);
            else
                mlogArg(b, c, 1);
            break;
        }
        case 's':
        {
            const char *s = va_arg(ap, const char *);
            if(s == NULL)
                break;
            size_t n = 0;
            while((prec < 0 || n < (size_t)prec) && s[n] != 0)
                n++;
            mlogArg(b, s, n);
            break;
        }
        case 'f':
            mlogFloat(b, va_arg(ap, double), prec);
            break;
        default:        // unknown conversion: the arguments cannot be followed
            mlogPut(b, "?", 1);
            return;
        }
    }
}

// Writes the whole line to out (cap >= 64) and returns its length. No NUL.
static inline size_t mlogFormatLine(char *out, size_t cap, uint64_t up_ms, uint16_t number,
                                    char level, const char *fmt, va_list ap)
{
    MlogBuf b = {out, cap, 0, 0, 0, false, false};
    mlogPut(b, "~", 1);
    mlogPut(b, "1", 1);
    mlogPut(b, " ", 1);
    mlogNumber(b, up_ms / 1000, false, 10, false, 0, false, false);
    mlogPut(b, ".", 1);
    mlogNumber(b, up_ms % 1000, false, 10, false, 3, true, false);
    mlogPut(b, " ", 1);
    mlogNumber(b, number, false, 10, false, 0, false, false);
    mlogPut(b, " ", 1);
    mlogPut(b, &level, 1);
    mlogPut(b, " ", 1);
    mlogBody(b, fmt, ap);
    if(b.quoted)
        b.p[b.len++] = '"';
    b.p[b.len++] = '\n';
    return b.len;
}
