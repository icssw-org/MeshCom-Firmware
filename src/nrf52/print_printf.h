// Print::printf() without a length limit for the nRF52 boards.
//
// The printf() of the Adafruit core formats into 256 bytes, but then writes as many bytes as the whole text would have had:
// from character 256 on, the output was whatever lay behind the buffer. This one takes memory for a long text.
#pragma once

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

// P: anything with write(const uint8_t *, size_t).
template <class P>
size_t printfAll(P &out, const char *format, va_list ap, void *(*getMem)(size_t) = malloc, void (*freeMem)(void *) = free)
{
    char buf[256];
    va_list again;
    va_copy(again, ap);
    const int len = vsnprintf(buf, sizeof buf, format, ap);
    size_t n = 0;
    if (len > 0 && (size_t)len < sizeof buf)
        n = out.write((const uint8_t *)buf, (size_t)len);
    else if (len > 0)
    {
        char *big = (char *)getMem((size_t)len + 1);
        if (big)
        {
            vsnprintf(big, (size_t)len + 1, format, again);
            n = out.write((const uint8_t *)big, (size_t)len);
            freeMem(big);
        }
        else   // no memory: the first 255 characters and a visible mark, never bytes from behind the buffer
        {
            static const char cut[] = "[cut: no memory]";
            n = out.write((const uint8_t *)buf, sizeof buf - 1);
            n += out.write((const uint8_t *)cut, sizeof cut - 1);
        }
    }
    va_end(again);
    return n;
}
