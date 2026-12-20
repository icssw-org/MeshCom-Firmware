// takes the place of Print::printf() of the Adafruit core in the whole image.
// Linker flag -Wl,--wrap=_ZN5Print6printfEPKcz in [nrf52_base]; why: print_printf.h.
#include <Arduino.h>

#include "print_printf.h"

extern "C" size_t __wrap__ZN5Print6printfEPKcz(Print *self, const char *format, ...)
{
    va_list ap;
    va_start(ap, format);
    const size_t n = printfAll(*self, format, ap);
    va_end(ap);
    return n;
}
