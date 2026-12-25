/**
 * FNV-1a (32 bit), header-only, the only place the constants live.
 *
 *   start value  2166136261 (0x811C9DC5)
 *   step         h = (h ^ v) * 16777619
 *   check        "" -> 0x811C9DC5, "a" -> 0xE40C292C, "foobar" -> 0xBF9CF968
 *
 * Casts, separators and final folds stay at the call site. fnv1aAdd() takes the
 * whole 32-bit value (not one byte), the string and buffer forms feed bytes as
 * unsigned. Pure C++, no Arduino dependency, so the native test build can use it.
 * tools/tests/test_fnv1a_single_source.py fails if the constants appear in src/ elsewhere.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#define FNV1A_INIT 2166136261u

static inline uint32_t fnv1aAdd(uint32_t h, uint32_t v)
{
    return (h ^ v) * 16777619u;
}

/* nullptr leaves h unchanged. */
static inline uint32_t fnv1aStr(uint32_t h, const char *s)
{
    for (; s != nullptr && *s != '\0'; s++)
        h = fnv1aAdd(h, (uint8_t)*s);
    return h;
}

static inline uint32_t fnv1aBuf(uint32_t h, const void *p, size_t n)
{
    const uint8_t *b = (const uint8_t *)p;
    for (size_t i = 0; i < n; i++)
        h = fnv1aAdd(h, b[i]);
    return h;
}
