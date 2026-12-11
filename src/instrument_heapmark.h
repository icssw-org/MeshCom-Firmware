/**
 * TEMPORARY MEASUREMENT SCAFFOLDING (AU-33) -- not intended for upstream.
 *
 * Granular internal-heap marks for INSTRUMENT builds on ESP32: one line per boot step / task creation,
 * plus a log that keeps the marks for replay: the first HMARK_HEAD_LEN are frozen (early boot, before Serial or the
 * net console exist), later ones roll through a HMARK_TAIL_LEN tail. Storage is PSRAM (allocated on the first mark),
 * with a small internal static log as fallback.
 *
 *   [HMARK];<tag>;ms;<ms>;if;<internal free>;d;<delta vs previous mark>;ib;<largest internal block>;im;<internal min ever>;pf;<psram free>
 *   [HMARK];task;<name>;stack;<bytes>;ok;<0|1>;if;<internal free>;d;<delta>
 *
 * Console: --heapmarks replays the log and prints a fresh "now" mark. Without INSTRUMENT_ENABLED (or off ESP32)
 * every call is an empty inline no-op and no RAM is used. The pure part (log, delta, formatting) has no
 * Arduino dependency and is covered by the native suite test_heapmark.
 */
#pragma once

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "instrument.h"

#if INSTRUMENT_ENABLED && defined(ESP32)
  #define HEAPMARK_ENABLED 1
#else
  #define HEAPMARK_ENABLED 0
#endif

/* ---- pure part (always compiled, host testable) ---- */

#define HMARK_TAG_LEN   24      /* incl. NUL; longer tags are cut */
#define HMARK_HEAD_LEN  80      /* PSRAM log: first marks, never overwritten (a T-Deck boot makes ~60) */
#define HMARK_TAIL_LEN  32      /* PSRAM log: rolling newest marks after the head is full */
#define HMARK_FALLBACK_HEAD_LEN 16   /* internal static log used when no PSRAM storage is available */
#define HMARK_FALLBACK_TAIL_LEN 8

enum { HMARK_KIND_MARK = 0, HMARK_KIND_TASK = 1 };

struct HmEntry
{
    uint32_t ms;
    uint32_t iFree;
    uint32_t iBlk;
    uint32_t iMin;
    uint32_t pFree;
    uint32_t stack;             /* task entries: stack bytes */
    int32_t  delta;             /* iFree minus the previous mark's iFree (0 for the first) */
    uint8_t  kind;
    uint8_t  ok;                /* task entries: xTaskCreate result */
    char     tag[HMARK_TAG_LEN];
};

/** Copy `src` into a tag buffer of `n` bytes, always NUL terminated; NULL becomes "". */
static inline void hmCopyTag(char *dst, size_t n, const char *src)
{
    if (n == 0)
        return;
    size_t i = 0;
    if (src)
        for (; i + 1 < n && src[i]; i++)
            dst[i] = src[i];
    dst[i] = '\0';
}

/** Signed difference of two unsigned free counters (no wrap surprises). */
static inline int32_t hmDelta(uint32_t cur, uint32_t prev)
{
    return (int32_t)((int64_t)cur - (int64_t)prev);
}

/**
 * Frozen head + rolling tail over caller-provided storage of headCap + tailCap entries. The first headCap marks are
 * never overwritten (the early boot marks are the ones that matter); later marks roll through the newest tailCap.
 * `total` counts every push. e == NULL (no storage) counts pushes and keeps nothing.
 */
struct HmLog
{
    HmEntry *e;
    uint32_t headCap;
    uint32_t tailCap;
    uint32_t total;
};

static inline HmLog hmLogInit(HmEntry *storage, uint32_t headCap, uint32_t tailCap)
{
    HmLog l;
    l.e = storage;
    l.headCap = headCap;
    l.tailCap = tailCap;
    l.total = 0;
    return l;
}

static inline void hmLogPush(HmLog *l, const HmEntry *src)
{
    if (l->e)
    {
        if (l->total < l->headCap)
            l->e[l->total] = *src;
        else if (l->tailCap)
            l->e[l->headCap + (l->total - l->headCap) % l->tailCap] = *src;
    }
    l->total++;
}

static inline uint32_t hmLogCount(const HmLog *l)
{
    if (!l->e)
        return 0;
    uint32_t cap = l->headCap + l->tailCap;
    return l->total < cap ? l->total : cap;
}

/** Marks pushed but no longer kept (overwritten in the tail). */
static inline uint32_t hmLogDropped(const HmLog *l)
{
    return l->e ? l->total - hmLogCount(l) : 0;
}

/** i-th kept entry in push order, head first, then the tail oldest first (0 .. hmLogCount-1). */
static inline const HmEntry *hmLogAt(const HmLog *l, uint32_t i)
{
    if (i < l->headCap)
        return &l->e[i];
    uint32_t tailKept = hmLogCount(l) - l->headCap;
    uint32_t seq = l->total - tailKept + (i - l->headCap);     /* push number of that entry */
    return &l->e[l->headCap + (seq - l->headCap) % l->tailCap];
}

/** Fill the free-counter part of an entry and its delta against `prevFree` (valid only if havePrev). */
static inline void hmFill(HmEntry *e, uint8_t kind, const char *tag, uint32_t ms, uint32_t iFree, uint32_t iBlk,
                          uint32_t iMin, uint32_t pFree, bool havePrev, uint32_t prevFree)
{
    memset(e, 0, sizeof(*e));
    e->kind = kind;
    e->ms = ms;
    e->iFree = iFree;
    e->iBlk = iBlk;
    e->iMin = iMin;
    e->pFree = pFree;
    e->delta = havePrev ? hmDelta(iFree, prevFree) : 0;
    hmCopyTag(e->tag, sizeof(e->tag), tag);
}

/** One output line (with trailing newline) for an entry; returns snprintf's length. */
static inline int hmFormat(char *buf, size_t n, const HmEntry *e)
{
    if (e->kind == HMARK_KIND_TASK)
        return snprintf(buf, n, "[HMARK];task;%s;stack;%lu;ok;%u;if;%lu;d;%ld\n", e->tag, (unsigned long)e->stack,
                        (unsigned)(e->ok ? 1 : 0), (unsigned long)e->iFree, (long)e->delta);
    return snprintf(buf, n, "[HMARK];%s;ms;%lu;if;%lu;d;%ld;ib;%lu;im;%lu;pf;%lu\n", e->tag, (unsigned long)e->ms,
                    (unsigned long)e->iFree, (long)e->delta, (unsigned long)e->iBlk, (unsigned long)e->iMin,
                    (unsigned long)e->pFree);
}

/* ---- target part ---- */

#if HEAPMARK_ENABLED
/** Record + print one mark. Safe before Serial.begin (the log keeps it). Allocates nothing from the internal heap
 *  (the log lives in PSRAM, allocated once on the first mark; a small static log is the fallback). */
void instrument_heapmark(const char *tag);
/** Call right after a firmware xTaskCreate*: name, stack in bytes, creation succeeded. */
void instrument_heapmark_task(const char *name, uint32_t stackBytes, bool ok);
/** Replay every kept mark (push order); notes how many middle marks the rolling tail dropped. */
void instrument_heapmark_dump(void);
#else
static inline void instrument_heapmark(const char *) {}
static inline void instrument_heapmark_task(const char *, uint32_t, bool) {}
static inline void instrument_heapmark_dump(void) {}
#endif
