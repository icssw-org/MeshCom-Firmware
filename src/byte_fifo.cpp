// byte_fifo: Umsetzung. Was die Datei tut und warum, steht in byte_fifo.h.

#include "byte_fifo.h"

#include <string.h>

#if defined(NRF52_SERIES) && !defined(NATIVE_BUILD)
#include <FreeRTOS.h>
#include <task.h>
#define BF_LOCK()   taskENTER_CRITICAL()
#define BF_UNLOCK() taskEXIT_CRITICAL()
#elif defined(ARDUINO_ARCH_ESP32) && !defined(NATIVE_BUILD)
// ESP32: producers (loop task, LoRa task, web, BLE) and the AU job task (bf_detach, core 1
// prio 1 next to the loop task) share the rings. A spinlock critical section is enough: every
// section below is a few index updates and at most one memcpy of a frame (two with wrap), nothing
// inside allocates, logs, blocks or calls out.
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
static portMUX_TYPE s_bfMux = portMUX_INITIALIZER_UNLOCKED;
#define BF_LOCK()   portENTER_CRITICAL(&s_bfMux)
#define BF_UNLOCK() portEXIT_CRITICAL(&s_bfMux)
#elif defined(BF_TEST_LOCK_HOOK)
// Nur im Host-Test (env:native_byte_fifo): die Suite zaehlt mit, welche
// Funktion die Sperre nimmt.
void bf_test_lock(void);
void bf_test_unlock(void);
#define BF_LOCK()   bf_test_lock()
#define BF_UNLOCK() bf_test_unlock()
#else
#define BF_LOCK()   ((void)0)
#define BF_UNLOCK() ((void)0)
#endif

// Umbruch am Ringende: eine Kopie, hoechstens zwei memcpy.
static void bf_write_at(byte_fifo_t *f, uint16_t pos, const uint8_t *src, uint16_t n)
{
    uint16_t first = (uint16_t)(f->cap - pos);
    if (first > n)
        first = n;
    memcpy(f->buf + pos, src, first);
    if (n > first)
        memcpy(f->buf, src + first, (size_t)(n - first));
}

static void bf_read_at(const byte_fifo_t *f, uint16_t pos, uint8_t *dst, uint16_t n)
{
    uint16_t first = (uint16_t)(f->cap - pos);
    if (first > n)
        first = n;
    memcpy(dst, f->buf + pos, first);
    if (n > first)
        memcpy(dst + first, f->buf, (size_t)(n - first));
}

static inline uint16_t bf_adv(const byte_fifo_t *f, uint16_t pos, uint16_t n)
{
    uint32_t p = (uint32_t)pos + n;
    if (p >= f->cap)
        p -= f->cap;
    return (uint16_t)p;
}

static inline uint16_t bf_hdr(uint16_t len) { return len < 255 ? 1 : 2; }

// Length of the frame at pos (its length field, see BF_MAX_FRAME).
static inline uint16_t bf_len_at(const byte_fifo_t *f, uint16_t pos)
{
    const uint8_t l = f->buf[pos];
    return l < 255 ? l : (uint16_t)(255 + f->buf[bf_adv(f, pos, 1)]);
}

static inline uint16_t bf_next(const byte_fifo_t *f, uint16_t pos)
{
    const uint16_t len = bf_len_at(f, pos);
    return bf_adv(f, pos, (uint16_t)(bf_hdr(len) + len));
}

// Copies at most outmax bytes of the frame at pos, returns its full length.
static uint16_t bf_copy_at(const byte_fifo_t *f, uint16_t pos, uint8_t *out, uint16_t outmax)
{
    const uint16_t len = bf_len_at(f, pos);
    const uint16_t n = len < outmax ? len : outmax;
    if (n)
        bf_read_at(f, bf_adv(f, pos, bf_hdr(len)), out, n);
    return len;
}

void bf_reset(byte_fifo_t *f)
{
    BF_LOCK();
    f->head = f->tail = f->oldest = 0;
    f->used = f->frames = f->unread = 0;
    f->tail_gen++;
    f->evict_gen++;
    f->hint_seq = 0;   // LIVE-HAZ-01 W7: no read hint (0 = none) after reset/attach/detach
    BF_UNLOCK();
}

int bf_push2(byte_fifo_t *f, const uint8_t *a, uint16_t alen, const uint8_t *b, uint16_t blen)
{
    const uint32_t len = (uint32_t)alen + blen;
    if (len == 0 || len > BF_MAX_FRAME)
        return -1;

    int lost = 0;
    BF_LOCK();

    // cap is read under the lock: bf_detach() on another task sets it to 0 (and buf to NULL)
    // under the same lock, so a push either completes on the old storage or drops.
    const uint16_t need = (uint16_t)(bf_hdr((uint16_t)len) + len);
    if (need > f->cap)
    {
        BF_UNLOCK();
        return -1;
    }

    // Platz schaffen: aelteste Frames weg, bis need Byte frei sind.
    while ((uint16_t)(f->cap - f->used) < need)
    {
        const uint16_t l = bf_len_at(f, f->oldest);
        bool was_unread = (f->frames == f->unread);
        f->oldest = bf_next(f, f->oldest);
        f->used = (uint16_t)(f->used - (bf_hdr(l) + l));
        f->frames--;
        if (was_unread)
        {
            f->tail = f->oldest;
            f->unread--;
            f->tail_gen++;
            lost++;
        }
        f->evict_gen++;
    }

    f->buf[f->head] = (uint8_t)(len < 255 ? len : 255);
    uint16_t p = bf_adv(f, f->head, 1);
    if (len >= 255)
    {
        f->buf[p] = (uint8_t)(len - 255);
        p = bf_adv(f, p, 1);
    }
    if (alen)
    {
        bf_write_at(f, p, a, alen);
        p = bf_adv(f, p, alen);
    }
    if (blen)
        bf_write_at(f, p, b, blen);

    f->head = bf_adv(f, f->head, need);
    f->used = (uint16_t)(f->used + need);
    f->frames++;
    f->unread++;
    f->pushed++;

    BF_UNLOCK();
    return lost;
}

uint16_t bf_peek(byte_fifo_t *f, uint8_t *out, uint16_t outmax)
{
    uint16_t l = 0;
    BF_LOCK();
    if (f->cap && f->unread)
    {
        l = bf_copy_at(f, f->tail, out, outmax);
    }
    BF_UNLOCK();
    return l;
}

uint16_t bf_peek_gen(byte_fifo_t *f, uint8_t *out, uint16_t outmax, uint16_t *gen)
{
    uint16_t l = 0;
    BF_LOCK();
    if (f->cap && f->unread)
    {
        l = bf_copy_at(f, f->tail, out, outmax);
    }
    *gen = f->tail_gen;
    BF_UNLOCK();
    return l;
}

uint16_t bf_peek_gen_seq(byte_fifo_t *f, uint8_t *out, uint16_t outmax, uint16_t *gen, uint32_t *seq)
{
    uint16_t l = 0;
    BF_LOCK();
    if (f->cap && f->unread)
    {
        l = bf_copy_at(f, f->tail, out, outmax);
        *seq = f->pushed - f->unread + 1u;
    }
    *gen = f->tail_gen;
    BF_UNLOCK();
    return l;
}

uint32_t bf_seq_oldest(byte_fifo_t *f)
{
    BF_LOCK();
    uint32_t s = f->pushed - f->frames + 1u;
    BF_UNLOCK();
    return s;
}

uint32_t bf_seq_tail(byte_fifo_t *f)
{
    BF_LOCK();
    uint32_t s = f->pushed - f->unread + 1u;
    BF_UNLOCK();
    return s;
}

uint32_t bf_seq_next(byte_fifo_t *f)
{
    BF_LOCK();
    uint32_t s = f->pushed + 1u;
    BF_UNLOCK();
    return s;
}

bool bf_pop_if(byte_fifo_t *f, uint16_t gen)
{
    bool popped = false;
    BF_LOCK();
    if (f->cap && f->unread && f->tail_gen == gen)
    {
        f->tail = bf_next(f, f->tail);
        f->unread--;
        f->tail_gen++;
        popped = true;
    }
    BF_UNLOCK();
    return popped;
}

void bf_pop(byte_fifo_t *f)
{
    BF_LOCK();
    if (f->cap && f->unread)
    {
        f->tail = bf_next(f, f->tail);
        f->unread--;
        f->tail_gen++;
    }
    BF_UNLOCK();
}

void bf_iter_begin(const byte_fifo_t *f, bf_iter_t *it)
{
    // Unter Sperre: sonst kann zwischen den drei Lesezugriffen eine
    // Verdraengung liegen, und der Iterator startet mit einem pos von VOR
    // und einem gen von NACH der Verdraengung. bf_iter_next() haelt das
    // fuer gueltig, liest ein beliebiges Byte als Laenge und liefert Muell,
    // bis left aufgebraucht ist (in-bounds, aber sichtbar auf der
    // Web-Nachrichtenseite). Aus #1157 (f1c5b14f) nachgezogen.
    BF_LOCK();
    it->pos = f->oldest;
    it->left = f->cap ? f->frames : 0;
    it->gen = f->evict_gen;
    BF_UNLOCK();
}

uint16_t bf_iter_next(byte_fifo_t *f, bf_iter_t *it, uint8_t *out, uint16_t outmax)
{
    uint16_t l = 0;
    BF_LOCK();
    if (f->cap && it->left && it->gen == f->evict_gen)
    {
        l = bf_copy_at(f, it->pos, out, outmax);
        it->pos = bf_next(f, it->pos);
        it->left--;
    }
    else
    {
        it->left = 0;
    }
    BF_UNLOCK();
    return l;
}

#ifdef BF_TEST_LOCK_HOOK
uint32_t bf_test_scan_steps = 0;
#define BF_SCAN_STEP() (bf_test_scan_steps++)
#else
#define BF_SCAN_STEP() ((void)0)
#endif

// Cost: a read hint (hint_seq/hint_pos, valid for one evict_gen) remembers the frame after the one
// returned last, so AppLink resume reading seq = from..to walks O(1) per call. Without a usable hint
// (first call, seq before the hint, any eviction/reset/attach/detach: they all bump evict_gen) the walk
// starts at the oldest frame, as before. pop never moves frames, so it leaves the hint alone.
uint16_t bf_read_seq(byte_fifo_t *f, uint32_t seq, uint8_t *out, uint16_t outmax)
{
    uint16_t l = 0;
    BF_LOCK();
    uint32_t first = f->pushed - f->frames + 1u;
    uint32_t skip = seq - first; // unsigned: seq < first wraps to a huge value
    if (f->cap && f->frames && skip < f->frames)
    {
        // Same step as bf_iter_next (length field, then the frame), under the lock taken here.
        uint16_t pos = f->oldest;
        uint32_t cur = first;
        // hint_seq >= first also rules out a stale hint after the 16-bit evict_gen wrapped.
        if (f->hint_seq != 0 && f->hint_gen == f->evict_gen && f->hint_seq >= first &&
            f->hint_seq <= seq && f->hint_seq - first < f->frames)
        {
            pos = f->hint_pos;
            cur = f->hint_seq;
        }
        for (; cur != seq; cur++)
        {
            BF_SCAN_STEP();
            pos = bf_next(f, pos);
        }
        l = bf_copy_at(f, pos, out, outmax);
        f->hint_pos = bf_next(f, pos);
        f->hint_seq = seq + 1u;
        f->hint_gen = f->evict_gen;
    }
    BF_UNLOCK();
    return l;
}

uint8_t *bf_detach(byte_fifo_t *f)
{
    BF_LOCK();
    uint8_t *old = f->buf;
    f->cap = 0;
    f->buf = NULL;
    f->head = f->tail = f->oldest = 0;
    f->used = f->frames = f->unread = 0;
    f->tail_gen++;
    f->evict_gen++;
    f->hint_seq = 0;   // LIVE-HAZ-01 W7: no read hint (0 = none) after reset/attach/detach
    BF_UNLOCK();
    return old;
}

void bf_attach(byte_fifo_t *f, uint8_t *storage, uint16_t cap)
{
    BF_LOCK();
    f->head = f->tail = f->oldest = 0;
    f->used = f->frames = f->unread = 0;
    f->tail_gen++;
    f->evict_gen++;
    f->hint_seq = 0;   // LIVE-HAZ-01 W7: no read hint (0 = none) after reset/attach/detach
    f->buf = storage;
    f->cap = cap;
    BF_UNLOCK();
}

bool bf_attach_all(byte_fifo_t *const *rings, const uint16_t *caps, uint8_t n, bf_alloc_fn alloc,
                   bf_free_fn release)
{
    uint8_t *mem[BF_ATTACH_MAX] = {0};
    if (n > BF_ATTACH_MAX)
        return false;

    bool ok = true;
    for (uint8_t i = 0; i < n; i++)
    {
        if (rings[i]->cap != 0)
            continue; // already attached
        mem[i] = (uint8_t *)alloc(caps[i]);
        if (mem[i] == NULL)
        {
            ok = false;
            break;
        }
    }
    if (!ok)
    {
        for (uint8_t i = 0; i < n; i++)
            if (mem[i])
                release(mem[i]); // all or nothing
        return false;
    }
    for (uint8_t i = 0; i < n; i++)
        if (mem[i])
            bf_attach(rings[i], mem[i], caps[i]);
    return true;
}

void bf_detach_free(byte_fifo_t *const *rings, uint8_t n, bf_free_fn release)
{
    for (uint8_t i = 0; i < n; i++)
    {
        uint8_t *old = bf_detach(rings[i]);
        if (old)
            release(old); // detach ran under the ring lock: no accessor holds old any more
    }
}
