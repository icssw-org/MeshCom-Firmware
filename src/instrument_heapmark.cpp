/**
 * TEMPORARY MEASUREMENT SCAFFOLDING (AU-33) -- see src/instrument_heapmark.h.
 * Compiles to nothing unless INSTRUMENT_ENABLED on ESP32 (built by every board env).
 *
 * No allocation from the internal heap on any path: the log storage is one PSRAM block (heap_caps_malloc with
 * MALLOC_CAP_SPIRAM, once, on the first mark; PSRAM is up before setup()), a small static array is the fallback,
 * and lines are formatted with snprintf into a stack buffer and written with Serial.write (Serial.printf would
 * malloc for output >= 64 B). Serial is MSerial here (net_console.h): its write(buf, size) also feeds the net console.
 */
#include "instrument_heapmark.h"

#if HEAPMARK_ENABLED

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include "net_console.h"

#define HM_CAPS_INT (MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)

static HmEntry s_fallback[HMARK_FALLBACK_HEAD_LEN + HMARK_FALLBACK_TAIL_LEN];
static HmLog s_log;
static bool s_logReady = false;
static uint32_t s_prevFree;
static bool s_havePrev = false;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

/** Pick the storage once: PSRAM block if there is PSRAM, else the static fallback. */
static void hmEnsureLog(void)
{
    if (s_logReady)
        return;
    void *p = heap_caps_malloc(sizeof(HmEntry) * (HMARK_HEAD_LEN + HMARK_TAIL_LEN), MALLOC_CAP_SPIRAM);
    portENTER_CRITICAL(&s_mux);
    if (!s_logReady)
    {
        if (p)
        {
            s_log = hmLogInit((HmEntry *)p, HMARK_HEAD_LEN, HMARK_TAIL_LEN);
            p = NULL;                   // now owned by the log
        }
        else
            s_log = hmLogInit(s_fallback, HMARK_FALLBACK_HEAD_LEN, HMARK_FALLBACK_TAIL_LEN);
        s_logReady = true;
    }
    portEXIT_CRITICAL(&s_mux);
    if (p)
        heap_caps_free(p);              // lost the race to another first mark
}

static void hmWriteLine(const HmEntry *e)
{
    char line[160];
    int n = hmFormat(line, sizeof(line), e);
    if (n > 0)
        Serial.write((const uint8_t *)line, (size_t)(n < (int)sizeof(line) ? n : (int)sizeof(line) - 1));
}

static void hmRecord(uint8_t kind, const char *tag, uint32_t stack, bool ok)
{
    hmEnsureLog();
    HmEntry e;
    uint32_t f = (uint32_t)heap_caps_get_free_size(HM_CAPS_INT);
    uint32_t b = (uint32_t)heap_caps_get_largest_free_block(HM_CAPS_INT);
    uint32_t m = (uint32_t)heap_caps_get_minimum_free_size(HM_CAPS_INT);
    uint32_t p = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    portENTER_CRITICAL(&s_mux);
    hmFill(&e, kind, tag, (uint32_t)millis(), f, b, m, p, s_havePrev, s_prevFree);
    e.stack = stack;
    e.ok = ok ? 1 : 0;
    s_prevFree = f;
    s_havePrev = true;
    hmLogPush(&s_log, &e);
    portEXIT_CRITICAL(&s_mux);
    hmWriteLine(&e);
}

void instrument_heapmark(const char *tag)
{
    hmRecord(HMARK_KIND_MARK, tag, 0, true);
}

void instrument_heapmark_task(const char *name, uint32_t stackBytes, bool ok)
{
    hmRecord(HMARK_KIND_TASK, name, stackBytes, ok);
}

void instrument_heapmark_dump(void)
{
    hmEnsureLog();
    uint32_t n, total, dropped;
    portENTER_CRITICAL(&s_mux);
    n = hmLogCount(&s_log);
    total = s_log.total;
    dropped = hmLogDropped(&s_log);
    portEXIT_CRITICAL(&s_mux);
    char head[96];
    int hn = snprintf(head, sizeof(head), "[HMARK];log;total;%lu;kept;%lu;dropped;%lu;head;%lu\n", (unsigned long)total,
                      (unsigned long)n, (unsigned long)dropped, (unsigned long)s_log.headCap);
    if (hn > 0)
        Serial.write((const uint8_t *)head, (size_t)(hn < (int)sizeof(head) ? hn : (int)sizeof(head) - 1));
    for (uint32_t i = 0; i < n; i++)
    {
        HmEntry e;
        portENTER_CRITICAL(&s_mux);
        e = *hmLogAt(&s_log, i);
        portEXIT_CRITICAL(&s_mux);
        hmWriteLine(&e);
        if ((i & 7) == 7)
            delay(1);   // let the USB-CDC / net console drain
    }
}

#endif
