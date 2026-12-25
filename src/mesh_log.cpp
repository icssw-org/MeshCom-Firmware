// LOG-FORMAT-01: number, lock and output of the structured log. Formatter: mesh_log_format.h.
//
// Lock: an atomic flag, waited for by sleeping one tick at a time for at most
// 100 ms, not at all while the scheduler is stopped. A waiter therefore never
// deadlocks (holder in a lower priority task runs, recursion times out); the
// line is then lost, its number is taken, so the reader sees the gap.

#include <Arduino.h>
#include <atomic>

#include "mesh_log.h"
#include "mesh_log_format.h"
#include "mesh_log_out.h"

#if defined(ESP32)
#include <esp_timer.h>
#include "net_console.h"    // Serial -> MSerial: USB/UART and the 2323 console
#else
#include <Adafruit_TinyUSB.h>   // CFG_TUD_CDC_TX_BUFSIZE
#include <FreeRTOS.h>
#include <task.h>
#include "printfdeb_functions.h"   // g_cdcTxDropped
#endif

static std::atomic_flag s_busy = ATOMIC_FLAG_INIT;
static std::atomic<uint32_t> s_number{0};
static char s_line[MLOG_LINE_MAX];  // owned by the holder of s_busy

static uint64_t uptimeMs(void)
{
#if defined(ESP32)
    return (uint64_t)esp_timer_get_time() / 1000ULL;
#else
    // tick count and overflow count, read together by FreeRTOS
    TimeOut_t t;
    vTaskSetTimeOutState(&t);
    return mlogTicksToMs((uint32_t)t.xOverflowCount, (uint32_t)t.xTimeOnEntering, configTICK_RATE_HZ);
#endif
}

#if defined(NRF52_SERIES)
struct CdcPort
{
    bool connected() { return (bool)Serial; }
    size_t room() { return (size_t)Serial.availableForWrite(); }
    void write(const uint8_t *p, size_t n) { Serial.write(p, n); }
    uint32_t ms() { return millis(); }
    void pause() { yield(); }
};

// A dead bulk endpoint must not block (N-21, see cdcReady()): mesh_log_out.h.
static void writeLine(const char *line, size_t len, bool canWait)
{
    static MlogCdc state;
    CdcPort port;
    if(g_consoleLineOpen)
    {
        g_consoleLineOpen = false;
        state.torn = true;
    }
    g_cdcTxDropped += (unsigned long)mlogWriteCdc(state, port, (const uint8_t *)line, len, canWait, CFG_TUD_CDC_TX_BUFSIZE);
}
#else
// Serial may take only a part (HWCDC with timeout 0, console socket): mesh_log_out.h.
static void writeLine(const char *line, size_t len, bool)
{
#if !defined(DISABLE_NET_CONSOLE)
    netConsoleWriteLine((const uint8_t *)line, len);   // per output
#else
    static bool mid = false;
    mlogWriteLine(mid, [](const uint8_t *p, size_t n) { return Serial.write(p, n); }, (const uint8_t *)line, len);
#endif
}
#endif

void mlog(char level, const char *fmt, ...)
{
    const bool canWait = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
    for(TickType_t waited = 0; s_busy.test_and_set(std::memory_order_acquire); waited++)
    {
        if(!canWait || waited >= pdMS_TO_TICKS(100))
        {
            s_number.fetch_add(1);
            return;
        }
        vTaskDelay(1);
    }

    va_list ap;
    va_start(ap, fmt);
    const size_t len = mlogFormatLine(s_line, sizeof(s_line), uptimeMs(),
                                      (uint16_t)s_number.fetch_add(1), level, fmt, ap);
    va_end(ap);
    writeLine(s_line, len, canWait);

    s_busy.clear(std::memory_order_release);
}

void mlogSysClock(int year, int month, int day, int hour, int minute, int second, const char *src)
{
    mlog('I', "sys.clock time=%04d-%02d-%02dT%02d:%02d:%02d src=%s", year, month, day, hour, minute, second, src);
}
