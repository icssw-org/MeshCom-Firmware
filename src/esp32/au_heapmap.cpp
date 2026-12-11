// au_heapmap.cpp -- AU-31: light heap map per AU step. See au_heapmap.h.
#if defined(ESP32)

#include "au_heapmap.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <string.h>

#include "fw_update_net.h" // auLog, fwNetBuf32Held

namespace
{

// Worst case of every line with a step name capped at 8 characters and every number at its 32-bit maximum
// (10 digits): 60 bytes with the "\n", i.e. under the 64 B at which Print::printf mallocs. Real values are 6 digits
// (heap) or 7 digits (PSRAM), 48 bytes at most.
constexpr size_t kWorstFreeLine = sizeof("[AU];hm;12345678;int;f;4294967295;b;4294967295;m;4294967295\n") - 1;
constexpr size_t kWorstBlkLine = sizeof("[AU];hm;12345678;int;ub;4294967295;fb;4294967295\n") - 1;
constexpr size_t kWorstBufLine = sizeof("[AU];hm;12345678;buf32;4294967295;tasks;4294967295\n") - 1;
static_assert(kWorstFreeLine < 64, "heap map line must stay under 64 bytes");
static_assert(kWorstBlkLine < 64, "heap map line must stay under 64 bytes");
static_assert(kWorstBufLine < 64, "heap map line must stay under 64 bytes");

void mapClass(const char *step, const char *cls, uint32_t caps)
{
    multi_heap_info_t info;
    heap_caps_get_info(&info, caps);
    auLog("[AU];hm;%.8s;%s;f;%u;b;%u;m;%u\n", step, cls, (unsigned)info.total_free_bytes,
          (unsigned)info.largest_free_block, (unsigned)info.minimum_free_bytes);
    auLog("[AU];hm;%.8s;%s;ub;%u;fb;%u\n", step, cls, (unsigned)info.allocated_blocks, (unsigned)info.free_blocks);
}

} // namespace

void auHeapMap(const char *step)
{
    static bool timed = false;
    const int64_t t0 = timed ? 0 : esp_timer_get_time();
    mapClass(step, "i8", MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    mapClass(step, "dma", MALLOC_CAP_DMA);
    mapClass(step, "int", MALLOC_CAP_INTERNAL);
    if (psramFound())
        mapClass(step, "ps", MALLOC_CAP_SPIRAM);
    auLog("[AU];hm;%.8s;buf32;%u;tasks;%u\n", step, (unsigned)fwNetBuf32Held(), (unsigned)uxTaskGetNumberOfTasks());
    if (!timed)
    {
        timed = true;
        auLog("[AU];hm;us;%u\n", (unsigned)(esp_timer_get_time() - t0));
    }
}

#endif // ESP32
