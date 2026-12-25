// au_heapmap.cpp -- AU-31: light heap map per AU step. See au_heapmap.h.
#if defined(ESP32)

#include "au_heapmap.h"

#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_timer.h>
#include <mesh_log.h>
#include <string.h>

#include "fw_update_net.h" // fwNetBuf32Held

namespace
{

void mapClass(const char *step, const char *cls, uint32_t caps)
{
    multi_heap_info_t info;
    heap_caps_get_info(&info, caps);
    mlog('D', "au.heap step=%.8s pool=%s free=%u blk=%u min=%u", step, cls, (unsigned)info.total_free_bytes,
         (unsigned)info.largest_free_block, (unsigned)info.minimum_free_bytes);
    mlog('D', "au.heap step=%.8s pool=%s ablk=%u fblk=%u", step, cls, (unsigned)info.allocated_blocks,
         (unsigned)info.free_blocks);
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
    mlog('D', "au.heap step=%.8s buf32=%u tasks=%u", step, (unsigned)fwNetBuf32Held(),
         (unsigned)uxTaskGetNumberOfTasks());
    if (!timed)
    {
        timed = true;
        mlog('D', "au.heap took_us=%u", (unsigned)(esp_timer_get_time() - t0));
    }
}

#endif // ESP32
