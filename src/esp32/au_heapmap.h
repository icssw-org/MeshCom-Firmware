// au_heapmap.h -- AU-31: light heap map per AU step (release builds, no RAM cost, no heap allocation).
#pragma once

// Logs, per heap class (i8, dma, int, ps when PSRAM is found), two au.heap lines plus one for buf32 and the tasks:
//   au.heap step=<step> pool=<cls> free=<free> blk=<largest> min=<min>
//   au.heap step=<step> pool=<cls> ablk=<allocated_blocks> fblk=<free_blocks>
//   au.heap step=<step> buf32=<held> tasks=<n>
// and once the duration of the first map: au.heap took_us=<micros>.
// ESP32 only; empty on other targets.
#if defined(ESP32)
void auHeapMap(const char *step);
#else
inline void auHeapMap(const char *) {}
#endif
