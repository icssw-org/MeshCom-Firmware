// au_heapmap.h -- AU-31: light heap map per AU step (release builds, no RAM cost, no heap allocation).
#pragma once

// Prints, per heap class (i8, dma, int, ps when PSRAM is found), two marker lines plus one buf32/tasks line:
//   [AU];hm;<step>;<cls>;f;<free>;b;<largest>;m;<min>
//   [AU];hm;<step>;<cls>;ub;<allocated_blocks>;fb;<free_blocks>
//   [AU];hm;<step>;buf32;<held>;tasks;<n>
// and once the duration of the first map: [AU];hm;us;<micros>. Every line is under 64 bytes.
// ESP32 only; empty on other targets.
#if defined(ESP32)
void auHeapMap(const char *step);
#else
inline void auHeapMap(const char *) {}
#endif
