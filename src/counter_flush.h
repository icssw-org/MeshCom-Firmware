#ifndef COUNTER_FLUSH_H
#define COUNTER_FLUSH_H

#include <atomic>

// Deferred flash write of a counter. mark() may run in any task (radio receive
// path); flush() runs in the loop task only. flush() clears the mark BEFORE it
// saves and save() reads the value at write time, so a mark set during the write
// stays set and is written by the next flush(). A failed save is not repeated
// here, the next mark writes again. Load and store only, no read-modify-write.
struct CounterFlush
{
    std::atomic<bool> dirty{false};

    void mark() { dirty.store(true); }

    template <typename Save>
    bool flush(Save save)   // true = save() was called
    {
        if(!dirty.load())
            return false;
        dirty.store(false);
        save();
        return true;
    }
};

#endif
