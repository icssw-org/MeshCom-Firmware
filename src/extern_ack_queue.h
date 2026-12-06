// extern_ack_queue.h -- pure ring steps of the deferred EXTUDP ack datagrams
// (EXTUDP-STATUS-01, plan 4.2, D7). Header-only, host-tested by test/test_ext_queue.
//
// Two instances live in extudp_functions.cpp, one per producer task (radio side:
// OnRxDone; loop side: the main loop), so every ring has ONE producer and ONE
// consumer (flushExternQueue()). The writer is extQueueWrite() (ext_queue_core.h,
// TLA+ extqueue.tla): check `used` first, count a drop, never overwrite a slot
// the reader may be sending. A full ring drops and counts; the caller prints
// the console line, this header stays pure.
#pragma once
#include <atomic>
#include <stdint.h>
#include <string.h>
#include "ext_queue_core.h"
#include "ack_attribution.h"   // ACK_ATTR_CALL_MAX

#define EXTERN_ACK_RING_N 4

struct ExternAckSlot
{
    std::atomic<bool> used{false};
    uint32_t msg_id = 0;
    uint8_t  status = 0;
    char     from[ACK_ATTR_CALL_MAX + 1] = {0};
    char     via[8] = {0};
};

// Producer. `from` is cut at ACK_ATTR_CALL_MAX characters (always terminated);
// NULL from / via become "". Returns false when the ring was full (counted in drops).
static inline bool externAckEnqueue(ExternAckSlot *ring, int n, int &wr, uint32_t &drops,
                                    uint32_t msg_id, uint8_t status,
                                    const char *from, const char *via)
{
    return extQueueWrite(ring, n, wr, drops, [&](ExternAckSlot *s) {
        s->msg_id = msg_id;
        s->status = status;
        size_t i = 0;
        if(from)
            for(; from[i] && i < ACK_ATTR_CALL_MAX; i++)
                s->from[i] = from[i];
        s->from[i] = '\0';
        i = 0;
        if(via)
            for(; via[i] && i < sizeof(s->via) - 1; i++)
                s->via[i] = via[i];
        s->via[i] = '\0';
    });
}

// Consumer: calls send(slot) for each queued slot in FIFO order, clears `used`
// after the send (the slot is the reader's until then). Returns the count sent.
template <typename Send>
static inline int externAckDrain(ExternAckSlot *ring, int n, int &rd, Send send)
{
    int sent = 0;
    while(ring[rd].used.load(std::memory_order_acquire))
    {
        send(ring[rd]);
        ring[rd].used.store(false, std::memory_order_release);
        rd = (rd + 1) % n;
        sent++;
        if(sent >= n)
            break;
    }
    return sent;
}
