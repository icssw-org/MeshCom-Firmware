// Per-cycle buffers of the APRS-IS weather upload (src/aprs_is_client.cpp).
// Held only while one upload cycle runs: allocated in aprsIsStartCycle(), wiped and freed in aprsIsReset()
// and on the early returns of aprsIsStartCycle().
// Nodes that never upload keep no static RAM for them. Host-testable: alloc/free are injectable.
#ifndef APRS_IS_BUF_H
#define APRS_IS_BUF_H

#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#include "hmac_sha256.h"   // hmac_sha256_detail::wipe: the volatile wipe (a memset before free is a dead store)

struct AprsIsBuf
{
    char line[200];    // "CALL>APRS,TCPIP*:!...\r\n"
    char login[96];    // contains the passcode: wiped after sending, never logged
    char rx[160];
    size_t rx_len;
};

typedef void *(*AprsIsAllocFn)(size_t);
typedef void (*AprsIsFreeFn)(void *);

// Allocates a zeroed block into *slot. false = no memory (*slot stays NULL). A block already held is kept.
static inline bool aprsIsBufAlloc(AprsIsBuf **slot, AprsIsAllocFn alloc = malloc)
{
    if(*slot != NULL)
        return true;
    AprsIsBuf *b = (AprsIsBuf *)alloc(sizeof(AprsIsBuf));
    if(b == NULL)
        return false;
    memset(b, 0, sizeof(*b));
    *slot = b;
    return true;
}

// Wipes every byte (volatile), frees, sets *slot to NULL. Harmless when *slot is already NULL.
static inline void aprsIsBufRelease(AprsIsBuf **slot, AprsIsFreeFn release = free)
{
    if(*slot == NULL)
        return;
    hmac_sha256_detail::wipe(*slot, sizeof(AprsIsBuf));
    release(*slot);
    *slot = NULL;
}

#endif
