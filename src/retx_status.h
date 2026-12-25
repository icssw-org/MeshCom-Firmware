#ifndef _RETX_STATUS_H_
#define _RETX_STATUS_H_

// Retry ladder of the TX ring and the state it shares with lora_functions.cpp.

#include <stdint.h>

#include "pn_retry.h"   // Rm1StoppedSet

// ORIGINAL ids of own RM1 commands the RM layer stopped (see retx_status.cpp).
extern Rm1StoppedSet rm1Stopped;

// msg id of the frame in a ring slot.
uint32_t extractRingMsgId(int slot);

// Ages the parked slots, one tick per call; true when a slot was re-armed.
bool updateRetransmissionStatus(void);

// FNK-01: the QTA notice for an evicted own group text (loop_functions.cpp).
void bpNoticeEvictedText(const char *dst);

#endif // _RETX_STATUS_H_
