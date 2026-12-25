// Network time in both directions: the one way to take a received time, and the time of a live source.
#pragma once

#include <stdint.h>

// loop_functions.cpp. UTC fields as received. Rank gate, forward-only filter and quorum as for {CET}; true when the clock was set.
bool cetApplyReceived(uint16_t Year, uint16_t Month, uint16_t Day, uint16_t Hour, uint16_t Minute, uint16_t Second, const char *src);

// lora_functions.cpp. rank: TR_NTP or TR_GPS (time_rank.h), from the live flags. False: the source delivered no time just now.
bool liveUtcMs(int rank, uint64_t *now_ms);
