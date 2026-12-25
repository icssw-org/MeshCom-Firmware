// pin_hash.h -- SHA-256 of a BLE/phone PIN as zero-padded 6-digit decimal text.
// The phone sends the hash of the same bytes; test/test_pin_hash pins them.
// Pure C++, no Arduino; sha256() lives in hmac_sha256.cpp.
#ifndef _PIN_HASH_H_
#define _PIN_HASH_H_

#include <stdint.h>
#include <stdio.h>

#include "hmac_sha256.h"

static inline void pinHashSha256(uint32_t pin_code, uint8_t out_hash[32])
{
    char pin_str[8] = {0};
    snprintf(pin_str, sizeof(pin_str), "%06u", (unsigned)pin_code);
    sha256(reinterpret_cast<const uint8_t *>(pin_str), 6, out_hash);
}

#endif
