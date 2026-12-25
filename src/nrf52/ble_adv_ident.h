// BLE-IOS-RAK-01: the node name as MeshCom manufacturer data (company id "MC", then the BLE name as text).
// The phone app prefers this field; iOS fills the plain name from its cache of an earlier connection, on an nRF52
// board even with the name of the bootloader ("AdaDFU"). Same bytes as on ESP32 (s_bleManuf). No Arduino.
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define BLE_ADV_MAX 31      // bytes in an advertising packet or a scan response
#define BLE_ADV_AD_HEAD 2   // length and type in front of every field

// Fills out[] and returns the byte count for addManufacturerData(). 0 = the scan response has to carry the plain name:
// the name is empty, or it does not fit completely behind the `advUsed` bytes already in the advertising packet.
static inline uint8_t bleAdvIdent(const char *name, size_t advUsed, uint8_t out[BLE_ADV_MAX - BLE_ADV_AD_HEAD])
{
    const size_t n = strlen(name);
    if(n == 0 || advUsed + BLE_ADV_AD_HEAD + n > BLE_ADV_MAX || 2 + n > BLE_ADV_MAX - BLE_ADV_AD_HEAD)
        return 0;
    out[0] = 'M';
    out[1] = 'C';
    memcpy(out + 2, name, n);
    return (uint8_t)(2 + n);
}
