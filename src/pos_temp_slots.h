// TEMP-SWAP-01: which temperature goes into which position tag.
// Normally temp (main sensor) -> /T= and temp2 (DS18B20) -> /O=. With the
// swap setting on the two values trade places; tag order and length stay.
// A value of 0 still means "not sent" (decided by the caller per tag).
#pragma once

static inline void posTempSlots(bool swap, float temp, float temp2, float *t_slot, float *o_slot)
{
    *t_slot = swap ? temp2 : temp;
    *o_slot = swap ? temp : temp2;
}
