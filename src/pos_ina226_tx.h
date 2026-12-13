// pos_ina226_tx.h -- which tag family PositionToAPRS() puts into the position frame.
// Pure (no globals, no Arduino), host-tested by test/test_pos_ina226_tx.
//
// EXTUDP-STATUS-01 (S5, D1): the switch "transmit INA226" (node_inatx).
//   parmSet            a set --parm switches every automatic tag off: NONE (wins over the rest)
//   ina226On && tx     /V=5 /A /B /U /I: today's INA226 frame
//   parmSet && parmKeep  POS-PARM-01 (node_posparmk): BASE = /B /A /N only, no weather and no INA226 tags
//   everything else    the weather tags (also INA226 on with tx off: INA226 stays local)
#pragma once

enum PosTagSet { POS_TAGS_NONE, POS_TAGS_INA226, POS_TAGS_WEATHER, POS_TAGS_BASE };

static inline PosTagSet posTagSet(bool parmSet, bool ina226On, bool ina226Tx, bool parmKeep = false)
{
    if(parmSet)
        return parmKeep ? POS_TAGS_BASE : POS_TAGS_NONE;
    if(ina226On && ina226Tx)
        return POS_TAGS_INA226;
    return POS_TAGS_WEATHER;
}
