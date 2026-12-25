// SL-00 -- the parts of `--setlog on` that build natively, see setlog_lines.h.

#include "setlog_lines.h"

#include <mesh_log.h>

// SL-05: ring.stat kind=stat, the 5 minute line under --setlog on.
void logStatLine(const struct setlogStatFields &f)
{
    mlog('D', "ring.stat kind=stat util=%u rx_ms=%lu tx_ms=%lu newid=%lu dup=%lu err=%lu txn=%lu txfail=%lu "
              "ringmax=%u ringsize=%u d1=%u d2=%u d3=%u d4=%u d5=%u mh=%u heap=%lu trickle_s=%lu consistent=%u "
              "fw=%u fwsub=%c layout=%lu up_s=%lu onrx_n=%lu onrx_avg_ms=%lu onrx_p95_ms=%lu onrx_p99_ms=%lu "
              "onrx_max_ms=%lu onrx_warn=%lu",
         (unsigned)f.util_pct,
         (unsigned long)f.rx_ms, (unsigned long)f.tx_ms,
         (unsigned long)f.newid, (unsigned long)f.dup,
         (unsigned long)f.err, (unsigned long)f.txn,
         (unsigned long)f.txfail,
         (unsigned)f.ringmax, (unsigned)f.ring_size,
         (unsigned)f.drop[0], (unsigned)f.drop[1], (unsigned)f.drop[2], (unsigned)f.drop[3], (unsigned)f.drop[4],
         (unsigned)f.mh, (unsigned long)f.heap,
         (unsigned long)f.trk_interval_s, (unsigned)f.trk_consistent,
         (unsigned)f.fw_major, f.fw_sub,
         (unsigned long)f.flash, (unsigned long)f.up_s,
         (unsigned long)f.onrx_n, (unsigned long)f.onrx_avg_ms,
         (unsigned long)f.onrx_p95_ms, (unsigned long)f.onrx_p99_ms,
         (unsigned long)f.onrx_max_ms, (unsigned long)f.onrx_warn);
}

// WQ-01 (2026-09-05): queue panel on the rxlog web page.
//
// window_min = round(ring_size * interval_s / (newid * 60)); siehe
// setlog_lines.h fuer die Herleitung. 64-bit Zwischenwerte vermeiden einen
// Ueberlauf bei ring_size * interval_s; das Runden auf die naechste Minute
// geschieht per Halbaddition vor der Ganzzahldivision.
uint32_t setlogDedupWindowMin(uint32_t newid, uint32_t interval_s, uint32_t ring_size)
{
    if(newid == 0 || interval_s == 0)
        return 0;

    uint64_t numerator = (uint64_t)ring_size * (uint64_t)interval_s;
    uint64_t denominator = (uint64_t)newid * 60ULL;

    return (uint32_t)((numerator + denominator / 2) / denominator);
}
