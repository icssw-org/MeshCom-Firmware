#ifndef _SETLOG_LINES_H_
#define _SETLOG_LINES_H_

// SL-00 -- what `--setlog on` needs and builds natively: the STAT fields and the
// ring.stat line (LOG-FORMAT-01), the dedup window and the ringSource[] codes.
// No Arduino dependency: env:native compiles setlog_lines.cpp.

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

//////////////////////////////////////////////////////////////////////////////
// SL-05 -- Statuszeile alle fuenf Minuten (PRIO_STAT_INTERVAL_S).
//
// Viele Werte, deshalb ein Struct statt einer Parameterlawine. Alle
// Intervallzaehler setzt der Aufrufer nach dem Druck auf null (exchange(0)).
struct setlogStatFields
{
    uint8_t  util_pct;        // Kanalauslastung ueber das 5-min-Fenster in %
    uint32_t rx_ms;           // aufsummierte RX-Luftzeit im Fenster
    uint32_t tx_ms;           // aufsummierte TX-Luftzeit im Fenster
    uint32_t newid;           // neue msg_id im Dedup-Ring (SL-01)
    uint32_t dup;             // erkannte Kopien (SL-01)
    uint32_t err;             // RX-/CRC-Fehler (SL-04)
    uint32_t txn;             // eigene Sendungen (SL-03)
    uint32_t txfail;          // vom TX-Watchdog abgebrochene Sendungen
    uint8_t  ringmax;         // Hochwasser von txRingDepth() im Fenster
    uint8_t  ring_size;       // MAX_RING des Boards
    uint16_t drop[5];         // stat_drop_count[1..5], Prio 1..5
    uint16_t mh;              // Nachbarzahl aus nbr_views (bis Welle 4 MHeard-Zaehlung)
    uint32_t heap;            // freier Heap in Byte
    uint32_t trk_interval_s;  // Trickle-Intervall in Sekunden
    uint16_t trk_consistent;  // konsistente HEYs seit letztem Reset
    uint8_t  fw_major;        // shortVERSION()
    char     fw_sub;          // shortSUBVERSION()
    uint32_t flash;           // FLASH_VERSION
    uint32_t up_s;            // Uptime in Sekunden
    uint32_t t_ms;            // millis()
    // OR-STAT, appended at the end of the line (ms values, see onrx_stats.h)
    uint32_t onrx_n;          // OnRxDone calls in the window
    uint32_t onrx_avg_ms;
    uint32_t onrx_p95_ms;
    uint32_t onrx_p99_ms;
    uint32_t onrx_max_ms;
    uint32_t onrx_warn;       // calls > ONRXDONE_WARN_MS
};

// ring.stat kind=stat, the 5 minute line under --setlog on.
void logStatLine(const struct setlogStatFields &f);

//////////////////////////////////////////////////////////////////////////////
// WQ-01 (2026-09-05): queue panel on the rxlog web page -- reines
// Rechenhilfsmittel fuer das Dedup-Fenster, keine Formatierer-Funktion.
//
// Effektives Dedup-Gedaechtnisfenster in ganzen Minuten:
//
//     window_min = round(ring_size * interval_s / (newid * 60))
//
// Herleitung: newid neue msg_id in interval_s Sekunden fuellen den Ring mit
// ring_size Slots. Bei dieser Rate braucht der Ring ring_size / (newid /
// interval_s) Sekunden, um sich einmal komplett umzudrehen -- das ist das
// Zeitfenster, in dem eine bereits gesehene msg_id noch als Duplikat erkannt
// wird, bevor ihr Slot ueberschrieben ist. Umgeformt auf Minuten:
// ring_size * interval_s / (newid * 60).
//
// Die Feldmessung in src/dedup_functions.h beziffert den sicheren Korridor
// mit ungefaehr 40 bis 48 Minuten; dieser Helfer liefert den aktuellen Wert
// zum Vergleich gegen diesen Korridor.
//
// newid == 0 oder interval_s == 0 liefert 0 (Aufrufer zeigt "n/a" -- eine
// Rate von null neuen IDs hat kein sinnvolles Fenster).
uint32_t setlogDedupWindowMin(uint32_t newid, uint32_t interval_s, uint32_t ring_size);

//////////////////////////////////////////////////////////////////////////////
// SL-06/SL-03 -- Herkunftskennung fuer ringSource[].
//
// Bewusst `inline` im Header und nicht in setlog_lines.cpp: txring_functions.cpp
// braucht die Abbildung, wird aber in `env:native_aprs` gebaut, wo
// setlog_lines.cpp NICHT im build_src_filter steht (dort laeuft test_txring).
// Als Header-Inline entsteht keine Link-Abhaengigkeit.
//
// Abbildung der `source`-Labels, die addTxRingEntry() heute nur in der
// `RING_WRITE ... src=`-Zeile druckt:
//
//   "rx_relay", "rx_ack_fwd", "rx_dm_ack_gw", "rx_dm_ack_new"  -> 'r'
//        alles, was aus einem Empfang heraus weitergereicht wird
//   "udp_rx"                                                    -> 'g'
//        vom Server eingespeist (WiFi-UDP und RAK-Ethernet nutzen dasselbe
//        Label)
//   alles andere ("user_msg", "beacon", "user_pos", "phone_msg", ...) -> 'o'
static inline uint8_t setlogRingSourceCode(const char *source)
{
    if(source == NULL)
        return (uint8_t)'o';

    if(strncmp(source, "rx_", 3) == 0)
        return (uint8_t)'r';

    if(strcmp(source, "udp_rx") == 0)
        return (uint8_t)'g';

    return (uint8_t)'o';
}

#endif // _SETLOG_LINES_H_
