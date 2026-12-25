#pragma once

// Rohframe-Mitschnitt fuer die Luftschnittstelle.
//
// Wozu: die Logausgabe der Firmware zeigt Frames DEKODIERT
// (printBuffer_aprs()) -- also das Ergebnis unseres Parsers, nicht das, was
// auf dem Kanal lag. Ein Frame, den der Decoder falsch liest, steht falsch
// geparst im Log; nichts darin verraet die Wahrheit. Fuer Interop-Analysen
// und als Testkorpus (test/test_aprs_fuzz, test/test_aprs_reencode) braucht
// es die Bytes selbst.
//
// Bisher gab es nur zwei Teilquellen: der CRC-Dump der VERWORFENEN Frames
// (esp32_main.cpp, nur ESP32) und ein Hex-Dump hinter `-D MC_TEST_HOOKS`, der
// in keinem Produktionsbuild einkompiliert ist. Dieses Modul macht den
// Mitschnitt zur Laufzeit schaltbar.
//
// Warum gepuffert und nicht direkt gedruckt:
//
//   RX  OnRxDone() laeuft auf nRF52 im Timer-Service-Task mit 1 KB Stack;
//       printfdeb() belegt allein ~900 Byte davon (300 B Formatpuffer +
//       600 B Ausgabepuffer, printfdeb_functions.cpp:78/119). Dazu kaemen
//       ~48 ms Serial-Zeit fuer eine 550 Zeichen lange Zeile -- mitten im
//       RX-Pfad.
//
//   TX  Der Mitschnitt sitzt in doTX() zwischen der CAD-Entscheidung
//       "Kanal frei" und startTransmit(). Eine halbe Sekunde Serial-Ausgabe
//       an dieser Stelle wuerde die Kanalmessung entwerten, auf der der
//       Sendezeitpunkt beruht.
//
// Deshalb: captureFrame() kopiert nur (memcpy, kein printf, keine
// Allokation), captureDrain() gibt aus dem Loop-Kontext aus.
//
// Der Ring ist byteorientiert statt slotorientiert: typische Frames sind
// 45-130 Byte, feste 255-Byte-Slots wuerden den groessten Teil des RAM
// verschenken. Bei 768 Byte fasst er ~9 Positionsbaken oder 2 Maximalframes.
//
// Verworfene Frames werden gezaehlt und gemeldet. Das ist kein Beiwerk: der
// Mitschnitt wird genau dann lueckenhaft, wenn der Kanal voll ist -- also in
// den Kollisionslagen, um derentwillen man ihn einschaltet. Ein Korpus, der
// nicht sagt was fehlt, behauptet Vollstaendigkeit die er nicht hat.

#include <stdint.h>
#include <stddef.h>

#include "configuration_global.h"   // MC_DIAG

// Wie MC_INJECT_HOOKS (test_inject.h): default einkompiliert, mit
// -D MC_DIAG=0 vollstaendig herausgebaut. Gesetzt nur auf der RAM-knappsten
// Variante (E22_XML, dieselbe die auch DISABLE_NET_CONSOLE traegt) -- der Ring
// + Drain-Zeile kosten ~1,4 kB statisches DRAM.
//
// Der Schalter hiess bis 2026-09-16 MC_CAPTURE und wohnte hier. Er heisst
// jetzt MC_DIAG und wohnt in configuration_global.h, weil er nicht mehr nur
// den Mitschnitt schaltet, sondern auch die vier --spec*-Kommandos -- eine
// Politik, ein Name, ein Ort. Begruendung dort. R3-11/D2-09.

// Schaltet den TX-Mitschnitt: "--txcapture on/off", persistiert in
// node_sset4 Bit 0x0008. Der RX-Mitschnitt haengt an bLORADEBUG.
// Bleibt auch bei MC_DIAG=0 ein echtes Global, damit Kommando-Handler
// und Settings-Laden unveraendert kompilieren (setzt dann ein totes Flag).
extern bool bTXCAPTURE;

#if MC_DIAG

/**
 * @brief Legt einen Frame in den Mitschnittring.
 *
 * Aufrufbar aus Radio-Callback-Kontext: kopiert nur, druckt nicht, allokiert
 * nicht. Passt der Frame nicht mehr in den Ring, wird er verworfen und
 * gezaehlt (die Zaehlung erscheint in der naechsten Ausgabe).
 *
 * @param dir   'R' fuer Empfang, 'T' fuer Senden
 * @param buf   Frame-Bytes
 * @param len   Anzahl Bytes
 * @param rssi  nur fuer 'R' sinnvoll
 * @param snr   nur fuer 'R' sinnvoll
 */
void captureFrame(char dir, const uint8_t *buf, uint16_t len, int16_t rssi, int8_t snr);

// captureNext(): what it delivers.
enum CaptureKind : uint8_t { CAPTURE_NONE, CAPTURE_FRAME, CAPTURE_DROPPED };

// CAPTURE_FRAME sets dir, len, rssi, snr; CAPTURE_DROPPED sets dropped, serial_bytes.
struct CaptureRecord
{
    char          dir;
    uint16_t      len;
    int16_t       rssi;
    int8_t        snr;
    uint32_t      dropped;
    unsigned long serial_bytes;
};

/**
 * @brief Holt den naechsten gepufferten Satz, die Bytes als Hex nach `hex`.
 *
 * Trennt das Lesen vom Drucken, damit der Ring nativ testbar ist
 *. Ein zu kleiner Puffer kuerzt das Hex, der Satz ist
 * trotzdem verbraucht.
 *
 * @return CAPTURE_NONE bei leerem Ring ohne Verlustmeldung.
 */
CaptureKind captureNext(CaptureRecord &rec, char *hex, size_t hexsz);

/**
 * @brief Gibt hoechstens einen gepufferten Frame aus.
 *
 * Aus dem Loop-Kontext aufzurufen (main.cpp). Ein Frame pro Durchlauf haelt
 * die Loop-Latenz bei ~48 ms Serial-Zeit statt bei einem Vielfachen davon.
 */
void captureDrain(void);

#else // MC_DIAG=0: herausgebaut, Aufrufer kompilieren unveraendert

inline void captureFrame(char, const uint8_t *, uint16_t, int16_t, int8_t)
{
}
inline void captureDrain(void)
{
}

#endif // MC_DIAG
