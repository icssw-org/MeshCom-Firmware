#pragma once

#include <stdint.h>
#include <stdbool.h>

// Mindestabstand zwischen zwei selbst erzeugten Positions-Beacons des
// "sofort senden"-Pfades (uintervall == 0x9999: --sendpos, Doppelklick auf den
// User-Button, und die EXTUDP-Telemetrie-Injektion).
//
// Warum das noetig ist:
// Der periodische Beacon-Pfad in esp32_main.cpp/nrf52_main.cpp haelt seit
// POSINFO-LAG-01 POSINFO_AUTO_MIN_MS (60 s) ab dem letzten Positions-TX jeder
// Art ein (posinfo_timer_min und lastOwnPosTx, posinfo_timer.h). Der Sofort-Pfad haelt gar keine ein: jeder Ausloeser
// erzeugt genau einen Beacon, ohne zu pruefen, wann der letzte hinausging.
//
// handleExternTelemetry() (extudp_functions.cpp) ruft sendPosition() einmal pro
// angenommenem {"type":"tele"}-Datagramm auf. Diese Schnittstelle ist
// unauthentifiziert und liegt im LAN: eine Quelle, die im Loop-Takt sendet,
// laesst den Knoten im Loop-Takt beaconen. Dasselbe gilt fuer eine App oder ein
// Skript, das --sendpos in einer Schleife schickt.
//
// Feldbefund 2026-08-30 (mcmap-Rohlog interlink, DL6MDF-11): 25.146
// Positionsrahmen in 21 Minuten, ~20 Rahmen/s, jeder mit frischer msg_id --
// der 10-Bit-Zaehler node_msgid (0..999) lief alle ~50 s einmal komplett durch,
// darum sah der Hub "genau 1000 verschiedene msg_ids, jede 24-26 mal". Die
// Rahmen waren nicht wiederholt, sondern jeweils neu erzeugt: der
// Batteriewert schwankt von Rahmen zu Rahmen (88/92/100/91/93 %), was ein
// erneut ausgespielter Puffer nicht kann. Derselbe Knoten sendet regulaer
// einen Beacon alle 30 Minuten.
//
// Die Schranke hier macht diese Klasse unmoeglich, unabhaengig davon, welcher
// Ausloeser sie antreibt: aus jedem Sofort-Pfad geht hoechstens alle
// BEACON_SHOT_MIN_MS ein eigener Positionsrahmen hinaus. Der periodische Pfad
// und der Track-/APRS-Pfad bleiben unberuehrt -- sie tragen ihre eigene,
// laengere Kadenz.

// 30 s: Mindestabstand fuer manuelle Sofort-Beacons (--sendpos, Button).
// Automatische Beacons (Intervall, Track/SmartBeaconing, posinfo_shot inkl.
// --posshot und App-Positions-Push, EXTUDP-Telemetrie) halten
// POSINFO_AUTO_MIN_MS (60 s) ein.
#define BEACON_SHOT_MIN_MS (30UL * 1000UL)

// 60 s: minimum spacing of AUTOMATIC position beacons (periodic, track, smart beaconing, posinfo_shot)
// from the last position TX of any kind. aprs.fi warns when a station's average interval drops
// below ~30 s; 60 s is a 2x margin. Also gates --posshot, the app position push and EXTUDP telemetry
// (deferred via posinfo_shot). Manual sends (--sendpos, button) keep BEACON_SHOT_MIN_MS.
#define POSINFO_AUTO_MIN_MS (60UL * 1000UL)

/**
 * @brief Darf jetzt ein Sofort-Beacon ("send now") ausgesendet werden?
 *
 * Reine Funktion, damit sie nativ testbar ist (test_beacon_rate).
 *
 * @param now_ms   millis() jetzt
 * @param last_ms  millis() des letzten selbst erzeugten Positions-Beacons
 * @param have_last false, solange noch nie einer hinausging (dann immer erlaubt)
 * @param min_ms   Mindestabstand in Millisekunden
 * @return true, wenn gesendet werden darf
 *
 * Die Differenz wird als uint32_t gebildet, damit der millis()-Ueberlauf nach
 * 49,7 Tagen nicht faelschlich zu einer riesigen Wartezeit fuehrt -- dieselbe
 * Rechenweise, die der Rest der Firmware seit test_millis_rollover verwendet.
 */
static inline bool beaconShotAllowed(uint32_t now_ms, uint32_t last_ms,
                                     bool have_last, uint32_t min_ms)
{
    if(!have_last)
        return true;

    return (uint32_t)(now_ms - last_ms) >= min_ms;
}

// Manual send command with its own spacing (--sendtele, --sendtrack): one state
// per command, so they neither block each other nor automatic beacons.
// Track mode sends LoRa-APRS frames on another frequency. MeshCom nodes do not hear them (and drop that format), so
// a normal mesh position goes out as well, at least this often.
#define TRACK_MESH_MS 300000UL

struct PosRoute
{
    bool aprs;
    bool mesh;
};

// hasTrackFreq: the country has a LoRa-APRS frequency (868 has none, the mesh position stays).
static inline PosRoute posRoute(bool track, bool fix, bool hasTrackFreq, uint32_t now_ms, uint32_t last_mesh_ms)
{
    if(!track || !fix)
        return {false, true};
    return {hasTrackFreq, (uint32_t)(now_ms - last_mesh_ms) >= TRACK_MESH_MS};
}

struct CmdShotState
{
    uint32_t last_ms;
    bool have;
    uint32_t refused;   // refusals since the last accepted send
};

// false = still inside BEACON_SHOT_MIN_MS after the last frame that went out.
static inline bool cmdShotAllowed(CmdShotState *s, uint32_t now_ms)
{
    if(beaconShotAllowed(now_ms, s->last_ms, s->have, BEACON_SHOT_MIN_MS))
        return true;
    s->refused++;
    return false;
}

// A frame went out: the window starts here, not at an attempt that sent nothing.
static inline void cmdShotSent(CmdShotState *s, uint32_t now_ms)
{
    s->have = true;
    s->last_ms = now_ms;
    s->refused = 0;
}
