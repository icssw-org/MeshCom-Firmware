#pragma once

// C5 carve-out (DRY unification U6, audit row D3-05): the country table out of
// lora_setcountry().
//
// The switch was 14 near-identical blocks, each assigning the same six
// settings fields, doubled by a `#if BOARD_RAK4630 || USE_HELTEC_T114 ||
// BOARD_T_ECHO` because those boards store different units (see radio_units.h
// and OPT-D14). countryProfile() is the pure half: it reads nothing, writes
// only the struct, and depends on nothing but the per-variant configuration
// macros -- which is what makes test_country_twin possible, one native env per
// `#if` side, all 15 codes compared as tuples.
//
// The field types mirror the settings struct, and the values are in the
// platform's STORED unit, not a normalized one: freq is MHz on the SX127x path
// and Hz on the SX126x path, bw is kHz vs a bandwidth index, cr is a 4/N
// denominator vs an index. Normalizing them is OPT-D14's job and a separate
// decision; this carve preserves the split exactly as it is.
#define TRACK_FREQ_NONE_SENTINEL 999 // no APRS/track frequency defined for this region

// Can this node send LoRa-APRS? false for a node_track_freq that stands for "none" (country 868) and on the
// T-LoRa V2.1, where doTX() has no LoRa-APRS path: no such frame is queued then, positions go out on the mesh.
static inline bool countryHasTrackFreq(float track_freq)
{
#if defined(BOARD_TLORA_OLV216)
    (void)track_freq;
    return false;
#else
    return track_freq != (float)TRACK_FREQ_NONE_SENTINEL;
#endif
}

struct CountryProfile
{
    float freq;
    float bw;
    int   sf;
    int   cr;
    float track_freq;
    int   preamble;
};

// Fills `out` for a country code and returns true. Returns false for code 7
// (MAN, manual), which is not a table entry at all: it validates whatever is
// already stored rather than assigning literals, so it stays with the caller.
// Unknown codes fall to the EU default and return true, as the switch did.
bool countryProfile(int iCtry, CountryProfile &out);

// RF-EU-RETIRE-01 (2026-12-02): EU (0) is retired, every request for it runs
// as EU8 (8). Returns the code a node really uses; all other codes pass
// through unchanged. Boot has mapped a stored 0 to 8 since 4.34w; this covers
// --setctry EU and every other path through lora_setcountry().
int countryCanonical(int iCtry);
