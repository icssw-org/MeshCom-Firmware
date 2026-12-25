// NOTIFY-01: unified beeper core. Pure header: no Arduino, no settings global, no clock.
// The caller passes `now` (millis()) and applies the returned output change to the board output.
// Step values and the Morse timing are those of the Heltec T114 beeper by DH1FR (upstream #1347,
// src/nrf52/t114_beep.cpp), which is the reference this core must stay equivalent to.
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#define BEEP_MAX_STEPS        128
#define BEEP_HZ               3400    // loudest pitch of the T114 piezo; also the Morse and alarm pitch
#define BEEP_MORSE_UNIT_MS    50      // one dot; a dash is 3 units
#define BEEP_ALARM_DM_PAUSE_MS 3000
#define BEEP_ALARM_DEFAULT_MS 60000u
#define BEEP_CALL_LEN         10
#define BEEP_ID_RING          8
#define BEEP_MELODIES         3       // selectable 1..N; 0 = the built-in tone of each kind

struct BeepStep { uint16_t hz; uint16_t ms; };   // hz 0 = silence

// Output change of one pass: change == false means "leave the output as it is".
struct BeepOut { bool change; uint16_t hz; };

// One code byte per step: an index into kBeepSteps (flash), or BEEP_CODE_CUSTOM = the single
// BeepStep `custom` held in the sequence (the --beeptest tone). Zero-initialised = empty.
#define BEEP_CODE_CUSTOM      0xFF

static const BeepStep kBeepSteps[] = {
    { 3400, 30 }, { 3400, 50 }, { 3400, 100 }, { 3400, 120 }, { 3400, 150 }, { 3400, 200 },
    { 0, 50 }, { 0, 100 }, { 0, 400 }, { 0, BEEP_ALARM_DM_PAUSE_MS },
    { 3000, 200 }, { 2600, 150 },
};
#define BEEP_NSTEPS (sizeof(kBeepSteps) / sizeof(kBeepSteps[0]))

struct BeepSeq
{
    uint8_t  code[BEEP_MAX_STEPS];
    BeepStep custom;      // valid while has_custom
    bool     has_custom;
    uint8_t  n;
    uint8_t  i;
    bool     run;
    uint32_t start;   // now when the current step began
    uint32_t dur;     // length of the current step in ms
};

enum BeepPattern { BEEP_PAT_MSG, BEEP_PAT_GROUP, BEEP_PAT_POS, BEEP_PAT_START, BEEP_PAT_WAKE, BEEP_PAT_SLEEP, BEEP_PAT_MORSE, BEEP_PAT_TEST };
enum BeepAlarmKind { BEEP_ALARM_NONE = 0, BEEP_ALARM_DM, BEEP_ALARM_EMC };
enum BeepKind { BEEP_K_NONE = 0, BEEP_K_MSG, BEEP_K_GROUP, BEEP_K_DM, BEEP_K_DM_ALARM, BEEP_K_EMC_ALARM };

struct BeepAlarm
{
    BeepAlarmKind kind;
    uint32_t      start_ms;
    uint32_t      timeout_ms;
    char          call[BEEP_CALL_LEN];
    uint8_t       melody;     // 0 = built-in cycle of the kind
};

struct BeepCore { BeepSeq seq; BeepAlarm alarm; };

struct BeepIdRing { uint32_t ids[BEEP_ID_RING]; uint8_t head; uint8_t count; };

// ---- sequencer ---------------------------------------------------------------------------

inline void beepSeqClear(BeepSeq &s) { s.n = 0; s.has_custom = false; }

inline BeepStep beepSeqStep(const BeepSeq &s, uint8_t i)
{
    return s.code[i] == BEEP_CODE_CUSTOM ? s.custom : kBeepSteps[s.code[i]];
}

inline void beepSeqAdd(BeepSeq &s, uint16_t hz, uint16_t ms)
{
    if(s.n < BEEP_MAX_STEPS)
    {
        uint8_t c = BEEP_CODE_CUSTOM;
        for(uint8_t k = 0; k < BEEP_NSTEPS; k++)
            if(kBeepSteps[k].hz == hz && kBeepSteps[k].ms == ms) { c = k; break; }
        if(c == BEEP_CODE_CUSTOM)
        {
            // One custom slot: a second, different pair is dropped rather than played wrong.
            if(s.has_custom && (s.custom.hz != hz || s.custom.ms != ms))
                return;
            s.custom.hz = hz;
            s.custom.ms = ms;
            s.has_custom = true;
        }
        s.code[s.n++] = c;
    }
}

inline BeepOut beepSeqBegin(BeepSeq &s, uint32_t now)
{
    BeepOut o = { false, 0 };
    if(s.n == 0)
        return o;
    s.i = 0;
    s.run = true;
    s.start = now;
    BeepStep st = beepSeqStep(s, 0);
    s.dur = st.ms;
    o.change = true;
    o.hz = st.hz;
    return o;
}

// Wrap-safe (uint32_t subtraction). A finished sequence reports silence once.
inline BeepOut beepSeqTick(BeepSeq &s, uint32_t now)
{
    BeepOut o = { false, 0 };
    if(!s.run)
        return o;
    if((uint32_t)(now - s.start) < s.dur)
        return o;

    s.i++;
    o.change = true;
    if(s.i >= s.n)
    {
        s.run = false;
        s.n = 0;
        s.has_custom = false;
        o.hz = 0;
        return o;
    }
    s.start = now;
    BeepStep st = beepSeqStep(s, s.i);
    s.dur = st.ms;
    o.hz = st.hz;
    return o;
}

// ---- pattern builders (each replaces the content of `s`) ---------------------------------

inline void beepBuildMsg(BeepSeq &s)   { beepSeqClear(s); beepSeqAdd(s, BEEP_HZ, 120); }
inline void beepBuildPos(BeepSeq &s)   { beepSeqClear(s); beepSeqAdd(s, BEEP_HZ, 30); }

inline void beepBuildGroup(BeepSeq &s)
{
    beepSeqClear(s);
    beepSeqAdd(s, BEEP_HZ, 30);   // the position tone, twice
    beepSeqAdd(s, 0, 50);
    beepSeqAdd(s, BEEP_HZ, 30);
}

inline void beepBuildStart(BeepSeq &s)
{
    beepSeqClear(s);
    beepSeqAdd(s, 3000, 200);     // dark
    beepSeqAdd(s, BEEP_HZ, 200);  // bright
}

inline void beepBuildWake(BeepSeq &s)
{
    beepSeqClear(s);
    beepSeqAdd(s, 2600, 150);     // low
    beepSeqAdd(s, 0, 50);
    beepSeqAdd(s, BEEP_HZ, 150);  // high
}

inline void beepBuildSleep(BeepSeq &s)
{
    beepSeqClear(s);
    beepSeqAdd(s, BEEP_HZ, 200);  // the power-on tones, reversed
    beepSeqAdd(s, 3000, 200);
}

inline const char *beepMorseOf(char c)
{
    static const char *const letters[26] = {
        ".-", "-...", "-.-.", "-..", ".", "..-.", "--.", "....", "..", ".---", "-.-", ".-..", "--",
        "-.", "---", ".--.", "--.-", ".-.", "...", "-", "..-", "...-", ".--", "-..-", "-.--", "--.." };
    static const char *const digits[10] = {
        "-----", ".----", "..---", "...--", "....-", ".....", "-....", "--...", "---..", "----." };

    if(c >= 'A' && c <= 'Z') return letters[c - 'A'];
    if(c >= 'a' && c <= 'z') return letters[c - 'a'];
    if(c >= '0' && c <= '9') return digits[c - '0'];
    if(c == '/')             return "-..-.";
    return NULL;
}

// The SSID after '-' is left out; characters without a code are skipped.
inline void beepBuildMorse(BeepSeq &s, const char *call)
{
    beepSeqClear(s);
    if(call == NULL)
        return;

    for(const char *p = call; *p != 0 && *p != '-'; p++)
    {
        const char *code = beepMorseOf(*p);
        if(code == NULL)
            continue;

        for(const char *q = code; *q != 0; q++)
        {
            beepSeqAdd(s, BEEP_HZ, (*q == '.') ? BEEP_MORSE_UNIT_MS : 3 * BEEP_MORSE_UNIT_MS);
            beepSeqAdd(s, 0, BEEP_MORSE_UNIT_MS);          // gap between the elements
        }
        beepSeqAdd(s, 0, 2 * BEEP_MORSE_UNIT_MS);          // letter gap: 3 units in total
    }
}

// Emergency cycle steps: 3 x (100 on, 100 off), 400 pause. Appended, the sequence is not cleared.
inline void beepAppendEmcCycle(BeepSeq &s)
{
    for(int k = 0; k < 3; k++)
    {
        beepSeqAdd(s, BEEP_HZ, 100);
        beepSeqAdd(s, 0, 100);
    }
    beepSeqAdd(s, 0, 400);
}

// Own melodies, at most 1.5 s each. Every pair must be listed in kBeepSteps (one byte per step).
static const BeepStep kBeepMelodyRise[] = {                 // three notes upwards
    { 2600, 150 }, { 0, 50 }, { 3000, 200 }, { 0, 50 }, { 3400, 200 } };
static const BeepStep kBeepMelodyKnock[] = {                // two knocks, then two notes downwards
    { 3400, 50 }, { 0, 50 }, { 3400, 50 }, { 0, 100 }, { 3000, 200 }, { 0, 50 }, { 2600, 150 } };
static const BeepStep kBeepMelodySwing[] = {                // high and low, twice
    { 3400, 100 }, { 0, 50 }, { 2600, 150 }, { 0, 50 }, { 3400, 100 }, { 0, 50 }, { 2600, 150 } };

inline bool beepMelodyValid(uint8_t melody) { return melody >= 1 && melody <= BEEP_MELODIES; }

// Appended, the sequence is not cleared. An unknown number appends nothing.
inline void beepAppendMelody(BeepSeq &s, uint8_t melody)
{
    static const struct { const BeepStep *step; uint8_t n; } list[BEEP_MELODIES] = {
        { kBeepMelodyRise,  (uint8_t)(sizeof(kBeepMelodyRise) / sizeof(BeepStep)) },
        { kBeepMelodyKnock, (uint8_t)(sizeof(kBeepMelodyKnock) / sizeof(BeepStep)) },
        { kBeepMelodySwing, (uint8_t)(sizeof(kBeepMelodySwing) / sizeof(BeepStep)) },
    };
    if(!beepMelodyValid(melody))
        return;
    for(uint8_t k = 0; k < list[melody - 1].n; k++)
        beepSeqAdd(s, list[melody - 1].step[k].hz, list[melody - 1].step[k].ms);
}

inline void beepBuildMelody(BeepSeq &s, uint8_t melody) { beepSeqClear(s); beepAppendMelody(s, melody); }

// DM: Morse of the sender, then a silent pause. Emergency: see beepAppendEmcCycle.
// A melody replaces the tones, the pause of the kind stays.
inline void beepBuildAlarmCycle(BeepSeq &s, BeepAlarmKind kind, const char *call, uint8_t melody = 0)
{
    if(beepMelodyValid(melody))
    {
        beepBuildMelody(s, melody);
        beepSeqAdd(s, 0, (kind == BEEP_ALARM_EMC) ? 400 : BEEP_ALARM_DM_PAUSE_MS);
        return;
    }
    if(kind == BEEP_ALARM_EMC)
    {
        beepSeqClear(s);
        beepAppendEmcCycle(s);
        return;
    }
    beepBuildMorse(s, call);
    beepSeqAdd(s, 0, BEEP_ALARM_DM_PAUSE_MS);
}

// --beep test: one DM cycle with the own call, then one emergency cycle; no timeout, no alarm state.
// Appended straight to s: no second BeepSeq (144 B) on the nRF52 loop stack.
inline void beepBuildTest(BeepSeq &s, const char *call)
{
    beepBuildAlarmCycle(s, BEEP_ALARM_DM, call);
    beepAppendEmcCycle(s);
}

// --beep test with the configured melodies: DM signal, group melody (only if one is set), alarm cycle.
// All 0 gives the same steps as beepBuildTest().
inline void beepBuildTestConfigured(BeepSeq &s, const char *call, uint8_t mel_dm, uint8_t mel_group, uint8_t mel_alarm)
{
    if(beepMelodyValid(mel_dm))
        beepBuildMelody(s, mel_dm);
    else
        beepBuildMorse(s, call);
    beepSeqAdd(s, 0, BEEP_ALARM_DM_PAUSE_MS);
    if(beepMelodyValid(mel_group))
    {
        beepAppendMelody(s, mel_group);
        beepSeqAdd(s, 0, 400);
    }
    if(beepMelodyValid(mel_alarm))
    {
        beepAppendMelody(s, mel_alarm);
        beepSeqAdd(s, 0, 400);
    }
    else
        beepAppendEmcCycle(s);
}

// ---- core: single tones and alarm --------------------------------------------------------

inline bool beepAlarmActive(const BeepCore &c) { return c.alarm.kind != BEEP_ALARM_NONE; }

inline uint16_t beepCurrentHz(const BeepCore &c) { return c.seq.run ? beepSeqStep(c.seq, c.seq.i).hz : (uint16_t)0; }

// A single tone is ignored while another sequence runs and while an alarm is active (T114
// behaviour plus V9). SLEEP is the exception: it drops whatever runs and ends an alarm.
// The caller builds nothing: BEEP_PAT_MORSE takes the callsign, the others ignore `call`.
// `melody` replaces the built-in tone of BEEP_PAT_GROUP and BEEP_PAT_MORSE (the DM tone) only.
inline BeepOut beepCorePlay(BeepCore &c, BeepPattern p, const char *call, uint32_t now, uint8_t melody = 0)
{
    BeepOut none = { false, 0 };

    if(p == BEEP_PAT_SLEEP)
    {
        c.alarm.kind = BEEP_ALARM_NONE;
        c.seq.run = false;
    }
    else if(c.seq.run || beepAlarmActive(c))
        return none;

    if((p == BEEP_PAT_GROUP || p == BEEP_PAT_MORSE) && beepMelodyValid(melody))
    {
        beepBuildMelody(c.seq, melody);
        return beepSeqBegin(c.seq, now);
    }

    switch(p)
    {
        case BEEP_PAT_MSG:   beepBuildMsg(c.seq);   break;
        case BEEP_PAT_GROUP: beepBuildGroup(c.seq); break;
        case BEEP_PAT_POS:   beepBuildPos(c.seq);   break;
        case BEEP_PAT_START: beepBuildStart(c.seq); break;
        case BEEP_PAT_WAKE:  beepBuildWake(c.seq);  break;
        case BEEP_PAT_SLEEP: beepBuildSleep(c.seq); break;
        case BEEP_PAT_MORSE: beepBuildMorse(c.seq, call); break;
        case BEEP_PAT_TEST:  beepBuildTest(c.seq, call);  break;
        default:             return none;
    }
    return beepSeqBegin(c.seq, now);
}

inline BeepOut beepCoreTone(BeepCore &c, uint16_t hz, uint16_t ms, uint32_t now)
{
    BeepOut none = { false, 0 };
    if(c.seq.run || beepAlarmActive(c))
        return none;
    beepSeqClear(c.seq);
    beepSeqAdd(c.seq, hz, ms);
    return beepSeqBegin(c.seq, now);
}

inline void beepAlarmSetCall(BeepAlarm &a, const char *call)
{
    size_t n = 0;
    if(call != NULL)
        while(n < BEEP_CALL_LEN - 1 && call[n] != 0)
        {
            a.call[n] = call[n];
            n++;
        }
    a.call[n] = 0;
}

// Starts or refreshes an alarm. Every trigger restarts the timeout. Emergency replaces a DM
// alarm at once; a DM never replaces an emergency alarm; a new DM sender replaces the Morse
// call from the next cycle on. An alarm preempts a running single tone.
inline BeepOut beepAlarmTrigger(BeepCore &c, BeepAlarmKind kind, const char *call, uint32_t timeout_ms, uint32_t now,
                                uint8_t melody = 0)
{
    BeepOut none = { false, 0 };
    if(kind == BEEP_ALARM_NONE)
        return none;

    c.alarm.start_ms = now;
    c.alarm.timeout_ms = (timeout_ms == 0) ? BEEP_ALARM_DEFAULT_MS : timeout_ms;

    if(c.alarm.kind == BEEP_ALARM_EMC)
        return none;                                  // EMC stays; a DM only restarts the timeout

    if(c.alarm.kind == BEEP_ALARM_DM && kind == BEEP_ALARM_DM)
    {
        beepAlarmSetCall(c.alarm, call);              // next cycle uses the new sender
        c.alarm.melody = melody;
        return none;
    }

    c.alarm.kind = kind;                              // new alarm, or EMC over DM
    beepAlarmSetCall(c.alarm, call);
    c.alarm.melody = melody;
    beepBuildAlarmCycle(c.seq, kind, c.alarm.call, melody);
    return beepSeqBegin(c.seq, now);
}

// True when an alarm was active (the click is consumed). The caller silences the output.
inline bool beepAlarmClear(BeepCore &c)
{
    bool was = beepAlarmActive(c);
    c.alarm.kind = BEEP_ALARM_NONE;
    if(was)
        c.seq.run = false;
    return was;
}

// --beep dm off ends a running DM alarm; an emergency alarm stays. True when one was ended.
inline bool beepAlarmClearDm(BeepCore &c)
{
    return c.alarm.kind == BEEP_ALARM_DM && beepAlarmClear(c);
}

inline BeepOut beepCoreTick(BeepCore &c, uint32_t now)
{
    if(!beepAlarmActive(c))
        return beepSeqTick(c.seq, now);

    if((uint32_t)(now - c.alarm.start_ms) >= c.alarm.timeout_ms)   // ends exactly at start + timeout
    {
        BeepOut o = { true, 0 };
        c.alarm.kind = BEEP_ALARM_NONE;
        c.seq.run = false;
        return o;
    }

    BeepOut o = beepSeqTick(c.seq, now);
    if(!c.seq.run)                                    // cycle over: same cycle again
    {
        beepBuildAlarmCycle(c.seq, c.alarm.kind, c.alarm.call, c.alarm.melody);
        BeepOut b = beepSeqBegin(c.seq, now);
        if(b.change)
            return b;
    }
    return o;
}

// ---- classifier --------------------------------------------------------------------------

inline bool beepIdRingHas(const BeepIdRing &r, uint32_t id)
{
    for(uint8_t k = 0; k < r.count && k < BEEP_ID_RING; k++)
        if(r.ids[k] == id)
            return true;
    return false;
}

inline void beepIdRingPush(BeepIdRing &r, uint32_t id)
{
    r.ids[r.head] = id;
    r.head = (uint8_t)((r.head + 1) % BEEP_ID_RING);
    if(r.count < BEEP_ID_RING)
        r.count++;
}

// group_no is the result of CheckGroup() (0 = no group). The emergency group (emgrp > 0) is
// the only group that alarms. An alarm kind whose msg_id is in the ring is dropped (K3);
// msg_id 0 is never deduplicated. `ring` may be NULL. dm_on off silences DMs, alarm included;
// group_on off silences group tones, not the emergency alarm.
inline BeepKind beepClassify(const char *dest, const char *src, const char *own_call, uint32_t group_no,
                             uint32_t emgrp, uint32_t msg_id, bool alarm_on, BeepIdRing *ring,
                             bool dm_on = true, bool group_on = true)
{
    bool own = (own_call != NULL && own_call[0] != 0);

    if(own && src != NULL && strcmp(src, own_call) == 0)
        return BEEP_K_NONE;                           // own echo

    BeepKind k;
    if(own && dest != NULL && strcmp(dest, own_call) == 0)
        k = !dm_on ? BEEP_K_NONE : alarm_on ? BEEP_K_DM_ALARM : BEEP_K_DM;
    else if(group_no > 0 && emgrp > 0 && group_no == emgrp)
        k = alarm_on ? BEEP_K_EMC_ALARM : group_on ? BEEP_K_GROUP : BEEP_K_NONE;
    else if(group_no > 0)
        k = group_on ? BEEP_K_GROUP : BEEP_K_NONE;
    else
        k = BEEP_K_MSG;

    if((k == BEEP_K_DM_ALARM || k == BEEP_K_EMC_ALARM) && ring != NULL && msg_id != 0)
    {
        if(beepIdRingHas(*ring, msg_id))
            return BEEP_K_NONE;
        beepIdRingPush(*ring, msg_id);
    }
    return k;
}

// ---- pin levels --------------------------------------------------------------------------

inline bool beepIdleLevel(bool active_low) { return active_low; }                  // idle = inactive level
inline bool beepBuzzerLevel(bool on, bool active_low) { return on != active_low; }
inline bool beepLedLevel(bool on, bool active_low) { return on != active_low; }
inline bool beepLedOn(uint16_t hz) { return hz > 0; }                              // LED follows the tone
