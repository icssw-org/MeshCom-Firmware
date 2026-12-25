// NOTIFY-01: unified beeper glue. See beep.h; the logic is src/beep_core.h.

#if defined(BEEP_DISPATCH_HOST)
// host test seam (test/test_beep_dispatch): stub environment and a recorder instead of the board headers
#include <beep_dispatch_env.h>
#else
#include <Arduino.h>

#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "aprs_structures.h"

#if defined(BOARD_HELTEC_T114) && defined(PIN_BEEPER)
#include "nrf52/t114_beep.h"
#define BEEP_OUT_PWM 1
#elif defined(BOARD_T_DECK) || defined(BOARD_T_DECK_PLUS)
#include <esp32/esp32_audio.h>
#define BEEP_OUT_AUDIO 1
#elif defined(ESP32)
#include "esp32/beep_esp32.h"
#define BEEP_OUT_LEDC 1
#endif
#endif

// after the board includes: Audio.h changes the GCC optimize level, which must not split the declarations from their definitions
#include "beep_core.h"   // after the board includes too: beepAlarmClear() is overloaded in beep_core.h and beep.h
#include "beep.h"

static BeepCore   g_core;   // zero-initialised: no sequence, no alarm
#if !defined(BEEP_OUT_AUDIO)
static BeepIdRing g_ring;   // T-Deck plays its sound file and has no alarm, so no ring there
#endif

#if defined(BEEP_OUT_PWM) || defined(BEEP_OUT_LEDC)

// a board output exists and, on ESP32, is configured
static bool outReady()
{
#if defined(BEEP_OUT_LEDC)
    return beepOutConfigured();
#else
    return true;
#endif
}

static void outLed(bool on)
{
#if defined(BEEP_OUT_LEDC)
    beepOutLed(on);
#else
    (void)on;
#endif
}

static void apply(BeepOut o)
{
    if(!o.change)
        return;
    if(o.hz > 0)
        beepOutTone(o.hz);
    else
        beepOutOff();
    outLed(beepLedOn(o.hz));
}

static void silence()
{
    beepOutOff();
    outLed(false);
}

#else

static bool outReady() { return false; }
static void apply(BeepOut) {}
static void silence() {}

#endif

static bool beepOn() { return meshcom_settings.node_beep && outReady(); }

static void playSingle(BeepPattern p)
{
    if(!beepOn())
        return;
    apply(beepCorePlay(g_core, p, NULL, millis()));
}

void beepTick()
{
    if(!outReady())
        return;
    apply(beepCoreTick(g_core, millis()));
}

void beepTone(uint16_t hz, uint16_t ms)
{
    if(!outReady())
        return;
    apply(beepCoreTone(g_core, hz, ms, millis()));
}

void beepWake()  { playSingle(BEEP_PAT_WAKE); }
void beepStart() { playSingle(BEEP_PAT_START); }
void beepPos()   { playSingle(BEEP_PAT_POS); }

void beepSleep()
{
    if(!outReady())
        return;

    if(meshcom_settings.node_beep)
    {
        apply(beepCorePlay(g_core, BEEP_PAT_SLEEP, NULL, millis()));
        while(g_core.seq.run)   // blocking on purpose: deep sleep follows right after this
        {
            apply(beepCoreTick(g_core, millis()));
            delay(5);
        }
    }
    silence();
#if defined(BEEP_OUT_LEDC)
    beepOutHold();
#endif
}

void beepOnText(struct aprsMessage &aprsmsg, int group_no)
{
#if defined(BEEP_OUT_AUDIO)
    // T-Deck (+ Plus): the event keeps its sound file or CW, gated by --mute inside the audio code (not by --beep).
    (void)aprsmsg;
    (void)group_no;
    audio_play_file_or_cw(meshcom_settings.node_audio_msg, 12, 'r');
    return;
#else
    if(!beepOn())
        return;

    const uint32_t emgrp = meshcom_settings.node_beep_emgrp > 0 ? (uint32_t)meshcom_settings.node_beep_emgrp : 0;
    const BeepKind k = beepClassify(aprsmsg.msg_destination_call, aprsmsg.msg_source_call, meshcom_settings.node_call,
                                    group_no > 0 ? (uint32_t)group_no : 0, emgrp, (uint32_t)aprsmsg.msg_id,
                                    meshcom_settings.node_beep_alarm != 0, &g_ring);
    const uint32_t now = millis();
    const uint32_t timeout_ms = (meshcom_settings.node_beep_time >= 10 && meshcom_settings.node_beep_time <= 3600)
                                    ? (uint32_t)meshcom_settings.node_beep_time * 1000u : BEEP_ALARM_DEFAULT_MS;

    switch(k)
    {
        case BEEP_K_MSG:       apply(beepCorePlay(g_core, BEEP_PAT_MSG, NULL, now)); break;
        case BEEP_K_GROUP:     apply(beepCorePlay(g_core, BEEP_PAT_GROUP, NULL, now)); break;
        case BEEP_K_DM:        apply(beepCorePlay(g_core, BEEP_PAT_MORSE, aprsmsg.msg_source_call, now)); break;
        case BEEP_K_DM_ALARM:  apply(beepAlarmTrigger(g_core, BEEP_ALARM_DM, aprsmsg.msg_source_call, timeout_ms, now)); break;
        case BEEP_K_EMC_ALARM: apply(beepAlarmTrigger(g_core, BEEP_ALARM_EMC, aprsmsg.msg_source_call, timeout_ms, now)); break;
        default: break;
    }
#endif
}

bool beepAlarmClear()
{
    const bool was = beepAlarmClear(g_core);
    if(was)
        silence();
    return was;
}

bool beepBusy()
{
    return g_core.seq.run || beepAlarmActive(g_core);
}

void beepAlarmTest()
{
#if defined(BEEP_OUT_AUDIO)
    audio_play_file_or_cw(meshcom_settings.node_audio_msg, 12, 'r');
#else
    if(!outReady())
        return;
    beepAlarmClear(g_core);
    g_core.seq.run = false;
    apply(beepCorePlay(g_core, BEEP_PAT_TEST, meshcom_settings.node_call, millis()));
#endif
}

void beepOutputApply()
{
#if defined(BEEP_OUT_LEDC)
    beepOutInit();
#endif
    beepAlarmClear(g_core);
    g_core.seq.run = false;
    silence();
}
