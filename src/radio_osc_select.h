// EORA-TX-01: which oscillator mode the probe results lead to. Pure (no Arduino, no RadioLib), used by
// src/esp32/radio_osc.cpp.
#ifndef _RADIO_OSC_SELECT_H_
#define _RADIO_OSC_SELECT_H_

#include <stdint.h>

// Voltage on DIO3 in millivolts; 0 = crystal mode.
constexpr uint16_t ROSC_MV_XTAL   = 0;
constexpr uint16_t ROSC_MV_TCXO   = 1600;   // the value of today's call, radio.begin(433.175)
constexpr uint16_t ROSC_MV_TCXO22 = 2200;   // Ebyte manual

constexpr uint8_t ROSC_XTAL_TRIES = 3;

// SX126x device errors: PLL calibration, oscillator start, PLL lock.
constexpr uint16_t ROSC_ERR_PLL_CALIB  = 4;
constexpr uint16_t ROSC_ERR_XOSC_START = 32;
constexpr uint16_t ROSC_ERR_PLL_LOCK   = 64;

struct RadioOscOutcome
{
    bool run;
    bool ok;
};

struct RadioOscProbes
{
    RadioOscOutcome xtal[ROSC_XTAL_TRIES];
    RadioOscOutcome tcxo16;
    RadioOscOutcome tcxo22;
};

enum RadioOscWhy : uint8_t
{
    ROSC_WHY_XTAL_OK,
    ROSC_WHY_XTAL_FAIL,
    ROSC_WHY_BOTH_FAIL,
    ROSC_WHY_NO_CHIP,
    ROSC_WHY_BEGIN_FAIL,
    ROSC_WHY_COMMAND
};

struct RadioOscChoice
{
    bool today_call;    // start with radio.begin(433.175), no probed mode
    uint16_t mv;
    RadioOscWhy why;
};

// One probe passes: no SPI error or timeout (rc) and none of the three device errors.
inline bool radioOscProbeOk(int16_t rc, uint16_t err)
{
    return rc == 0 && !(err & (ROSC_ERR_PLL_CALIB | ROSC_ERR_XOSC_START | ROSC_ERR_PLL_LOCK));
}

inline bool radioOscXtalOk(const RadioOscProbes &p)
{
    for (uint8_t i = 0; i < ROSC_XTAL_TRIES; i++)
        if (p.xtal[i].run && p.xtal[i].ok)
            return true;
    return false;
}

// Another crystal probe: none passed yet and fewer than ROSC_XTAL_TRIES were run.
inline bool radioOscNeedXtalProbe(const RadioOscProbes &p)
{
    return !radioOscXtalOk(p) && !p.xtal[ROSC_XTAL_TRIES - 1].run;
}

// 2.2 V only after the crystal probes and the 1.6 V probe all failed.
inline bool radioOscNeedTcxo22(const RadioOscProbes &p)
{
    return !radioOscXtalOk(p) && !(p.tcxo16.run && p.tcxo16.ok);
}

inline RadioOscChoice radioOscSelect(const RadioOscProbes &p)
{
    if (radioOscXtalOk(p))
        return {false, ROSC_MV_XTAL, ROSC_WHY_XTAL_OK};
    if (p.tcxo16.run && p.tcxo16.ok)
        return {false, ROSC_MV_TCXO, ROSC_WHY_XTAL_FAIL};
    if (p.tcxo22.run && p.tcxo22.ok)
        return {false, ROSC_MV_TCXO22, ROSC_WHY_XTAL_FAIL};
    return {true, ROSC_MV_TCXO, ROSC_WHY_BOTH_FAIL};
}

// Mode the chip is in after today's call returned 0. RadioLib falls back to crystal mode without saying so
// when the oscillator does not start at 1.6 V (SX126x::modSetup()); the 1.6 V probe shows that case.
inline uint16_t radioOscTodayMv(bool probed16, uint16_t err16)
{
    return (probed16 && (err16 & ROSC_ERR_XOSC_START)) ? ROSC_MV_XTAL : ROSC_MV_TCXO;
}

inline const char *radioOscWhyWord(RadioOscWhy why)
{
    switch (why)
    {
        case ROSC_WHY_XTAL_OK:    return "xtal_ok";
        case ROSC_WHY_XTAL_FAIL:  return "xtal_fail";
        case ROSC_WHY_BOTH_FAIL:  return "both_fail";
        case ROSC_WHY_NO_CHIP:    return "no_chip";
        case ROSC_WHY_BEGIN_FAIL: return "begin_fail";
        case ROSC_WHY_COMMAND:    return "command";
    }
    return "command";
}

// The select line is written at level E for these.
inline bool radioOscWhyIsError(RadioOscWhy why)
{
    return why == ROSC_WHY_BOTH_FAIL || why == ROSC_WHY_NO_CHIP || why == ROSC_WHY_BEGIN_FAIL;
}

#endif // _RADIO_OSC_SELECT_H_
