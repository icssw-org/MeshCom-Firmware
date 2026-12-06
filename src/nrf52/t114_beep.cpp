// Heltec T114: piezo beeper output (PWM), by DH1FR (upstream #1347). See t114_beep.h.
// NOTIFY-01: the sequencer, the patterns and the Morse table moved to src/beep_core.h (same values,
// pinned by test/test_beep_core); this file keeps pwmOn()/pwmOff() unchanged and exposes them as
// beepOutTone()/beepOutOff() for src/beep.cpp.

#if defined(BOARD_HELTEC_T114)

#include <Arduino.h>
#include <string.h>
#include "HardwarePWM.h"

#include "configuration.h"
#include "t114_beep.h"
#include "beep.h"

#if defined(PIN_BEEPER)

#define BEEP_TOKEN    0x54424550u   // owner token of the PWM module ("TBEP")

static bool g_pwm = false;

static void pwmOff()
{
    if(!g_pwm)
        return;

    HwPWM2.removePin(PIN_BEEPER);
#if defined(PIN_BEEPER2)
    HwPWM2.removePin(PIN_BEEPER2);
#endif
    HwPWM2.stop();
    HwPWM2.releaseOwnership(BEEP_TOKEN);
    pinMode(PIN_BEEPER, OUTPUT);
    digitalWrite(PIN_BEEPER, LOW);   // idle low: no DC across the piezo
#if defined(PIN_BEEPER2)
    pinMode(PIN_BEEPER2, OUTPUT);
    digitalWrite(PIN_BEEPER2, LOW);
#endif
    g_pwm = false;
}

static void pwmOn(uint16_t hz)
{
    if(g_pwm || hz < 100 || hz > 8000)
        return;

    if(!HwPWM2.takeOwnership(BEEP_TOKEN))   // module busy: stay silent, keep the timing
        return;

    const uint16_t top = (uint16_t)(1000000UL / hz);   // 16 MHz / 16 = 1 MHz counter clock

    HwPWM2.setMaxValue(top);
    HwPWM2.setClockDiv(PWM_PRESCALER_PRESCALER_DIV_16);
    HwPWM2.addPin(PIN_BEEPER);
#if defined(PIN_BEEPER2)
    HwPWM2.addPin(PIN_BEEPER2);
#endif
    HwPWM2.writePin(PIN_BEEPER, top / 2);   // 50 % duty: loudest
#if defined(PIN_BEEPER2)
    HwPWM2.writePin(PIN_BEEPER2, top / 2, true);   // inverted: antiphase to PIN_BEEPER, the piezo sees +/-3.3 V
#endif
    g_pwm = true;
}

// Output of the unified beeper (src/beep.cpp): one step = pwmOff() + pwmOn(hz), as the T114 sequencer did.
void beepOutTone(uint16_t hz)
{
    pwmOff();
    pwmOn(hz);
}

void beepOutOff()
{
    pwmOff();
}

#else

void beepOutTone(uint16_t) {}
void beepOutOff() {}

#endif

#endif
