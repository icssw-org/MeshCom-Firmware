/**
 * Radio front end of the Heltec V4, see pa_control.h.
 */

#include "pa_control.h"

#if defined(BOARD_HELTEC_V4) && defined(HELTEC_V4_HAS_PA)

#include "mesh_log.h"

static bool s_v43 = false;

void initPAControl() {
    pinMode(P_LORA_PA_POWER, OUTPUT);
    digitalWrite(P_LORA_PA_POWER, HIGH);
    delay(1);   // supply of the chip up, or its pull is not there yet

    pinMode(P_LORA_PA_EN, INPUT);
    delay(1);
    s_v43 = digitalRead(P_LORA_PA_EN) == HIGH;

    pinMode(P_LORA_PA_EN, OUTPUT);
    digitalWrite(P_LORA_PA_EN, HIGH);

    pinMode(s_v43 ? P_LORA_PA_CTX : P_LORA_PA_TX_EN, OUTPUT);
    disablePATransmit();

    mlog('I', "sys.boot what=%s", s_v43 ? "kct8103l" : "gc1109");
}

void enablePATransmit() {
    digitalWrite(s_v43 ? P_LORA_PA_CTX : P_LORA_PA_TX_EN, HIGH);
}

void disablePATransmit() {
    digitalWrite(s_v43 ? P_LORA_PA_CTX : P_LORA_PA_TX_EN, LOW);   // V4.3: receive with the amplifier
}

#endif
