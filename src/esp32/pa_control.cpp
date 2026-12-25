/**
 * Radio front end of the Heltec V4, see pa_control.h.
 */

#include "pa_control.h"

#if defined(BOARD_HELTEC_V4) && defined(HELTEC_V4_HAS_PA)

#include "mesh_log.h"
#include "meshcom_settings.h"

static bool s_v43 = false;
static bool s_sending = false;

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
    s_sending = true;
    digitalWrite(s_v43 ? P_LORA_PA_CTX : P_LORA_PA_TX_EN, HIGH);
}

void disablePATransmit() {
    s_sending = false;
    // V4.3: low = receive with the amplifier, high = around it
    if(s_v43)
        digitalWrite(P_LORA_PA_CTX, meshcom_settings.node_rxamp ? LOW : HIGH);
    else
        digitalWrite(P_LORA_PA_TX_EN, LOW);
}

bool paHasRxBypass(void) { return s_v43; }

void paApplyRxAmp(void) {
    if(!s_sending)
        disablePATransmit();
}

#endif
