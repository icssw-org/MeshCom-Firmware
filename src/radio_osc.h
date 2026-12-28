// EORA-TX-01: oscillator detection of the SX1268 module on the Ebyte EoRa-S3-400TB (plain crystal or TCXO on DIO3).
// Only BOARD_EORA_S3_400TB builds it (src/esp32/radio_osc.cpp); no other board changes its radio start-up.
// The result lives in RAM: every start detects again. The selection itself is pure: src/radio_osc_select.h.
#ifndef _RADIO_OSC_H_
#define _RADIO_OSC_H_

#if defined(BOARD_EORA_S3_400TB)

#include <stddef.h>
#include <stdint.h>

enum RadioOscReq : uint8_t
{
    ROSC_REQ_XTAL,      // crystal mode, DIO3 without voltage
    ROSC_REQ_TCXO,      // TCXO mode, 1.6 V on DIO3 (the start-up before this detection)
    ROSC_REQ_TCXO22,    // TCXO mode, 2.2 V on DIO3 (Ebyte manual)
    ROSC_REQ_AUTO       // detect again and use the result
};

enum RadioOscRes : uint8_t
{
    ROSC_SET_OK,        // the radio runs in the requested (AUTO: detected) mode
    ROSC_SET_BUSY,      // refused: no radio, sending, receiving; nothing was touched
    ROSC_SET_FAILED,    // the requested mode did not start; the radio is back in the mode radioOscText() names
    ROSC_SET_DOWN       // the radio did not come back completely (radio.osc_fail lines); restart the node
};

// Begin of the RF chip, called by loraChipBegin(). First call: detect. Later calls: the mode in use, no probing.
// Returns the RadioLib status of the final begin().
int radioOscBegin(void);

// --radioosc <mode>: switch now, until the next restart. Loop context only. Receives again when it returns.
RadioOscRes radioOscSet(RadioOscReq req);

// --radioosc: print the kept detection report and the mode in use again (radio.osc lines).
void radioOscReport(void);

// One short text without line end for --info and the replies, for example "xtal 0 mV (auto, xtal_ok)"; with rc= if
// the last begin() failed.
void radioOscText(char *buf, size_t size);

// Loop: prints the report once more about 60 s after the start (native USB loses the first lines).
void radioOscService(uint32_t now_ms);

// Loop, after the end of a transmission and before the receiver starts: device errors since the last such line
// (--loradebug on).
void radioOscTxDone(void);

#endif
#endif // _RADIO_OSC_H_
