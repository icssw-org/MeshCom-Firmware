/* debug_gate.h - compile-time gate for the bulky debug output lines.
 *
 * On a normal nRF52 build (INSTRUMENT_ENABLED == 0) the code and strings behind
 * --debug, --bledebug and --wxdebug are not in the image: DBG_GEN, DBG_BLE and
 * DBG_WX are the constant (false), so the compiler drops every guarded block.
 * The variables bDEBUG, bBLEDEBUG, bWXDEBUG, their settings bits and commands
 * stay real (writes, command table, boot restore, info page keep the variable).
 * Every READ that only guards output uses the macro. ESP32, native and
 * INSTRUMENT builds read the variable as before.
 *
 * lint: test/golden/debug_gate_lint.py allows a raw read of the variables
 * only where it is listed there.
 */
#pragma once

/* instrument.h defines INSTRUMENT_ENABLED (default 0, forced 0 off ESP32/nRF52),
 * so the result cannot depend on the include order of the caller. */
#include "instrument.h"

#if defined(NRF52_SERIES) && !INSTRUMENT_ENABLED
  #define DEBUG_GATE_COMPILED_OUT 1
  #define DBG_GEN (false)
  #define DBG_BLE (false)
  #define DBG_WX  (false)
#else
  #define DEBUG_GATE_COMPILED_OUT 0
  #define DBG_GEN (bDEBUG)
  #define DBG_BLE (bBLEDEBUG)
  #define DBG_WX  (bWXDEBUG)
#endif
