// hey_policy.h -- pure decision helpers for the periodic (trickle) HEY.
//
// F6 (docs/soak-20260928-verdict.md Finding 6, docs/soak-20260928-impl-plan.md
// "Gateway flag design"): receivers learn "sender is a gateway" from a HEY to
// "HG" and let that flag lapse after NBR_GW_HOLD_MIN = 3 x TRICKLE_IMAX_S. A
// trickle-suppressed gateway can stay silent for hours (DK5EN-98 heard none
// from DK5EN-1 for 15.6 h), so the sender side guarantees at least one HG per
// TRICKLE_IMAX_S: a gateway does not suppress when its next trickle decision
// would come later than Imax after its last own HEY. Non-gateways keep the
// plain RFC 6206 rule.
//
// Why the next decision counts: a check of "is my last HEY already Imax old?"
// alone is not enough. Measured 17.12.2026: the first version only asked "is my last HEY
// already Imax old?". After a topology change the ramp decisions (60 ... 960 s)
// all came too early, the doubling then put the next one a whole Imax after
// the last suppressed one, and a test gateway stayed silent for 58 min. Receivers
// with older firmware (45 min hold) dropped its gateway flag.
//
// ENABLE_SOFTSER builds (t_deck, vision-master-e290) wait 10 min longer
// between decisions; there the bound is Imax + 10 min = 40 min, still under
// the 45 min hold of older receivers.
//
// Platform-neutral on purpose: compiled into the native suite.
#pragma once

#include <stdint.h>

// Age of the last own HEY in ms. Never sent since boot -> "infinitely old"
// (UINT32_MAX), so a gateway is never suppressed before its first HEY.
// Unsigned subtraction: correct across a millis() wrap.
inline uint32_t heySinceLastOwn(uint32_t now_ms, uint32_t last_own_ms, bool have_last)
{
    return have_last ? (uint32_t)(now_ms - last_own_ms) : 0xFFFFFFFFu;
}

// Time from this trickle decision to the next one: the interval doubles after
// every decision, capped at Imax (esp32_main.cpp / nrf52_main.cpp), plus the
// fixed extra of ENABLE_SOFTSER builds. cur_ms is the interval this decision
// ran on, after any topology reset to Imin.
inline uint32_t heyNextDecisionMs(uint32_t cur_ms, uint32_t imax_ms, uint32_t extra_ms)
{
    uint32_t next = (cur_ms < imax_ms / 2) ? cur_ms * 2 : imax_ms;
    return next + extra_ms;
}

// true = skip this trickle HEY.
//   consistent   consistent HEYs heard in the current interval
//   k            redundancy threshold (TRICKLE_K)
//   is_gateway   bGATEWAY
//   since_last_own_hey_ms  see heySinceLastOwn()
//   next_decision_ms       see heyNextDecisionMs()
//   imax_ms      TRICKLE_IMAX_S * 1000
inline bool heyShouldSuppress(int consistent, int k, bool is_gateway,
                              uint32_t since_last_own_hey_ms, uint32_t next_decision_ms,
                              uint32_t imax_ms)
{
    if(consistent < k)
        return false;
    // 64 bit: "never sent" is UINT32_MAX. ">=": the next decision fires late,
    // never early, so reaching exactly Imax there would already overshoot.
    if(is_gateway && (uint64_t)since_last_own_hey_ms + next_decision_ms >= imax_ms)
        return false;   // keep the HG alive at least once per Imax
    return true;
}
